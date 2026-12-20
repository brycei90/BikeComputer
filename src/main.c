#include <zephyr/kernel.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <hal/nrf_gpio.h>
#include <errno.h>
#include <zephyr/drivers/uart.h>
#include <stdlib.h>
#include <string.h>
#include <zephyr/bluetooth/bluetooth.h>
#include <zephyr/bluetooth/gap.h>
#include <zephyr/bluetooth/uuid.h>
#include <zephyr/sys/atomic.h>

/* ==========================================
 * I2C DEVICE ADDRESSES
 * ========================================== */

#define BMA         0x14
#define BMP         0x47
#define MAX_GAUGE   0x36

static const struct device *const bus =
    DEVICE_DT_GET(DT_NODELABEL(i2c0));

/* ==========================================
 * LCD PIN ASSIGNMENTS
 * ========================================== */

#define CLK_PIN   NRF_GPIO_PIN_MAP(0, 13)
#define SI_PIN    NRF_GPIO_PIN_MAP(0, 14)
#define CS_PIN    NRF_GPIO_PIN_MAP(0, 15)
#define COM_PIN   NRF_GPIO_PIN_MAP(1, 8)
#define DISP_PIN  NRF_GPIO_PIN_MAP(0, 25)

/* ==========================================
 * BLUETOOTH LOW ENERGY
 * ========================================== */

static atomic_t ble_packets;
static atomic_t hr_packets;

static atomic_t last_hr_rssi = ATOMIC_INIT(-127);

struct scan_result {
    char name[32];
    bool heart_rate;
};

/* ==========================================
 * PARSE BLUETOOTH ADVERTISEMENTS
 * ========================================== */

static bool ble_parse(struct bt_data *data,
                      void *user_data)
{
    struct scan_result *result = user_data;

    switch (data->type) {

    case BT_DATA_NAME_SHORTENED:
    case BT_DATA_NAME_COMPLETE:
    {
        size_t len = data->data_len;

        if (len >= sizeof(result->name)) {
            len = sizeof(result->name) - 1;
        }

        memcpy(result->name, data->data, len);

        result->name[len] = '\0';

        break;
    }

    case BT_DATA_UUID16_SOME:
    case BT_DATA_UUID16_ALL:

        for (size_t i = 0;
             i + 1 < data->data_len;
             i += 2) {

            uint16_t uuid =
                sys_get_le16(&data->data[i]);

            /* Heart Rate Service */

            if (uuid == 0x180D) {
                result->heart_rate = true;
            }
        }

        break;

    case BT_DATA_SVC_DATA16:

        if (data->data_len >= 2 &&
            sys_get_le16(data->data) == 0x180D) {

            result->heart_rate = true;
        }

        break;

    default:
        break;
    }

    return true;
}

/* ==========================================
 * BLUETOOTH DEVICE DISCOVERY
 * ========================================== */

static void ble_device_found(
    const bt_addr_le_t *addr,
    int8_t rssi,
    uint8_t type,
    struct net_buf_simple *ad)
{
    (void)addr;
    (void)type;

    struct scan_result result = {0};

    atomic_inc(&ble_packets);

    bt_data_parse(ad, ble_parse, &result);

    /* Heart rate sensor detected */

    if (result.heart_rate) {

        atomic_set(&last_hr_rssi, rssi);

        if (atomic_inc(&hr_packets) == 0) {

            printk("\n========================\n");
            printk("HEART RATE SENSOR FOUND!\n");
            printk("Name: %s\n",
                   result.name[0] ?
                   result.name : "Unnamed");

            printk("RSSI: %d dBm\n", rssi);
            printk("========================\n");
        }
    }

    /* Print a limited sample of named devices */

    if (result.name[0] != '\0') {

        static int64_t last_print;

        int64_t now = k_uptime_get();

        if (now - last_print >= 500) {

            printk("BLE: %s | %d dBm\n",
                   result.name,
                   rssi);

            last_print = now;
        }
    }
}

/* ==========================================
 * BLUETOOTH INITIALIZATION
 * ========================================== */

static int ble_init(void)
{
    int err;

    printk("\nInitializing Bluetooth...\n");

    err = bt_enable(NULL);

    if (err) {

        printk("Bluetooth initialization "
               "failed: %d\n", err);

        return err;
    }

    printk("Bluetooth initialized!\n");

    err = bt_le_scan_start(
        BT_LE_SCAN_ACTIVE,
        ble_device_found
    );

    if (err) {

        printk("Bluetooth scan failed: %d\n",
               err);

        return err;
    }

    printk("Bluetooth scanning started!\n");

    return 0;
}

/* ==========================================
 * BLUETOOTH STATUS
 * ========================================== */

static void ble_status(void)
{
    printk("\n--- Bluetooth Diagnostics ---\n");

    printk("BLE packets: %d\n",
           (int)atomic_get(&ble_packets));

    printk("HR packets: %d\n",
           (int)atomic_get(&hr_packets));

    if (atomic_get(&hr_packets) > 0) {

        printk("Last HR RSSI: %d dBm\n",
               (int)atomic_get(&last_hr_rssi));

    } else {

        printk("Searching for HR sensor...\n");
    }
}

	/* ==========================================
 * GPS CONFIGURATION
 * ========================================== */

#define GPS_UART_NODE DT_NODELABEL(uart0)
#define GPS_LINE_SIZE 128

static const struct device *const gps_uart =
    DEVICE_DT_GET(GPS_UART_NODE);

K_MSGQ_DEFINE(gps_queue, GPS_LINE_SIZE, 16, 4);

static char gps_buffer[GPS_LINE_SIZE];
static int gps_index = 0;

static int speed10 = -1;
static int sats = -1;

static int64_t rmc_time = -10000;
static int64_t gga_time = -10000;

static unsigned int gps_messages = 0;

/* ==========================================
 * GPS UART INTERRUPT
 * ========================================== */

static void gps_callback(const struct device *dev,
                         void *user_data)
{
    (void)user_data;

    uint8_t c;

    if (!uart_irq_update(dev)) {
        return;
    }

    if (!uart_irq_rx_ready(dev)) {
        return;
    }

    while (uart_fifo_read(dev, &c, 1) == 1) {

        /* Start of a new NMEA sentence */

        if (c == '$') {
            gps_index = 0;
        }

        if (gps_index == 0 && c != '$') {
            continue;
        }

        if (c == '\r') {
            continue;
        }

        if (c == '\n') {

            gps_buffer[gps_index] = '\0';

            k_msgq_put(&gps_queue,
                       gps_buffer,
                       K_NO_WAIT);

            gps_index = 0;

        } else if (gps_index < GPS_LINE_SIZE - 1) {

            gps_buffer[gps_index++] = c;

        } else {

            gps_index = 0;
        }
    }
}

/* ==========================================
 * GPS INITIALIZATION
 * ========================================== */

static int gps_init(void)
{
    if (!device_is_ready(gps_uart)) {

        printk("GPS UART not ready!\n");

        return -1;
    }

    int rc = uart_irq_callback_user_data_set(
        gps_uart,
        gps_callback,
        NULL);

    if (rc != 0) {

        printk("GPS callback error: %d\n", rc);

        return rc;
    }

    uart_irq_rx_enable(gps_uart);

    printk("GPS UART initialized at 9600 baud\n");

    return 0;
}

/* ==========================================
 * HEXADECIMAL CONVERSION
 * ========================================== */

static int gps_hexval(char c)
{
    if (c >= '0' && c <= '9') {
        return c - '0';
    }

    if (c >= 'A' && c <= 'F') {
        return c - 'A' + 10;
    }

    return -1;
}

/* ==========================================
 * KNOTS TO KM/H
 * Returns speed in tenths of km/h
 * ========================================== */

static int knots10(const char *s)
{
    if (*s < '0' || *s > '9') {
        return -1;
    }

    int n = 0;
    int scale = 1;

    while (*s >= '0' && *s <= '9') {

        n = n * 10 + (*s++ - '0');

        if (n > 999) {
            return -1;
        }
    }

    if (*s == '.') {

        s++;

        while (*s >= '0' && *s <= '9') {

            if (scale < 1000) {

                scale *= 10;

                n = n * 10 + (*s - '0');
            }

            s++;
        }
    }

    if (*s) {
        return -1;
    }

    return (n * 1852 + 50 * scale)
           / (100 * scale);
}

/* ==========================================
 * GPS SIGNAL STRENGTH
 * ========================================== */

static int peaks[10];
static int64_t peak_second;

static void age_peaks(int64_t now)
{
    int64_t sec = now / 1000;

    if (sec - peak_second > 10) {
        peak_second = sec - 10;
    }

    while (peak_second < sec) {
        peaks[++peak_second % 10] = 0;
    }
}

static void gsv(char *line, int64_t now)
{
    age_peaks(now);

    int *peak = &peaks[peak_second % 10];

    char *p = line;

    for (int i = 0; i <= 19 && p; i++) {

        char *next = strchr(p, ',');

        if (next) {
            *next++ = '\0';
        }

        /* C/N0 fields in GSV messages */

        if (i >= 7 &&
            (i - 7) % 4 == 0 &&
            *p &&
            strlen(p) <= 2 &&
            strspn(p, "0123456789") == strlen(p)) {

            int value = atoi(p);

            if (value > *peak) {
                *peak = value;
            }
        }

        p = next;
    }
}

/* ==========================================
 * NMEA MESSAGE PARSER
 * ========================================== */

static void parse_gps(char *line, int64_t now)
{
    char *star = strchr(line, '*');

    if (!star ||
        strlen(star) != 3 ||
        line[0] != '$') {

        return;
    }

    /* Verify NMEA checksum */

    unsigned int sum = 0;

    for (char *p = line + 1; p < star; p++) {

        sum ^= (unsigned char)*p;
    }

    if (gps_hexval(star[1]) != (int)(sum >> 4) ||
        gps_hexval(star[2]) != (int)(sum & 15)) {

        return;
    }

    gps_messages++;

    *star = '\0';

	/* Process satellite signal information */

	if (strlen(line) >= 7 &&
		strncmp(line + 3, "GSV,", 4) == 0) {

		gsv(line, now);

		return;
	}

    /* Separate fields while preserving empty fields */

    char *f[8] = {line};

    for (int i = 1; i < 8; i++) {

        char *comma = strchr(f[i - 1], ',');

        if (!comma) {
            return;
        }

        *comma = '\0';

        f[i] = comma + 1;
    }

    char *end = strchr(f[7], ',');

    if (end) {
        *end = '\0';
    }

    if (strlen(f[0]) != 6) {
        return;
    }

    /* RMC contains speed and fix validity */

    if (!strcmp(f[0] + 3, "RMC")) {

        rmc_time = now;

        if (!strcmp(f[2], "A")) {

            speed10 = knots10(f[7]);

        } else {

            speed10 = -1;
        }
    }

    /* GGA contains satellite count */

    else if (!strcmp(f[0] + 3, "GGA")) {

        gga_time = now;

        sats = -1;

        if (*f[7] &&
            strlen(f[7]) <= 2 &&
            strspn(f[7], "0123456789") ==
            strlen(f[7])) {

            sats = atoi(f[7]);
        }
    }
}

/* ==========================================
 * PROCESS GPS MESSAGES
 * ========================================== */

static void gps_process(void)
{
    char line[GPS_LINE_SIZE];

    int64_t now = k_uptime_get();
	age_peaks(now);

    while (k_msgq_get(&gps_queue,
                      line,
                      K_NO_WAIT) == 0) {

        /* Print selected raw NMEA messages */

        if (strstr(line, "RMC,") ||
		strstr(line, "GGA,") ||
		strstr(line, "GSV,")) {

		printk("%s\n", line);
	}

        parse_gps(line, now);
    }

    /* Discard stale data */

    if (now - rmc_time > 3000) {
        speed10 = -1;
    }

    if (now - gga_time > 3000) {
        sats = -1;
    }

    printk("GPS messages: %u\n", gps_messages);

    if (sats >= 0) {

        printk("Satellites used: %d\n", sats);

    } else {

        printk("Waiting for GPS satellite data\n");
    }

    if (speed10 >= 0) {

        printk("GPS FIX | Speed: %d.%d km/h\n",
               speed10 / 10,
               speed10 % 10);

    } else {

        printk("GPS: Waiting for valid speed fix\n");
    }
}

/* ==========================================
 * SENSOR INITIALIZATION
 * ========================================== */

static int setup(uint8_t addr)
{
    uint8_t id;

    int rc = i2c_reg_read_byte(
        bus, addr, addr == BMA ? 0x00 : 0x01, &id);

    if (rc) {
        return rc;
    }

    if (id != (addr == BMA ? 0x90 : 0x50)) {
        printk("Unexpected ID at 0x%02X: 0x%02X\n",
               addr, id);
        return -ENODEV;
    }

    if (addr == BMA) {

        /* BMA400 normal mode */
        rc = i2c_reg_write_byte(bus, BMA, 0x19, 0x02);

        if (rc) {
            return rc;
        }

        k_msleep(5);

        /* +/-2g, 100 Hz */
        rc = i2c_reg_write_byte(bus, BMA, 0x1A, 0x38);

        if (rc) {
            return rc;
        }

        return i2c_reg_write_byte(bus, BMA, 0x1B, 0x00);
    }

    /* BMP581 standby mode */
    rc = i2c_reg_write_byte(bus, BMP, 0x37, 0xE0);

    if (rc) {
        return rc;
    }

    k_msleep(20);

    /* Pressure x8, temperature x1 */
    rc = i2c_reg_write_byte(bus, BMP, 0x36, 0x58);

    if (rc) {
        return rc;
    }

    /* Normal mode, 5 Hz */
    return i2c_reg_write_byte(bus, BMP, 0x37, 0xE1);
}

/* ==========================================
 * BMA400 ACCELEROMETER
 * ========================================== */

static int axis_mg(const uint8_t *p)
{
    int x = sys_get_le16(p) & 0x0FFF;

    if (x & 0x0800) {
        x -= 4096;
    }

    return x * 1000 / 1024;
}

static void acceleration(void)
{
    uint8_t b[6];

    int rc = i2c_burst_read(bus, BMA, 0x04,
                            b, sizeof(b));

    if (rc) {
        printk("BMA400 read error %d\n", rc);
        return;
    }

    printk("BMA400  X=%d Y=%d Z=%d mg\n",
           axis_mg(b),
           axis_mg(b + 2),
           axis_mg(b + 4));
}

/* ==========================================
 * PRESSURE ALTITUDE CALCULATION
 * ========================================== */

static int pressure_altitude(uint32_t pa)
{
    static const int16_t metres[] = {
        9165, 9054, 8945, 8837, 8731, 8625,
        8522, 8419, 8318, 8217, 8118, 8020,
        7924, 7828, 7733, 7640, 7547, 7456,
        7365, 7275, 7186, 7098, 7011, 6925,
        6840, 6755, 6672, 6589, 6507, 6425,
        6344, 6265, 6185, 6107, 6029, 5952,
        5875, 5799, 5724, 5649, 5575, 5502,
        5429, 5357, 5285, 5214, 5143, 5073,
        5003, 4934, 4866, 4798, 4730, 4663,
        4597, 4531, 4465, 4400, 4335, 4271,
        4207, 4144, 4081, 4018, 3956, 3894,
        3833, 3772, 3711, 3651, 3591, 3532,
        3473, 3414, 3356, 3298, 3240, 3183,
        3126, 3069, 3013, 2957, 2901, 2846,
        2791, 2736, 2681, 2627, 2573, 2520,
        2467, 2414, 2361, 2309, 2256, 2205,
        2153, 2102, 2051, 2000, 1949, 1899,
        1849, 1799, 1750, 1700, 1651, 1603,
        1554, 1506, 1458, 1410, 1362, 1315,
        1267, 1220, 1174, 1127, 1081, 1035,
        989, 943, 897, 852, 807, 762,
        717, 673, 629, 584, 540, 497,
        453, 410, 366, 323, 281, 238,
        195, 153, 111, 69, 27, -15,
        -56, -97, -139, -180, -220, -261,
        -302, -342, -382, -422, -462, -502,
        -541, -581, -620, -659, -698
    };

    int i = (pa - 30000) / 500;

    if (i == 160) {
        return metres[i];
    }

    int offset = (pa - 30000) % 500;

    return metres[i] +
        ((metres[i + 1] - metres[i]) * offset - 250)
        / 500;
}

/* ==========================================
 * BMP581 BAROMETER
 * ========================================== */

#include <string.h>
#include <hal/nrf_gpio.h>

/* ==========================================
 * DISPLAY CONFIGURATION
 * ========================================== */

#define ROTATE 0

#define LCD_WIDTH  128
#define LCD_HEIGHT 128

/*
 * ROTATE 0 = Default
 * ROTATE 1 = 90 degrees
 * ROTATE 2 = 180 degrees
 * ROTATE 3 = 270 degrees
 */

/* ==========================================
 * FRAMEBUFFERS
 * ========================================== */

static uint8_t fb[128][16];
static uint8_t prev[128][16];

/* ==========================================
 * 5x7 BITMAP FONT
 * ========================================== */

static const char chars[] =
    "0123456789GPSKMH ALTEC-./%:NYF";

static const uint8_t font[][5] = {

    /* Numbers */

    {62, 81, 73, 69, 62},       // 0
    {0, 66, 127, 64, 0},        // 1
    {66, 97, 81, 73, 70},       // 2
    {33, 65, 69, 75, 49},       // 3
    {24, 20, 18, 127, 16},      // 4
    {39, 69, 69, 69, 57},       // 5
    {60, 74, 73, 73, 48},       // 6
    {1, 113, 9, 5, 3},          // 7
    {54, 73, 73, 73, 54},       // 8
    {6, 73, 73, 41, 30},        // 9

    /* Letters */

    {62, 65, 73, 73, 122},      // G
    {127, 9, 9, 9, 6},          // P
    {38, 73, 73, 73, 50},       // S
    {127, 8, 20, 34, 65},       // K
    {127, 2, 12, 2, 127},       // M
    {127, 8, 8, 8, 127},        // H
    {0, 0, 0, 0, 0},            // Space
    {126, 9, 9, 9, 126},        // A
    {127, 64, 64, 64, 64},      // L
    {1, 1, 127, 1, 1},          // T
    {127, 73, 73, 73, 65},      // E
    {62, 65, 65, 65, 34},       // C

    /* Symbols */

    {8, 8, 8, 8, 8},            // -
    {0, 96, 96, 0, 0},          // .
    {32, 16, 8, 4, 2},          // /
    {35, 19, 8, 100, 98},       // %
    {0, 54, 54, 0, 0},          // :
	{127, 4, 8, 16, 127},       // N
	{3, 4, 120, 4, 3},          // Y
	{127, 9, 9, 9, 1}           // F
};

/* ==========================================
 * DRAW FILLED RECTANGLE
 * ========================================== */

static void rect(int x, int y, int w, int h)
{
    for (int j = y; j < y + h; j++) {

        for (int i = x; i < x + w; i++) {

            int a = i;
            int b = j;

            /* Display rotation */

            for (int r = 0; r < ROTATE; r++) {

                int old = a;

                a = 127 - b;
                b = old;
            }

            if ((unsigned)a < LCD_WIDTH &&
                (unsigned)b < LCD_HEIGHT) {

                fb[b][a / 8] &= ~(1U << (a % 8));
            }
        }
    }
}

/* ==========================================
 * DRAW CENTRED TEXT
 * ========================================== */

static void label(int cx, int y,
                  int scale, const char *str)
{
    int x = cx -
        ((int)strlen(str) * 6 - 1) * scale / 2;

    for (; *str; str++, x += 6 * scale) {

        const char *c = strchr(chars, *str);

        if (!c) {
            continue;
        }

        for (int i = 0; i < 5; i++) {

            for (int j = 0; j < 7; j++) {

                if (font[c - chars][i] & (1U << j)) {

                    rect(x + i * scale,
                         y + j * scale,
                         scale,
                         scale);
                }
            }
        }
    }
}

/* ==========================================
 * DASHBOARD LAYOUT
 * ========================================== */

static void draw(unsigned int seconds,
                 const char *alt,
                 const char *temp,
                 int pct)
{
    char str[16];

    /* Clear framebuffer to white */

    memset(fb, 0xFF, sizeof(fb));

    /* GPS status */

	if (sats >= 0) {

		snprintk(str, sizeof(str),
				"GPS %02d", sats);

		label(21, 5, 1, str);

	} else {

		label(21, 5, 1, "GPS --");
	}

    /* Uptime */

    snprintk(str, sizeof(str),
             "%02u:%02u",
             (seconds / 60) % 100,
             seconds % 60);

    label(63, 5, 1, str);

    /* Battery percentage */

    if (pct >= 0) {

        snprintk(str, sizeof(str),
                 "%d%%", pct);

    } else {

        strcpy(str, "--%");
    }

    label(94, 5, 1, str);

    /* Battery outline */

    rect(108, 4, 16, 1);
    rect(108, 12, 16, 1);
    rect(108, 4, 1, 9);
    rect(123, 4, 1, 9);

    /* Battery terminal */

    rect(124, 6, 2, 5);

    /* Battery fill */

    if (pct > 0) {

        rect(110, 6,
             12 * pct / 100, 5);
    }

    /* Top divider */

    rect(0, 16, 128, 2);

    /* Main speed indicator */

    if (speed10 >= 0) {

		snprintk(str, sizeof(str),
				"%d.%d",
				speed10 / 10,
				speed10 % 10);

		int scale;

    if (strlen(str) <= 3) {

        scale = 6;

    } else if (strlen(str) == 4) {

        scale = 5;

    } else {

        scale = 4;
    }

    int y = 40 - (7 * scale) / 2;

    label(64, y, scale, str);

	} else {

		label(64, 18, 7, "--");
	}

    /* Speed units */

    label(64, 61, 2, "KM/H");

    /* Bottom divider */

    rect(0, 81, 128, 2);

    /* Vertical divider */

    rect(63, 83, 2, 45);

    /* Altitude and temperature headings */

    label(31, 90, 1, "ALT M");
    label(96, 90, 1, "TEMP C");

    /* Live measurements */

    label(31, 105, 2, alt);
    label(96, 105, 2, temp);
}

/* ==========================================
 * LCD COM INVERSION
 * ========================================== */

static void lcd_pulse(struct k_timer *timer)
{
    (void)timer;

    nrf_gpio_pin_set(COM_PIN);

    k_busy_wait(5);

    nrf_gpio_pin_clear(COM_PIN);
}

K_TIMER_DEFINE(lcd_timer, lcd_pulse, NULL);

/* ==========================================
 * LCD SOFTWARE SPI
 * ========================================== */

static void lcd_byte(uint8_t x)
{
    for (int bit = 0; bit < 8; bit++) {

        nrf_gpio_pin_write(SI_PIN, x & 1U);

        k_busy_wait(1);

        nrf_gpio_pin_set(CLK_PIN);

        k_busy_wait(1);

        nrf_gpio_pin_clear(CLK_PIN);

        x >>= 1;
    }
}

static void lcd_begin(void)
{
    nrf_gpio_pin_set(CS_PIN);

    k_busy_wait(10);
}

static void lcd_end(void)
{
    k_busy_wait(5);

    nrf_gpio_pin_clear(CS_PIN);
    nrf_gpio_pin_clear(SI_PIN);

    k_busy_wait(10);
}

/* ==========================================
 * UPDATE CHANGED DISPLAY ROWS
 * ========================================== */

static void flush_lcd(void)
{
    for (int y = 0; y < 128; y++) {

        /* Skip unchanged rows */

        if (memcmp(fb[y], prev[y], 16) == 0) {
            continue;
        }

        /* Prevent COM pulses during a row write */

        unsigned int key = irq_lock();

        lcd_begin();

        /* Write command */

        lcd_byte(0x01);

        /* Row address */

        lcd_byte(y + 1);

        /* Send 128 pixels */

        for (int i = 0; i < 16; i++) {

            lcd_byte(fb[y][i]);
        }

        /* End of row and frame */

        lcd_byte(0x00);
        lcd_byte(0x00);

        lcd_end();

        irq_unlock(key);

        /* Save current row */

        memcpy(prev[y], fb[y], 16);
    }
}

/* ==========================================
 * LCD INITIALIZATION
 * ========================================== */

static void lcd_init(void)
{
    const uint32_t pins[] = {
        DISP_PIN,
        CS_PIN,
        CLK_PIN,
        SI_PIN,
        COM_PIN
    };

    for (unsigned int i = 0; i < 5; i++) {

        nrf_gpio_pin_clear(pins[i]);

        nrf_gpio_cfg_output(pins[i]);
    }

    k_msleep(10);

    /* Clear LCD memory */

    lcd_begin();

    lcd_byte(0x04);
    lcd_byte(0x00);

    lcd_end();

    k_msleep(2);

    memset(prev, 0xFF, sizeof(prev));

    /* Enable display */

    nrf_gpio_pin_set(DISP_PIN);

    lcd_pulse(NULL);

    /* Start approximately 60 Hz inversion */

    k_timer_start(&lcd_timer,
                  K_USEC(16667),
                  K_USEC(16667));

    k_msleep(1);

    printk("LCD initialized!\n");
}

/* ==========================================
 * PHYSICAL BUTTONS
 * ========================================== */

static const uint32_t keys[] = {

    NRF_GPIO_PIN_MAP(1, 4),   // UP
    NRF_GPIO_PIN_MAP(0, 31),  // DOWN
    NRF_GPIO_PIN_MAP(0, 2),   // LEFT
    NRF_GPIO_PIN_MAP(0, 12),  // RIGHT
    NRF_GPIO_PIN_MAP(0, 29),  // SELECT
    NRF_GPIO_PIN_MAP(1, 2)    // BACK
};

static const char *const names[] = {
    "UP",
    "DOWN",
    "LEFT",
    "RIGHT",
    "SELECT",
    "BACK"
};

static int page = 0;

static unsigned int seen = 0;

static uint32_t flash_id = 0;

/* ==========================================
 * FLASH GPIO CONFIGURATION
 * ========================================== */

#define FLASH_CS_PIN    NRF_GPIO_PIN_MAP(0, 17)
#define FLASH_CLK_PIN   NRF_GPIO_PIN_MAP(0, 19)
#define FLASH_MOSI_PIN  NRF_GPIO_PIN_MAP(0, 20)
#define FLASH_MISO_PIN  NRF_GPIO_PIN_MAP(0, 21)
#define FLASH_WP_PIN    NRF_GPIO_PIN_MAP(0, 22)
#define FLASH_RST_PIN   NRF_GPIO_PIN_MAP(0, 23)

static void out_pin(uint32_t pin, int high)
{
    nrf_gpio_pin_write(pin, high);
    nrf_gpio_cfg_output(pin);
}

/* ==========================================
 * FLASH SOFTWARE SPI
 * ========================================== */

static uint8_t flash_byte(uint8_t tx)
{
    uint8_t rx = 0;

    for (int i = 7; i >= 0; i--) {

        nrf_gpio_pin_write(
            FLASH_MOSI_PIN,
            (tx >> i) & 1
        );

        k_busy_wait(2);

        nrf_gpio_pin_set(FLASH_CLK_PIN);

        k_busy_wait(2);

        rx = (rx << 1) |
             nrf_gpio_pin_read(FLASH_MISO_PIN);

        nrf_gpio_pin_clear(FLASH_CLK_PIN);
    }

    return rx;
}

/* ==========================================
 * BUTTON AND FLASH INITIALIZATION
 * ========================================== */

static void bench_init(void)
{
    /* Internal button pull-ups */

    for (int i = 0; i < 6; i++) {

        nrf_gpio_cfg_input(
            keys[i],
            NRF_GPIO_PIN_PULLUP
        );
    }

    printk("Buttons initialized\n");

    /* Flash interface */

    out_pin(FLASH_CS_PIN, 1);
    out_pin(FLASH_CLK_PIN, 0);
    out_pin(FLASH_MOSI_PIN, 0);

    nrf_gpio_cfg_input(
        FLASH_MISO_PIN,
        NRF_GPIO_PIN_NOPULL
    );

    nrf_gpio_cfg_input(
        FLASH_WP_PIN,
        NRF_GPIO_PIN_PULLUP
    );

    nrf_gpio_cfg_input(
        FLASH_RST_PIN,
        NRF_GPIO_PIN_PULLUP
    );

    k_msleep(2);

    /* Read JEDEC identification */

    flash_id = 0;

    nrf_gpio_pin_clear(FLASH_CS_PIN);

    k_busy_wait(2);

    flash_byte(0x9F);

    for (int i = 0; i < 3; i++) {

        flash_id = (flash_id << 8)
                   | flash_byte(0x00);
    }

    nrf_gpio_pin_set(FLASH_CS_PIN);

    printk("Flash ID: 0x%06X\n",
           (unsigned int)flash_id);

    if (flash_id == 0xC22817) {

        printk("MX25R6435F detected - PASS\n");

    } else {

        printk("Flash identification failed\n");
    }
}

/* ==========================================
 * BUTTON DEBOUNCING AND NAVIGATION
 * ========================================== */

static int buttons(void)
{
    static uint8_t count[6];
    static uint8_t down[6];

    int changed = 0;

    for (int i = 0; i < 6; i++) {

        int pressed =
            !nrf_gpio_pin_read(keys[i]);

        if (pressed == down[i]) {

            count[i] = 0;

            continue;
        }

        /* Three consecutive matching samples */

        if (++count[i] < 3) {
            continue;
        }

        count[i] = 0;

        down[i] = pressed;

        if (!pressed) {
            continue;
        }

        /* Record successful button test */

        seen |= 1U << i;

        printk("Button: %s | Mask: %02X/3F\n",
               names[i], seen);

        /* BACK */

        if (i == 5) {

            page = 0;
        }

        /* SELECT */

        else if (i == 4) {

            page = 1;
        }

        /* UP or LEFT */

        else if (i == 0 || i == 2) {

            page = (page + 2) % 3;
        }

        /* DOWN or RIGHT */

        else {

            page = (page + 1) % 3;
        }

        changed = 1;
    }

    return changed;
}

/* ==========================================
 * DIAGNOSTIC PAGES
 * ========================================== */

static void bench_page(void)
{
    char s[24];

    memset(fb, 0xFF, sizeof(fb));

    /* GPS DIAGNOSTICS PAGE */

    if (page == 1) {

        label(64, 4, 2, "GPS");

        rect(0, 21, 128, 2);

        if (speed10 >= 0) {

            label(64, 27, 1, "GPS A");

        } else {

            label(64, 27, 1, "GPS --");
        }

        /* Satellites used */

        if (sats < 0) {

            strcpy(s, "SAT --");

        } else {

            snprintk(s, sizeof(s),
                     "SAT %02d", sats);
        }

        label(64, 43, 2, s);

        /* Strongest recently received signal */

        int peak = 0;

        for (int i = 0; i < 10; i++) {

            if (peaks[i] > peak) {
                peak = peaks[i];
            }
        }

        if (peak > 0) {

            snprintk(s, sizeof(s),
                     "C/N0 %d", peak);

        } else {

            strcpy(s, "C/N0 --");
        }

        label(64, 70, 2, s);

        rect(0, 92, 128, 2);

        snprintk(s, sizeof(s),
                 "MSG %u", gps_messages);

        label(64, 102, 1, s);
    }

    /* HARDWARE DIAGNOSTICS PAGE */

    else {

        label(64, 4, 2, "TEST");

        rect(0, 21, 128, 2);

        label(64, 27, 1, "KEYS");

        for (int i = 0; i < 6; i++) {

            int x = 14 + i * 20;

            snprintk(s, sizeof(s),
                     "%d", i + 1);

            label(x, 42, 2, s);

            /* Underline tested buttons */

            if (seen & (1U << i)) {

                rect(x - 6, 61, 13, 4);
            }
        }

        rect(0, 73, 128, 2);

        label(64, 82, 1, "FLASH");

        if (flash_id == 0xC22817) {

            label(64, 99, 2, "PASS");

        } else {

            label(64, 99, 2, "--");
        }
    }
}

/* ==========================================
 * READ AND DISPLAY LIVE SENSOR DATA
 * ========================================== */

static void live(int bmp_status)
{
    char alt[12] = "--";
    char temp[12] = "--";

    int pct = -1;

    uint8_t b[6];

    /* Read BMP581 */

    int rc = bmp_status ? bmp_status :
        i2c_burst_read(bus, BMP, 0x1D, b, 6);

    if (rc == 0) {

        int t = sys_get_le24(b);

        if (t & 0x800000) {
            t -= 0x1000000;
        }

        unsigned int pa =
            (sys_get_le24(b + 3) + 32U) / 64U;

        if (pa >= 30000 &&
            pa <= 110000 &&
            t != 0x7FFFFF) {

            int tc =
                ((t < 0 ? -t : t) * 10 + 32768)
                / 65536;

            snprintk(alt, sizeof(alt),
                     "%d", pressure_altitude(pa));

            snprintk(temp, sizeof(temp),
                     "%s%d.%d",
                     t < 0 ? "-" : "",
                     tc / 10,
                     tc % 10);

            printk("BMP581 %s C | "
                   "%u.%02u hPa | %s m\n",
                   temp,
                   pa / 100,
                   pa % 100,
                   alt);

        } else {

            printk("BMP581 invalid sample\n");
        }

    } else {

        printk("BMP581 error %d\n", rc);
    }

    /* Read battery voltage */

    rc = i2c_burst_read(bus,
                        MAX_GAUGE,
                        0x02,
                        b,
                        2);

    /* Read battery SOC */

    if (rc == 0) {

        rc = i2c_burst_read(bus,
                            MAX_GAUGE,
                            0x04,
                            b + 2,
                            2);
    }

    if (rc == 0) {

        unsigned int mv =
            sys_get_be16(b) * 5U / 64U;

        unsigned int soc =
            sys_get_be16(b + 2) * 100U / 256U;

        pct = (soc + 50) / 100;

        if (pct > 100) {
            pct = 100;
        }

        printk("Battery %u.%03u V | %u.%02u %%\n",
               mv / 1000,
               mv % 1000,
               soc / 100,
               soc % 100);

    } else {

        printk("Gauge error %d\n", rc);
    }

    /* Render dashboard */

    if (page == 0) {

		draw((unsigned int)(k_uptime_get() / 1000),
			alt,
			temp,
			pct);

	} else {

		bench_page();
	}

    /* Send updated rows to LCD */

    flush_lcd();
}

/* ==========================================
 * MAIN APPLICATION
 * ========================================== */

int main(void)
{
    printk("\n================================\n");
    printk("  BIKE COMPUTER v0.6.0\n");
    printk("  Bluetooth Integration\n");
    printk("================================\n");

    if (!device_is_ready(bus)) {

        printk("I2C initialization failed!\n");

        return 1;
    }

    k_msleep(500);

    /* Buttons and flash */

    bench_init();

    /* GPS */

    int gps_status = gps_init();

    /* Sensors */

    int a = setup(BMA);
    int p = setup(BMP);

    /* LCD */

    lcd_init();

    k_msleep(500);

    /* Bluetooth */

    int bluetooth_status = ble_init();

    while (1) {

        printk("\n--- Live Dashboard ---\n");

        if (gps_status == 0) {

            gps_process();

        } else {

            printk("GPS initialization failed\n");
        }

        if (a == 0) {

            acceleration();

        } else {

            printk("BMA400 error %d\n", a);
        }

        printk("Flash ID: 0x%06X\n",
               (unsigned int)flash_id);

        /* Bluetooth diagnostics */

        if (bluetooth_status == 0) {

            ble_status();

        } else {

            printk("Bluetooth error: %d\n",
                   bluetooth_status);
        }

        /* Update display */

        live(p);

        /* Button polling */

        for (int i = 0; i < 100; i++) {

            k_msleep(10);

            if (buttons()) {
                break;
            }
        }
    }

    return 0;
}
/* ========== END OF FILE ========== */