#include <zephyr/sys/poweroff.h>
#include <hal/nrf_power.h>
#include <zephyr/sys/util.h>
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
#include <zephyr/bluetooth/conn.h>
#include <zephyr/bluetooth/gatt.h>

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
 * BLUETOOTH HEART RATE MONITOR
 * ========================================== */

static atomic_t ble_packets;
static atomic_t heart_rate;
static atomic_t last_hr_time;
static atomic_t hr_connected;
static atomic_t hr_notifications;
static atomic_t scanning;
static atomic_t connecting;
static atomic_t restart_scan;

static struct bt_conn *hr_conn;

static struct bt_gatt_discover_params discovery;
static struct bt_gatt_discover_params ccc_discovery;
static struct bt_gatt_subscribe_params subscription;

static struct bt_uuid_16 measurement_uuid =
    BT_UUID_INIT_16(0x2A37);

K_MSGQ_DEFINE(hr_candidates,
              sizeof(bt_addr_le_t), 1, 4);

/* ==========================================
 * HEART RATE DECODING
 * ========================================== */

static int decode_hr(const uint8_t *p,
                     uint16_t len)
{
    if (!p || len < 2) {
        return 0;
    }

    /* Sensor contact supported but absent */

    if ((p[0] & 0x06) == 0x04) {
        return 0;
    }

    /* 16-bit heart rate measurement */

    if (p[0] & 0x01) {

        if (len < 3) {
            return 0;
        }

        return sys_get_le16(p + 1);
    }

    /* 8-bit heart rate measurement */

    return p[1];
}

/* ==========================================
 * GET CURRENT HEART RATE
 * ========================================== */

static int get_heart_rate(void)
{
    if (!atomic_get(&hr_connected)) {
        return 0;
    }

    uint32_t age =
        k_uptime_get_32() -
        (uint32_t)atomic_get(&last_hr_time);

    /* Discard stale readings */

    if (age > 5000U) {
        return 0;
    }

    return atomic_get(&heart_rate);
}

/* ==========================================
 * HEART RATE NOTIFICATION CALLBACK
 * ========================================== */

static uint8_t hr_notify(
    struct bt_conn *conn,
    struct bt_gatt_subscribe_params *params,
    const void *data,
    uint16_t length)
{
    (void)conn;
    (void)params;

    if (data == NULL) {

        printk("HR notifications stopped\n");

        atomic_set(&heart_rate, 0);
        atomic_set(&hr_notifications, 0);

        return BT_GATT_ITER_STOP;
    }

    int bpm = decode_hr(data, length);

    atomic_set(&heart_rate, bpm);

    atomic_set(&last_hr_time,
               (atomic_val_t)k_uptime_get_32());

    if (bpm > 0) {

        printk("Heart Rate: %d BPM\n", bpm);

    } else {

        printk("HRM waiting for valid reading\n");
    }

    return BT_GATT_ITER_CONTINUE;
}

/* ==========================================
 * SUBSCRIPTION CONFIRMATION
 * ========================================== */

static void hr_subscribed(
    struct bt_conn *conn,
    uint8_t err,
    struct bt_gatt_subscribe_params *params)
{
    (void)conn;
    (void)params;

    if (err) {

        printk("HR subscription failed: 0x%02X\n",
               err);

        atomic_set(&hr_notifications, 0);

        return;
    }

    atomic_set(&hr_notifications, 1);

    printk("Heart rate notifications enabled!\n");
}

/* ==========================================
 * HEART RATE CHARACTERISTIC DISCOVERY
 * ========================================== */

static uint8_t hr_discovered(
    struct bt_conn *conn,
    const struct bt_gatt_attr *attr,
    struct bt_gatt_discover_params *params)
{
    (void)params;

    if (!attr) {

        printk("HR measurement characteristic "
               "not found\n");

        return BT_GATT_ITER_STOP;
    }

    const struct bt_gatt_chrc *chrc =
        attr->user_data;

    if (!(chrc->properties & BT_GATT_CHRC_NOTIFY)) {

        printk("Characteristic lacks notifications\n");

        return BT_GATT_ITER_CONTINUE;
    }

    printk("Heart Rate Measurement discovered!\n");

    printk("Value handle: 0x%04X\n",
           chrc->value_handle);

    memset(&subscription, 0,
           sizeof(subscription));

    memset(&ccc_discovery, 0,
           sizeof(ccc_discovery));

    subscription.notify = hr_notify;

    subscription.subscribe = hr_subscribed;

    subscription.value = BT_GATT_CCC_NOTIFY;

    subscription.value_handle = chrc->value_handle;

    subscription.ccc_handle =
        BT_GATT_AUTO_DISCOVER_CCC_HANDLE;

    subscription.end_handle =
        BT_ATT_LAST_ATTRIBUTE_HANDLE;

    subscription.disc_params = &ccc_discovery;

    atomic_set_bit(
        subscription.flags,
        BT_GATT_SUBSCRIBE_FLAG_VOLATILE
    );

    int err = bt_gatt_subscribe(
        conn,
        &subscription
    );

    if (err) {

        printk("Subscribe request failed: %d\n",
               err);

    } else {

        printk("Subscription requested\n");
    }

    return BT_GATT_ITER_STOP;
}

/* ==========================================
 * BLUETOOTH CONNECTED CALLBACK
 * ========================================== */

static void hr_on_connected(
    struct bt_conn *conn,
    uint8_t err)
{
    atomic_set(&connecting, 0);

    if (err) {

        printk("HRM connection failed: 0x%02X\n",
               err);

        if (hr_conn) {

            bt_conn_unref(hr_conn);
            hr_conn = NULL;
        }

        atomic_set(&restart_scan, 1);

        return;
    }

    atomic_set(&hr_connected, 1);

    printk("\n============================\n");
    printk("  HRM 600 CONNECTED!\n");
    printk("============================\n");

    /* Discover Heart Rate Measurement UUID */

    memset(&discovery, 0, sizeof(discovery));

    discovery.uuid = &measurement_uuid.uuid;

    discovery.func = hr_discovered;

    discovery.start_handle =
        BT_ATT_FIRST_ATTRIBUTE_HANDLE;

    discovery.end_handle =
        BT_ATT_LAST_ATTRIBUTE_HANDLE;

    discovery.type =
        BT_GATT_DISCOVER_CHARACTERISTIC;

    int rc = bt_gatt_discover(conn, &discovery);

    if (rc) {

        printk("GATT discovery failed: %d\n",
               rc);
    }
}

/* ==========================================
 * BLUETOOTH DISCONNECTED CALLBACK
 * ========================================== */

static void hr_on_disconnected(
    struct bt_conn *conn,
    uint8_t reason)
{
    printk("HRM disconnected: 0x%02X\n",
           reason);

    atomic_set(&hr_connected, 0);
    atomic_set(&connecting, 0);
    atomic_set(&heart_rate, 0);
    atomic_set(&hr_notifications, 0);

    if (hr_conn == conn) {

        bt_conn_unref(hr_conn);

        hr_conn = NULL;
    }

    atomic_set(&restart_scan, 1);
}

BT_CONN_CB_DEFINE(hr_callbacks) = {
    .connected = hr_on_connected,
    .disconnected = hr_on_disconnected,
};

/* ==========================================
 * IDENTIFY GARMIN HRM 600
 * ========================================== */

static bool hr_parse_name(struct bt_data *data,
                          void *user_data)
{
    bool *found = user_data;

    if (data->type == BT_DATA_NAME_COMPLETE ||
        data->type == BT_DATA_NAME_SHORTENED) {

        char name[40] = {0};

        size_t len = MIN(data->data_len,
                         sizeof(name) - 1);

        memcpy(name, data->data, len);

        

        if (strstr(name, "HRM") != NULL) {
            *found = true;
            return false;
        }
    }

    return true;
}

/* ==========================================
 * DEVICE DISCOVERY CALLBACK
 * ========================================== */

static void ble_device_found(
    const bt_addr_le_t *addr,
    int8_t rssi,
    uint8_t type,
    struct net_buf_simple *ad)
{
    (void)type;

    atomic_inc(&ble_packets);

    if (atomic_get(&hr_connected) ||
        atomic_get(&connecting)) {

        return;
    }

    bool found = false;

    bt_data_parse(ad, hr_parse_name, &found);

    if (!found) {
        return;
    }

    /* Limit initial test to nearby sensors */

    if (rssi < -75) {
        return;
    }

    if (k_msgq_put(&hr_candidates,
                   addr,
                   K_NO_WAIT) == 0) {

        printk("HRM 600 found! RSSI: %d dBm\n",
               rssi);
    }
}

/* ==========================================
 * START BLUETOOTH SCANNING
 * ========================================== */

static int hr_start_scan(void)
{
    k_msgq_purge(&hr_candidates);

    int err = bt_le_scan_start(
        BT_LE_SCAN_ACTIVE,
        ble_device_found
    );

    if (err && err != -EALREADY) {

        printk("BLE scan failed: %d\n", err);

        return err;
    }

    atomic_set(&scanning, 1);

    printk("Searching for Garmin HRM 600...\n");

    return 0;
}

/* ==========================================
 * BLUETOOTH INITIALIZATION
 * ========================================== */

static int ble_init(void)
{
    printk("Initializing Bluetooth...\n");

    int err = bt_enable(NULL);

    if (err) {

        printk("Bluetooth initialization "
               "failed: %d\n", err);

        return err;
    }

    printk("Bluetooth initialized!\n");

    return hr_start_scan();
}

/* ==========================================
 * CONNECTION MANAGEMENT
 * ========================================== */

static void ble_status(void)
{
    bt_addr_le_t target;

    /* Restart scanning after disconnection */

    if (atomic_get(&restart_scan)) {

        if (hr_start_scan() == 0) {

            atomic_set(&restart_scan, 0);
        }

        return;
    }

    /* Process discovered HRM */

    if (!atomic_get(&hr_connected) &&
        !atomic_get(&connecting) &&
        atomic_get(&scanning) &&
        k_msgq_get(&hr_candidates,
                   &target,
                   K_NO_WAIT) == 0) {

        atomic_set(&connecting, 1);

        int err = bt_le_scan_stop();

        if (err) {

            printk("Scan stop error: %d\n", err);

            atomic_set(&connecting, 0);

            return;
        }

        atomic_set(&scanning, 0);

        printk("Connecting to HRM 600...\n");

        err = bt_conn_le_create(
            &target,
            BT_CONN_LE_CREATE_CONN,
            BT_LE_CONN_PARAM_DEFAULT,
            &hr_conn
        );

        if (err) {

            printk("Connection request "
                   "failed: %d\n", err);

            atomic_set(&connecting, 0);
            atomic_set(&restart_scan, 1);
        }
    }

    printk("\n--- Bluetooth Diagnostics ---\n");

    printk("BLE packets: %d\n",
           (int)atomic_get(&ble_packets));

    if (atomic_get(&hr_connected)) {

        printk("HRM 600: CONNECTED\n");

        int bpm = get_heart_rate();

        if (bpm > 0) {

            printk("Live HR: %d BPM\n", bpm);

        } else if (atomic_get(&hr_notifications)) {

            printk("Awaiting valid HR measurement\n");

        } else {

            printk("Awaiting subscription\n");
        }

    } else if (atomic_get(&connecting)) {

        printk("HRM 600: CONNECTING\n");

    } else {

        printk("HRM 600: SCANNING\n");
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
static int sats = -1, good_fix;

static int64_t rmc_time = -10000;
static int64_t gga_time = -10000;

static unsigned int gps_messages = 0;

/* ==========================================
 * GPS UART INTERRUPT
 * ========================================== */

static atomic_t gps_rx_bytes;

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

        atomic_inc(&gps_rx_bytes);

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

    /* Wake GPS if previously in software standby */

    uart_poll_out(gps_uart, 0xFF);

    k_msleep(100);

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

static int64_t sync_ms = -1;
static int local_sec;

static void set_clock(const char *v, int64_t now)
{
    for (int i = 0; i < 6; i++) {
        if (v[i] < '0' || v[i] > '9') {
            return;
        }
    }

    if (v[6] && v[6] != '.') {
        return;
    }

    int h = (v[0]-48)*10 + v[1]-48;
    int m = (v[2]-48)*10 + v[3]-48;
    int t = (v[4]-48)*10 + v[5]-48;

    if (h > 23 || m > 59 || t > 59) {
        return;
    }

    /* Alberta UTC-6 */

    local_sec = ((h + 18) % 24)*3600 + m*60 + t;

    sync_ms = now;
}

static void clock_text(char *out)
{
    if (sync_ms < 0) {
        strcpy(out, "--:--");
        return;
    }

    int t = (local_sec +
        (k_uptime_get() - sync_ms)/1000) % 86400;

    snprintk(out, 6, "%02d:%02d",
             t/3600, t/60%60);
}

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

            set_clock(f[1],now);
            speed10 = knots10(f[7]);

        } else {

            speed10 = -1;
        }
    }

    /* GGA contains satellite count */

    else if (!strcmp(f[0] + 3, "GGA")) {

        gga_time = now;

        good_fix = 0;

        if (end && atoi(f[6]) > 0) {

            char *hd = end + 1;
            char *q = strchr(hd, ',');

            if (q) {

                *q = 0;

                int n = 0;
                int k = 0;

                while (hd[k] >= '0' &&
                       hd[k] <= '9' &&
                       k < 3) {

                    n = n*10 + hd[k++] - '0';
                }

                if (k && (!hd[k] || hd[k] == '.')) {

                    int d = hd[k] == '.'
                        ? hd[k+1] - '0' : 0;

                    good_fix =
                        d >= 0 &&
                        d <= 9 &&
                        n*10+d > 0 &&
                        n*10+d <= 25;
                }
            }
        }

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

static int xyz[3], accel_ok;
static void acceleration(void)
{
    uint8_t b[6];

    int rc = i2c_burst_read(bus, BMA, 0x04,
                            b, sizeof(b));

    accel_ok = !rc;

    if (!rc) {
        for (int i = 0; i < 3; i++) {
            xyz[i] = axis_mg(b + 2*i);
        }
    }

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
    "0123456789GPSKMH ALTEC-./%:NYFBDIORUVW";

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
	{127, 9, 9, 9, 1},          // F
	{127,73,73,73,54},
    {127,65,65,34,28},  // D
    {0,65,127,65,0},    // I
    {62,65,65,65,62},   // O
    {127,9,25,41,70},   // R
    {63,64,64,64,63},   // U
    {31,32,64,32,31},
    {127,32,24,32,127}    // V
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

    (void)seconds;
    clock_text(str);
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
    label(96, 90, 1, "BPM");

    /* Live measurements */

    label(31, 105, 2, alt);
    /* Live heart rate */

	int bpm = get_heart_rate();

	if (bpm > 0) {

		snprintk(str, sizeof(str), "%d", bpm);

		label(96, 105, 2, str);

	} else {

		label(96, 105, 2, "--");
	}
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
static int menu = 0;
static int pick = 0;
static int bar = 0;

static const char *const titles[] = {
    "RIDE",
    "GPS",
    "TEST",
    "HEART",
    "SENSORS",
    "BATTERY",
    "MAP"
};


/* ==========================================
 * RIDE ENGINE
 * ========================================== */

enum {
    READY,
    RIDING,
    PAUSED,
    FINISHED
};

static struct {

    int state;

    int peak;
    int hrmax;
    int samples;
    int total;

    int64_t start;
    int64_t active;
    int64_t since;
    int64_t stop;
    int64_t last;
    int64_t units;

} ride;

static int stats;
static int confirm_clear;

/* ==========================================
 * ACTIVE RIDE TIME
 * ========================================== */

static int64_t active_ms(int64_t now)
{
    return ride.active +
        (ride.state == RIDING ?
         now - ride.since : 0);
}

/* ==========================================
 * RECORD RIDE DATA
 * ========================================== */

static void sample_ride(void)
{
    if (ride.state != RIDING) {
        return;
    }

    int64_t now = k_uptime_get();

    /* Heart rate */

    int hr = get_heart_rate();

    if (hr > 0) {

        ride.samples++;

        ride.total += hr;

        ride.hrmax = MAX(ride.hrmax, hr);
    }

    /* GPS quality checks */

    if (!good_fix ||
        sats < 5 ||
        speed10 < 30 ||
        speed10 > 1200 ||
        now - rmc_time > 1800 ||
        now - gga_time > 1800) {

        ride.last = 0;

        return;
    }

    /* Integrate GPS speed */

    int64_t dt = rmc_time - ride.last;

    if (ride.last &&
        dt > 0 &&
        dt <= 2200) {

        ride.units += (int64_t)speed10 * dt;

        ride.peak = MAX(ride.peak, speed10);
    }

    if (rmc_time >= ride.since) {

        ride.last = rmc_time;
    }
}

/* ==========================================
 * DYNAMIC MENU
 * ========================================== */

static const char *entry(int i)
{
    if (confirm_clear) {

        return i ? "DISCARD" : "CANCEL";
    }

    if (!i) {

        const char *a[] = {
            "START RIDE",
            "PAUSE",
            "RESUME",
            "SUMMARY"
        };

        return a[ride.state];
    }

    if (i == 1 &&
        (ride.state == RIDING ||
         ride.state == PAUSED)) {

        return "FINISH";
    }

    if (i == 1 &&
        ride.state == FINISHED) {

        return "DISCARD";
    }

    if (i == 2 &&
        ride.state != READY) {

        return "RIDE STATS";
    }

    return titles[i];
}

/* ==========================================
 * BUTTON NAVIGATION
 * ========================================== */

static void navigate(int key)
{
    int64_t now = k_uptime_get();

    int d = (key == 0 || key == 2)
        ? -1 : 1;

    if (!menu) {

        if (key == 4) {

            menu = 1;

            pick = bar = 0;

        } else if (key == 5) {

            stats = 0;

            page = 0;

        } else {

            stats = 0;

            page = (page + d + 7) % 7;
        }

        return;
    }

    /* BACK */

    if (key == 5) {

        confirm_clear = menu = 0;

        return;
    }

    /* Move highlight */

    if (key != 4) {

        pick = CLAMP(
            pick + d,
            0,
            confirm_clear ? 1 : 6
        );

        return;
    }

    menu = 0;

    /* Confirm discard */

    if (confirm_clear) {

        confirm_clear = 0;

        if (pick == 1) {

            memset(&ride, 0, sizeof(ride));

            stats = page = 0;

            printk("Ride discarded\n");
        }

        return;
    }

    /* Request discard */

    if (pick == 1 &&
        ride.state == FINISHED) {

        confirm_clear = menu = 1;

        pick = bar = 0;

        return;
    }

    stats = 0;

    /* Ride controls */

    if (pick == 0 ||
        (pick == 1 &&
         ride.state != READY)) {

        page = 0;

        if (ride.state == RIDING) {

            ride.active = active_ms(now);
        }

        ride.last = 0;

        /* Finish ride */

        if (pick == 1 ||
            ride.state == FINISHED) {

            if (ride.state != FINISHED) {

                ride.stop = now;
            }

            ride.state = FINISHED;

            stats = 1;

            printk("Ride finished\n");

        } else if (ride.state == RIDING) {

            /* Pause */

            ride.state = PAUSED;

            stats = 1;

            printk("Ride paused\n");

        } else {

            /* Start or resume */

            if (ride.state == READY) {

                ride.start = now;

                printk("Ride started\n");

            } else {

                printk("Ride resumed\n");
            }

            ride.since = now;

            ride.state = RIDING;
        }

    } else if (pick == 2 &&
               ride.state != READY) {

        stats = 1;

    } else {

        page = pick;
    }
}

/* ==========================================
 * RIDE STATISTICS SCREEN
 * ========================================== */

static void show_stats(void)
{
    char b[32];

    int64_t now = k_uptime_get();

    int64_t ms = active_ms(now);

    int sec = ms / 1000;

    int elapsed =
        ((ride.state == FINISHED
        ? ride.stop : now) - ride.start) / 1000;

    int km100 = ride.units / 360000;

    int avg = ms ? ride.units / ms : 0;

    int hr = ride.samples
        ? ride.total / ride.samples : 0;

    /* Header */

    label(64, 3, 2,
        ride.state == FINISHED ? "SUMMARY" :
        ride.state == PAUSED ? "PAUSED" :
        "RIDING");

    rect(0, 21, 128, 1);

    /* Distance */

    snprintk(b, sizeof(b),
             "%d.%02d KM",
             km100/100,
             km100%100);

    label(64, 27, 2, b);

    /* Active ride time */

    snprintk(b, sizeof(b),
             "RIDE %02d:%02d:%02d",
             sec/3600,
             sec/60%60,
             sec%60);

    label(64, 50, 1, b);

    /* Total elapsed time */

    snprintk(b, sizeof(b),
             "TOTAL %02d:%02d:%02d",
             elapsed/3600,
             elapsed/60%60,
             elapsed%60);

    label(64, 64, 1, b);

    /* Average speed */

    snprintk(b, sizeof(b),
             "AVG %d.%d KM/H",
             avg/10,
             avg%10);

    label(64, 78, 1, b);

    /* Maximum speed */

    snprintk(b, sizeof(b),
             "PEAK %d.%d KM/H",
             ride.peak/10,
             ride.peak%10);

    label(64, 92, 1, b);

    /* Heart rate statistics */

    if (hr) {

        snprintk(b, sizeof(b),
                 "BPM AVG %d PEAK %d",
                 hr,
                 ride.hrmax);

    } else {

        strcpy(b, "BPM --");
    }

    label(64, 108, 1, b);
}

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

    /* Release flash from deep power-down */

    nrf_gpio_pin_clear(FLASH_CS_PIN);

    flash_byte(0xAB);

    nrf_gpio_pin_set(FLASH_CS_PIN);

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

        navigate(i);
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


static char ui_alt[12];
static char ui_temp[12];

static int ui_pct;
static int ui_mv;

static void render_ui(void)
{
    char s[24];

    memset(fb, 0xFF, sizeof(fb));

    if (menu) {

        /* Menu header */

        clock_text(s);
        label(24, 5, 1, s);

        label(94,5,1,confirm_clear?"CLEAR":"SELECT");

        rect(0, 16, 128, 1);

        /* Menu entries */

        for (int i = 0; i < (confirm_clear?2:7); i++) {

            label(64, 23 + 15*i,
                  1, entry(i));
        }

        /* Animated selection bar */

        bar += CLAMP(15*pick - bar, -5, 5);

        /* Invert selected pixels */

        for (int y = 20 + bar;
             y < 34 + bar; y++) {

            for (int x = 0; x < 128; x++) {

                int a = x;
                int b = y;

                for (int r = 0; r < ROTATE; r++) {

                    int z = a;
                    a = 127 - b;
                    b = z;
                }

                fb[b][a/8] ^= 1U << (a%8);
            }
        }

    } else if (stats) {

        show_stats();

    } else if (page == 0) {

        /* Original ride dashboard */

        draw(0, ui_alt, ui_temp, ui_pct);

    } else if (page <= 2) {

        /* Original diagnostic screens */

        bench_page();

    } else {

        label(64, 5, 2, titles[page]);

        rect(0, 24, 128, 2);

        if (page == 3) {

            /* Heart rate page */

            int hr = get_heart_rate();

            if (hr > 0) {

                snprintk(s, sizeof(s),
                         "%d", hr);

            } else {

                strcpy(s, "--");
            }

            label(64, 38, 5, s);

            label(64, 83, 2, "BPM");

            label(64, 110, 1,
                atomic_get(&hr_connected)
                ? "BLE LINK" : "SCAN");

        } else if (page == 4) {

            /* Sensor page */

            snprintk(s, sizeof(s),
                     "%s C", ui_temp);

            label(64, 33, 2, s);

            snprintk(s, sizeof(s),
                     "ALT %s M", ui_alt);

            label(64, 56, 1, s);

            for (int i = 0; i < 3; i++) {

                if (accel_ok) {

                    snprintk(s, sizeof(s),
                             "%d MG", xyz[i]);

                } else {

                    strcpy(s, "--");
                }

                label(64, 75 + 16*i, 1, s);
            }

        } else if (page == 5) {

            /* Battery page */

            if (ui_pct >= 0) {

                snprintk(s, sizeof(s),
                         "%d%%", ui_pct);

            } else {

                strcpy(s, "--");
            }

            label(64, 42, 4, s);

            if (ui_pct >= 0) {

                snprintk(s, sizeof(s),
                         "%d MV", ui_mv);
            }

            label(64, 90, 2, s);

        } else {

            /* Future navigation page */

            label(64, 48, 2, "NO MAP");

            label(64, 85, 1, "BACK TO RIDE");
        }
    }

    flush_lcd();
}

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

        ui_mv = mv;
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

    strcpy(ui_alt, alt);
    strcpy(ui_temp, temp);

    ui_pct = pct;

    render_ui();

    
}

/* ==========================================
 * MAIN APPLICATION
 * ========================================== */


/* ==========================================
 * POWER MANAGEMENT V0.9.1
 * ========================================== */

#define POWER_KEY NRF_GPIO_PIN_MAP(1, 2)

static int64_t power_pressed_at = -1;

static void power_screen(const char *title,
                         const char *line1,
                         const char *line2)
{
    memset(fb, 0xFF, sizeof(fb));

    label(64, 15, 2, title);

    rect(0, 39, 128, 2);

    label(64, 60, 1, line1);

    label(64, 85, 1, line2);

    flush_lcd();
}

/* ==========================================
 * GPS SOFTWARE STANDBY
 * ========================================== */

static int gps_standby(void)
{
    if (!device_is_ready(gps_uart)) {
        return -1;
    }

    /*
     * UBX-RXM-PMREQ
     * Duration = indefinite
     * Backup and force flags
     * Wake using UART RX pin
     */

    static const uint8_t command[] = {

        0xB5, 0x62,
        0x02, 0x41,
        0x10, 0x00,

        0x00, 0x00, 0x00, 0x00,

        0x00, 0x00, 0x00, 0x00,

        0x06, 0x00, 0x00, 0x00,

        0x08, 0x00, 0x00, 0x00,

        0x61, 0x6B
    };

    printk("Requesting GPS standby\n");

    for (size_t i = 0;
         i < sizeof(command); i++) {

        uart_poll_out(gps_uart, command[i]);
    }

    /* Allow any pending messages to finish */

    k_msleep(500);

    atomic_val_t before =
        atomic_get(&gps_rx_bytes);

    k_msleep(1600);

    atomic_val_t after =
        atomic_get(&gps_rx_bytes);

    if (before != after) {

        printk("GPS still transmitting\n");

        return -1;
    }

    printk("GPS UART quiet\n");

    return 0;
}

/* ==========================================
 * LCD SHUTDOWN
 * ========================================== */

static void display_standby(void)
{
    /* Clear the visible image */

    memset(fb, 0xFF, sizeof(fb));

    flush_lcd();

    k_msleep(50);

    /* Disable display before stopping inversion */

    nrf_gpio_pin_clear(DISP_PIN);

    k_msleep(50);

    k_timer_stop(&lcd_timer);

    nrf_gpio_pin_clear(COM_PIN);
    nrf_gpio_pin_clear(CLK_PIN);
    nrf_gpio_pin_clear(SI_PIN);
    nrf_gpio_pin_clear(CS_PIN);
}

/* ==========================================
 * EXTERNAL FLASH SHUTDOWN
 * ========================================== */

static void flash_standby(void)
{
    nrf_gpio_pin_clear(FLASH_CS_PIN);

    flash_byte(0xB9);

    nrf_gpio_pin_set(FLASH_CS_PIN);

    k_msleep(2);

    printk("Flash deep power-down requested\n");
}

/* ==========================================
 * SYSTEM OFF
 * ========================================== */

static void bike_power_off(void)
{
    printk("\n--- SYSTEM SHUTDOWN ---\n");

    power_screen("SLEEP",
                 "GPS STANDBY",
                 "PLEASE WAIT");

    if (gps_standby() != 0) {

        power_screen("GPS",
                     "STANDBY FAIL",
                     "BACK TO RIDE");

        k_msleep(2000);

        uart_poll_out(gps_uart, 0xFF);

        render_ui();

        return;
    }

    /* BMA400 sleep mode */

    int accel_rc =
        i2c_reg_write_byte(
            bus, BMA, 0x19, 0x00
        );

    /* BMP581 standby */

    int bmp_rc =
        i2c_reg_write_byte(
            bus, BMP, 0x37, 0xE0
        );

    printk("BMA400 sleep result: %d\n",
           accel_rc);

    printk("BMP581 standby result: %d\n",
           bmp_rc);

    if (accel_rc || bmp_rc) {

        printk("Sensor shutdown failed\n");

        setup(BMA);
        setup(BMP);

        uart_poll_out(gps_uart, 0xFF);

        power_screen("FAIL",
                     "SENSOR ERROR",
                     "BACK TO RIDE");

        k_msleep(2000);

        render_ui();

        return;
    }

    flash_standby();

    /* Stop scanning if active */

    bt_le_scan_stop();

    power_screen("SLEEP",
                 "SYSTEM OFF",
                 "BACK TO BOOT");

    k_msleep(800);

    uart_irq_rx_disable(gps_uart);

    display_standby();

    /* Keep GPS UART TX idle-high */

    nrf_gpio_pin_set(NRF_GPIO_PIN_MAP(0, 6));

    nrf_gpio_cfg_output(
        NRF_GPIO_PIN_MAP(0, 6)
    );

    /* Release BACK before arming wake-up */

    while (!nrf_gpio_pin_read(POWER_KEY)) {

        k_msleep(10);
    }

    k_msleep(100);

    /* Active-low button wake-up */

    nrf_gpio_cfg_sense_input(
        POWER_KEY,
        NRF_GPIO_PIN_PULLUP,
        NRF_GPIO_PIN_SENSE_LOW
    );

    printk("Entering SYSTEM OFF\n");

    k_msleep(100);

    sys_poweroff();
}

/* ==========================================
 * SHUTDOWN CONFIRMATION
 * ========================================== */

static void power_prompt(void)
{
    if (ride.state != READY) {

        power_screen("RIDE",
                     "RIDE IN RAM",
                     "SLEEP BLOCKED");

        k_msleep(1800);

        render_ui();

        return;
    }

    power_screen("SLEEP",
                 "SELECT - YES",
                 "BACK - CANCEL");

    /* Wait for buttons to be released */

    while (!nrf_gpio_pin_read(keys[5]) ||
           !nrf_gpio_pin_read(keys[4])) {

        k_msleep(10);
    }

    k_msleep(100);

    int64_t timeout =
        k_uptime_get() + 10000;

    while (k_uptime_get() < timeout) {

        if (!nrf_gpio_pin_read(keys[4])) {

            k_msleep(40);

            if (!nrf_gpio_pin_read(keys[4])) {

                while (!nrf_gpio_pin_read(keys[4])) {
                    k_msleep(10);
                }

                bike_power_off();

                return;
            }
        }

        if (!nrf_gpio_pin_read(keys[5])) {

            k_msleep(40);

            if (!nrf_gpio_pin_read(keys[5])) {

                while (!nrf_gpio_pin_read(keys[5])) {
                    k_msleep(10);
                }

                break;
            }
        }

        k_msleep(10);
    }

    render_ui();
}

/* ==========================================
 * LONG PRESS DETECTION
 * ========================================== */

static void check_power_button(void)
{
    if (!nrf_gpio_pin_read(POWER_KEY)) {

        if (power_pressed_at < 0) {

            power_pressed_at = k_uptime_get();
        }

        if (k_uptime_get() -
            power_pressed_at >= 3000) {

            power_prompt();

            power_pressed_at = -1;
        }

    } else {

        power_pressed_at = -1;
    }
}

int main(void)
{
    uint32_t reset_reason =
        NRF_POWER->RESETREAS;

    bool woke_from_off =
        (reset_reason &
         POWER_RESETREAS_OFF_Msk) != 0;

    NRF_POWER->RESETREAS = reset_reason;

    printk("Reset reason: 0x%08X\n",
           reset_reason);

    if (woke_from_off) {

        printk("WAKE FROM SYSTEM OFF\n");
    }

    printk("\n================================\n");
    printk("  BIKE COMPUTER v0.9.1\n");
    printk("  Interactive Dashboard\n");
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

    if (woke_from_off) {

        power_screen("ONLINE",
                     "SYSTEM WAKE",
                     "PASS");

        k_msleep(1500);

    } else {

        power_screen("ONLINE",
                     "BIKE COMPUTER",
                     "V0.9.1");

        k_msleep(1000);
    }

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

        sample_ride();

        live(p);

        
        int64_t until = k_uptime_get() + 1000;

        while (k_uptime_get() < until) {

            k_msleep(10);

            check_power_button();

            if (buttons() ||
                (menu && bar != 15*pick)) {

                render_ui();
            }
        }
    }

    return 0;
}
/* ========== END OF FILE ========== */