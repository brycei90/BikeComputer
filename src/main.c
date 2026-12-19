#include <zephyr/kernel.h>
#include <zephyr/drivers/i2c.h>
#include <zephyr/sys/byteorder.h>
#include <zephyr/sys/printk.h>
#include <hal/nrf_gpio.h>
#include <errno.h>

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

static void environment(void)
{
    uint8_t b[6];

    int rc = i2c_burst_read(bus, BMP, 0x1D,
                            b, sizeof(b));

    if (rc) {
        printk("BMP581 read error %d\n", rc);
        return;
    }

    int t = sys_get_le24(b);

    if (t & 0x800000) {
        t -= 0x1000000;
    }

    unsigned int tc =
        ((unsigned int)(t < 0 ? -t : t) * 100U
        + 32768U) / 65536U;

    unsigned int pa =
        (sys_get_le24(b + 3) + 32U) / 64U;

    if (pa < 30000 || pa > 110000 ||
        t == 0x7FFFFF) {

        printk("BMP581 sample unavailable\n");
        return;
    }

    printk("BMP581  %s%u.%02u C | "
           "%u.%02u hPa | pressure altitude %d m\n",
           t < 0 ? "-" : "",
           tc / 100,
           tc % 100,
           pa / 100,
           pa % 100,
           pressure_altitude(pa));
}

/* ==========================================
 * MAX17048 BATTERY FUEL GAUGE
 * ========================================== */

static void battery(void)
{
    uint8_t b[2];

    int rc = i2c_burst_read(bus, MAX_GAUGE,
                            0x02, b, 2);

    if (rc) {
        printk("Battery voltage error %d\n", rc);
        return;
    }

    unsigned int mv =
        sys_get_be16(b) * 5U / 64U;

    rc = i2c_burst_read(bus, MAX_GAUGE,
                        0x04, b, 2);

    if (rc) {
        printk("Battery SOC error %d\n", rc);
        return;
    }

    unsigned int soc =
        sys_get_be16(b) * 100U / 256U;

    printk("Battery %u.%03u V | %u.%02u %%\n",
           mv / 1000,
           mv % 1000,
           soc / 100,
           soc % 100);
}

/* ==========================================
 * SHARP LS013B7DH03 LCD
 * EXTCOMIN GENERATION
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
    /* Sharp Memory LCD uses LSB first */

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
    /* Active HIGH chip select */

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
 * LCD CHECKERBOARD TEST
 * ========================================== */

static void lcd_test(void)
{
    printk("\nInitializing Sharp LCD...\n");

    const uint32_t pins[] = {
        DISP_PIN,
        CS_PIN,
        CLK_PIN,
        SI_PIN,
        COM_PIN
    };

    /* Configure LCD GPIO outputs */

    for (unsigned int i = 0;
         i < sizeof(pins) / sizeof(pins[0]);
         i++) {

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

    /* Write checkerboard pattern */

    lcd_begin();

    lcd_byte(0x01);

    for (unsigned int y = 0; y < 128; y++) {

        /* LCD row addresses start at 1 */

        lcd_byte(y + 1);

        for (unsigned int col = 0;
             col < 16;
             col++) {

            if (((y / 16) + (col / 2)) & 1U) {
                lcd_byte(0xFF);
            } else {
                lcd_byte(0x00);
            }
        }

        /* End of row */

        lcd_byte(0x00);
    }

    /* End of frame */

    lcd_byte(0x00);

    lcd_end();

    k_busy_wait(50);

    /* Enable display */

    nrf_gpio_pin_set(DISP_PIN);

    /* Start approximately 60 Hz COM inversion */

    lcd_pulse(NULL);

    k_timer_start(&lcd_timer,
                  K_USEC(16667),
                  K_USEC(16667));

    printk("LCD checkerboard sent!\n");
    printk("EXTCOMIN timer started\n");
}

/* ==========================================
 * MAIN APPLICATION
 * ========================================== */

int main(void)
{
    printk("\n================================\n");
    printk(" BIKE COMPUTER - REV 1.0\n");
    printk(" LCD AND SENSOR TEST\n");
    printk("================================\n");

    if (!device_is_ready(bus)) {

        printk("I2C controller not ready!\n");
        return 1;
    }

    k_msleep(500);

    /* Initialize LCD */

    lcd_test();

    /* Initialize sensors */

    int a = setup(BMA);
    int p = setup(BMP);

    k_msleep(500);

    unsigned int n = 0;

    while (1) {

        printk("\n--- Live sensors #%u ---\n", ++n);

        if (a) {
            printk("BMA400 init error %d\n", a);
        } else {
            acceleration();
        }

        if (p) {
            printk("BMP581 init error %d\n", p);
        } else {
            environment();
        }

        battery();

        k_msleep(1000);
    }

    return 0;
}

/* ========== END OF FILE ========== */