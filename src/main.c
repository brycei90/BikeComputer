#include <zephyr/kernel.h>
#include <zephyr/sys/printk.h>
#include <hal/nrf_ficr.h>

int main(void)
{
    printk("\n================================\n");
    printk("  BIKE COMPUTER - REV 1.0\n");
    printk("  Custom PCB Bring-up\n");
    printk("================================\n");

    printk("Device ID: %08X %08X\n",
           (unsigned int)NRF_FICR->DEVICEID[0],
           (unsigned int)NRF_FICR->DEVICEID[1]);

    printk("System Online!\n\n");

    while (1) {
        printk("PCB Alive | Uptime: %lld ms\n",
               (long long)k_uptime_get());

        k_sleep(K_SECONDS(1));
    }

    return 0;
}