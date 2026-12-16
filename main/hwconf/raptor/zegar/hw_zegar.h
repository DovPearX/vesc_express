#ifndef MAIN_HWCONF_ZEGAR_H_
#define MAIN_HWCONF_ZEGAR_H_

#define HW_NAME                     "NX-PULSE"
#define HW_TARGET                   "esp32c3"

#define HW_INIT_HOOK()              hw_init()

// CAN
#define CAN_TX_GPIO_NUM             21
#define CAN_RX_GPIO_NUM             20

#define CONF_CAN_STATUS_RATE_HZ     0

// GC9A01
#define DISP_SD0                    7   // SDA (MOSI)
#define DISP_CLK                    6   // SCL (SCK)
#define DISP_CS                     10
#define DISP_RESET                  4   // RST
#define DISP_DC                     5
#define GC9A01_X_OFFSET             3   // Pixels to the right of the panel center

// Functions
void hw_init(void);

#endif /* MAIN_HWCONF_ZEGAR_H_ */
