#include "core/powerSave.h"
#include "hal/bright/bright.h"
#include "hal/device.h"
#include "hal/inputs/buttons.h"
#include <interface.h>

// Generic ESP32-S3 dev board (N8R2) + ST7789 172x320 + NRF24 + PN532 (I2C) + CC1101.
//
// Display pins live in the .ini (TFT_eSPI reads them from -D flags).
// Everything below is the runtime-remappable wiring: Config > Set Device pins
// can override it, and from the second boot /brucePins.conf wins.
//
// One shared SPI bus carries BOTH radios, with a separate CS each:
//   sck 5, miso 6, mosi 7
//   NRF24  cs 15, ce 16
//   CC1101 cs 17, gdo0 18, gdo2 8
// PN532 is on I2C (sda 1, scl 2) so it does not compete for the bus.

#define BTN_PREV 38
#define BTN_NEXT 39
#define BTN_UP 40
#define BTN_DOWN 41
#define BTN_SEL 42
#define BTN_ACT LOW

static DeviceButtons buttonsCfg() { return DeviceButtons{BTN_PREV, BTN_NEXT, BTN_UP, BTN_DOWN, BTN_SEL}; }

void _setup_gpio() {
    // PN532 on I2C
    bruceConfigPins.i2c_bus = {(gpio_num_t)1, (gpio_num_t)2}; // sda, scl

    // One SPI bus for both radios
    bruceConfigPins.NRF24_bus = {
        (gpio_num_t)5, (gpio_num_t)6, (gpio_num_t)7, (gpio_num_t)15, (gpio_num_t)16
    }; // sck,miso,mosi,cs,ce
    bruceConfigPins.CC1101_bus = {
        (gpio_num_t)5, (gpio_num_t)6, (gpio_num_t)7, (gpio_num_t)17, (gpio_num_t)18, (gpio_num_t)8
    }; // sck,miso,mosi,cs,gdo0,gdo2

    // Generic bus for drivers that have no bus of their own (RC522-SPI, W5500, ...).
    // No CS parked here: every spare GPIO is either used or left for IR/RF, so a
    // module added later gets its CS chosen in Config > Set Device pins.
    bruceConfigPins.outer_bus = {(gpio_num_t)5, (gpio_num_t)6, (gpio_num_t)7, GPIO_NUM_NC};
    // Same bus, for the case you move the reader from I2C to SPI later
    bruceConfigPins.PN532_bus = {(gpio_num_t)5, (gpio_num_t)6, (gpio_num_t)7, GPIO_NUM_NC};
    // No SD card on this build: park the bus so nothing tries to mount one
    bruceConfigPins.SDCARD_bus = {GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC, GPIO_NUM_NC};

    // One-pin IR / RF defaults (remappable in Config > Set Device pins)
    bruceConfigPins.irTx = 47;
    bruceConfigPins.irRx = 48;
    bruceConfigPins.rfTx = 21;
    bruceConfigPins.rfRx = 4;
    bruceConfigPins.rotation = 1;

    // Radios: CC1101 on the shared SPI bus, PN532 over I2C
    bruceConfigPins.rfModule = CC1101_SPI_MODULE;
    bruceConfigPins.rfidModule = PN532_I2C_MODULE;

    hal_buttons_init(buttonsCfg(), 5);

    pinMode(bruceConfigPins.NRF24_bus.cs, OUTPUT);
    pinMode(bruceConfigPins.CC1101_bus.cs, OUTPUT);
    digitalWrite(bruceConfigPins.NRF24_bus.cs, HIGH);
    digitalWrite(bruceConfigPins.CC1101_bus.cs, HIGH);
}

void _post_setup_gpio() {
    // Backlight PWM has to come after TFT init
    hal_bright_attach(TFT_BL);
    hal_bright_set(TFT_BL, 100);
}

void _setBrightness(uint8_t brightval) { hal_bright_set(TFT_BL, brightval); }

void InputHandler(void) { hal_buttons_poll_5(buttonsCfg()); }

void powerOff() {}

void checkReboot() {}
