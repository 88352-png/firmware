#include "core/powerSave.h"
#include "driver/gpio.h"
#include "hal/bright/bright.h"
#include "hal/device.h"
#include "hal/inputs/buttons.h"
#include <interface.h>
#include <SPI.h>
#include "modules/NRF24/nrf_common.h" // NRFradio, nrf_start (diagnostic build only)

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
//
// Buttons are NOT on GPIO 39-42. Those four are the S3's JTAG pads
// (MTCK/MTDO/MTDI/MTMS): MTDO is driven by the on-chip TAP, and MTDI/MTMS are
// pulled up inside it, so a button to GND on 40/41/42 never reads LOW even
// though pinMode(INPUT_PULLUP) succeeds. They stay unused here. The three
// buttons that used to sit there now use 4 / 47 / 37: plain GPIOs with no JTAG,
// strapping, USB, UART or PSRAM role on this module.

#define BTN_PREV 38
#define BTN_NEXT 39
#define BTN_UP 4
#define BTN_DOWN 47
#define BTN_SEL 37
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

    // No one-pin IR or RF hardware on this build (CC1101 handles RF over SPI).
    // Leaving these at -1 keeps the spare GPIOs free for the buttons above.
    bruceConfigPins.irTx = -1;
    bruceConfigPins.irRx = -1;
    bruceConfigPins.rfTx = -1;
    bruceConfigPins.rfRx = -1;
    bruceConfigPins.rotation = 1;

    // Radios: CC1101 on the shared SPI bus, PN532 over I2C
    bruceConfigPins.rfModule = CC1101_SPI_MODULE;
    bruceConfigPins.rfidModule = PN532_I2C_MODULE;

    // Detach every button pad from whatever peripheral function it may still
    // hold, then set it up as a plain pulled-up input.
    const int8_t btnPins[5] = {BTN_PREV, BTN_NEXT, BTN_UP, BTN_DOWN, BTN_SEL};
    for (uint8_t i = 0; i < 5; i++) {
        if (btnPins[i] >= 0) gpio_reset_pin((gpio_num_t)btnPins[i]);
    }
    hal_buttons_init(buttonsCfg(), 5);

    pinMode(bruceConfigPins.NRF24_bus.cs, OUTPUT);
    pinMode(bruceConfigPins.CC1101_bus.cs, OUTPUT);
    digitalWrite(bruceConfigPins.NRF24_bus.cs, HIGH);
    digitalWrite(bruceConfigPins.CC1101_bus.cs, HIGH);
}

void _post_setup_gpio() {
    // /brucePins.conf is loaded after _setup_gpio() (main.cpp: setup_gpio() then
    // begin_storage()), so the -1 defaults above only hold on a blank device. A
    // config written by an earlier build of this board (build 5 kept IR TX 47 /
    // IR RX 48 / RF TX 21 / RF RX 4) - or by another board's build - puts IR/RF
    // back onto 21/47/48, which are the Up/Down/Sel buttons here. Any IR or RF
    // screen then does setup_ir_pin(irTx, OUTPUT) / pinMode(rfTx, OUTPUT) and the
    // button on that pad stops reading LOW until the next reboot. Re-assert the
    // board wiring here, after the config is loaded and before the input task
    // starts, so no stored value can take the button pads. This board has no
    // one-pin IR or RF hardware (CC1101 does RF over SPI).
    bruceConfigPins.irTx = -1;
    bruceConfigPins.irRx = -1;
    bruceConfigPins.rfTx = -1;
    bruceConfigPins.rfRx = -1;

    // Backlight PWM has to come after TFT init
    hal_bright_attach(TFT_BL);
    hal_bright_set(TFT_BL, 100);
}

void _setBrightness(uint8_t brightval) { hal_bright_set(TFT_BL, brightval); }

extern SPIClass *NRFSPI; // defined in src/modules/NRF24/nrf_common.cpp

// DIAGNOSTIC BUILD ONLY. Prints, from boot and then once a second, whether the
// NRF24 answers and what it reads back, the pins the driver is actually using,
// and which SPI instance it landed on. Reads the registers with plain SPI
// transactions so it does not depend on RF24's protected register API. Remove
// this block and the two lines above it to go back to the normal build.
static uint8_t nrfDiagReg(uint8_t reg) {
    SPIClass *spi = (NRFSPI != nullptr) ? NRFSPI : &SPI;
    const int cs = bruceConfigPins.NRF24_bus.cs;
    spi->beginTransaction(SPISettings(1000000, MSBFIRST, SPI_MODE0));
    digitalWrite(cs, LOW);
    delayMicroseconds(5);
    spi->transfer(reg & 0x1F); // R_REGISTER | reg
    uint8_t v = spi->transfer(0xFF);
    digitalWrite(cs, HIGH);
    spi->endTransaction();
    return v;
}

static void nrfDiagProbe() {
    static bool began = false;
    static bool started = false;
    if (!started) {
        started = true;
        began = nrf_start(NRF_MODE_SPI); // once, so the bus and pins are the driver's own
        delay(10);
    }
    const uint8_t cfg = nrfDiagReg(0x00);  // CONFIG, reset 0x08
    const uint8_t st = nrfDiagReg(0x07);   // STATUS
    const uint8_t aw = nrfDiagReg(0x03);   // SETUP_AW, reset 0x03
    const uint8_t ch = nrfDiagReg(0x05);   // RF_CH, reset 0x02
    const uint8_t fifo = nrfDiagReg(0x17); // FIFO_STATUS, reset 0x11
    const bool chip = began ? NRFradio.isChipConnected() : false;
    const char *bus = (NRFSPI == nullptr) ? "none"
                      : (NRFSPI == &AUX_SPI) ? "AUX_SPI"
                      : (NRFSPI == &sdcardSPI) ? "sdcardSPI"
                                               : "other";
    Serial.printf(
        "NRF24 spi: sck=%d miso=%d mosi=%d csn=%d ce=%d bus=%s begin=%d chip=%d\n",
        (int)bruceConfigPins.NRF24_bus.sck,
        (int)bruceConfigPins.NRF24_bus.miso,
        (int)bruceConfigPins.NRF24_bus.mosi,
        (int)bruceConfigPins.NRF24_bus.cs,
        (int)bruceConfigPins.NRF24_bus.io0,
        bus,
        (int)began,
        (int)chip
    );
    Serial.printf(
        "NRF24 regs: CONFIG=0x%02X STATUS=0x%02X SETUP_AW=0x%02X RF_CH=0x%02X FIFO=0x%02X\n", cfg, st, aw, ch, fifo
    );
}

void InputHandler(void) {
    static unsigned long diagLast = 0;
    if (millis() - diagLast >= 1000) {
        diagLast = millis();
        nrfDiagProbe();
    }
    hal_buttons_poll_5(buttonsCfg());
}

void powerOff() {}

void checkReboot() {}
