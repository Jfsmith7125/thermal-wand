// TFT_eSPI User_Setup.h for the Thermal Wand (Arduino IDE only; PlatformIO uses platformio.ini)
// Copy this file over  Documents/Arduino/libraries/TFT_eSPI/User_Setup.h
#define USER_SETUP_INFO "ThermalWand_TBeam_ST7796"
#define ST7796_DRIVER
#define TFT_WIDTH  320
#define TFT_HEIGHT 480
#define TFT_MISO 39      // touch T_DO only; display SDO is not connected
#define TFT_MOSI 13
#define TFT_SCLK 14
#define TFT_CS   25
#define TFT_DC    2
#define TFT_RST  -1      // display RESET wired to T-Beam RST (EN)
#define TOUCH_CS 15
#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4
#define SPI_FREQUENCY        27000000
#define SPI_READ_FREQUENCY   16000000
#define SPI_TOUCH_FREQUENCY   2500000
