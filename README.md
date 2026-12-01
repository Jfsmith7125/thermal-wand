# Thermal Wand

Handheld thermal camera: MLX90640 (110°) + LilyGO T-Beam (ESP32) + 4" touchscreen, in a 3D-printed case.
Spot meter (tap to move), hot-spot marker, min/max, 3 palettes, range lock, freeze, battery %.

<p align="center">
  <img src="images/smooth_v12.jpg" width="32%" alt="Firmware v1.2 with smoothing on, about 6 fps">
  <img src="images/thermal_bench.jpg" width="32%" alt="Thermal view of a hot spot on the bench">
  <img src="images/inside.jpg" width="32%" alt="Inside: display and T-Beam in the front shell">
</p>

<p align="center">
  <img src="images/wand.jpg" width="32%" alt="The wand in hand">
  <img src="images/printing.jpg" width="32%" alt="Back shell printing at 45 degrees on a 220 mm bed">
</p>

![Case model](images/case_model.jpg)

## Parts
| Part | Notes |
|---|---|
| SparkFun Qwiic IR Array MLX90640, 110°x75° | 55° version also works (narrower view) |
| LilyGO T-Beam v1.2 (AXP2101) | Any ESP32 works with pin changes; the T-Beam just adds an 18650 holder + charger |
| 4.0" SPI TFT 480x320, ST7796 + XPT2046 touch (red "MSP4021"-style board) | |
| 18650 cell | |
| 6x M2.5x8 pan head, 4x M2.5x5 countersunk, 2x M2x6 | case + sensor pod |
| 28-30 AWG silicone wire | |

On the T-Beam: remove the OLED and the SMA connector (the case has no room for them). The firmware switches the LoRa and GPS power off, so the radio never transmits without its antenna.

## Wiring
| Display (J2) | T-Beam | | MLX90640 | T-Beam |
|---|---|---|---|---|
| VCC, LED | 3V3 | | 3.3V | 3.3V |
| GND | GND | | GND | GND |
| CS | 25 | | SDA | 21 |
| RESET | RST | | SCL | 22 |
| DC/RS | 2 | | | |
| SDI (MOSI), T_DIN | 13 | | | |
| SCK, T_CLK | 14 | | | |
| T_CS | 15 | | | |
| T_DO | VN (GPIO 39) | | | |
| SDO (MISO), T_IRQ | not connected | | | |

Notes:
- Leave display SDO disconnected: it may not release the bus and corrupts touch reads. Only the touch chip uses MISO.
- Don't use GPIO 4 for anything: it drives an LED on the T-Beam.
- Display J1 jumper: bridge it only if your meter confirms it bypasses the onboard regulator (for 3.3 V supply). Once bridged, never feed the display 5 V.
- I2C pull-ups total should be about 1.5-4.7 kOhm (SparkFun board + T-Beam).

## Firmware
**Arduino IDE**
1. Boards Manager: "esp32 by Espressif" **2.0.17** (3.x breaks TFT_eSPI).
2. Libraries: TFT_eSPI (Bodmer), Adafruit MLX90640 (+ Adafruit BusIO), XPowersLib (Lewis He).
3. Copy `firmware/ThermalWand_Arduino/User_Setup.h` over `Arduino/libraries/TFT_eSPI/User_Setup.h` (on Windows with OneDrive this is under `OneDrive\Documents\Arduino`).
4. Board "ESP32 Dev Module", 240 MHz, PSRAM disabled. Open `firmware/ThermalWand_Arduino/ThermalWand_Arduino.ino`, upload.

**PlatformIO:** open `firmware/` and upload. It builds the same sketch; pins are set in `platformio.ini`, no library editing.

**First boot:** a touch calibration screen appears. Tap the tip of each corner arrow (fingernail or stylus).
Hold the middle side button (IO38) while resetting to recalibrate.

Settings at the top of the code: `SENSOR_ROTATION`, `FLIP_X/Y` (fix sideways or mirrored image), `MLX_RATE`
(8/16/32 Hz), `MLX_I2C_HZ`, `EMISSIVITY`, `SMOOTH_DEFAULT`.

## Controls
| Control | Action |
|---|---|
| Tap image | Move the spot meter |
| AUTO / LOCKED | Lock the colour range |
| Palette button | Iron / rainbow / gray |
| FREEZE, or the IO38 side button | Hold the frame |
| CENTRE | Spot meter back to the centre |
| Tap the big temperature | Smoothing on/off |
| Hold PWR 4 s | Power off |

## Case
`cad/stl/` contains the ready-to-print parts. `cad/thermal_wand.py` is the parametric model: edit dimensions
at the top, then `pip install manifold3d trimesh numpy && python3 thermal_wand.py`.
- PETG, 0.2 mm layers, 4 walls, 25% gyroid, no supports.
- Shells are 230 mm long: on a 220 mm bed, rotate them 45°.
- Print orientation: front shell screen-face down, back shell back down, sensor pod outer face down.
- Print the button caps together with the pod, not on their own (too small to cool).
- Measure your own parts first (especially button positions and sensor-can height): these modules vary.

## First light
Before the case was closed up, sensor hanging on its wires:

<img src="images/first_light.jpg" width="40%" alt="First working image">

## Known limits
- 32x24 sensor: good for finding hot parts, not for fine detail. Small parts read low unless you get close.
- Shiny metal reads low (emissivity). Put Kapton or electrical tape on it.
- Allow 2-5 minutes warm-up before trusting absolute temperatures.

MIT licensed.
