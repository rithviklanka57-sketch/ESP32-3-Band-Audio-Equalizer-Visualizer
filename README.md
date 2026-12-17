# ESP32 3-Band Audio Equalizer & Visualizer

An ESP32-based Bluetooth A2DP audio receiver with a real-time 3-band equalizer (Bass, Mid, Treble), internal DAC audio output, and an SH1106 OLED audio level visualizer.

## Features

- **Bluetooth A2DP Audio Sink**: Streams 16-bit stereo audio from a paired device (`Magic8Ball`) at 44.1 kHz.
- **3-Band Equalizer**: Splits incoming audio into Bass (< 250 Hz), Mid (250 Hz – 4000 Hz), and Treble (> 4000 Hz) bands using real-time IIR filtering.
- **Hardware Knob Control**: Reads three potentiometers on ADC1 pins (12-bit resolution with smoothing and hysteresis) and maps them to `-9` to `+9` volume steps using a cubic audio taper (`-9` = mute, `+9` = 0 dB).
- **Internal DAC Output**: Outputs mixed audio continuously on ESP32 DAC Channel 0 (`GPIO 25`) at 44.1 kHz via a FreeRTOS stream buffer task.
- **128x64 OLED Visualizer**: Displays Bluetooth connection state (`WAITING FOR BT` / `AUDIO VISUALIZER`), real-time dB-scaled level bars (fast attack, slow decay), knob position tick marks, and current volume steps at ~20 FPS.
- **Serial Telemetry**: Prints current Bass, Mid, and Treble steps every 500 ms at `115200` baud.

## Hardware Pinout

| Component | ESP32 Pin | Notes |
| --- | --- | --- |
| Bass Potentiometer | `GPIO 34` | ADC1 (`ADC_11db`) |
| Mid Potentiometer | `GPIO 35` | ADC1 (`ADC_11db`) |
| Treble Potentiometer | `GPIO 32` | ADC1 (`ADC_11db`) |
| OLED SDA | `GPIO 21` | Default I2C (`0x3C`) |
| OLED SCL | `GPIO 22` | Default I2C (`0x3C`, 400 kHz) |
| Audio DAC Output | `GPIO 25` | Built-in DAC Channel 0 |

> **Note:** ADC1 pins (`32`, `34`, `35`) are used for the potentiometers because ADC2 cannot be used concurrently with Bluetooth on ESP32.

## Dependencies

Install the following libraries in the Arduino IDE (or PlatformIO) before compiling [Source_Code.ino](Source_Code/Source_Code.ino):

- **Adafruit GFX Library** (`Adafruit_GFX.h`)
- **Adafruit SH110X** (`Adafruit_SH110X.h`)
- **ESP32-A2DP** (`BluetoothA2DPSink.h`)
- ESP32 Arduino Core (`Wire.h`, `driver/dac_continuous.h`, FreeRTOS)

## Project Structure

```text
.
├── Source_Code/
│   └── Source_Code.ino
├── .gitignore
└── README.md
```
