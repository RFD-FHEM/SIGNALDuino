# SIGNALDuino firmware 4.1.0

Master: ![unittest](https://github.com/RFD-FHEM/SIGNALDuino/workflows/unittest/badge.svg?branch=master)

Firmware to receive and send digital radio signals and to pass them on to another system for demodulation.
Used mostly on 433 MHz and 868 MHz, with a CC1101 radio module or a simple transmitter/receiver.

Together with the FHEM module [RFFHEM](https://github.com/RFD-FHEM/RFFHEM) it forms the SIGNALduino.
A step by step guide including wiring is in the [FHEM wiki](https://wiki.fhem.de/wiki/SIGNALduino) (German).

## Supported hardware

The firmware supports at most one CC1101 per device.

| Platform | with CC1101 | simple transmitter/receiver |
| --- | --- | --- |
| Arduino Nano | `nanoCC1101` | `nano328` |
| Arduino Pro Mini 8 MHz | `promini8cc1101` | `promini8s` |
| Arduino Pro Mini 16 MHz | `promini16cc1101` | `promini16s` |
| miniCUL | `miniculCC1101` | – |
| Radino | `radinoCC1101` | – |
| ESP8266 | `esp8266cc1101` | `esp8266s` |
| ESP32 | `esp32cc1101` | `esp32s` |
| Wemos D1 mini Pro | `wemos_d1_mini_proCC1101` | `wemos_d1_mini_pro` (build it yourself) |
| Maple Mini (STM32F103CB), bootloader 1.0 | `MAPLEMINI_F103CBcc1101` | `MAPLEMINI_F103CBs` |
| Maple Mini, bootloader 2.0 | `MAPLEMINI_F103CBcc1101_bl20` (build it yourself) | – |

## Installation

Prebuilt files are attached to every [release](https://github.com/RFD-FHEM/SIGNALDuino/releases). There is no need to compile anything.
The names follow the pattern `SIGNALDuino_<name from the table>_<version>.hex` (or `.bin`).

### Arduino (Nano, Pro Mini, miniCUL, Radino): from FHEM

`avrdude` must be installed on the FHEM server. Define the device, then:

```
attr sduino hardware nanoCC1101
get sduino availableFirmware
set sduino flash <version>
```

### ESP8266 and ESP32

First installation is done via USB:

* ESP8266: write the `.bin` file with [esptool](https://github.com/espressif/esptool):
  `esptool.py --port /dev/ttyUSB0 write_flash 0x0 SIGNALDuino_esp8266cc1101_4.1.0.bin`
* ESP32: bootloader and partition table are needed as well, so upload with PlatformIO (see below).

Without stored WiFi credentials the device opens an access point named after itself (e.g. `SIGNAL-ESP32-B06CD4`), password `signalesp`.
FHEM connects to port 23.

Later updates can be done from FHEM over the network, with the same commands as above and the matching `hardware` value.

### Maple Mini

Flashing from FHEM is not possible. The release files are built for the original bootloader 1.0 and do not start on boards with bootloader 2.0.

## Building from source

The project is built with [PlatformIO](https://platformio.org/) (command line or VSCode extension). A devcontainer with PlatformIO preinstalled is included.

```bash
git clone https://github.com/RFD-FHEM/SIGNALDuino.git
cd SIGNALDuino
pio run -e nanoCC1101                                        # build
pio run -e nanoCC1101 -t upload --upload-port /dev/ttyUSB0   # upload
```

Use a name from the table as build target. `nano328_bootl_new` and `nanoCC1101_bootl_new` are for Nanos with the new bootloader.

## Serial interface

57600 baud on AVR, 115200 baud on ESP8266, ESP32 and Maple Mini.
The commands are described in the [wiki](https://github.com/RFD-FHEM/SIGNALDuino/wiki/Commands).

## Signal from my device is not detected

A pattern detection engine recognizes many, but not all, signal types.
The `SDC_DEBUGDETECT_*` build targets (ESP8266) print debug output of the detection.
If you find something that looks like a repeating pattern, please open an issue and provide as much information as possible.

## You found a bug

This software is not perfect.

1. Open an issue with a helpful title. Descriptive keywords help others to find it.
2. Tell us which version or branch, which microcontroller and which setup you use.
3. Describe the steps to reproduce the problem, with actual and expected results.
4. If you found the bug in the code, name the files and lines.

## Contributing

1. Open one or more issues for your development.
2. Fork the repository, or ask to be added to it.
3. Create a branch (`git checkout -b my_branch`).
4. Make your modifications and test them.
5. Commit your changes and push the branch.
6. Open a pull request. Describe what your change does and why it should be added, and reference the open issues it fixes.
