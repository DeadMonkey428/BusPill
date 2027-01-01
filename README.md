# BusPill

USB to UART, I2C, SPI and ADC on a Blue Pill (STM32F103C6), with a printable case and stickers.

![Case](enclosure/Vorschau.png)

One USB serial port, two modes, chosen by the baud rate the PC opens it with:

- **1200 baud and up:** UART bridge. Baud rate, parity and stop bits follow the PC; always 8 data bits.
- **300 baud:** menu for UART, I2C, SPI and ADC. It appears when the port opens; Enter shows it again.

| Function | Pins | 5 V tolerant input |
|---|---|---|
| UART TX / RX | PA9 / PA10 | yes |
| Auto-reset EN / IO0 | PB8 / PB9 | yes |
| I2C SCL / SDA | PB6 / PB7 | yes |
| SPI CS / SCK / MISO / MOSI | PA15 / PB3 / PB4 / PB5 | yes, except PB5 |
| ADC | PA0, PA1 | **no**, 3.3 V max |

PA11/PA12 are USB: leave them free. I2C needs pull-ups (most modules have them).
Never power one side of a wired link while the other is off: the powered side feeds the other one
through the data pins and can destroy it.

## Auto-reset (DTR/RTS)

PB8 -> EN (reset), PB9 -> IO0 (boot select) lets esptool put an ESP32 into flash mode. Same logic as the
transistor pair on ESP32 boards: RTS only = EN low, DTR only = IO0 low, both or none = released. The pins are
open drain, so the target needs its usual pull-ups. Connect them straight to EN/IO0, not to a transistor circuit.

## Menu (300 baud, end with Enter)

`1` UART bridge at 115200, `2` I2C scan, `3` SPI flash ID, `4` ADC. A bridge started here (also with `uart <baud>`)
ends with Ctrl+X or on closing the port. Ctrl+X is not passed on, so for binary data open the port at the real
baud rate instead. Input is echoed.

Addresses (7 bit) and data in hex, read counts in decimal.

| Command | Does |
|---|---|
| `uart 921600` | bridge at any rate from 1200 baud, the terminal stays at 300 |
| `i2c 48 2 00` | write `00` to device 0x48, then read 2 bytes |
| `i2c 48 0 01 60` | write only |
| `spi 3 9F` | send `9F`, then read 3 bytes (flash JEDEC ID) |
| `spi 256 03 00 00 00` | read 256 bytes from flash address 0 |

The ADC reads PA0 and PA1 in mV, assuming a 3.3 V supply. SPI is mode 0, MSB first. I2C and SPI are bit-banged because the Arduino drivers do not fit into 32K.

## Enclosure

`enclosure/`: print-ready STLs (no supports) and the SolidCraft source. Hook the lid in at the USB end, fold it down,
then two M2.5x10 screws from below. Fits boards of 22.9 x 53.3 mm with pins up and the SWD header lying flat.
The pins stick out 1-2 mm so you can see where to plug in. Wide slots take Dupont plugs (PA9 to 3V3, PA0/PA1);
the narrow ones only let the unused pins through.

Stickers: `Aufkleber-A4.pdf` (print at 100 %, check the 100 mm line) and `Aufkleber-BusPill.svg`, both made by
`python aufkleber.py .` (needs matplotlib).

## Build and test

`pio run`, `pio run -t upload` (ST-Link on the SWD pins).
Command mode has a PC test with simulated chips: see the top of `test/test_tools.cpp`.

Status: UART (up to 921600 baud), menu and DTR/RTS are tested on the board with TX and RX bridged. SPI output
(CS, SCK, MOSI) is checked with a logic analyzer, SPI input with MOSI and MISO bridged, neither yet with a real SPI chip.
I2C scan, write and read are tested with an SSD1306 display. Auto-reset is not yet tested with a real ESP32.
