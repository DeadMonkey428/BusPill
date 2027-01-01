# BusPill

USB to UART, I2C, SPI, 1-Wire and ADC, plus a frequency generator and counter and a programmer for SWD, SPI flash and I2C EEPROMs, on a Blue Pill (STM32F103C6), with a printable case and stickers.

![Case](enclosure/Vorschau.png)

One USB serial port, two modes, chosen by the baud rate the PC opens it with:

- **1200 baud and up:** UART bridge. Baud rate, parity and stop bits follow the PC; always 8 data bits.
- **300 baud:** command prompt for all functions, modelled on the Bus Pirate.

| Function | Pins | 5 V tolerant input |
|---|---|---|
| UART TX / RX | PA9 / PA10 | yes |
| Auto-reset EN / IO0 | PB8 / PB9 | yes |
| I2C SCL / SDA | PB6 / PB7 | yes |
| SPI CS / SCK / MISO / MOSI | PA15 / PB3 / PB4 / PB5 | yes, except PB5 |
| 1-Wire | PB9 | yes |
| SWD SWCLK / SWDIO / reset | PB3 / PB4 / PB8 | yes |
| ADC | PA0, PA1 | **no**, 3.3 V max |
| Frequency generator | PA0 | output, 3.3 V |
| Frequency counter | PA10 | yes |

PA11/PA12 are USB: leave them free. I2C needs pull-ups (most modules have them).
Never power one side of a wired link while the other is off: the powered side feeds the other one
through the data pins and can destroy it.

## Auto-reset (DTR/RTS)

PB8 -> EN (reset), PB9 -> IO0 (boot select) lets esptool put an ESP32 into flash mode. Same logic as the
transistor pair on ESP32 boards: RTS only = EN low, DTR only = IO0 low, both or none = released. The pins are
open drain, so the target needs its usual pull-ups. Connect them straight to EN/IO0, not to a transistor circuit.

## Command prompt (300 baud)

It starts in HiZ mode: all pins off, so you can wire things up safely. Closing the port goes back to HiZ.

```
BusPill> m
1 HiZ  2 UART  3 I2C  4 SPI  5 1WIRE  6 SWD
Mode> 3
I2C> scan
 0x3C  (W 0x78, R 0x79)
I2C> [0x78 0x00 [0x79 r:2]
START  TX 0x78 ACK 0x00 ACK
START  TX 0x79 ACK  RX 0x03 ACK 0x03 NACK
STOP
```

| Everywhere | |
|---|---|
| `m`, `m i2c` | choose a mode: `hiz`, `uart`, `i2c`, `spi`, `1wire`, `swd` |
| `i`, `?` | pins and settings, help for the current mode |
| `v` | voltage at PA0 and PA1, assuming a 3.3 V supply |
| `a PB8`, `A PB8`, `@ PB8` | pin low, high (3.3 V), read; not for pins the mode uses, no output in HiZ |
| `G 1000`, `G 1000 25`, `g` | 1 kHz square wave on PA0, the same with 25 % duty, off; 1 Hz to 8 MHz |
| `G 1000 sine`, `tri`, `saw` | sine, triangle or sawtooth, 1 Hz to 10 kHz, see below |
| `f` | frequency and duty cycle at PA10, about 1 Hz to 8 MHz |
| arrow up, Ctrl+C | previous line, stop a long command |

The generator works in every mode, also in HiZ, and shows the frequency really set. Generator and counter run from the crystal of the Blue Pill.
During a measurement PA10 has a weak pull-up, so outputs that only pull low (fan tacho) work directly.
Sine, triangle and sawtooth come as 187.5 kHz PWM with 8 bit resolution, 0 to 3.3 V. To get a smooth voltage, add a
filter: 1k from PA0 to your output and 33 nF from there to GND. It starts to weaken signals above about 2 kHz; use 10 nF
for higher frequencies. Above 1.5 kHz the curve gets coarser, down to 16 steps at 10 kHz.

| Bus syntax | |
|---|---|
| `[` `]` | I2C start and stop, SPI chip select low and high, 1-Wire reset (`[` only), UART: forget old input and show the answer |
| `0x1F` `31` `0b11111` `"text"` | write; numbers without a prefix are decimal |
| `r` | read a byte |
| `0x55:3`, `r:5` | repeat |
| `d:10`, `D:10` | wait 10 us, 10 ms |

A line with a mistake is rejected as a whole, nothing is sent. I2C addresses are the full first byte, as on the wire;
`scan` shows both the write and the read address.

| Mode | Extra commands |
|---|---|
| UART | `baud 9600`; `bridge` passes everything through until Ctrl+X (for binary data open the port at the real baud rate instead) |
| I2C | `scan`; `P` / `p` turns weak internal pull-ups on / off, enough for a module on short wires |
| SPI | `{` instead of `[` also shows the bytes read while writing; `flash` shows the chip ID; `dump 0 256` reads 256 bytes from address 0; `prog 0x1000 DEADBEEF` writes up to 64 bytes into erased flash |
| 1WIRE | `scan` lists all devices; `temp` reads all DS18B20 sensors; `P` / `p` as for I2C. Sensors need 3.3 V on their supply pin and a pull-up of about 4.7k |
| SWD | `id`; `read 0x08000000 16` reads 16 words; `write 0x20000000 0x1234` writes words, `half` the same as two 16 bit accesses |

SPI is mode 0, MSB first. I2C and SPI are bit-banged because the Arduino drivers do not fit into 32K.

## Memory chips

The app reads, writes, verifies and erases SPI flash chips (25xx, up to 16 MB) and I2C EEPROMs (24C01 to 24C512). It writes only
what differs and keeps the rest of each sector, so a small change is quick. Cancelling never leaves a sector half written.

| | Pins |
|---|---|
| SPI flash | CS PA15, CLK PB3, DO PB4, DI PB5, 3.3 V, GND; WP and HOLD to 3.3 V |
| I2C EEPROM | SCL PB6, SDA PB7, 3.3 V, GND; WP to GND to allow writing; pull-ups |

Choose the EEPROM type printed on the chip, it cannot be detected. Save the content before you write. Never power a flash chip that
sits in a switched-on device. Reading SPI flash runs at about 100 KB/s.

## SWD programmer

The app programs STM32F1 chips, for example another Blue Pill, without an ST-Link: it writes a `.bin` or `.hex` and verifies it,
erases, restarts, and removes the read protection (the chip erases its flash then; the app asks first). Only the
pages in the file are erased. On most other Cortex-M chips it can identify the chip and read its memory, not write its flash.

| BusPill | Target |
|---|---|
| PB3 | SWCLK |
| PB4 | SWDIO |
| GND | GND |
| 3V3 | 3.3 V, only if the target has no supply of its own |
| PB8 | reset, optional: needed if the firmware on the target switches SWD off |

Writing and verifying 32 KB takes about 4 seconds.

### Upload and debug from PlatformIO and VS Code

`BusPill.exe` also works as a command, without a window:

| Command | |
|---|---|
| `BusPill.exe info` | shows the chip |
| `BusPill.exe flash firmware.bin` | writes a `.bin` or `.hex`, verifies it and starts the program |
| `BusPill.exe gdb` | GDB server on `localhost:3333` for one debug session; `gdb 4444` uses another port |

For PlatformIO, add this to `platformio.ini` with your own path. Then "Upload" and "Start Debugging" in VS Code work as with an ST-Link:

```
upload_protocol = custom
upload_command = "C:/Tools/BusPill.exe" flash $SOURCE
debug_tool = custom
debug_server =
  C:/Tools/BusPill.exe
  gdb
debug_server_ready_pattern = ready for gdb
```

The debugger has breakpoints (6 in flash on an STM32F1), 4 watchpoints, single steps, registers, memory and loading the program.
OpenOCD is not needed. Only one program can use the BusPill at a time, so click "Disconnect" in the app first.
From source, use `python buspill.py flash ...` in the same way.

## Windows app

![Windows app](gui/screenshot.png)

`BusPill.exe` from the [releases](https://github.com/DeadMonkey428/BusPill/releases) controls everything with the mouse:

- **Generator** with preview; change the frequency while it runs; measures frequency and duty cycle at PA10
- **I2C:** scanner, text on an OLED, EEPROMs, free transfers, and readings with curves from BME280/BMP280, SHT3x, SHT4x, AHT20, LM75/TMP102,
  BH1750, INA219, INA226, ADS1115, DS3231, DS1307, MPU-6050 and PCF8574
- **SPI:** identify, read, write and erase flash chips, free transfers
- **UART:** terminal, AT commands, Modbus RTU master, GPS (NMEA); 1200 to 2000000 baud, 8N1, 8E1, 8O1 or 8N2
- **1-Wire:** DS18B20, DS1822, DS18S20 (temperature curves, resolution), DS2413 (switch), DS2431, DS2433, DS28EC20 (memory)
- **SWD:** program STM32F1 chips, see above
- **Voltage curves** of PA0 and PA1, single pins
- All curves can be saved as CSV

It finds the BusPill by itself, works offline and speaks English and German. The log at the bottom shows the commands it
sends and takes your own; click its title to fold it away. It needs firmware 2.2.0 or later (2.3.0 for SWD, 2.4.0 for the frequency counter and for writing SPI flash) and the WebView2 runtime, which is part of Windows 11. While the
app is connected, no other program can use the port; "Disconnect" frees it. Modbus over RS485 needs a converter that
switches direction by itself.

From source (Python 3.12), in `gui/`:

```
pip install -r requirements.txt
python buspill.py            # or: python buspill.py --demo, without hardware
python test_device.py        # tests against a simulated BusPill
pip install pyinstaller==6.22.3
pyinstaller --onefile --windowed --name BusPill --icon buspill.ico --add-data "index.html;." buspill.py
```

## Enclosure

`enclosure/`: print-ready STLs (no supports) and the SolidCraft source. Hook the lid in at the USB end, fold it down,
then two M2.5x10 screws from below. Fits boards of 22.9 x 53.3 mm with pins up and the SWD header lying flat.
The pins stick out 1-2 mm so you can see where to plug in. Wide slots take Dupont plugs (PA9 to 3V3, PA0/PA1);
the narrow ones only let the unused pins through.

Stickers: `Aufkleber-A4.pdf` (print at 100 %, check the 100 mm line) and `Aufkleber-BusPill.svg`, both made by
`python aufkleber.py .` (needs matplotlib).

## Build and test

`pio run`, `pio run -t upload` (ST-Link on the SWD pins).
The command prompt has a PC test with simulated chips: see the top of `test/test_tools.cpp`.

Tested on the board: UART up to 921600 baud and SPI with their pins bridged, DTR/RTS, I2C with an SSD1306 display, and the
generator with a logic analyzer. The frequency counter is tested with the generator, 1 Hz to 8 MHz and 1 to 99 % duty. 1-Wire is only tested against simulated sensors, its timing is measured on the board.
Not yet tested: a real DS18B20, a real SPI flash chip or EEPROM, auto-reset with a real ESP32.

SWD is tested with a Blue Pill (STM32F103C6) as the target: writing, verifying, erasing, the read protection, and
uploading and debugging with PlatformIO on the command line. Not yet tested: the reset line, and any other chip.

The app is tested on the board for the generator, pins, voltages and the UART in all formats (pins bridged). Everything else that needs
a device on the other end is so far **only tested against simulated ones**: the OLED, all I2C sensors, 1-Wire devices, flash chips, EEPROMs,
Modbus, AT commands and GPS. The sensor formulas are checked with the examples of the data sheets where there are any.
