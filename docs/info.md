<!---

This file is used to generate your project datasheet. Please fill in the information below and delete any unused
sections.

You can also include images in this folder and reference them in the markdown. Each image must be less than
512 kb in size, and the combined size of all images must be less than 1 MB.
-->

## How it works

SPI with a 16-byte transmit FIFO and a 16-byte receive FIFO, running from a 50 MHz clock. It can be
the master or the slave, in modes 0-3, 8 bits, MSB first.

**Configuration.** Put the settings on `ui[7:0]` and pulse `CFG`: bit 0 = master (1) or slave (0),
bit 1 = CPOL, bit 2 = CPHA, bits 5:4 = master speed (SCK = 3.125 MHz, 1.56 MHz, 781 kHz or
391 kHz). `CFG` is ignored while a transfer is running. After reset the chip is a slave in mode 0
and drives no bus pin.

**Sending.** Put a byte on `ui[7:0]` and pulse `PUSH`. As master, the chip starts at once and keeps
`CS_n` low for as long as the FIFO has bytes. As slave, the bytes wait until an outside master clocks
them out; when the FIFO is empty the slave sends 0x00.

**Receiving.** With `SEL` low, `uo` shows the oldest received byte; pulse `POP` to remove it. With
`SEL` high, `uo` shows the status byte:

| Bit | Meaning |
|---|---|
| 0 | busy |
| 1 | a received byte is waiting |
| 2 | receive FIFO full |
| 3 | bytes still waiting to be sent |
| 4 | transmit FIFO full |
| 5 | a received byte was dropped (cleared by `CFG`) |
| 6 | master |

**Limits.** In slave mode the outside SCK must be 6.25 MHz (clock / 8) or slower, and `CS_n` must
fall at least 120 ns before the first SCK edge. Hold `ui` and each strobe steady for at least 4 clock
cycles.

## How to test

As master: pulse `CFG` with `ui = 0x01`, connect `MOSI` to `MISO`, push a byte and read the same byte
back. As slave: connect a microcontroller's SPI master to `CS_n`, `MOSI`, `MISO` and `SCK`.

## External hardware

None required. The bus pins follow the Tiny Tapeout SPI Pmod order (CS, MOSI, MISO, SCK).
