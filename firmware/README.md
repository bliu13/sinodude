# sinodude-serial

AVR-based programmer firmware for SinoWealth 8051 microcontrollers using the ICP protocol.

## Supported Features

| Feature | Supported |
|---|---|
| Read flash | Yes |
| Write flash | Yes |
| Mass erase | Yes |
| Sector erase | Yes |
| Read, write and erase data EEPROM | Yes |
| Read and apply read/write protection | Yes |
| Unlock with key | Yes |
| Customer ID, operation number, customer option, serial number | Yes |
| Target supply | 5 V |
| Link | 4-wire |
| Parts | 5 V parts; writing security bits needs security level 4 and chip type `0x07` |

## Supported Controllers

- ATmega328P ([Arduino Nano](https://docs.arduino.cc/hardware/nano/))
- ATmega328PB (Arduino Nano derivatives)
- ATmega32U4 ([Arduino Leonardo](https://docs.arduino.cc/hardware/leonardo/), SparkFun Pro Micro)

## Pin Connections

```mermaid
flowchart TD
    subgraph PRG ["Arduino programmer (sinodude-serial)"]
        PINS["D2-D6 + GND (pin maps below)"]
        FIVEV["5V pin"]
    end
    subgraph PWR ["Power switch (external parts)"]
        FET["P-MOSFET + 10k gate pull-up"]
    end
    subgraph TGT ["SinoWealth target"]
        ICP["ICP interface: TDI, TDO, TMS, TCK, VDD, GND"]
        MCU["Target MCU"]
    end
    PINS -->|"TDI, TDO, TMS, TCK (5 V TTL)"| ICP
    PINS -->|"GND"| ICP
    FIVEV --> FET
    PINS -->|"POWER (D6), gate control"| FET
    FET -->|"switched VCC"| ICP
    ICP --> MCU
```

### Arduino Nano (ATmega328P/PB)

| Arduino Nano Pin | Function | SinoWealth Target |
|------------------|----------|-------------------|
| D2               | TDO      | Test Data Out     |
| D3               | TMS      | Test Mode Select  |
| D4               | TDI      | Test Data In      |
| D5               | TCK      | Test Clock        |
| D6               | POWER    | VCC (via MOSFET)  |
| GND              | GND      | Ground            |

### Arduino Leonardo (ATmega32U4)

The Leonardo has no USB-to-UART bridge, so the host link is implemented as a
USB CDC-ACM device (`src/usb_cdc.rs`). It shows up as `/dev/ttyACM0` (Linux)
and is used with `sinodude --port /dev/ttyACM0` like any other port. The board
must run at 16 MHz from its crystal (Leonardo default).

PD5 is not bonded out on the Leonardo (it drives the on-board TX LED), so the
ICP signals use different 32U4 ports than on the Nano, while keeping the same
header pin labels:

| Arduino Leonardo Pin | 32U4 Pin | Function | SinoWealth Target |
|----------------------|----------|----------|-------------------|
| D2                   | PD1      | TDO      | Test Data Out     |
| D3                   | PD0      | TMS      | Test Mode Select  |
| D4                   | PD4      | TDI      | Test Data In      |
| D5                   | PC6      | TCK      | Test Clock        |
| D6                   | PD7      | POWER    | VCC (via MOSFET)  |
| GND                  | GND      | GND      | Ground            |

Flashing the Leonardo does **not** replace its bootloader. The ATmega32U4
holds 32 KB of flash; the Caterina bootloader lives in the boot section at
the top of it, while the sinodude-serial image (~20 KB) is linked to start
at address `0x0000` and stays well below that section. The firmware also
performs no self-programming: it contains no SPM instructions and never
writes its own flash or fuses, so flashing it cannot corrupt the bootloader.

To flash, set `board = "leonardo"` in `Ravedude.toml` and run
`cargo run --release`, or flash directly with `avrdude -p atmega32u4 -c
avr109 -P /dev/ttyACM0 -U flash:w:sinodude-serial-atmega32u4.hex:i`. To
re-flash or recover the board later, press its reset button: Caterina sees
the external reset, stays in programming mode, and re-enumerates as a serial
port, so the same command works over USB. If the application area is ever
erased, Caterina waits for a new image indefinitely, so an external ISP
programmer is not needed.

### Target side

The SinoWealth ICP interface is six pins — VDD, GND, TCK, TDI, TMS, TDO — so
the wires in the tables above are the complete connection (SH88F6161/SH88F6162
datasheet §8.3.2; the SH68F89 in CIY keyboards is register-for-register the
SH88F6162). All four signal lines are 5 V TTL on both ends, so they connect
straight through with no level shifting.

The same section adds two cautions: the programming pins must be isolated
from the target's application circuit while programming — five jumpers, VDD
and the four signal lines, GND left common — and the target must not be
powered from its own supply at the same time as the programmer (ICP mode
assumes the user system is power-off). Power the target only through the
switched VCC below.

## Power Control Circuit

The programmer controls power to the target using a P-channel MOSFET. This allows power cycling on command which is required for entering ICP mode.

```mermaid
flowchart TD
    V5["Arduino 5V"] -->|"Source"| FET["P-channel MOSFET"]
    D6["D6 (POWER)"] -->|"Gate"| FET
    PU["10k pull-up, gate to source"] -.-> FET
    FET -->|"Drain: switched 5V"| TARGET["Target VCC"]
```

**Components:**
- P-channel MOSFET (e.g., IRF9540, IRFU9024, or similar logic-level MOSFET)
- 10K resistor (pull-up from gate to source)

**How it works:**
- When D6 is LOW, Vgs becomes negative, MOSFET turns ON, power flows to target
- When D6 is HIGH (or floating), gate is pulled to source via 10K resistor (Vgs=0), MOSFET turns OFF
- The 10K resistor ensures the MOSFET stays OFF during Arduino reset

**Target safety:** the firmware boots with the POWER pin high (MOSFET off),
so the target is unpowered by default; power is applied only for an active
ICP connection and removed on disconnect. The ICP protocol does not depend
on the firmware already on the target, so a failed or interrupted write can
be recovered by re-flashing over ICP. Keep a dump of the target's stock
image before writing to it.

## ICP entry sequence

`IcpController::connect` power-cycles the target and drives the entry
waveform the protocol expects: the datasheet requires a specific waveform on
the four signal lines before the CPU enters programming mode (SH88F6161/
SH88F6162 §8.3.2). The full sequence:

```mermaid
sequenceDiagram
    participant F as sinodude firmware
    participant T as Target MCU
    F->>T: POWER low — target powered via MOSFET
    Note over F,T: wait 5 ms
    F->>T: TMS, TDI, TCK driven high
    Note over F,T: wait 3 ms
    F->>T: TCK low 2 µs, high, wait 50 µs
    F->>T: 165 TMS toggles
    F->>T: 105 TDI toggles
    F->>T: 90 TCK cycles
    F->>T: 20480 TMS cycles
    Note over F: wait 8 µs, TMS low
    F->>T: mode byte 150 (ICP) on TDI, MSB first
    F->>T: 1644 TCK cycles
    F->>F: reset pulse
    F->>T: re-enter ICP mode, ping
    F->>T: IB offset round-trip — target must echo 0x69
    alt echo matches
        Note over F,T: connected, ICP mode active
    else echo failed
        F->>T: POWER high — target unpowered
    end
```

A failed connect powers the target back off rather than leaving it powered
from the programmer.

## Acknowledgments

The sinodude-serial programmer wouldn't have been possible if not for the reverse engineering work by [gashtaan](https://github.com/gashtaan) and his open-source projects:

- [sinowealth-8051-dumper](https://github.com/gashtaan/sinowealth-8051-dumper) - Flash dumper for SinoWealth 8051 MCUs
- [sinowealth-8051-bl-updater](https://github.com/gashtaan/sinowealth-8051-bl-updater) - Bootloader updater and ICP protocol implementation
