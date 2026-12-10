# sinodude

A programming tool for SinoWealth 8051 microcontrollers.

## Warning

**This tool is experimental. Use at your own risk.**

SinoWealth microcontrollers have limited public documentation. This tool has been developed through reverse engineering and may not work correctly with all chip variants and all configurations.

## Known issues

Open findings from the hardening audit, with verification status and a hardware test checklist: [docs/known-issues.md](docs/known-issues.md).

## Supported Programmers

| Programmer | Description | Notes |
|------------|-------------|-------|
| sinodude-serial | Open-source Arduino Nano (ATmega328P or ATmega328PB) or Arduino Leonardo (ATmega32U4) based programmer. See [firmware/README.md](firmware/README.md) for details. | Recommended |
| sinolink | The genuine SinoWealth SinoLink USB dongle (`258a:5063`) running its 8051 firmware. See [docs/sinolink.md](docs/sinolink.md). | 8051 parts only |
