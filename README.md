# FlySky AFHDS 2A receiver on a bare ESP32-C6

**[Flash it from your browser](https://yasinmas.github.io/esp32c6-flysky-receiver/)**

An experimental RC receiver that needs **no external radio chip**. The ESP32-C6
receives the FlySky 2.4 GHz signal with its own radio, demodulates it in software
and answers with telemetry.

> **Experimental. Do not use it to fly or to drive anything that can hurt people.**
> Range and long-term reliability have not been measured.

## Features

| Feature | Status |
|---|---|
| Binding with the radio’s own bind mode | works (FlySky FS-i6) |
| 6 channels as servo PWM, failsafe | works |
| CRC check of received data | works |
| Telemetry: receiver voltage and error rate | works |
| Battery voltage input | implemented, not verified |
| i-BUS or S.BUS output | implemented, not tested on hardware |
| Long range / outdoor use | not tested |

At short range it gets roughly 60–70 channel updates per second.

## Wiring

| Function | Pin |
|---|---|
| CH1 – CH6 (PWM) | GPIO 18, 19, 20, 21, 22, 2 |
| i-BUS / S.BUS output | GPIO 1 |
| Battery voltage | GPIO 0 |
| Bind button | BOOT (GPIO 9) |

**Voltage divider:** battery + → 100 kΩ → GPIO 0 → 10 kΩ → GND. Do not swap the
resistors. Never connect a battery directly to a pin.

Power servos from a separate 5 V supply (BEC) and connect the grounds together.

## Flashing

### From the browser (nothing to install)

Open **https://yasinmas.github.io/esp32c6-flysky-receiver/** in Chrome or Edge on a
computer, connect the board with a USB cable and press **Connect and install**.

### With esptool

Download [`docs/flysky_c6_receiver.bin`](docs/flysky_c6_receiver.bin), then:

```
pip install esptool
python -m esptool --chip esp32c6 -p PORT write-flash 0x0 flysky_c6_receiver.bin
```

Replace `PORT` with your serial port (for example `COM5` or `/dev/ttyACM0`).
Flashing erases the saved binding.

## Binding

1. Put the radio into bind mode (AFHDS 2A).
2. Press **BOOT** on the board.
3. Wait for `BOUND to radio ...` in the serial monitor.

Every board uses an ID derived from its factory MAC address. Bind one receiver at
a time.

## Serial commands (115200 baud)

| Key | Action |
|---|---|
| `o` | output mode: PWM → i-BUS → S.BUS (only one is active) |
| `v` | voltage: fixed 5.00 V ↔ read from GPIO 0 |
| `t` | telemetry on / off |
| `d` | status lines on / off |
| `k` | CRC check on / off (debugging only) |
| `j` | copy the ID of an already bound receiver (that receiver must stay off) |

Other keys (`r`, `s`, `+`, `-`, `m`, `h`, `x`) are development tools.

The default voltage is a **fixed 5.00 V**, so it says nothing about your battery
until you press `v`.

## Building from source

Target: **ESP32-C6 only**. Use ESP-IDF commit
`25fe69f946311abdaf9ad56591f25fedbc20ac98`, then run from an ESP-IDF shell:

```
bash tools/build.sh
```

The script downloads a pinned version of ESP-SDR, applies the small patch in
`firmware/` and adds our receiver.

## Repository

| Path | Contents |
|---|---|
| [`firmware/src/receiver.c`](firmware/src/receiver.c) | The FlySky receiver |
| [`firmware/`](firmware/) | Patch for ESP-SDR and the pinned upstream commit |
| [`tools/build.sh`](tools/build.sh) | Build script |
| [`docs/`](docs/) | Web flasher page and ready-to-flash image |

## How it works, briefly

It uses undocumented functions of the chip: raw I/Q capture (from ESP-SDR) to
receive, and the PHY tone generator to transmit. A future ESP-IDF version may
break this.

## Legal

This project transmits on 2.4 GHz with hardware and methods that are **not
certified** for this use. You are responsible for following the radio rules of
your country. Not affiliated with or endorsed by FlySky or Espressif. All names
are trademarks of their owners. No warranty.

## Credits

- [ESP-SDR](https://github.com/ESPARGOS/esp-sdr) by ESPARGOS: the base of this
  project and the raw capture. `receiver.c` is a modified version of its C5/C6/C61 receiver
- [esp32-s3-elrs-receiver](https://github.com/RomanLut/esp32-s3-elrs-receiver):
  how to control the tone generator
- [DIY-Multiprotocol-TX-Module](https://github.com/pascallanger/DIY-Multiprotocol-TX-Module):
  AFHDS 2A protocol reference
- [ESP-IDF](https://github.com/espressif/esp-idf) and
  [ESP-DSP](https://github.com/espressif/esp-dsp) by Espressif
- Developed with the help of Claude, an AI assistant by Anthropic

## License

GPL-3.0-or-later, the same as ESP-SDR. See [LICENSE](LICENSE).
