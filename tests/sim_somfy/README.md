# Somfy RTS in the AVR simulator (issue #452)

Reproduces "last Manchester bit is missing when the pause is >= maxPulse" with the
unmodified `nanoCC1101` firmware, without hardware.

```
tests/sim_somfy/run.sh                      # this checkout
tests/sim_somfy/run.sh /path/to/other/tree  # e.g. a worktree of another version
```

Needs only Docker. Exit code 1 while at least one message is incomplete.

| File | Content |
|---|---|
| `somfy.py` | Somfy RTS waveform (wake-up, syncs, 56 Manchester bits, frame gap) |
| `sim.c` | simavr harness: edges on D2/INT0, UART to stdout, CC1101 stand-in on SPI |
| `run.py` | test cases and evaluation of the `MC;` messages |
| `run.sh`, `Dockerfile` | build firmware (PlatformIO) and harness, run the cases |

Real in the simulation: interrupt handler, `Timer1`/`cronjob` (which creates the
32001 us pause on the ATmega), FIFO, detector, decoder, serial output.

Not covered: radio path (AGC noise, jitter, asymmetric pulses), a real CC1101,
ESP8266/ESP32/STM32 builds.
