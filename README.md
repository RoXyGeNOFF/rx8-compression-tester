# Rotary compression tester — honest firmware

Replacement firmware for a DIY rotary-engine compression tester (Arduino Nano / ATmega328P + 200 psi pressure sensor + 20x4 I2C LCD), aimed at the **Mazda RX-8 (Renesis 13B-MSP)**.

The point of this firmware is what it *doesn't* do: **no fudge factors**. Pressure is derived from the sensor's actual transfer function, and when the data can't support a number, it says so instead of printing something plausible.

> Rotary compression is not car compression. Each rotor has three faces, each one must be measured separately, and the reading is meaningless unless normalised to a reference cranking speed. That is the whole difficulty, and most of what this firmware does.

## Why replace the stock firmware

Measured against the original firmware read out of the same device:

- **It dropped real compression pulses.** Its detection threshold sat at ~3.5 bar, so weak faces — exactly the ones you are testing for — were silently skipped.
- **It hung on LCD glitches.** If the display dropped off the I2C bus, the firmware locked up. This one recovers the bus and keeps going.

## What it does differently

**Ratiometric maths, so supply voltage cancels out.** The sensor outputs `Vs * (0.1 + 0.8 * P/200)` and the ADC measures a fraction of AVcc. If both run from the *same* supply, the actual voltage (4.7 V, 5.0 V, 5.4 V) does not affect the result at all:

```c
const float SENSOR_FS_PSI = 200.0;
const float PSI_PER_LSB   = SENSOR_FS_PSI / (0.8 * 1023.0);  // 0.2444
const float BAR_PER_LSB   = PSI_PER_LSB * 0.0689476;         // 0.016847
```

> ⚠️ **Power the sensor and the board from one source.** Board on USB + sensor on a bench supply = a free ~8% error. This is the single easiest way to get wrong numbers.

**Refuses to guess.** Readings are normalised to 250 rpm multiplicatively:

```
N250 = FACT * 8.482 / (0.019955 * RPM + 3.493)
```

Outside a 190–300 rpm cranking band the multiplier stops being trustworthy, so the firmware **prints FACT and the face spread only** rather than inventing a normalised figure. Inside the band the correction stays within +16%/−10%.

**Keeps results.** Up to 8 measurements survive power-off in EEPROM (932 of the 1024 bytes), with raw ADC counts, peak intervals and tare — so a reading can be re-derived later instead of taken on faith.

**Has a scope.** `s` streams the raw waveform at 5 kHz over USB. This is what makes the tool debuggable rather than a black box — see below.

## Reference: Mazda limits (at 250 rpm, gauge)

| | |
|---|---|
| Healthy | 8.5 bar (120 psi) |
| Minimum | 6.9 bar (98.6 psi) |
| Max spread between faces | 1.5 bar |

## Reading the numbers: mains hum looks exactly like compression

A hard-won lesson worth passing on. A **disconnected sensor input floats and picks up 50 Hz mains**, and the firmware will faithfully process that as pressure — around 11 bar of beautiful, entirely fake compression.

Caught live on the built-in scope while unplugging the sensor:

| state | ADC | what it looked like |
|---|---|---|
| sensor connected | 73–122, avg 96 | 0.8 bar span, no 50 Hz |
| moment of unplug | 0–1023 | rail-to-rail slam |
| input floating | 0–770, avg ~400 | exactly 100 crossings/s = **50.0 Hz** |

**How to recognise it — any one of these means electrical noise, not compression:**

- peak intervals of 19–21 ms (period 20 ms = 50 Hz), often shown as a suspiciously round `RPM: 3000`
- **spread between faces = 0.0** — three rotor faces are never identical; only a sine wave is that neat
- live pressure going **negative** at atmosphere — physically impossible
- ADC values outside 102…921 — beyond what the sensor can actually output

If you see these, check the sensor connection before you condemn the engine. This class of "the engine is dead" panic is usually a wire.

## Hardware

| Part | Note |
|---|---|
| Arduino Nano (ATmega328P) | old bootloader |
| Pressure sensor 0.5–4.5 V, 0–200 psi | ratiometric, → A0 |
| LCD 20x4 I2C (PCF8574) | address 0x27, → A4/A5 |
| Button → RESET | tare is taken at startup |

Keep the supply near 5.0 V. 5.5 V is the ATmega328P ceiling — a 5.4 V bench supply is cutting it close.

## Flash it

```bash
arduino-cli compile --fqbn arduino:avr:nano:cpu=atmega328old rx8_compression
arduino-cli upload -p /dev/ttyUSB0 --fqbn arduino:avr:nano:cpu=atmega328old rx8_compression
```

Fits with room to spare: 21996 bytes of flash (71%) and 1366 bytes of RAM (66%) on an ATmega328P.

**Back up the original firmware first** — it is not in this repository, and you will want the option to go back:

```bash
avrdude -c arduino -p m328p -P /dev/ttyUSB0 -b 57600 -U flash:r:stock.hex:i
```

## Serial commands (250000 baud)

| | |
|---|---|
| `d` | dump stored measurements (raw ADC, intervals, tare, best peak shape) |
| `e` | erase stored measurements |
| `z` | re-tare zero |
| `s` | live waveform, 5 kHz |
| `r` | repeat last result |

## How to measure

1. Sensor and board on **one** power source.
2. Screw the sensor into the **leading** spark plug hole of one rotor.
3. Power up without cranking — it tares against atmosphere.
4. Crank for **3–4 seconds minimum** (needs at least 9 pulses). It detects the end of cranking, computes, and saves automatically.
5. Repeat for the second rotor.

`tools/rx8_logger/` is a separate diagnostic sketch: it dumps raw sensor data with no calibration applied at all — useful for checking what the sensor really does before trusting any firmware, including this one.

## Credits

Prior art: [TR-01 Open Source DIY Rotary Engine Compression Tester](https://www.rx8club.com/) by John Doss (2017) — the project that established the approach for these DIY testers. This firmware is an independent implementation and shares no code with it.

## License

MIT

## Disclaimer

Diagnostic tool, not a certified instrument. Compression numbers inform a decision about an engine — verify against a known-good gauge before spending money on one.
