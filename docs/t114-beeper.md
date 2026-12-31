# Heltec T114: piezo beeper

An optional piezo beeper for the Heltec Mesh Node T114. It gives an acoustic signal for new messages,
positions, direct messages (the sender's callsign in Morse code), and for power-on, wake-up and deep sleep.

- Board: Heltec T114 only (`BOARD_HELTEC_T114`). Other boards are not affected.
- Switch: `--beep on` / `--beep off`. **Default: off.** Saved permanently (`node_beep`).
- Test: `--beeptest <Hz> [ms]` plays one tone, independent of the switch.
- Status: tested by the author on one T114 with the part below; included in the official firmware since v4.41a.12.24 at the latest.

## 1. The part

Used and tested: **POPESQ Buzzer mini signal generator, self-adhesive, 10 mm piezo (#A3203)**.

Data from the vendor listing (not measured by us):

| Property | Value |
|---|---|
| Diameter x height | 10 mm x 2 mm |
| Drive voltage | 1 V to 30 V **AC** (not DC) |
| Frequency range | 100 Hz to 5 kHz |
| Sound level | 75 dB (conditions not stated) |
| Mounting | self-adhesive |

It is a *passive* piezo element: it has no oscillator of its own and only makes a sound when the voltage
across it **changes**. A constant voltage gives no tone. The firmware therefore drives it with a square wave
of the tone frequency. A bare piezo disc (no housing) or an *active* buzzer (built-in oscillator, one fixed
tone) is not a substitute.

Measured by ear on the T114 with this part: **3400 Hz is the loudest pitch**. Lower and higher tones are
audible but quieter, so most signals use 3400 Hz and differ by length and rhythm, not by pitch.

## 2. Pins

The beeper is connected between **two header pins**. There is no GND connection and no 3.3 V connection.

| Signal | Pin | nRF52840 | Header | Macro |
|---|---|---|---|---|
| Beeper lead A | GPIO45 | P1.13 | P2 (left row) | `PIN_BEEPER` |
| Beeper lead B | GPIO47 | P1.15 | P2 (left row), directly above GPIO45 | `PIN_BEEPER2` |

Order of the P2 header (left row, top to bottom, Heltec pinout): 3V3, GND, GPIO8, GPIO7, GPIO44, GPIO46,
GPIO5, **GPIO47, GPIO45**, GPIO31, GPIO29, GPIO30, GPIO28.

Both pins are defined in `variants/heltec_t114/configuration.h` and reserved in `src/pin_board.cpp`, so no
user function (1-Wire, analog input, switchable pin) can be placed on them.

### Wiring

```
 GPIO45 ──[ 330 Ω ]──┐
                     ├── piezo (10 mm, 2 leads, polarity does not matter)
 GPIO47 ─────────────┘
```

One 330 Ω resistor in series with the piezo, on either lead.

### Why the 330 Ω resistor

A piezo element is a capacitor. Every time a pin switches, the capacitance is charged or discharged, which
causes a short current spike through the GPIO. The series resistor limits this spike to a value the
nRF52840 pin can deliver (3.3 V / 330 Ω = 10 mA at most), so the pins are not stressed.

- The value is a rule of thumb, not critical. 100 Ω to 470 Ω is fine.
- A larger resistor makes the tone quieter, a smaller one brings the spike closer to the pin limit.
- Do not connect the piezo without a resistor.

### Why two pins instead of one pin and GND

The piezo only reacts to the voltage **between** its two leads. The two pins are driven in **antiphase**
(same PWM signal, one inverted):

| State | GPIO45 | GPIO47 | Voltage across the piezo |
|---|---|---|---|
| 1 | 3.3 V | 0 V | +3.3 V |
| 2 | 0 V | 3.3 V | -3.3 V |

Each pin stays between 0 V and 3.3 V, as the chip allows. The piezo sees a swing of 6.6 V peak-to-peak
instead of 3.3 V, so the tone is louder than with one pin and GND. The gain was judged by ear, not measured.
In idle both pins are LOW, so no DC voltage stays across the piezo.

## 3. Sounds

All sounds play only when `--beep on` is set. A sound request is ignored while another sound is still playing
(no queue).

| Event | Sound |
|---|---|
| Power-on / any reset except wake-up | 3000 Hz, 200 ms (dark), then 3400 Hz, 200 ms (bright) |
| Wake-up from deep sleep | 2600 Hz, 150 ms, then 3400 Hz, 150 ms |
| Before deep sleep | 3400 Hz, 200 ms (bright), then 3000 Hz, 200 ms (dark): the power-on tones reversed |
| Position received | 3400 Hz, 30 ms (short) |
| Group message | the position tone twice: 3400 Hz, 30 ms, 50 ms pause, 3400 Hz, 30 ms |
| Message to all (`*`) | 3400 Hz, 120 ms |
| Direct message to this node | the sender's callsign as Morse code, 3400 Hz, dot = 50 ms (120 characters per minute); the `-SSID` part is left out |

Morse code covers letters, digits and `/`. A callsign such as `DH1FR` takes about 3 s.

## 4. Commands

| Command | Effect |
|---|---|
| `--beep on` | switch the beeper on and save it |
| `--beep off` | switch the beeper off and save it |
| `--beeptest <Hz> [ms]` | one test tone, 100 to 8000 Hz, 1 to 2000 ms (default 200 ms); works with `--beep off` too |

`--beep` is also shown in `--info` (`...BEEP on/off`) and in `--help`. All commands work over the serial port
and over Bluetooth. After `--beep on/off` the node sends its settings to the phone.

### Bluetooth settings key

The second settings frame (`"TYP":"SN1"`) carries `"BEEP": true|false` (true = beeper on). The key is only
sent by the T114. A phone app or hub should show the switch only if the key is present, and change it with
`--beep on` / `--beep off`. `SN1` has a size limit of 244 bytes; in the worst case (very long `VIACALL`,
`WSPWD` and `TZ` together) the last keys of the frame are dropped first.

## 5. Software

| File | Content |
|---|---|
| `src/nrf52/t114_beep.h/.cpp` | tone sequencer: PWM on `HwPWM2`, non-blocking, `t114BeepTick()` once per main loop pass |
| `variants/heltec_t114/configuration.h` | `PIN_BEEPER`, `PIN_BEEPER2` |
| `src/pin_board.cpp` | both pins reserved |
| `src/meshcom_settings.h`, `src/settings_schema.h` | setting `node_beep` (default false) |
| `src/command_functions.cpp` | `--beep`, `--beeptest`, `--info`, `--help` |
| `src/loop_functions.cpp` | triggers for messages, groups, DMs and positions |
| `src/nrf52/nrf52_main.cpp` | start / wake-up sound and the loop tick |
| `src/nrf52/nrf52_sleep.cpp` | the sound before deep sleep |

Notes:
- The beeper uses PWM module 2. The backlight dimming uses module 3, so they do not collide.
- The sound before deep sleep **waits** (about 0.4 s) until it is played, because System OFF follows at once.
  All other sounds do not block the main loop.
- The 44 to 47 in `src/nrf52/api_functions.cpp` are the LoRa pins of the RAK4631, not of the T114. On the
  T114 the pins 45 and 47 are free.

## 6. Hints

- **Mounting:** the part is self-adhesive. Glue it with its whole surface to a stiff, flat wall of the case;
  the wall acts as a sounding board. Hanging loose it is much quieter.
- **No sound at all:** check `--info` for `...BEEP on`, then `--beeptest 3400 300`. If it stays silent, check
  that the leads are on GPIO45 and GPIO47 and that the resistor is in the circuit.
- **Sound is quiet:** use 3400 Hz, mount the piezo on a wall, and check the resistor value (smaller is louder).
- **Every reset beeps**, also an unwanted one (watchdog, crash). This is intended, it shows that the node
  restarted.
- **Many positions:** every received position gives a short tone. On a busy channel this can be often.
  `--beep off` switches it off.
- There is no volume setting.
