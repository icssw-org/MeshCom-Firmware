# Position, GPS and track mode

[← User Manual](../USER_MANUAL.md) · [All in-depth chapters](README.md) · As of: 31 Dec 2026 · Firmware 4.41a (`dev`)

In-depth chapter for the section [Position and track mode](../USER_MANUAL.md#position-and-track-mode).

## GPS

- `--gps on` switches the receiver on. What `--gps off` does depends on the board ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)): T-Beam (except Supreme), T-Beam 1W, Heltec V4, Faketec, T-Deck Pro, E213 and E290 cut the power supply. T114, T-Echo and T-Beam Supreme put the module into standby. On all other boards a u-blox module sleeps, an L76K keeps running. The console names the result: `module off`, `module asleep` or `module runs on`.
- **Module not detected:** `--setublox on` or `--setl76k on` skips the detection. Then enter `--reboot`. `--gps reset` detects the GPS module again and sets it up again; boards with a reset line restart it in the process. The command does not reset anything to factory settings. On RAK4631 and Faketec it does nothing while the GPS is running, and on the T-Deck Pro it does not exist.
- **Wrong date:** Older receivers sometimes report a date about 20 years in the past. The position is still taken over, the time is not ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)).
- **Steady position:** A filter stops a stationary node from jumping around. `--gpsfilter off` switches it off until the next restart ([#1235](https://github.com/icssw-org/MeshCom-Firmware/pull/1235)). RAK4631 and Faketec do not have this filter.
- **Transmit interval:** `--postime` applies only with the GPS switched off (`--gps off`), on ESP32 boards also if no GPS module was found. With the GPS switched on the node transmits every 30 minutes, in track mode according to movement. On RAK4631, T114, T-Echo and Faketec enter `--postime` only after `--gps off` or `--track off`, or restart the node afterwards.

## Connecting and checking the GPS

`--pos` shows the state, for example `SAT: 7 - fix - HDOP 1.4`: number of satellites, reception (`fix` or `nofix`, meaning no usable position yet) and accuracy (HDOP, smaller is better).

- A position counts only with at least 6 satellites and HDOP below 6. RAK4631 and Faketec require at least 5 satellites and HDOP below 3. The T-Deck Pro has no such limits and takes every valid fix. These three show HDOP times 100, so 140 means 1.4.
- Wait for the first fix outdoors, this can take several minutes.
- Without a GPS receiver: `--gps off` and enter the position with `--setlat`, `--setlon` and `--setalt`. EoRa-S3, Wireless Paper and T5 E-Paper have no GPS in the firmware.
- For troubleshooting use `--gpsdebug on`, afterwards `--gpsdebug off` again.

An external receiver is connected crosswise: its output (TX) to the receive pin of the board, its input (RX) to the transmit pin.

| Board | Board receives on GPIO | Board transmits on GPIO |
| --- | --- | --- |
| Heltec V3, Wireless Stick V3 | 47 | 48 |
| Heltec V4 | 39 | 38 |
| Heltec V2 | 13 | 12 |
| T3-S3 V1.3, Vision Master E213 and E290 | 44 | 43 |
| LoRa32 V2.1 | 13 | 15 |
| T-ETH-Elite | 39 | 42 |
| T-Connect Pro | 5 | 4 |
| E22 with ESP32-S3 | 16 | 15 |
| E22 with ESP32, ESP32 LoRa-APRS | 16 | 17 |

## Altitude and air pressure

All displays and beacons use the same altitude: the GPS altitude as soon as it is stable, otherwise `--setalt` ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).

- `--setalt` accepts -1000 to 40000 m. 0 is a valid altitude, `-1` deletes the altitude.
- Without a known altitude the air pressure converted to sea level (QNH) is missing. Stations with a pressure sensor and without GPS therefore need `--setalt`.
- `--setpress` sets the base of the barometer to the current altitude.

## What goes out with the position

Comment, name and all values share 100 bytes. What does not fit is left out.

- `--aprscomment` stores up to 39 bytes, 25 go on air ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).
- Battery, altitude and number of neighbours always go along, where available.
- `--posvalues` selects the other values and their order ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)):

```
--posvalues temp,hum,qnh
```

| Keyword | Value |
| --- | --- |
| `temp`, `onewire` | temperature, second probe |
| `hum`, `press`, `qnh` | humidity, station pressure, pressure at sea level |
| `baroalt` | altitude from air pressure |
| `gasres`, `co2` | gas resistance, CO₂ equivalent |
| `vbus`, `vcurrent` | voltage and current of the INA226 |
| `uvindex` | UV index |
| `digital` | inputs of the MCP23017 |

`--posvalues none` leaves out all selectable values, `--posvalues off` returns to the default. In the web interface the card "Position frame and Sensor Data" shows a preview with a byte counter.

## Track mode

In track mode the node transmits according to movement and turns on the LoRa-APRS frequency 433.775 MHz. With country `PL` ESP32 boards use 434.855 MHz; RAK4631, T114, T-Echo and Faketec stay on 433.775 MHz. With country `868` and on the LoRa32 V2.1 there is no LoRa-APRS, the position then goes only into the MeshCom network.

- LoRa-APRS iGates on this frequency receive the beacon, MeshCom nodes do not.
- The beacon carries the path `WIDE1-1`. Common LoRa-APRS digipeaters therefore pass it on ([#1179](https://github.com/icssw-org/MeshCom-Firmware/pull/1179)).
- Automatic positions keep a spacing of at least 60 seconds, so on the move at most one beacon per minute ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).
- On the move a normal position additionally goes into the MeshCom network about every 5 minutes ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)). If the node is standing still, it transmits only every 30 minutes, then on both routes. Without a GPS fix the position goes only into the MeshCom network.
- While the node transmits on the APRS frequency, it does not hear MeshCom. Use the mode only on the move.
- When you end the mode with the button, the GPS goes off only if the button had switched it on for track mode ([#1350](https://github.com/icssw-org/MeshCom-Firmware/pull/1350)).

`--gps autosymbol` selects the APRS symbol according to speed, `--gps fixsymbol` keeps the configured one.

## Why am I not on the map?

You appear on the map only if the node has a position and a gateway hears it, or the node is a gateway itself.

1. **Is there a position?** Check with `--pos`. Without a stored position and without a GPS fix the node does not send one.
2. **Was it sent?** `--sendpos` transmits immediately. On its own the first position goes out about 2 minutes after start, after that every 30 minutes while stationary (different with `--postime`, see [GPS](#gps)). If the GPS fix was still missing at that moment, the next attempt follows only after this interval.
3. **Gateway in range?** Positions are relayed over at most 2 hops. If your own gateway is switched off, you appear only if another gateway on the same server hears you.

A node that has not been reported for more than an hour appears paler on the MeshCom map (as of 12/2026). If you want to show your position only roughly, `--posprec` helps, see [Position and track mode](../USER_MANUAL.md#position-and-track-mode).

## West of Greenwich and south of the equator

Before [#1284](https://github.com/icssw-org/MeshCom-Firmware/pull/1284) distance, bearing and track beacons were wrong there. Please bring nodes in these areas to at least version 4.41a.12.24.

---

← [Network, gateway and remote management](05-network-and-gateway.md) · [User Manual](../USER_MANUAL.md) · [Sensors, telemetry and weather](07-sensors-telemetry-weather.md) →
