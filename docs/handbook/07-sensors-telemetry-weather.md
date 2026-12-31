# Sensors, telemetry and weather

[← User Manual](../USER_MANUAL.md) · [All in-depth chapters](README.md) · As of: 31 Dec 2026 · Firmware 4.41a (`dev`)

In-depth chapter for [Chapter 6, Sensors and additional functions](../USER_MANUAL.md#6-sensors-and-additional-functions).

## Connecting a sensor

I²C sensors go to the SDA and SCL pins of the board, plus GND and 3.3 V (check the voltage of the sensor module).

| Board | SDA | SCL | not in the firmware |
| --- | --- | --- | --- |
| Heltec V3, Wireless Stick V3 | 41 | 42 | |
| Heltec V4 | 4 | 3 | INA226 |
| Heltec V2 (same pins as the display) | 4 | 15 | |
| Heltec Wireless Tracker | 7 | 6 | |
| Wireless Paper | 41 | 42 | BME280, BMP280, BME680, BMP390, AHT20, SHT21, INA226, CCS811 |
| Vision Master E213 | 39 | 38 | BME280, BMP280, BME680, BMP390, AHT20, SHT21, INA226, CCS811 |
| Vision Master E290 | 39 | 38 | CCS811 |
| T-Beam (SX1278, SX1262, SX1268), LoRa32 V2.1 | 21 | 22 | |
| T-Beam Supreme | 17 | 18 | |
| T-Beam 1W | 8 | 9 | |
| T3 S3 V1.3 | 18 | 17 | |
| T-Connect Pro | - | - | all I²C sensors: the firmware does not start the sensor bus on this board (as of 12/2026) |
| T-ETH-Elite | 17 | 18 | BME680, BMP390, AHT20, SHT21, INA226, CCS811 |
| T-Deck, T-Deck Plus | 18 | 8 | BMP390, AHT20, SHT21, INA226, CCS811 |
| T-Deck Pro | 13 | 14 | BME280, BMP280, BME680, BMP390, AHT20, SHT21, INA226, CCS811 |
| E22 with ESP32-S3 | 8 | 9 | |
| E22 with ESP32, ESP32 LoRa-APRS | 21 | 22 | |
| EoRa-S3-400TB | 38 | 39 | |
| RAK4631 (WisBlock I²C) | 13 | 14 | SHT21 |
| Faketec V4 | 36 (P1.04) | 11 (P0.11) | SHT21 |
| T-Echo | 26 | 27 | BME680, BMP390, AHT20, SHT21, INA226, CCS811 |
| T5 E-Paper | - | - | BME280, BMP280, BME680, BMP390, AHT20, SHT21, INA226, CCS811 |
| Heltec T114 | - | - | BME280, BMP280, BME680, BMP390, AHT20, SHT21, INA226, CCS811 |

On RAK4631, Faketec and T-Echo these are the pin numbers of the firmware; they do not necessarily match the printing on the board. 0 to 31 are P0.00 to P0.31, from 32 on P1.00 begins.

## Sensor is not found

1. `--showi2c` shows whether the sensor answers on the bus. If not: check power supply, SDA and SCL.
2. Switch the sensor on, the commands are in the [User Manual](../USER_MANUAL.md#sensors).
3. `--wx` shows `found` or `error` after the sensor; for the INA226 only `on` or `off`, `off` right after switching on means not found.

| Sensor | I²C address |
| --- | --- |
| BME280 | 0x76 with `--bme on` (T-Echo: 0x77) |
| BMP280 | 0x77 with `--bmp on` |
| BME680 | 0x76 or 0x77 |
| BMP390 | 0x77 |
| AHT20 | 0x38 |
| INA226 | 0x40 |

- If a BME280 or BMP280 reports `error` although `--showi2c` shows it, it is on the other address. Then use the respective other command: `--bme on` searches on 0x76, `--bmp on` on 0x77 (T-Echo: both on 0x77). The node detects the sensor type itself.
- A BME680 does not work together with BME280 or BMP280: first `--bmx off`, then `--680 on`. `--bmx off` also switches off the BMP390; switch it on again afterwards with `--390 on`.
- With the BME680 only one of the addresses 0x76 and 0x77 may answer.

## Judging measured values

- If a sensor fails, the last good temperature stays valid for another 3 minutes. After that displays, web interface and `--weather` show `--` for it ([#1440](https://github.com/icssw-org/MeshCom-Firmware/pull/1440)). Humidity and pressure keep showing the last value or 0. If a BMP280, BME280, BMP390 or BME680 no longer answers at all, the old temperature also stays and continues to be sent. If a value does not change for hours, check sensor and cable.
- 0.0 °C is a normal measured value and is sent ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).
- `--tempoff in` corrects the main sensor, `--tempoff out` the second one. Use a point as the decimal separator on the console ([#1201](https://github.com/icssw-org/MeshCom-Firmware/pull/1201)).

## Indoor or outdoor

The main sensor (BME280, DHT, AHT20 and others) counts as indoor temperature. The second sensor counts as outdoor temperature: a DS18B20 or an SHT21. If only an SHT21 is connected, display and web interface show `--` for the temperature; the value is in `--weather` under `TOUT`. If the main sensor hangs outdoors, `--tempswap on` swaps the two fields ([#1401](https://github.com/icssw-org/MeshCom-Firmware/pull/1401)). Display and telemetry do not change as a result.

## Individual sensors

### DHT11 and DHT22

```
--dht 22
--onewire gpio <Pin>
--onewire on
```

DHT and DS18B20 are not available on T-Beam 1W, T3 S3, T-Connect Pro, T-Deck Pro, T114, T-Echo and Faketec.

`--weather` distinguishes the states `found`, `read error`, `probing` and `not found` in the `ONEWIRE` line ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)). According to [#1277](https://github.com/icssw-org/MeshCom-Firmware/pull/1277) the DHT22 was not tested on hardware.

### INA226

- Usable on Heltec V3, Wireless Stick and Wireless Tracker since [#1272](https://github.com/icssw-org/MeshCom-Firmware/pull/1272).
- `--shunt` and `--imax` must match: shunt times maximum current at most 81.9 mV. A too large `--imax` is rejected ([#1328](https://github.com/icssw-org/MeshCom-Firmware/pull/1328)).
- Values appear in the position only with `--ina226 tx on` ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).

### UV index and anemometer (ESP32)

Not available on Vision Master E290 and E213, Wireless Paper, T-Deck Pro and the nRF52 boards (RAK4631, T114, T-Echo, Faketec).

```
--uv on
--windpin <Pin>
--windcal 2.4
--wind on
```

The LTR390 sits on the I²C bus. The anemometer needs a reed contact on a free pin; `--windcal` is the speed in km/h per pulse per second. Both functions had not been tested with real sensors when they were introduced, feedback is welcome ([#1251](https://github.com/icssw-org/MeshCom-Firmware/pull/1251)).

## Assigning pins safely

`--onewire gpio`, `--button gpio`, `--analog gpio` and `--windpin` reject pins that the board already uses ([#1281](https://github.com/icssw-org/MeshCom-Firmware/pull/1281)). Free pins of an ESP32 can be switched:

```
--gpiocontrol on
--gpio list
--gpio 13 on
--gpio 13 release
```

## Telemetry over LoRa

Up to five values go out as APRS telemetry. Names, units and values belong together in the same order. Nothing is sent until all three lists are set; `none` clears a list:

```
--parm Temp,Humidity,Batt
--unit degC,%,V
--values temp,hum,batt
--ptime 15
```

- Permitted values: `press`, `hum`, `temp`, `onewire`, `gasres`, `co2`, `batt`, `proz`, `vbus`, `vcurrent`, `qnh`, `uvindex`, `wind`, `gust`. `uvindex`, `wind` and `gust` exist only on boards with UV and wind support (see above).
- `--ptime` accepts 5 to 120 minutes.
- On ESP32 boards the first values arrive only after about four intervals, so with `--ptime 15` after roughly an hour. Before that the node sends names, units and conversion. This repeats after every 20 values.
- A gateway sends its telemetry to the server and not over LoRa. Only if the server does not answer does it go over LoRa. With v4.41a.12.24, on a gateway with its own network connection it never goes over LoRa.
- All three lists and the preview are also available in the web interface under "Telemetry over LoRa" ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).
- With `--parm` set, the position no longer sends measured values: battery, altitude, number of neighbours, weather and INA226 values are left out. `--posparmkeep on` keeps battery, altitude and number of neighbours ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)). If you select the values of the position yourself with `--posvalues`, this does not affect you.
- Before [#1251](https://github.com/icssw-org/MeshCom-Firmware/pull/1251) many nodes did not send their configured telemetry at all. After the update it uses airtime; so do not choose too short an interval.

## Weather report to APRS-IS (ESP32)

The basic setup is in the [User Manual](../USER_MANUAL.md#weather-station-on-aprs-is-esp32). In addition:

- `--aprswxfields` selects the values, the default is `wind,gust,t:main,hum,b:qnh`. `t:second` takes the second probe, `b:station` the station pressure.
- `--aprswxint` accepts 5 to 1440 minutes.
- `--sendaprswx` sends immediately, `--aprswx` shows the status.
- The node refuses to switch it on, giving the reason, if the weather callsign (`--aprswxcall`, not that of the node), the passcode or the WiFi is missing or no measured value is selected ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).
- In detail: [aprs_is_wx.md](../aprs_is_wx.md).

APRS-IS is a public network. The position of the report is visible worldwide; `--posprec` rounds it.

## Values are missing on aprs.fi

If aprs.fi shows telemetry but no weather, the [weather report to APRS-IS](#weather-report-to-aprs-is-esp32) is missing: only `--aprswx on` reports weather values as a weather station.

- If telemetry is missing for several stations at the same time, the cause is not your own node; the gap in the history remains (as of 12/2026).
- If it is missing only for your own station: `--tel` shows the telemetry settings (names, units, values, interval), not the measured values. INA226 values go out in the position only with `--ina226 tx on`.
- Values from a third-party weather station can be fed in via [external UDP](05-network-and-gateway.md#external-udp).

---

← [Position, GPS and track mode](06-position-gps-track.md) · [User Manual](../USER_MANUAL.md) · [Devices, display and power saving](08-devices-and-power-saving.md) →
