# Sensoren, Telemetrie und Wetter

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 31.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zu [Kapitel 6, Sensoren und Zusatzfunktionen](../BENUTZERHANDBUCH.md#6-sensoren-und-zusatzfunktionen).

## Messwerte beurteilen

- Fällt ein Sensor aus, gilt die letzte gute Temperatur noch 3 Minuten. Danach zeigen Displays, Weboberfläche und `--weather` dafür `--` ([#1440](https://github.com/icssw-org/MeshCom-Firmware/pull/1440)). Feuchte und Druck zeigen weiter den letzten Wert oder 0. Antwortet ein BMP280, BME280, BMP390 oder BME680 gar nicht mehr, bleibt auch die alte Temperatur stehen und wird weiter gesendet. Ändert sich ein Wert über Stunden nicht, Sensor und Kabel prüfen.
- 0,0 °C ist ein normaler Messwert und wird gesendet ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).
- `--tempoff in` korrigiert den Hauptsensor, `--tempoff out` den zweiten. In der Konsole einen Punkt als Dezimalzeichen verwenden ([#1201](https://github.com/icssw-org/MeshCom-Firmware/pull/1201)).

## Innen oder außen

Der Hauptsensor (BME280, DHT, AHT20 und andere) gilt als Innentemperatur. Als Außentemperatur gilt der zweite Sensor: ein DS18B20 oder ein SHT21. Ist nur ein SHT21 angeschlossen, zeigen Display und Weboberfläche bei der Temperatur `--`; der Wert steht in `--weather` unter `TOUT`. Hängt der Hauptsensor im Freien, tauscht `--tempswap on` die beiden Felder ([#1401](https://github.com/icssw-org/MeshCom-Firmware/pull/1401)). Display und Telemetrie ändern sich dadurch nicht.

## Einzelne Sensoren

### DHT11 und DHT22

```
--dht 22
--onewire gpio <Pin>
--onewire on
```

DHT und DS18B20 gibt es nicht auf T-Beam 1W, T3 S3, T-Connect Pro, T-Deck Pro, T114, T-Echo und Faketec.

`--weather` unterscheidet in der Zeile `ONEWIRE` die Zustände `found`, `read error`, `probing` und `not found` ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)). Der DHT22 wurde laut [#1277](https://github.com/icssw-org/MeshCom-Firmware/pull/1277) nicht auf Hardware geprüft.

### INA226

- Auf Heltec V3, Wireless Stick und Wireless Tracker seit [#1272](https://github.com/icssw-org/MeshCom-Firmware/pull/1272) nutzbar.
- `--shunt` und `--imax` müssen zusammenpassen: Shunt mal Maximalstrom höchstens 81,9 mV. Ein zu großes `--imax` wird abgelehnt ([#1328](https://github.com/icssw-org/MeshCom-Firmware/pull/1328)).
- Werte in der Position erst mit `--ina226 tx on` ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).

### UV-Index und Windmesser (ESP32)

Nicht verfügbar auf Vision Master E290 und E213, Wireless Paper, T-Deck Pro und den nRF52-Boards (RAK4631, T114, T-Echo, Faketec).

```
--uv on
--windpin <Pin>
--windcal 2.4
--wind on
```

Der LTR390 hängt am I²C-Bus. Der Windmesser braucht einen Reed-Kontakt an einem freien Pin; `--windcal` ist die Geschwindigkeit in km/h je Impuls pro Sekunde. Beide Funktionen waren bei der Einführung nicht mit echten Sensoren getestet, Rückmeldungen sind willkommen ([#1251](https://github.com/icssw-org/MeshCom-Firmware/pull/1251)).

## Pins sicher zuweisen

`--onewire gpio`, `--button gpio`, `--analog gpio` und `--windpin` lehnen Pins ab, die das Board schon verwendet ([#1281](https://github.com/icssw-org/MeshCom-Firmware/pull/1281)). Freie Pins eines ESP32 lassen sich schalten:

```
--gpiocontrol on
--gpio list
--gpio 13 on
--gpio 13 release
```

## Telemetrie über LoRa

Bis zu fünf Werte gehen als APRS-Telemetrie hinaus. Namen, Einheiten und Werte gehören in derselben Reihenfolge zusammen. Gesendet wird erst, wenn alle drei Listen gesetzt sind; `none` löscht eine Liste:

```
--parm Temp,Feuchte,Akku
--unit degC,%,V
--values temp,hum,batt
--ptime 15
```

- Erlaubte Werte: `press`, `hum`, `temp`, `onewire`, `gasres`, `co2`, `batt`, `proz`, `vbus`, `vcurrent`, `qnh`, `uvindex`, `wind`, `gust`. `uvindex`, `wind` und `gust` gibt es nur auf Boards mit UV- und Windunterstützung (siehe oben).
- `--ptime` nimmt 5 bis 120 Minuten an.
- Auf ESP32-Boards kommen die ersten Werte erst nach etwa vier Intervallen, bei `--ptime 15` also nach rund einer Stunde. Vorher sendet der Knoten Namen, Einheiten und Umrechnung. Nach je 20 Werten wiederholt sich das.
- Ein Gateway schickt seine Telemetrie an den Server und nicht über LoRa. Nur wenn der Server nicht antwortet, geht sie über LoRa.
- Beide Listen und die Vorschau gibt es auch in der Weboberfläche unter „Telemetry over LoRa“ ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).
- Mit gesetztem `--parm` sendet die Position keine Messwerte mehr: Akku, Höhe, Nachbarzahl, Wetter- und INA226-Werte entfallen. `--posparmkeep on` behält Akku, Höhe und Nachbarzahl ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)). Wer die Werte der Position mit `--posvalues` selbst auswählt, ist davon nicht betroffen.
- Vor [#1251](https://github.com/icssw-org/MeshCom-Firmware/pull/1251) sendeten viele Knoten ihre eingestellte Telemetrie gar nicht. Nach dem Update belegt sie Sendezeit; das Intervall daher nicht zu kurz wählen.

## Wetterbericht auf APRS-IS (ESP32)

Die Grundeinrichtung steht im [Benutzerhandbuch](../BENUTZERHANDBUCH.md#wetterstation-auf-aprs-is-esp32). Zusätzlich gilt:

- `--aprswxfields` wählt die Werte, Standard ist `wind,gust,t:main,hum,b:qnh`. `t:second` nimmt den zweiten Fühler, `b:station` den Stationsdruck.
- `--aprswxint` nimmt 5 bis 1440 Minuten an.
- `--sendaprswx` sendet sofort, `--aprswx` zeigt den Status.
- Der Knoten lehnt das Einschalten mit Grund ab, wenn das Wetter-Rufzeichen (`--aprswxcall`, nicht das des Knotens), der Passcode oder das WLAN fehlt oder kein Messwert ausgewählt ist ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).
- Ausführlich: [aprs_is_wx.md](../aprs_is_wx.md).

APRS-IS ist ein öffentliches Netz. Die Position des Berichts ist weltweit sichtbar; `--posprec` rundet sie.

---

← [Position, GPS und Track-Modus](06-position-gps-track.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Geräte, Anzeige und Stromsparen](08-geraete-und-stromsparen.md) →
