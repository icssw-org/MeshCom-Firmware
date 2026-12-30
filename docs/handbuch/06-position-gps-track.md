# Position, GPS und Track-Modus

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 30.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zum Abschnitt [Position und Track-Modus](../BENUTZERHANDBUCH.md#position-und-track-modus).

## GPS

- `--gps on` schaltet den Empfänger ein. `--gps off` trennt auf T-Beam, T-Beam 1W, Heltec V4, T114 und FakeTec auch die Versorgung oder versetzt das Modul in Standby. Auf RAK4631, T-Deck, Wireless Tracker, T-Echo und T-Beam Supreme bleibt es versorgt ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).
- **Modul nicht erkannt:** `--setublox on` oder `--setl76k on` überspringt die Erkennung. `--gps reset` setzt das Modul auf Werkseinstellung.
- **Falsches Datum:** Ältere Empfänger melden manchmal ein Datum, das rund 20 Jahre zurückliegt. Die Position wird trotzdem übernommen, die Uhrzeit nicht ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)).
- **Ruhige Position:** Ein Filter verhindert, dass ein stehender Knoten springt. `--gpsfilter off` schaltet ihn bis zum Neustart ab ([#1235](https://github.com/icssw-org/MeshCom-Firmware/pull/1235)).
- **Ohne GPS-Empfang** gilt weiter das eingestellte `--postime` ([#1346](https://github.com/icssw-org/MeshCom-Firmware/pull/1346)).

## Höhe und Luftdruck

Alle Anzeigen und Baken nutzen dieselbe Höhe: die GPS-Höhe, sobald sie stabil ist, sonst `--setalt` ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).

- `--setalt` nimmt -1000 bis 40000 m an. 0 ist eine gültige Höhe.
- Ohne bekannte Höhe fehlt der auf Meereshöhe umgerechnete Luftdruck (QNH). Stationen mit Drucksensor und ohne GPS brauchen daher `--setalt`.
- `--setpress` setzt die Basis des Barometers auf die aktuelle Höhe.

## Was in der Position mitgeht

Kommentar, Name und alle Werte teilen sich 100 Byte. Was nicht passt, entfällt.

- `--aprscomment` speichert bis 39 Byte, auf Sendung gehen 25 ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).
- Akku, Höhe und Nachbarzahl gehen immer mit, soweit vorhanden.
- `--posvalues` wählt die übrigen Werte und ihre Reihenfolge ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)):

```
--posvalues temp,hum,qnh
```

| Schlüsselwort | Wert |
| --- | --- |
| `temp`, `onewire` | Temperatur, zweiter Fühler |
| `hum`, `press`, `qnh` | Feuchte, Stationsdruck, Druck auf Meereshöhe |
| `baroalt` | Höhe aus dem Luftdruck |
| `gasres`, `co2` | Gaswiderstand, CO₂-Äquivalent |
| `vbus`, `vcurrent` | Spannung und Strom des INA226 |
| `uvindex` | UV-Index |
| `digital` | Eingänge des MCP23017 |

`--posvalues none` lässt alle wählbaren Werte weg, `--posvalues off` kehrt zum Standard zurück. In der Weboberfläche zeigt die Karte „Position frame and Sensor Data“ eine Vorschau mit Byte-Zähler.

## Track-Modus

Im Track-Modus sendet der Knoten je nach Bewegung und Kurven auf der LoRa-APRS-Frequenz, in den meisten Ländern 433,775 MHz und in Polen 434,855 MHz.

- Die Bake trägt den Pfad `WIDE1-1`. Übliche LoRa-APRS-Digipeater geben sie dadurch weiter ([#1179](https://github.com/icssw-org/MeshCom-Firmware/pull/1179)).
- Automatische Positionen halten mindestens 60 Sekunden Abstand ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).
- Zusätzlich geht alle 5 Minuten eine normale Position ins MeshCom-Netz ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).
- Während der Knoten auf der APRS-Frequenz sendet, hört er MeshCom nicht. Den Modus nur unterwegs verwenden.
- Beim Beenden mit der Taste bleibt ein GPS eingeschaltet, das schon vorher lief ([#1350](https://github.com/icssw-org/MeshCom-Firmware/pull/1350), T114 und andere nRF52-Boards).

`--gps autosymbol` wählt das APRS-Symbol nach der Geschwindigkeit, `--gps fixsymbol` behält das eingestellte.

## Westlich von Greenwich und südlich des Äquators

Vor [#1284](https://github.com/icssw-org/MeshCom-Firmware/pull/1284) waren dort Entfernung, Richtung und Track-Baken falsch. Knoten in diesen Gebieten bitte aktualisieren.

---

← [Netzwerk, Gateway und Fernwartung](05-netzwerk-und-gateway.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Sensoren, Telemetrie und Wetter](07-sensoren-telemetrie-wetter.md) →
