# Position, GPS und Track-Modus

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 31.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zum Abschnitt [Position und Track-Modus](../BENUTZERHANDBUCH.md#position-und-track-modus).

## GPS

- `--gps on` schaltet den Empfänger ein. `--gps off` wirkt je nach Board ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)): T-Beam (außer Supreme), T-Beam 1W, Heltec V4, Faketec, T-Deck Pro, E213 und E290 trennen die Versorgung. T114, T-Echo und T-Beam Supreme versetzen das Modul in Standby. Auf allen anderen Boards schläft ein u-blox-Modul, ein L76K läuft weiter. Die Konsole nennt das Ergebnis: `module off`, `module asleep` oder `module runs on`.
- **Modul nicht erkannt:** `--setublox on` oder `--setl76k on` überspringt die Erkennung. Danach `--reboot` eingeben. `--gps reset` erkennt das GPS-Modul neu und richtet es neu ein; Boards mit Reset-Leitung starten es dabei neu. Auf Werkseinstellung setzt der Befehl nichts zurück. Auf RAK4631 und Faketec bewirkt er bei laufendem GPS nichts, auf dem T-Deck Pro gibt es ihn nicht.
- **Falsches Datum:** Ältere Empfänger melden manchmal ein Datum, das rund 20 Jahre zurückliegt. Die Position wird trotzdem übernommen, die Uhrzeit nicht ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)).
- **Ruhige Position:** Ein Filter verhindert, dass ein stehender Knoten springt. `--gpsfilter off` schaltet ihn bis zum Neustart ab ([#1235](https://github.com/icssw-org/MeshCom-Firmware/pull/1235)). RAK4631 und Faketec haben diesen Filter nicht.
- **Sendeabstand:** `--postime` gilt nur bei ausgeschaltetem GPS (`--gps off`), auf ESP32-Boards auch, wenn kein GPS-Modul gefunden wurde. Mit eingeschaltetem GPS sendet der Knoten alle 30 Minuten, im Track-Modus je nach Bewegung. Auf RAK4631, T114, T-Echo und Faketec `--postime` erst nach `--gps off` oder `--track off` eingeben, oder den Knoten danach neu starten.

## Höhe und Luftdruck

Alle Anzeigen und Baken nutzen dieselbe Höhe: die GPS-Höhe, sobald sie stabil ist, sonst `--setalt` ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).

- `--setalt` nimmt -1000 bis 40000 m an. 0 ist eine gültige Höhe, `-1` löscht die Höhe.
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

Im Track-Modus sendet der Knoten je nach Bewegung und Kurven auf der LoRa-APRS-Frequenz 433,775 MHz. Mit Land `PL` nutzen ESP32-Boards 434,855 MHz; RAK4631, T114, T-Echo und Faketec bleiben auf 433,775 MHz. Mit Land `868` und auf dem T-LoRa V2.1 gibt es kein LoRa-APRS, die Position geht dann nur ins MeshCom-Netz.

- Die Bake trägt den Pfad `WIDE1-1`. Übliche LoRa-APRS-Digipeater geben sie dadurch weiter ([#1179](https://github.com/icssw-org/MeshCom-Firmware/pull/1179)).
- Automatische Positionen halten mindestens 60 Sekunden Abstand, unterwegs also höchstens eine Bake pro Minute ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).
- Unterwegs geht zusätzlich etwa alle 5 Minuten eine normale Position ins MeshCom-Netz ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)). Steht der Knoten, sendet er nur alle 30 Minuten, dann auf beiden Wegen. Ohne GPS-Fix geht die Position nur ins MeshCom-Netz.
- Während der Knoten auf der APRS-Frequenz sendet, hört er MeshCom nicht. Den Modus nur unterwegs verwenden.
- Beim Beenden mit der Taste geht das GPS nur aus, wenn die Taste es für den Track-Modus eingeschaltet hat ([#1350](https://github.com/icssw-org/MeshCom-Firmware/pull/1350)).

`--gps autosymbol` wählt das APRS-Symbol nach der Geschwindigkeit, `--gps fixsymbol` behält das eingestellte.

## Westlich von Greenwich und südlich des Äquators

Vor [#1284](https://github.com/icssw-org/MeshCom-Firmware/pull/1284) waren dort Entfernung, Richtung und Track-Baken falsch. Knoten in diesen Gebieten bitte mindestens auf Version 4.41a.12.24 bringen.

---

← [Netzwerk, Gateway und Fernwartung](05-netzwerk-und-gateway.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Sensoren, Telemetrie und Wetter](07-sensoren-telemetrie-wetter.md) →
