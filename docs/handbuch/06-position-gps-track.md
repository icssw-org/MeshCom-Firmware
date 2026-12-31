# Position, GPS und Track-Modus

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 31.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zum Abschnitt [Position und Track-Modus](../BENUTZERHANDBUCH.md#position-und-track-modus).

## GPS

- `--gps on` schaltet den Empfänger ein. `--gps off` wirkt je nach Board ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)): T-Beam (außer Supreme), T-Beam 1W, Heltec V4, Faketec, T-Deck Pro, E213 und E290 trennen die Versorgung. T114, T-Echo und T-Beam Supreme versetzen das Modul in Standby. Auf allen anderen Boards schläft ein u-blox-Modul, ein L76K läuft weiter. Die Konsole nennt das Ergebnis: `module off`, `module asleep` oder `module runs on`.
- **Modul nicht erkannt:** `--setublox on` oder `--setl76k on` überspringt die Erkennung. Danach `--reboot` eingeben. `--gps reset` erkennt das GPS-Modul neu und richtet es neu ein; Boards mit Reset-Leitung starten es dabei neu. Auf Werkseinstellung setzt der Befehl nichts zurück. Auf RAK4631 und Faketec bewirkt er bei laufendem GPS nichts, auf dem T-Deck Pro gibt es ihn nicht.
- **Falsches Datum:** Ältere Empfänger melden manchmal ein Datum, das rund 20 Jahre zurückliegt. Die Position wird trotzdem übernommen, die Uhrzeit nicht ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)).
- **Ruhige Position:** Ein Filter verhindert, dass ein stehender Knoten springt. `--gpsfilter off` schaltet ihn bis zum Neustart ab ([#1235](https://github.com/icssw-org/MeshCom-Firmware/pull/1235)). RAK4631 und Faketec haben diesen Filter nicht.
- **Sendeabstand:** `--postime` gilt nur bei ausgeschaltetem GPS (`--gps off`), auf ESP32-Boards auch, wenn kein GPS-Modul gefunden wurde. Mit eingeschaltetem GPS sendet der Knoten alle 30 Minuten, im Track-Modus je nach Bewegung. Auf RAK4631, T114, T-Echo und Faketec `--postime` erst nach `--gps off` oder `--track off` eingeben, oder den Knoten danach neu starten.

## GPS anschließen und prüfen

`--pos` zeigt den Zustand, zum Beispiel `SAT: 7 - fix - HDOP 1.4`: Zahl der Satelliten, Empfang (`fix` oder `nofix`, also noch keine brauchbare Position) und Genauigkeit (HDOP, kleiner ist besser).

- Eine Position gilt erst mit mindestens 6 Satelliten und HDOP unter 6. RAK4631 und Faketec verlangen mindestens 5 Satelliten und HDOP unter 3. Der T-Deck Pro hat diese Grenzen nicht und nimmt jeden gültigen Fix. Diese drei zeigen HDOP mal 100, 140 heißt also 1,4.
- Den ersten Empfang im Freien abwarten, das kann einige Minuten dauern.
- Ohne GPS-Empfänger: `--gps off` und die Position mit `--setlat`, `--setlon` und `--setalt` eintragen. EoRa-S3, Wireless Paper und T5 E-Paper haben kein GPS in der Firmware.
- Zur Fehlersuche `--gpsdebug on`, danach wieder `--gpsdebug off`.

Ein externer Empfänger wird gekreuzt angeschlossen: sein Ausgang (TX) an den Empfangspin des Boards, sein Eingang (RX) an den Sendepin.

| Board | Board empfängt auf GPIO | Board sendet auf GPIO |
| --- | --- | --- |
| Heltec V3, Wireless Stick V3 | 47 | 48 |
| Heltec V4 | 39 | 38 |
| Heltec V2 | 13 | 12 |
| T3-S3 V1.3, Vision Master E213 und E290 | 44 | 43 |
| LoRa32 V2.1 | 13 | 15 |
| T-ETH-Elite | 39 | 42 |
| T-Connect Pro | 5 | 4 |
| E22 mit ESP32-S3 | 16 | 15 |
| E22 mit ESP32, ESP32 LoRa-APRS | 16 | 17 |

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

Im Track-Modus sendet der Knoten je nach Bewegung und Kurven auf der LoRa-APRS-Frequenz 433,775 MHz. Mit Land `PL` nutzen ESP32-Boards 434,855 MHz; RAK4631, T114, T-Echo und Faketec bleiben auf 433,775 MHz. Mit Land `868` und auf dem LoRa32 V2.1 gibt es kein LoRa-APRS, die Position geht dann nur ins MeshCom-Netz.

- LoRa-APRS-iGates auf dieser Frequenz empfangen die Bake, MeshCom-Knoten nicht.
- Die Bake trägt den Pfad `WIDE1-1`. Übliche LoRa-APRS-Digipeater geben sie dadurch weiter ([#1179](https://github.com/icssw-org/MeshCom-Firmware/pull/1179)).
- Automatische Positionen halten mindestens 60 Sekunden Abstand, unterwegs also höchstens eine Bake pro Minute ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).
- Unterwegs geht zusätzlich etwa alle 5 Minuten eine normale Position ins MeshCom-Netz ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)). Steht der Knoten, sendet er nur alle 30 Minuten, dann auf beiden Wegen. Ohne GPS-Fix geht die Position nur ins MeshCom-Netz.
- Während der Knoten auf der APRS-Frequenz sendet, hört er MeshCom nicht. Den Modus nur unterwegs verwenden.
- Beim Beenden mit der Taste geht das GPS nur aus, wenn die Taste es für den Track-Modus eingeschaltet hat ([#1350](https://github.com/icssw-org/MeshCom-Firmware/pull/1350)).

`--gps autosymbol` wählt das APRS-Symbol nach der Geschwindigkeit, `--gps fixsymbol` behält das eingestellte.

## Warum bin ich nicht auf der Karte?

Auf die Karte kommst du nur, wenn der Knoten eine Position hat und ein Gateway sie hört oder er selbst eines ist.

1. **Position vorhanden?** Mit `--pos` prüfen. Ohne gespeicherte Position und ohne GPS-Fix sendet der Knoten keine.
2. **Gesendet?** `--sendpos` sendet sofort. Von selbst geht die erste Position rund 2 Minuten nach dem Start hinaus, danach im Stand alle 30 Minuten (abweichend mit `--postime`, siehe [GPS](#gps)). Fehlte zu diesem Zeitpunkt noch der GPS-Fix, folgt der nächste Versuch erst nach diesem Abstand.
3. **Gateway in Reichweite?** Positionen werden höchstens über 2 Hops weitergeleitet. Ist dein eigenes Gateway ausgeschaltet, erscheinst du nur, wenn ein anderes Gateway am selben Server dich hört.

Ein Knoten, der länger als eine Stunde nicht gemeldet wurde, erscheint auf der MeshCom-Karte blasser (Stand 12/2026). Willst du die Position nur ungenau zeigen, hilft `--posprec`, siehe [Position und Track-Modus](../BENUTZERHANDBUCH.md#position-und-track-modus).

## Westlich von Greenwich und südlich des Äquators

Vor [#1284](https://github.com/icssw-org/MeshCom-Firmware/pull/1284) waren dort Entfernung, Richtung und Track-Baken falsch. Knoten in diesen Gebieten bitte mindestens auf Version 4.41a.12.24 bringen.

---

← [Netzwerk, Gateway und Fernwartung](05-netzwerk-und-gateway.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Sensoren, Telemetrie und Wetter](07-sensoren-telemetrie-wetter.md) →
