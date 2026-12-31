# Funk, Mesh und Nachbarschaft

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 31.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zu [Kapitel 4, Bedienung](../BENUTZERHANDBUCH.md#4-bedienung) und zur Befehlsliste [Funk und Mesh](../BENUTZERHANDBUCH.md#funk-und-mesh).

## Weiterleiten

- `--mesh on` leitet fremde Nachrichten weiter. Mit `--mesh off` laufen eigene Nachrichten, Gateway und Postfach weiter ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
- `--maxhop 1-6` bestimmt, wie viele Relais ein eigener Text durchläuft. Standard ist 4. Mehr Hops kosten im ganzen Netz Sendezeit.
- Ein Relais mit stark verrauschtem Empfänger wartet länger, bevor es weiterleitet. So kommen besser gelegene Knoten zuerst an die Reihe (`--relaynoise`, Standard an, [#1386](https://github.com/icssw-org/MeshCom-Firmware/pull/1386)).
- Ein Relais schweigt, wenn alle seine Nachbarn die Nachricht schon haben. Diese Entscheidung ist fest eingebaut ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).

## Baken und ihr Takt

| Bake | Inhalt | Takt |
| --- | --- | --- |
| Position | Ort, Akku, Messwerte | alle 30 Minuten; bei ausgeschaltetem GPS einstellbar mit `--postime` |
| `HEY` | „ich bin da“, Zahl der Nachbarn | beim Start, danach in wachsendem Abstand von 1 bis 30 Minuten; bei geänderter Nachbarzahl beginnt der Abstand von vorn; entfällt, wenn der Knoten genug andere `HEY` hört |
| `HN` | wen der Knoten direkt hört, höchstens 8 Einträge | alle 15 Minuten, der erste 5 Minuten nach dem Start |

Ein Gateway mit Verbindung zum Server sendet mindestens etwa alle 30 Minuten ein `HEY`. T-Deck, T-Deck Plus, E290 und der Build `E22_XML-DevKitC` warten jeweils 10 Minuten länger.

Seit [#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417) senden alle Knoten `HN`, mit SNR, nach der Version 4.41a.12.24 auch mit RSSI ([#1462](https://github.com/icssw-org/MeshCom-Firmware/pull/1462)). Ausnahme: Ist ein Ping-Ziel eingetragen, sendet der Knoten weder `HEY` noch `HN` (siehe [Ping](03-nachrichten-und-store-knoten.md#ping)). Automatische Positionen halten mindestens 60 Sekunden Abstand ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).

## Nachbarn ansehen

| Befehl | Zeigt |
| --- | --- |
| `--mheard` | gehörte Stationen der letzten 12 Stunden, neueste zuerst |
| `--path` | Hop-Zahl und Nachbarn je Absender |
| `--neighbours` | wer wen hört, als Matrix |
| `--nbrreset` | leert die Matrix und damit auch MHeard und Path |

Die Seiten MHeard und Path der Weboberfläche nennen auch den Firmware-Stand jeder Station ([#1214](https://github.com/icssw-org/MeshCom-Firmware/pull/1214)). Ein `HN`-Bericht mit RSSI wird von Version 4.41a.12.24 und älter verworfen; ihrer Matrix fehlen dann diese Einträge.

## Sendeleistung

`--txpower` stellt den Funkchip ein, nicht die Leistung an der Antenne. Boards mit nachgeschaltetem Verstärker geben mehr ab.

| Boards | Erlaubt (dBm) |
| --- | --- |
| T-Beam mit SX127x, T-LoRa V2.1, RA-01 | 2 bis 17 und 20 |
| Heltec V2 | 2 bis 15 |
| T-Beam 1W | nach Versorgung begrenzt, siehe [Akku und Stromsparen](../BENUTZERHANDBUCH.md#akku-und-stromsparen) |
| übrige | bis 22 |

20 dBm sind auf SX127x ein Hochleistungsmodus. Der Hersteller erlaubt dafür höchstens 1 % Sendezeit ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)). Für Relais mit viel Verkehr sind 17 dBm die sichere Wahl.

## Empfang verbessern

- `--setboostedgain on` erhöht die Empfindlichkeit des Empfängers und braucht etwas mehr Strom. Der Knoten startet danach neu; auf T-Deck und T-Deck Plus `--reboot` selbst eingeben. Den Befehl kennen nur Boards mit SX126x, und davon nicht Heltec V4, EoRa-S3-400TB, E22 mit ESP32-S3 und T5 E-Paper.
- **Heltec V4.3:** `--rxamp off` umgeht den Empfangsverstärker, falls ein starker Sender in der Nähe stört ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).
- **T-Beam, LoRa32 V2.1, Heltec V2, RA-01:** Vor [#1438](https://github.com/icssw-org/MeshCom-Firmware/pull/1438) schaltete sich der Empfänger ohne Verkehr nach gut 8 Sekunden ab. Diese Boards unbedingt aktualisieren.
- **EoRa-S3-400TB:** Der Knoten erkennt den Oszillator des Funkmoduls beim Start. `--radioosc` zeigt das Ergebnis ([#1462](https://github.com/icssw-org/MeshCom-Firmware/pull/1462)). Den Befehl gibt es erst nach Version 4.41a.12.24.

## Spektrum

„Scan now“ in der Weboberfläche oder `--spectrum` misst den Bereich um den eigenen Kanal, bei `EU8` 432 bis 434 MHz. Während der Messung empfängt der Knoten nicht. Ein schmales Signal erscheint rund 234 kHz breit, weil der Messfilter so breit ist ([#1388](https://github.com/icssw-org/MeshCom-Firmware/pull/1388), [#1399](https://github.com/icssw-org/MeshCom-Firmware/pull/1399)). Die Messung gibt es nur auf ESP32-Boards mit SX126x, aber nicht auf Heltec V4, EoRa-S3-400TB, E22 mit ESP32-S3, T-Deck Pro und T5 E-Paper. Nicht unterstützte Boards antworten auf `--spectrum` mit `SCAN ERR`. Achtung: Schon das Öffnen der Seite „Spectrum“ startet bis zu 10 Messungen hintereinander. Ein Klick auf „Stop“ beendet die Reihe.

## Empfang prüfen

`--info` nennt in der Zeile `RXSIL` Phasen ohne jeden Empfang seit dem Start ([#1247](https://github.com/icssw-org/MeshCom-Firmware/pull/1247)). Lange Phasen trotz aktiver Nachbarn sprechen für ein Problem am Knoten. `--loradebug on` zeigt Einzelheiten, bremst aber den Knoten und sollte danach wieder aus sein.

---

← [Nachrichten, Zustellung und Store-Knoten](03-nachrichten-und-store-knoten.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Netzwerk, Gateway und Fernwartung](05-netzwerk-und-gateway.md) →
