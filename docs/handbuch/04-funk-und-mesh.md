# Funk, Mesh und Nachbarschaft

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 30.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zu [Kapitel 4, Bedienung](../BENUTZERHANDBUCH.md#4-bedienung) und zur Befehlsliste [Funk und Mesh](../BENUTZERHANDBUCH.md#funk-und-mesh).

## Weiterleiten

- `--mesh on` leitet fremde Nachrichten weiter. Mit `--mesh off` laufen eigene Nachrichten, Gateway und Postfach weiter ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
- `--maxhop 1-6` bestimmt, wie viele Relais ein eigener Text durchläuft. Standard ist 4. Mehr Hops kosten im ganzen Netz Sendezeit.
- Ein Relais mit stark verrauschtem Empfänger wartet länger, bevor es weiterleitet. So kommen besser gelegene Knoten zuerst an die Reihe (`--relaynoise`, Standard an, [#1386](https://github.com/icssw-org/MeshCom-Firmware/pull/1386)).
- Ein Relais schweigt, wenn alle seine Nachbarn die Nachricht schon haben. Diese Entscheidung ist fest eingebaut ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).

## Baken und ihr Takt

| Bake | Inhalt | Takt |
| --- | --- | --- |
| Position | Ort, Akku, Messwerte | `--postime`, Standard 30 Minuten |
| `HEY` | „ich bin da“, Zahl der Nachbarn | nach Änderungen ab 30 s, in Ruhe bis 30 Minuten |
| `HN` | wen der Knoten direkt hört, höchstens 8 Einträge | alle 15 Minuten, der erste 5 Minuten nach dem Start |

Seit [#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417) senden alle Knoten `HN`, seit [#1462](https://github.com/icssw-org/MeshCom-Firmware/pull/1462) mit RSSI und SNR. Automatische Positionen halten mindestens 60 Sekunden Abstand ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).

## Nachbarn ansehen

| Befehl | Zeigt |
| --- | --- |
| `--mheard` | gehörte Stationen der letzten 12 Stunden, neueste zuerst |
| `--path` | Hop-Zahl und Nachbarn je Absender |
| `--neighbours` | wer wen hört, als Matrix |
| `--nbrreset` | leert die Matrix |

Die Seiten MHeard und Path der Weboberfläche nennen auch den Firmware-Stand jeder Station ([#1214](https://github.com/icssw-org/MeshCom-Firmware/pull/1214)). Ein `HN`-Bericht mit RSSI wird von älterer Firmware verworfen; ihrer Matrix fehlen dann diese Einträge.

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

- `--setboostedgain on` erhöht die Empfindlichkeit des Empfängers und braucht etwas mehr Strom.
- **Heltec V4.3:** `--rxamp off` umgeht den Empfangsverstärker, falls ein starker Sender in der Nähe stört ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).
- **T-Beam, LoRa32 V2.1, Heltec V2, RA-01:** Vor [#1438](https://github.com/icssw-org/MeshCom-Firmware/pull/1438) schaltete sich der Empfänger ohne Verkehr nach gut 8 Sekunden ab. Diese Boards unbedingt aktualisieren.
- **EoRa-S3-400TB:** Der Knoten erkennt den Oszillator des Funkmoduls beim Start. `--radioosc` zeigt das Ergebnis ([#1462](https://github.com/icssw-org/MeshCom-Firmware/pull/1462)).

## Spektrum

„Scan now“ in der Weboberfläche oder `--spectrum` misst den Bereich um den eigenen Kanal, bei `EU8` 432 bis 434 MHz. Während der Messung empfängt der Knoten nicht. Ein schmales Signal erscheint rund 234 kHz breit, weil der Messfilter so breit ist ([#1388](https://github.com/icssw-org/MeshCom-Firmware/pull/1388), [#1399](https://github.com/icssw-org/MeshCom-Firmware/pull/1399)).

## Empfang prüfen

`--info` nennt in der Zeile `RXSIL` Phasen ohne jeden Empfang seit dem Start ([#1247](https://github.com/icssw-org/MeshCom-Firmware/pull/1247)). Lange Phasen trotz aktiver Nachbarn sprechen für ein Problem am Knoten. `--loradebug on` zeigt Einzelheiten, bremst aber den Knoten und sollte danach wieder aus sein.

---

← [Nachrichten, Zustellung und Store-Knoten](03-nachrichten-und-store-knoten.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Netzwerk, Gateway und Fernwartung](05-netzwerk-und-gateway.md) →
