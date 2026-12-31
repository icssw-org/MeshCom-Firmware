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

**Angaben in der Nachbarliste** (Seiten „MHeard“ und „Neighbours“ der Weboberfläche):

- **Hears me: yes, … dB:** Der Nachbar hat gemeldet, dass er dich hört, mit diesem SNR.
- **Hears me: not reported:** Es ist noch kein solcher Bericht angekommen. Das heißt nicht, dass er dich nicht hört. Ein `HN`-Bericht nennt nur die 8 stärksten Stationen ab -16 dB SNR; ältere Firmware und Knoten mit eingetragenem Ping-Ziel senden keinen.
- **Cov:** wie viele andere direkte Nachbarn diese Station ebenfalls hören.
- **Role** oder **Relay role:** `Super` ist der Super-Node (siehe unten). `Needed` hört mindestens eine Station, die kein anderer Nachbar hört. `Redundant` hört nichts, was nicht auch andere hören.
- **Super node in range:** der Nachbar, der als Relais für dich am wertvollsten ist. Er hört mindestens 2 Stationen allein und mindestens doppelt so viele wie der nächstbeste. Sonst steht dort `none`. Die Angabe ist nur Information.

## Sendeleistung

`--txpower` stellt den Funkchip ein, nicht die Leistung an der Antenne. Boards mit nachgeschaltetem Verstärker geben mehr ab.

| Boards | Standard (dBm) | Erlaubt (dBm) |
| --- | --- | --- |
| die meisten, etwa Heltec V3 und V4 | 22 | 1 bis 22 |
| RAK4631, Faketec, E213, Wireless Paper | 22 | 2 bis 22 |
| T-Deck Pro | 21 | 1 bis 22 |
| T-Beam mit SX127x, T-LoRa V2.1 | 20 | 2 bis 17 und 20 |
| ESP32 LoRa-APRS mit RA-01 | 10 | 2 bis 17 und 20 |
| ESP32 LoRa-APRS mit E22 | 10 | 1 bis 22 |
| Heltec V2 | 15 | 2 bis 15 |
| T3-S3 V1.3, T-Connect Pro | 8 | 1 bis 22 |
| T-Beam 1W | 8 | 1 bis 22 einstellbar, wirksam höchstens 19; je nach Versorgung 18 oder 16, siehe [Akku und Stromsparen](../BENUTZERHANDBUCH.md#akku-und-stromsparen) |

20 dBm sind auf SX127x ein Hochleistungsmodus. Der Hersteller erlaubt dafür höchstens 1 % Sendezeit ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)). Für Relais mit viel Verkehr sind 17 dBm die sichere Wahl.

**Externe Endstufe:** Ein Schaltausgang dafür ist in der Firmware nicht dokumentiert. Die Leistung des Funkchips so weit senken, wie die Endstufe es verlangt. Mehr Sendeleistung ohne besseren Empfang hilft wenig: Du wirst weit gehört, hörst die anderen aber nicht und störst sie.

## Reichweite und Antenne

Hörst du niemanden oder hört dich niemand, liegt es meist an Antenne oder Standort. In dieser Reihenfolge prüfen:

1. **Empfängt der Knoten?** Siehe [Empfang prüfen](#empfang-prüfen), dazu `--mheard`.
2. **Sendet er?** `--sendpos` eingeben. Oder in der Weboberfläche eine Nachricht an Gruppe 9 senden: Ein ✓ heißt, ein anderer Knoten hat dich gehört.
3. **Ist jemand in Reichweite?** Auf der [MeshCom-Karte](https://meshmap.oevsv.at/) nachsehen.

Die Antenne gehört senkrecht, hoch und möglichst ins Freie, für das richtige Band, mit kurzem und dämpfungsarmem Kabel. Höhe und freie Sicht bringen mehr als Sendeleistung.

## Empfang verbessern

- `--setboostedgain on` erhöht die Empfindlichkeit des Empfängers und braucht etwas mehr Strom. Der Knoten startet danach neu; auf T-Deck und T-Deck Plus `--reboot` selbst eingeben. Den Befehl kennen nur Boards mit SX126x, und davon nicht Heltec V4, EoRa-S3-400TB, E22 mit ESP32-S3 und T5 E-Paper.
- **Heltec V4.3:** `--rxamp off` umgeht den Empfangsverstärker, falls ein starker Sender in der Nähe stört ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).
- **T-Beam, LoRa32 V2.1, Heltec V2, RA-01:** Vor [#1438](https://github.com/icssw-org/MeshCom-Firmware/pull/1438) schaltete sich der Empfänger ohne Verkehr nach gut 8 Sekunden ab. Diese Boards unbedingt aktualisieren.
- **EoRa-S3-400TB:** Der Knoten erkennt den Oszillator des Funkmoduls beim Start. `--radioosc` zeigt das Ergebnis ([#1462](https://github.com/icssw-org/MeshCom-Firmware/pull/1462)). Den Befehl gibt es erst nach Version 4.41a.12.24.

## Bandfilter

Ein Bandfilter lohnt sich nur bei einem starken Sender in der Nähe, etwa Mobilfunk oder Rundfunk. Zuerst den [Störpegel messen](#spektrum).

- Auch das eigene Sendesignal läuft durch den Filter. Die zulässige Leistung im Datenblatt prüfen: Viele kleine SAW-Filter vertragen höchstens 20 dBm, die meisten Boards senden ab Werk mit 22 dBm. Die Leistung einige dB unter den Grenzwert des Filters stellen, bei 20 dBm zum Beispiel `--txpower 17`.
- Hinter einem Leistungsverstärker ist ein kleines SAW-Filter ungeeignet. Das gilt auch für Boards mit eingebautem Verstärker wie den T-Beam 1W: Dort zählt die Ausgangsleistung, nicht der Wert von `--txpower`.
- Ein Vorverstärker hilft gegen Störungen nicht.

## Spektrum

„Scan now“ in der Weboberfläche oder `--spectrum` misst den Bereich um den eigenen Kanal, bei `EU8` 432 bis 434 MHz. Während der Messung empfängt der Knoten nicht. Ein schmales Signal erscheint rund 234 kHz breit, weil der Messfilter so breit ist ([#1388](https://github.com/icssw-org/MeshCom-Firmware/pull/1388), [#1399](https://github.com/icssw-org/MeshCom-Firmware/pull/1399)). Die Messung gibt es nur auf ESP32-Boards mit SX126x, aber nicht auf Heltec V4, EoRa-S3-400TB, E22 mit ESP32-S3, T-Deck Pro und T5 E-Paper. Nicht unterstützte Boards antworten auf `--spectrum` mit `SCAN ERR`. Achtung: Schon das Öffnen der Seite „Spectrum“ startet bis zu 10 Messungen hintereinander. Ein Klick auf „Stop“ beendet die Reihe.

**Was ist ein guter Wert?** Je tiefer der Störpegel, desto besser. Die Werte sind Erfahrungswerte, also eine Schätzung:

| Störpegel im Scan | Einordnung |
| --- | --- |
| um -115 dBm | sehr ruhig |
| -110 bis -105 dBm | normal in der Stadt |
| -100 dBm und höher | Ursache suchen: Schaltnetzteile, LED-Lampen, Rechner, starke Sender |

Boards mit Empfangsverstärker, etwa der T-Beam 1W, zeigen höhere Werte. Solche Boards nur mit sich selbst vergleichen, zum Beispiel an einem anderen Antennenplatz.

## Empfang prüfen

`--info` nennt in der Zeile `RXSIL` Phasen ohne jeden Empfang seit dem Start ([#1247](https://github.com/icssw-org/MeshCom-Firmware/pull/1247)). Lange Phasen trotz aktiver Nachbarn sprechen für ein Problem am Knoten. `--loradebug on` zeigt Einzelheiten, bremst aber den Knoten und sollte danach wieder aus sein.

## Kann ein Knoten nur empfangen?

Nein, eine solche Einstellung gibt es nicht. Auch mit `--mesh off` sendet der Knoten weiter: eigene Positionen, `HEY`, `HN`, Bestätigungen und als Gateway den Verkehr vom Server.

So sendet er möglichst wenig:

- `--mesh off`: nichts weiterleiten
- `--gateway nopos`: als Gateway keine Positionen vom Server senden
- `--gps off` und `--postime 86400`: eigene Position nur einmal am Tag
- `--track off`

Auch die kleinste Sendeleistung (1 oder 2 dBm) sendet noch. Den Knoten deshalb nie über T-Stück oder Splitter an die Antenne eines anderen Empfängers hängen, der Empfänger kann beschädigt werden.

---

← [Nachrichten, Zustellung und Store-Knoten](03-nachrichten-und-store-knoten.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Netzwerk, Gateway und Fernwartung](05-netzwerk-und-gateway.md) →
