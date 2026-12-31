# Nachrichten, Zustellung und Store-Knoten

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 31.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zu [Kapitel 4, Bedienung](../BENUTZERHANDBUCH.md#4-bedienung) und zum Abschnitt [Store-Knoten](../BENUTZERHANDBUCH.md#store-knoten).

## Weg einer Direktnachricht

1. Der Knoten sendet die Nachricht und wartet auf die Bestätigung des Empfängers.
2. Bleibt sie aus, wiederholt er bis zu dreimal im Abstand von 40 Sekunden. Insgesamt sind das vier Aussendungen in gut zwei Minuten ([#1186](https://github.com/icssw-org/MeshCom-Firmware/pull/1186)).
3. Der Empfänger zeigt die Nachricht nur einmal, bestätigt aber jede Wiederholung.
4. Kommt keine Bestätigung, gilt die Nachricht als fehlgeschlagen (✗).

Seit [#1168](https://github.com/icssw-org/MeshCom-Firmware/pull/1168) trägt jede Wiederholung eine neue Kennung. Relais leiten sie deshalb erneut weiter. Knoten mit sehr alter Firmware zeigen den Text dadurch unter Umständen mehrfach.

Nachrichten an alle und an Gruppen haben keine Bestätigung vom Empfänger.

Auf einem Gateway kann in der App eine Zeile wie `OE0XXX-1 :ack358` erscheinen. Das ist keine neue Nachricht, sondern die Empfangsbestätigung für deine Direktnachricht. Sie kam über den Server.

## Textlänge

- App-, Web- und T-Deck-Eingabe rechnen in Byte: 149 Byte, bei Direkt- und Gruppennachrichten abzüglich Ziel. Ein Umlaut belegt 2 Byte, ein Emoji meist 4 ([#1249](https://github.com/icssw-org/MeshCom-Firmware/pull/1249)).
- Mit hohem `--maxhop` lehnt der Knoten sehr lange Texte ab, weil jedes Relais den Rahmen verlängert. Früher wurden sie unterwegs abgeschnitten ([#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349)).
- Zeichen, die ein Display nicht darstellen kann, werden umgeschrieben, zum Beispiel `ł` zu `l` ([#1249](https://github.com/icssw-org/MeshCom-Firmware/pull/1249)). Der gesendete Text bleibt unverändert.

## Warteschlange beim Senden

Der Knoten sendet nur, wenn der Kanal frei ist. Bis dahin warten Nachrichten in einer Warteschlange. Die Weboberfläche zeigt sie als „TX queue“.

| Was wartet | Verfällt nach |
| --- | --- |
| eigene Texte und Nachrichten mit offener Bestätigung | nicht wegen Wartezeit |
| weitergeleitete Texte | 300 s |
| HEY-Baken | 180 s |
| Positionen | 120 s |
| weitergeleitete Bestätigungen | 90 s |

Wer zu schnell zu viel sendet, bekommt vom eigenen Knoten Betriebsabkürzungen zurück. Sie gehen nie über Funk ([#1115](https://github.com/icssw-org/MeshCom-Firmware/pull/1115), [#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)):

| Meldung | Bedeutung |
| --- | --- |
| `QRS` | langsamer senden |
| `QRT` | nicht mehr senden, Warteschlange voll |
| `QTA` | Nachricht wurde verworfen |
| `QRV` | wieder bereit |

## Store-Knoten im Detail

Ein Store-Knoten hält Direktnachrichten für Stationen, die gerade nicht erreichbar sind. Er liefert aus, sobald er das Ziel wieder direkt hört. Verfügbar auf ESP32-S3-Boards, RAK4631, T114, T-Echo und Faketec ([#1186](https://github.com/icssw-org/MeshCom-Firmware/pull/1186)).

| Einstellung | Wirkung | Standard |
| --- | --- | --- |
| `--store off` | aus | ja |
| `--store own` | Ziele mit demselben Rufzeichen wie der Knoten, jede SSID | |
| `--store list` | Rufzeichen aus `--storecall`, höchstens 16 | |
| `--store heard` | Ziele, die in den letzten 12 Stunden gehört wurden | |
| `--storetime 1-168` | Haltezeit in Stunden | 24 |
| `--storeslots 1-50` | Zahl der Plätze | 50 |
| `--storenotice on/off` | Hinweis `:sto` an den Absender | on |

So liefert er aus:

- neun Versuche in gut sieben Minuten, danach eine Stunde Pause
- höchstens 20 Aktionen pro Stunde und keine bei mehr als 25 % Kanalauslastung
- Schluss, sobald das Ziel bestätigt oder ein anderer Knoten dieselbe Nachricht ausliefert

> ℹ️ Das Postfach liegt nur im Arbeitsspeicher. Ein Neustart löscht alle gehaltenen Nachrichten. Es ist auch kein Archiv zum Nachlesen: Alte Nachrichten lassen sich daraus nicht abrufen.

Ein Gateway mit Postfach nimmt auch Direktnachrichten vom Server an ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)). Bei Firmware vor [#1257](https://github.com/icssw-org/MeshCom-Firmware/pull/1257) konnte ein Store-Knoten dieselbe Nachricht stundenlang wiederholen; solche Knoten bitte aktualisieren.

Für den eigenen Funkverkehr reicht meist `--store own`. `--store heard` eignet sich für gut gelegene Dauerknoten.

## Ping

```
--pingcall OE0XXX-1
--ping start
--ping stop
--pingcall none
```

Ziel ist immer ein Rufzeichen, keine Gruppe ([#1247](https://github.com/icssw-org/MeshCom-Firmware/pull/1247)). Abstand und Anzahl sind fest vorgegeben. Das Ergebnis steht 10 Sekunden auf dem Display ([#1280](https://github.com/icssw-org/MeshCom-Firmware/pull/1280)). Im Track-Modus sendet der Knoten keine Pings, antwortet aber auf fremde ([#1157](https://github.com/icssw-org/MeshCom-Firmware/pull/1157), [#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).

Solange ein Ping-Ziel eingetragen ist, sendet der Knoten weder `HEY` noch `HN`, auch nach einem Neustart. `--ping stop` beendet nur die Pings. Nach dem Test deshalb `--pingcall none` eingeben.

## Unerwünschtes ausblenden

- `--blockcall OE0XXX` verwirft alles von diesem Rufzeichen oder über dieses Rufzeichen, mit jeder SSID; `--blockcall OE0XXX-5` sperrt nur diese SSID. Die Eingabe ersetzt die ganze Liste: höchstens 16 Einträge, durch Beistrich getrennt. `none` leert die Liste, `--blockcall` allein zeigt sie ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
- `--nomsgall on` blendet Nachrichten an alle aus: am Display, in der App und in der Weboberfläche. Weitergeleitet werden sie trotzdem.
- `--nopmother on` gibt fremde Direktnachrichten nicht an externes UDP und KISS weiter ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).

---

← [Konsole, Uhrzeit und Einstellungen](02-konsole-uhr-einstellungen.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Funk, Mesh und Nachbarschaft](04-funk-und-mesh.md) →
