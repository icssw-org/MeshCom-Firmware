# Firmware aktuell halten

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 31.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zu [Kapitel 2, Installation](../BENUTZERHANDBUCH.md#2-installation).

## Firmware läuft nach 365 Tagen ab

> ⚠️ 365 Tage nach dem Build-Datum sendet und empfängt ein Knoten nicht mehr. Ein Update setzt die Frist neu.

Ab 30 Tagen vorher weisen Display, Weboberfläche und `--info` darauf hin. So bleiben keine vergessenen Knoten mit alter Firmware unbeaufsichtigt auf Sendung ([#1440](https://github.com/icssw-org/MeshCom-Firmware/pull/1440)). Unbemannte Knoten deshalb einmal im Jahr einplanen.

## Welcher Weg passt?

| Weg | Boards | Wann |
| --- | --- | --- |
| Web-Flasher über USB | ESP32 | Erstinstallation, neuer Bootloader oder neues Safeboot nötig |
| Auto Update | ESP32 mit Internetzugang | normales Update aus der Ferne |
| OTA-Seite (Safeboot) | ESP32 | eigene Firmware-Datei, Netz ohne Internet |
| UF2-Datei über USB | RAK4631, T114, T-Echo, Faketec | alle Updates |

RAK4631, T114, T-Echo und Faketec lassen sich nur vor Ort aktualisieren, über USB oder per Bluetooth mit der App Nordic DFU. Über das Mesh geht es nicht.

## Update ohne Löschen

**Beim Update im Web-Flasher nicht löschen (Erase). Nur dann bleiben die Einstellungen erhalten.** Auto Update und OTA-Seite löschen nichts.

Löschen ist nur nötig, wenn vorher eine andere Firmware auf dem Board war, der Knoten noch eine sehr alte Speicheraufteilung ohne Safeboot hat oder die Einstellungen unbrauchbar geworden sind. Danach den Knoten neu einrichten.

## Zurück zur vorherigen Version

Das geht: die ältere Datei von der [Releases-Seite](https://github.com/icssw-org/MeshCom-Firmware/releases) mit dem Web-Flasher, der OTA-Seite oder als UF2-Datei einspielen. Das Auto Update bietet nur neuere Versionen an. Vorher die [Einstellungen sichern](02-konsole-uhr-einstellungen.md#einstellungen-sichern-und-übertragen), denn eine ältere Version übernimmt sie nicht immer.

## Knoten bleibt nach dem Flashen dunkel oder stumm

Meist hilft erneutes Flashen mit der richtigen Datei. Der Reihe nach:

1. **ESP32, einige Minuten warten.** Der Knoten steht vielleicht im Safeboot. Ist die Firmware intakt, startet er sie nach 3 Minuten ohne Upload wieder. Sonst über die [OTA-Seite](../BENUTZERHANDBUCH.md#update-über-das-netz-esp32) erneut hochladen.
2. **Nach dem Flashen über USB** einmal die Reset-Taste drücken, ohne die BOOT-Taste zu halten.
3. **Datei prüfen:** Stimmen Board und Funkchip? Beim T-Beam gibt es eigene Dateien für SX1278, SX1262 und SX1268, beim E290 für [zwei Displays](../BENUTZERHANDBUCH.md#unterstützte-hardware). Danach mit dem Web-Flasher über USB neu flashen, ohne Erase.
4. **T-Beam 1W,** der nach einem Update nur noch den Access Point des Updaters zeigt (er heißt wie das Rufzeichen, ohne Rufzeichen `MeshCom-OTA`): einmal mit dem Web-Flasher flashen, siehe `bootloader_dio` unter [Fehlermeldungen](#fehlermeldungen).
5. **RAK4631:** die Taste am Modul doppelt drücken und die UF2-Datei [neu kopieren](../BENUTZERHANDBUCH.md#rak4631-t114-t-echo-faketec-uf2-datei).

Hilft das nicht, das Protokoll der USB-Konsole (115200 Baud) als Textdatei speichern und den [Fehler melden](../BENUTZERHANDBUCH.md#8-fehlersuche).

## Auto Update (ESP32)

Der Knoten fragt etwa einmal am Tag das neueste Release auf GitHub ab und meldet es. Installiert wird erst auf Befehl ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)). Auf der Info-Seite führt ein Knopf durch Prüfen, Herunterladen und Neustart; die Konsolenbefehle stehen im [Benutzerhandbuch](../BENUTZERHANDBUCH.md#update-aus-dem-release-kanal-esp32).

- Das Image wird vor dem Einspielen mit SHA-256 und CRC geprüft.
- `--autoupdate auto` ist gesperrt. Die Befehle `--autoupdate delay`, `day` und `time` speichern einen Plan, der im Modus `notify` nichts auslöst.
- Während des Updates pausiert Bluetooth auf vielen Boards. Die App verbindet sich danach neu ([#1403](https://github.com/icssw-org/MeshCom-Firmware/pull/1403)).

### Fehlermeldungen

| Meldung | Ursache | Abhilfe |
| --- | --- | --- |
| `No connection to GitHub [tls -9984]` | GitHub hat am 26.12.2026 den Zertifikatsaussteller gewechselt; Firmware vor [#1460](https://github.com/icssw-org/MeshCom-Firmware/pull/1460) kennt ihn nicht | einmal Web-Flasher oder OTA-Seite; ein Neustart hilft nicht |
| `Not enough free memory` | zu wenig interner Speicher, vor allem T-Deck mit Ton und ESP32 ohne PSRAM | Firmware mit [#1403](https://github.com/icssw-org/MeshCom-Firmware/pull/1403) einspielen |
| `safeboot_too_old` | Safeboot im Flash ist zu alt | Web-Flasher |
| `bootloader_dio` | ESP32-S3 mit altem Bootloader | Web-Flasher |

Von der ersten Meldung sind vor allem Boards ohne PSRAM betroffen, zum Beispiel Heltec V3 und T-Beam. Das Release `v4.41a.12.24` enthält die Korrektur noch nicht.

## OTA-Seite im Safeboot (ESP32)

Safeboot ist eine kleine Firmware, die nur Updates annimmt.

- Dateien für einen falschen Chip werden abgelehnt, der Knoten bleibt dann im Safeboot ([#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349)). Ein falsches Board mit gleichem Chip erkennt diese Prüfung nicht. Den Dateinamen daher selbst kontrollieren.
- Neben `.bin` nimmt Safeboot auch die komprimierten Dateien `.autoupdate` aus dem Release an ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
- E-Paper-Boards erreichen den Updater erst wieder ab [#1405](https://github.com/icssw-org/MeshCom-Firmware/pull/1405). Davor startete der Knoten zurück in die normale Firmware; dann hilft nur der Web-Flasher.
- Diese Funktionen stecken im Safeboot selbst. Ein Update über das Netz erneuert nur die Firmware, nicht das Safeboot. Ein neues Safeboot kommt nur mit dem Web-Flasher oder `esptool` auf den Knoten.

`--id` nennt Board und Build-Namen und damit die passende Datei.

## Bootloader und Partitionstabelle je Board

T-Deck, T-Deck Plus, T-Deck Pro, T-Connect Pro und T-ETH-Elite haben seit [#1442](https://github.com/icssw-org/MeshCom-Firmware/pull/1442) einen eigenen Bootloader und eine eigene Partitionstabelle: `bootloader-s3-16.bin` und `partitions-16MB.bin`. Wer mit `esptool` vollständig flasht, nimmt diese statt der allgemeinen Dateien. Die Adressen bleiben gleich (Bootloader `0x0000`, Partitionstabelle `0x8000`). LilyGo T3 S3 V1.3 und EoRa-S3-400TB brauchen `bootloader-s3-4.bin` mit der allgemeinen `partitions.bin`. Alle anderen ESP32-S3-Boards nehmen `bootloader-s3.bin` und `partitions.bin`, auch wenn ihr Flash größer ist. Der erste Start eines T-Deck nach dem Web-Flasher dauert merklich länger.

## Was nach einem Update neu zu setzen ist

Einstellungen bleiben bei allen hier genannten Versionen erhalten. Ausnahmen, je nach vorheriger Version:

| Betrifft | Nach dem Update | Grund |
| --- | --- | --- |
| T-Beam mit SX127x, T-LoRa V2.1, auf denen der erste Build von `v4.41a.12.24` vom 25.12.2026 lief (das Release wurde am selben Tag unter gleicher Nummer neu gebaut) | bei Bedarf `--txpower 20` (siehe [Sendeleistung](04-funk-und-mesh.md)) | dieser Build begrenzte auf 17 dBm und speicherte den Wert; der aktuelle Build erlaubt wieder 20 dBm ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)) |
| INA226 bewusst abgeschaltet | `--ina226 off` einmal neu setzen | wird erst jetzt dauerhaft gespeichert ([#1460](https://github.com/icssw-org/MeshCom-Firmware/pull/1460)) |
| INA226-Werte in der Position | `--ina226 tx on` | Standard ist jetzt aus ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)) |
| Station ohne GPS auf Meereshöhe | `--setalt 0` | eine gespeicherte 0 gilt als „nicht gesetzt“ ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)) |
| Heltec V3 und RAK4631 mit `--lowpower on` | WLAN, GPS und Display bei Bedarf einzeln abschalten | `--lowpower` schaltet sie nicht mehr mit ab ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)) |
| DHT11, DHT22, LPS22 mit Offset | `--tempoff in` prüfen | der gespeicherte Offset wirkt jetzt ([#1419](https://github.com/icssw-org/MeshCom-Firmware/pull/1419)) |

Vor größeren Updates die [Einstellungen sichern](02-konsole-uhr-einstellungen.md#einstellungen-sichern-und-übertragen).

---

[Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Konsole, Uhrzeit und Einstellungen](02-konsole-uhr-einstellungen.md) →
