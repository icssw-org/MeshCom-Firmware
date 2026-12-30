# Firmware aktuell halten

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 30.12.2026 · Firmware 4.41a (`dev`)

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
| UF2-Datei über USB | RAK4631, T114, T-Echo, FakeTec | alle Updates |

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

Von der ersten Meldung sind vor allem Boards ohne PSRAM betroffen, zum Beispiel der Heltec V3. Das Release `v4.41a.12.24` enthält die Korrektur noch nicht.

## OTA-Seite im Safeboot (ESP32)

Safeboot ist eine kleine Firmware, die nur Updates annimmt.

- Dateien für einen falschen Chip werden abgelehnt, der Knoten bleibt dann im Safeboot ([#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349)). Ein falsches Board mit gleichem Chip erkennt diese Prüfung nicht. Den Dateinamen daher selbst kontrollieren.
- Neben `.bin` nimmt Safeboot auch die komprimierten Dateien `.autoupdate` aus dem Release an ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
- E-Paper-Boards erreichen den Updater erst wieder ab [#1405](https://github.com/icssw-org/MeshCom-Firmware/pull/1405). Davor startete der Knoten zurück in die normale Firmware; dann hilft nur der Web-Flasher.

`--id` nennt Board und Build-Namen und damit die passende Datei.

## Boards mit 16 MB Flash

T-Deck, T-Deck Plus, T-Deck Pro, T-Connect Pro und T-ETH-Elite haben seit [#1442](https://github.com/icssw-org/MeshCom-Firmware/pull/1442) einen eigenen Bootloader und eine eigene Partitionstabelle: `bootloader-s3-16.bin` und `partitions-16MB.bin`. Wer mit `esptool` vollständig flasht, nimmt diese statt der allgemeinen Dateien. Der erste Start eines T-Deck nach dem Web-Flasher dauert merklich länger.

## Was nach einem Update neu zu setzen ist

Einstellungen bleiben bei allen hier genannten Versionen erhalten. Ausnahmen, je nach vorheriger Version:

| Betrifft | Nach dem Update | Grund |
| --- | --- | --- |
| T-Beam mit SX127x, T-LoRa V2.1, die mit `v4.41a.12.24` liefen | bei Bedarf `--txpower 20` | gespeichert blieben 17 dBm ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)) |
| INA226 bewusst abgeschaltet | `--ina226 off` einmal neu setzen | wird erst jetzt dauerhaft gespeichert ([#1460](https://github.com/icssw-org/MeshCom-Firmware/pull/1460)) |
| INA226-Werte in der Position | `--ina226 tx on` | Standard ist jetzt aus ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)) |
| Station ohne GPS auf Meereshöhe | `--setalt 0` | eine gespeicherte 0 gilt als „nicht gesetzt“ ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)) |
| Knoten mit `--lowpower on` | WLAN, GPS und Display bei Bedarf einzeln abschalten | `--lowpower` schaltet sie nicht mehr mit ab ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)) |
| DHT11, DHT22, LPS22 mit Offset | `--tempoff in` prüfen | der gespeicherte Offset wirkt jetzt ([#1419](https://github.com/icssw-org/MeshCom-Firmware/pull/1419)) |

Vor größeren Updates die Konfiguration in der Weboberfläche exportieren. Die Datei enthält Kennwörter im Klartext, also sicher aufbewahren.

---

[Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Konsole, Uhrzeit und Einstellungen](02-konsole-uhr-einstellungen.md) →
