# MeshCom Firmware – Benutzerhandbuch

Stand: 31.12.2026 · Firmware 4.41a · [English version](USER_MANUAL.md)

MeshCom überträgt kurze Textnachrichten, Positionen und Messwerte über LoRa-Funkmodule im 70-cm-Amateurfunkband, ohne Mobilfunk und auf Wunsch ohne Internet. Dieses Handbuch gilt für die Firmware 4.41a (Entwicklungszweig `dev`, Stand 28.12.2026). Es richtet sich an Funkamateure, die einen Knoten einrichten und betreiben.

Einzelheiten zu jedem Thema stehen in den [Vertiefungen](handbuch/README.md).

## 1. Überblick

Jeder Knoten meldet sich mit einem Amateurfunkrufzeichen, empfängt Nachrichten und gibt fremde Nachrichten weiter. So entsteht ein Netz, das sich selbst aufbaut.

- **Knoten (Node):** ein LoRa-Modul mit MeshCom-Firmware. Bedient wird es per App, Weboberfläche, USB-Konsole oder am Gerät.
- **Gateway:** ein Knoten mit Verbindung zum MeshCom-Server über HAMNET oder Internet. Er verbindet Funkinseln, die einander nicht hören.
- **Server:** verteilt Nachrichten zwischen den Gateways.

### Voraussetzungen

- Amateurfunkbewilligung und eigenes Rufzeichen. Es gelten die Regeln des Amateurfunkdienstes: nicht kommerziell, experimentell.
- Ein unterstütztes Modul in der Ausführung für das 433-MHz-Band, mit passender Antenne
- USB-Datenkabel und ein Rechner mit Chrome, Edge oder Opera
- Optional ein Smartphone mit der MeshCom-App

> ⚠️ Zuerst die Antenne anschließen, dann einschalten. Senden ohne Antenne kann die Endstufe zerstören.

### Unterstützte Hardware

| Familie | Module | Firmware-Datei |
| --- | --- | --- |
| Heltec | WiFi LoRa 32 V2, V3, V4; Wireless Stick V3; Wireless Tracker | `.bin` |
| Heltec nRF52 | T114 | `.uf2`, `.zip` |
| Heltec E-Paper | Vision Master E290, E213; Wireless Paper | `.bin` |
| LilyGo T-Beam | T-Beam (SX1278, SX1262, SX1268), Supreme, 1W | `.bin` |
| LilyGo T-Deck | T-Deck, T-Deck Plus, T-Deck Pro | `.bin` |
| LilyGo weitere | LoRa32 V2.1, T3 S3 V1.3, T-Connect Pro, T-ETH-Elite | `.bin` |
| LilyGo nRF52 | T-Echo | `.uf2`, `.zip` |
| RAK WisBlock | RAK4631 | `.uf2`, `.zip` |
| Eigenbau | ESP32 oder ESP32-S3 mit Ebyte E22, Ebyte EoRa-S3-400TB, ESP32 LoRa-APRS, Faketec V4 | `.bin`; Faketec `.uf2`, `.zip` |

Beim **E290** entscheidet die Beschriftung am Flachbandkabel: `15-22243` braucht `vision-master-e290.bin`, `FPC-7519revb` braucht `vision-master-e290-otp.bin`. Die Dateien `E22_1262-DevKitC.bin` und `E22_1262_S3-DevKitC-1-N16R8.bin` sind für 868 MHz.

## 2. Installation

Der einfachste Weg ist der Web-Flasher im Browser. Kommandozeile und OTA-Update sind Alternativen.

> ⚠️ 365 Tage nach dem Build-Datum sendet und empfängt ein Knoten nicht mehr. Ein Update setzt die Frist neu.

### ESP32: Web-Flasher

1. Antenne anschließen und das Modul per USB-Datenkabel mit dem Rechner verbinden.
2. [esptool.oevsv.at](https://esptool.oevsv.at/) in Chrome, Edge oder Opera öffnen.
3. Das genaue Board wählen und den seriellen Port bestätigen.
4. Flashen und den Neustart abwarten.

### RAK4631, T114, T-Echo, Faketec: UF2-Datei

1. Die `.uf2`-Datei für das Board von den [GitHub-Releases](https://github.com/icssw-org/MeshCom-Firmware/releases) laden.
2. Den Bootloader starten: Läuft bereits MeshCom, genügt auf allen vier Boards der Befehl `--dfu`. Sonst beim RAK4631 die Taste am Modul doppelt drücken.
3. Die Datei auf das neu erscheinende USB-Laufwerk kopieren. Das Modul startet danach neu.

Bootloader-Update und Löschen des Flash beim RAK beschreibt die [RAK-WisBlock-Anleitung](https://icssw.org/en/rak-wisblock-anleitung/).

### ESP32: Kommandozeile

Benötigt wird `esptool` (`pip install esptool`). Für ein Update reicht die Firmware-Datei des Boards aus den GitHub-Releases an Adresse `0xC0000`, zum Beispiel `heltec_wifi_lora_32_V3.bin`. Das setzt voraus, dass der Knoten schon einmal mit dem Web-Flasher auf die heutige Speicheraufteilung mit Safeboot gebracht wurde. Die Einstellungen bleiben erhalten.

```
esptool.py -p <PORT> write_flash 0xC0000 heltec_wifi_lora_32_V3.bin
```

Für eine vollständige Installation werden alle fünf Dateien geschrieben:

| Datei | ESP32 | ESP32-S3 |
| --- | --- | --- |
| Bootloader | `0x1000`: `bootloader.bin` | `0x0000`: `bootloader-s3.bin` |
| Partitionstabelle | `0x8000`: `partitions.bin` | `0x8000`: `partitions.bin` |
| `otadata.bin` | `0xE000` | `0xE000` |
| Safeboot | `0x10000`: `safeboot.bin` | `0x10000`: `safeboot-s3.bin` |
| Firmware des Boards | `0xC0000` | `0xC0000` |

Ausnahmen beim ESP32-S3:

- T-Deck, T-Deck Plus, T-Deck Pro, T-Connect Pro, T-ETH-Elite: `bootloader-s3-16.bin` und `partitions-16MB.bin`
- T3 S3 V1.3, EoRa-S3-400TB: `bootloader-s3-4.bin`

### Update über das Netz (ESP32)

1. `--ota-update` eingeben oder in Weboberfläche oder App den OTA-Knopf drücken. Der Knoten startet in die Update-Firmware (Safeboot).
2. Die Update-Seite öffnen: `http://<RUFZEICHEN>.local` oder die IP-Adresse des Knotens. Ohne eingerichtetes WLAN, bei `--wifiap on` oder wenn das WLAN nach 25 Sekunden nicht erreichbar ist, öffnet der Knoten einen Access Point ohne Passwort. Er heißt wie das Rufzeichen, ohne gesetztes Rufzeichen `MeshCom-OTA`; die Seite liegt dann unter `http://192.168.4.1`. Benutzername und Passwort werden nicht abgefragt.
3. Die Firmware-Datei für das Board hochladen.

Ohne Upload startet der Knoten nach etwa 3 Minuten wieder mit der bisherigen Firmware; dann `--ota-update` erneut aufrufen. Bricht ein Upload mittendrin ab, bleibt er in der Update-Firmware und der Vorgang lässt sich wiederholen.

Die Update-Seite läuft nur über WLAN. T-ETH-Elite und T-Connect Pro sind währenddessen nicht über Ethernet erreichbar.

### Update aus dem Release-Kanal (ESP32)

Mit Internetzugang kann der Knoten die offiziellen Releases selbst abfragen. Er meldet neue Versionen, installiert sie aber nicht von allein.

| Befehl | Wirkung |
| --- | --- |
| `--update check` | nach einer neuen Version suchen |
| `--update install` | neue Version herunterladen |
| `--update status` | Fortschritt und Ergebnis zeigen |
| `--update apply` | heruntergeladene Version einspielen |

Meldet der Knoten `safeboot_too_old` oder `bootloader_dio`, muss er einmal per Web-Flasher neu bespielt werden.

Meldet er `No connection to GitHub [tls -9984]`, einmal von Hand aktualisieren, mit dem Web-Flasher oder über die OTA-Seite, siehe [Fehlermeldungen](handbuch/01-firmware-update.md#fehlermeldungen).

### Zurücksetzen (ESP32)

> ⚠️ Beide Befehle löschen Daten endgültig. Rufzeichen, WLAN und Position müssen danach neu eingegeben werden.

```
esptool.py --port <PORT> erase_region 0x009000 0x005000
esptool.py --port <PORT> erase_flash
```

Die erste Zeile löscht nur die Einstellungen, die zweite den gesamten Speicher samt Firmware.

**Mehr dazu:** [Firmware aktuell halten](handbuch/01-firmware-update.md)

## 3. Erste Inbetriebnahme

Rufzeichen und Land sind Pflicht. Ab Werk steht `XX0XXX-00` im Knoten.

### Verbindung zum Knoten

- **USB-Konsole:** ein Terminalprogramm wie PuTTY mit 115200 Baud auf dem COM-Port des Moduls. Befehle beginnen mit `--` und enden mit der Eingabetaste.
- **App:** Bluetooth einschalten, in der App nach Knoten suchen und koppeln. Ab Werk ist der Code `000000`. Die Apps gibt es auf der [App-Seite des ICSSW](https://icssw.org/en/meshcom-app).
- **Weboberfläche:** erst nach dem Einrichten des Netzes, siehe Kapitel 5.

### Grundeinstellung

1. Rufzeichen setzen, mit SSID höchstens 9 Zeichen. Das ICSSW empfiehlt `-12` für Gateways und `-1` aufwärts für Clients.

   ```
   --setcall OE0XXX-1
   ```
2. Land setzen. Der Code legt die Funkparameter fest; für Österreich und die meisten Länder Europas gilt `EU8`. Das alte `EU` wird automatisch als `EU8` gespeichert.

   ```
   --setctry EU8
   ```
3. Position eintragen, wenn der Knoten kein GPS hat (Grad dezimal, Höhe in Metern).

   ```
   --setlat 48.20800
   --setlon 16.37200
   --setalt 171
   ```

   Mit GPS-Empfänger stattdessen `--gps on`.
4. Zeitzone setzen, hier Mitteleuropa mit Sommerzeit.

   ```
   --settz CET-1CEST,M3.5.0,M10.5.0/3
   ```
5. Einen eigenen Bluetooth-Code vergeben, 100000 bis 999999.

   ```
   --btcode 123456
   ```
6. Kontrollieren mit `--info`, `--pos` und `--lora`.

Nach dem Setzen von Rufzeichen oder Land startet der Knoten nach etwa 15 Sekunden neu. Die nächsten Befehle erst danach eingeben. T-Deck und T-Deck Plus starten nicht von selbst neu; dort hilft `--reboot`.

### Funkparameter nach Land

Alle Knoten eines Netzes müssen dieselben Parameter verwenden. Die Coderate ist überall 4/6.

| Code | Frequenz (MHz) | Bandbreite (kHz) | SF |
| --- | --- | --- | --- |
| `EU8`, `EA`, `PL`, `US` | 433,175 | 250 | 11 |
| `ON` | 433,175 | 125 | 10 |
| `LA` | 433,925 | 125 | 10 |
| `UK`, `UK8` | 439,9125 | 125 | 10 |
| `435` | 435,750 | 250 | 11 |
| `VR2` | 435,775 | 250 | 11 |
| `436` | 436,250 | 250 | 11 |
| `442` | 442,000 | 250 | 11 |
| `868` | 869,525 | 250 | 11 |
| `915` | 906,875 | 250 | 11 |
| `MAN` | manuell | manuell | manuell |

Mit `MAN` gelten die Werte aus `--txfreq`, `--txbw`, `--txsf` und `--txcr`. Für zulässige Frequenz und Leistung ist der Betreiber verantwortlich.

### Funktionstest

1. `--sendpos` eingeben: Der Knoten sendet sofort seine Position.
2. `--mheard` eingeben: Die Liste zeigt gehörte Stationen der letzten 12 Stunden.
3. Ist ein Gateway in Reichweite, erscheint der Knoten auf der [MeshCom-Karte](https://meshmap.oevsv.at/).

**Mehr dazu:** [Konsole, Uhrzeit und Einstellungen](handbuch/02-konsole-uhr-einstellungen.md)

## 4. Bedienung

Nachrichten gehen an alle, an eine Gruppe oder direkt an ein Rufzeichen. Das Ziel entscheidet, wer sie sieht und ob der Empfang bestätigt wird.

### Nachrichten senden

In App und Weboberfläche kommt das Ziel in das Feld für die Direktnachricht (DM): leer für alle, sonst Gruppennummer oder Rufzeichen mit SSID. Auf der USB-Konsole beginnt jede Nachricht mit `::`, das Ziel steht in geschweiften Klammern.

| Ziel | Eingabe auf der Konsole |
| --- | --- |
| Alle | `::Hallo an alle` |
| Gruppe 232 | `::{232}Hallo OE` |
| Direktnachricht | `::{OE0XXX-1}Hallo` |

Das Textfeld der Weboberfläche nimmt 149 Byte auf, bei Direkt- und Gruppennachrichten etwas weniger. Ein Umlaut zählt 2 Byte, ein Emoji meist 4.

### Zustellstatus in der Weboberfläche

| Zeichen | Bedeutung |
| --- | --- |
| kein Zeichen | noch von keinem anderen Knoten gehört |
| ✓ | von einem anderen Knoten gehört |
| ☑ | bestätigt |
| ✗ | Direktnachricht nach allen Wiederholungen nicht bestätigt |
| ✉ | ein Store-Knoten bewahrt die Direktnachricht für das Ziel auf |

Eine Gruppe bestätigt den Empfang nicht. Bei Nachrichten an alle und an Gruppen heißt ☑ nur, dass ein Gateway die Nachricht übernommen hat, nicht, dass sie jemand gelesen hat. Bei Direktnachrichten kommt ☑ vom Empfänger.

### Gruppen

Bis zu sechs Gruppen lassen sich abonnieren, getrennt durch Strichpunkte:

```
--setgrc 232;2321;20;9
```

Ohne Eintrag zeigt der Knoten alle Gruppen. Nachrichten an alle und Direktnachrichten erscheinen unabhängig von der Gruppenliste; `--nomsgall on` blendet Nachrichten an alle aus. `--setgrc` ohne Wert löscht die Liste; `--info` zeigt sie an.

| Gruppe | Bereich |
| --- | --- |
| 9 | lokal, nur über Funk, nicht über den Server |
| 10 | deutschsprachig weltweit |
| 20 | Deutschland, Österreich, Schweiz |
| 232 | Österreich |
| 2321 bis 2329 | OE1 bis OE9 |
| 262 | Deutschland |
| 26200 bis 26299 | Regionalgruppen in Deutschland |

Die vollständige Liste steht auf der [Gruppenseite des ICSSW](https://icssw.org/en/grc-gruppen-call).

### Taste am Gerät

Ab Werk ist die Taste nur beim T-Beam (SX1278, SX1262, SX1268, Supreme) und beim Heltec V3 aktiv. Auf allen anderen Boards, auch beim T-Beam 1W, zuerst `--button on` eingeben.

| Betätigung | Die meisten Boards | T114 und T-Echo |
| --- | --- | --- |
| 1 × kurz | nächste Nachricht oder Statusseite | nächste Seite |
| 2 × kurz | Position senden | Display ein oder aus |
| 3 × kurz | Track-Modus ein oder aus | Track-Modus ein oder aus |
| Lang | je nach Board Display ein/aus oder Tiefschlaf | T114: Tiefschlaf; T-Echo: ausschalten |

Langer Druck bedeutet Tiefschlaf bei Heltec V3, V4, Wireless Tracker, Wireless Paper, E213 und LoRa32 V2.1. Beim E290 zeichnet er nur die Anzeige neu. Beim T-Beam schaltet er das Display, nach 3 Sekunden folgt der Tiefschlaf.

### Position und Track-Modus

- `--postime 1800` sendet die Position alle 1800 Sekunden. Erlaubt sind 300 bis 86400; `0` stellt den Standard von 30 Minuten ein. Das gilt nur bei ausgeschaltetem GPS (`--gps off`); mit GPS sendet der Knoten alle 30 Minuten. Auf RAK4631, T114, T-Echo und Faketec `--postime` erst nach `--gps off` oder `--track off` eingeben, oder den Knoten danach neu starten.
- `--posprec 1` rundet die eigene Position auf eine Bogenminute, `--posprec exact` sendet sie genau.
- `--track on` sendet Positionen abhängig von der Bewegung (SmartBeaconing) auf der LoRa-APRS-Frequenz. Zusätzlich geht höchstens alle 5 Minuten eine Position ins MeshCom-Netz. Ohne GPS-Empfang, mit Ländercode `868` und auf dem LoRa32 V2.1 sendet der Knoten nur im MeshCom-Netz.

> ⚠️ Im Track-Modus empfängt der Knoten MeshCom schlechter, Nachrichten können verloren gehen. Für feste Knoten und Gateways ausgeschaltet lassen.

**Mehr dazu:** [Nachrichten, Zustellung und Store-Knoten](handbuch/03-nachrichten-und-store-knoten.md) · [Funk, Mesh und Nachbarschaft](handbuch/04-funk-und-mesh.md) · [Position, GPS und Track-Modus](handbuch/06-position-gps-track.md)

## 5. Netzwerk, Gateway und HAMNET

Ein Netzanschluss ist nur für Weboberfläche, Gateway und Netzdienste nötig. Reiner Funkbetrieb braucht ihn nicht. ESP32-Boards nutzen WLAN, T-ETH-Elite und T-Connect Pro auch Ethernet (mit `--netmode eth` einschalten), der RAK4631 ein Ethernet-Modul (RAK13800).

### WLAN und Weboberfläche (ESP32)

```
--setssid MeinWLAN
--setpwd MeinPasswort
--webserver on
--webpwd WebPasswort
--reboot
```

Startet der Knoten zwischendurch von selbst neu, die restlichen Befehle danach eingeben. Die Seite öffnet sich im selben Netz unter `http://<IP-Adresse>`; die Adresse zeigt `--wifiset`.

Ohne WLAN in der Nähe öffnet `--wifiap on` einen eigenen Access Point mit dem Rufzeichen als Namen, die Seite liegt unter `http://192.168.4.1`. Der Access Point hat kein Passwort und schaltet den Gateway-Betrieb aus.

Die Weboberfläche enthält unter anderem Info, Nachrichten, Wetter, Position, gehörte Stationen (MHeard), Wege (Path), Nachbarn, Spektrum, Fernwartung und Setup.

### Gateway einrichten

1. WLAN oder Ethernet einrichten. T-ETH-Elite und T-Connect Pro nutzen ab Werk WLAN; `--netmode eth` schaltet auf Ethernet um, `--netmode wifi` zurück. Der Knoten startet jeweils neu.
2. Server wählen: `--gateway srv OE`. Bei eingeschaltetem Gateway startet der Knoten danach neu.
3. Netz wählen: `--setnet auto`. Bei einer eigenen Adresse 44.x.x.x nimmt der Knoten HAMNET, sonst Internet. Mit `hamnet` oder `inet` wird das Netz fest vorgegeben. Der Knoten startet danach neu (T-Deck und T-Deck Plus nicht); erst dann den nächsten Befehl eingeben.
4. Gateway einschalten: `--gateway on`, danach `--reboot`.
5. Im [MeshCom-Dashboard](https://meshcom.oevsv.at) prüfen, ob der Knoten erscheint.

| Code | Server | Internet | HAMNET |
| --- | --- | --- | --- |
| `OE` | Österreich und weltweit (Standard) | meshcom.oevsv.at | 44.143.8.143 |
| `DL` | Deutschland | meshcom.hamnet.network | über `HC` |
| `HC` | Hamcloud | über `DL` | 44.148.230.197 |
| `HB` | Schweiz | meshcom.emcomm.ch | 44.142.42.59 |
| `IT` | Italien | meshcom.dig-italia.it | keiner |
| `SP` | Polen | sp.meshcom.pl | keiner |
| `PA` | Niederlande | 44.137.42.40 | 44.137.42.40 |
| `TT` | Testserver | 89.185.97.35 | 44.143.8.141 |

**PA mit v4.41a.12.24:** Diese Version kennt für PA nur die HAMNET-Adresse. Im normalen Heimnetz zusätzlich `--setnet hamnet` setzen, sonst zeigt der Knoten die Serveradresse 0.0.0.0. Vor dem Wechsel auf einen anderen Server `--setnet auto` eingeben.

Der Knoten spricht mit dem Server über UDP-Port 1990. Mit `--gateway nopos` gibt das Gateway keine Positionen weiter, `--gateway pos` hebt das auf.

### Feste IP-Adresse

```
--setownip 192.168.1.50
--setownms 255.255.255.0
--setowngw 192.168.1.1
--setowndns 192.168.1.1
```

Das sind Beispielwerte für ein Heimnetz. Im HAMNET gelten die Adressen des zuständigen Koordinators.

### Weitere Netzdienste

| Dienst | Port | Einschalten | Zweck |
| --- | --- | --- | --- |
| Netzkonsole | TCP 2323 | `--netconsole on` | Konsole über das Netz (ESP32) |
| KISS | TCP 8001 | `--kiss on` | Anbindung von APRS-Programmen (ESP32) |
| AppLink | TCP 8002 | zuerst `--passwd <Passwort>`, dann `--applink on` | App über das LAN statt Bluetooth |
| Externes UDP | UDP 1799 | `--extudpip <IP>`, dann `--extudp on` | Nachrichten und Messwerte als JSON |

Nicht jedes Board enthält alle Dienste. Auf dem RAK4631 schließen sich AppLink und externes UDP aus. Ohne `--passwd` ist die Netzkonsole ohne Anmeldung offen, und AppLink lässt sich nicht einschalten.

Mit gesetztem `--passwd` klappt die Anmeldung an der Netzkonsole nicht mit einem einfachen Telnet-Programm, sondern mit `python3 tools/hmac_connect.py <IP-Adresse> --ask` aus dem Firmware-Repository.

### Passwörter und Fernwartung

Es gibt drei getrennte Zugangsdaten:

- `--btcode` schützt die Bluetooth-Verbindung.
- `--webpwd` schützt die Weboberfläche.
- `--passwd` (höchstens 14 Zeichen) schützt Netzkonsole, AppLink und Fernwartung, bei `--kiss auth on` auch KISS.

Mit gesetztem `--passwd` erlaubt `--remotemgmt on` die Fernwartung über Funk. Befehle gibt man auf der Seite „Remote“ des eigenen Knotens ein, zusammen mit dem Passwort des Zielknotens. Sie sind signiert, nicht verschlüsselt, und nur eine feste Auswahl ist zugelassen, zum Beispiel Neustart, Sendeleistung und Gateway ein oder aus. `--rmstrictsecurity on` (optional, Standard aus) sperrt Absender nach Fehlversuchen.

> ⚠️ Diese Dienste nur im eigenen Netz oder im HAMNET verwenden und nie ins Internet freigeben. Die Verbindungen sind nicht verschlüsselt.

**Mehr dazu:** [Netzwerk, Gateway und Fernwartung](handbuch/05-netzwerk-und-gateway.md)

## 6. Sensoren und Zusatzfunktionen

Sensoren werden einzeln eingeschaltet; ihre Werte gehen mit der Position oder als Telemetrie hinaus. Welche Sensoren ein Board unterstützt, zeigt dort `--help`.

### Sensoren

| Sensor | Messgrößen | Befehl |
| --- | --- | --- |
| BME280 | Temperatur, Feuchte, Druck | `--bme on` |
| BMP280 | Temperatur, Druck | `--bmp on` |
| BMP390 | Temperatur, Druck | `--390 on` |
| BME680 | Temperatur, Feuchte, Druck, Gas | `--680 on` |
| CCS811 | CO₂-Äquivalent | `--811 on` |
| AHT20, SHT21 | Temperatur, Feuchte | `--aht20 on`, `--sht21 on` |
| DS18B20, DHT11, DHT22 | Temperatur, DHT auch Feuchte | `--onewire on`, bei DHT zusätzlich `--dht 11` oder `--dht 22` |
| INA226 | Spannung, Strom | `--ina226 on` |
| LTR390 (nur ESP32, nicht E-Paper-Boards und T-Deck Pro) | UV-Index | `--uv on` |
| Windmesser (nur ESP32, nicht E-Paper-Boards und T-Deck Pro) | Windgeschwindigkeit | `--wind on` |

`--showI2C` listet angeschlossene I²C-Geräte, `--weather` zeigt die aktuellen Werte. Abweichungen korrigiert `--tempoff in 1.5` (innen) oder `--tempoff out 1.5` (außen).

### Wetterstation auf APRS-IS (ESP32)

Mit WLAN und Internet meldet der Knoten seine Wetterwerte direkt an APRS-IS. Die Wetterstation braucht ein eigenes Rufzeichen mit SSID, verschieden vom Knoten.

```
--aprswxcall OE0XXX-13
--aprsis pass 12345
--aprswxint 10
--aprswx on
```

### Store-Knoten

Ein Store-Knoten bewahrt Direktnachrichten für Stationen auf, die gerade nicht erreichbar sind. `--store own`, `list` oder `heard` bestimmt, für wen; `--storetime` legt 1 bis 168 Stunden fest, `--mbox` zeigt den Inhalt. `list` nutzt die Rufzeichen aus `--storecall`. Das Postfach gibt es nur auf Boards mit ESP32-S3 sowie auf RAK4631, T114, T-Echo und Faketec, nicht auf Boards mit klassischem ESP32 wie T-Beam (SX1278, SX1262, SX1268), LoRa32 V2.1 und Heltec V2.

### Akku und Stromsparen

- `--lowpower on` senkt den CPU-Takt auf 80 MHz (ESP32, nicht T-Deck und T-Deck Plus), auf älteren Boards nach einem Neustart. Heltec V3, Wireless Stick V3, Wireless Paper, E22 mit ESP32-S3, LoRa32 V2.1 und T-Beam (SX1278, SX1262, SX1268) schlafen zusätzlich zwischen den Paketen, wenn WLAN und GPS aus sind; LoRa32 und T-Beam nur, wenn auch Bluetooth aus ist.
- `--ble off` und `--wifi off` schalten Funkteile ab. Bluetooth läuft nach jedem Neustart noch 5 Minuten und bleibt so als Zugang erhalten. Bliebe danach kein anderer Zugang übrig, lehnt der Knoten ab; `--ble off confirm` oder `--wifi off confirm` schaltet trotzdem ab.
- `--display off` schaltet das Display ab. Eingehende Nachrichten wecken es, außer bei `--msgwake off`.
- `--maxv 4.12` setzt die Spannung, die als 100 % gilt.

Beim **T-Beam 1W** begrenzt die Firmware die Einstellung der Sendeleistung nach Versorgung: 19 dBm mit Akku ab 7,2 V, 18 dBm darunter, 16 dBm ohne Akku. Der Verstärker folgt erst danach; die Ausgangsleistung ist entsprechend höher (gemessen rund 32 dBm bei Einstellung 19).

### Signalton

Ein angeschlossener Summer meldet Nachrichten, Direktnachrichten mit dem Rufzeichen in Morse. Auf ESP32-Boards zuerst den Pin setzen: `--beep pin <GPIO>`, dann `--beep on`. T-Deck und T-Deck Plus haben eigene Töne; `--mute on` schaltet sie stumm.

**Mehr dazu:** [Sensoren, Telemetrie und Wetter](handbuch/07-sensoren-telemetrie-wetter.md) · [Geräte, Anzeige und Stromsparen](handbuch/08-geraete-und-stromsparen.md) · [Nachrichten, Zustellung und Store-Knoten](handbuch/03-nachrichten-und-store-knoten.md)

## 7. Befehlsreferenz

Diese Auswahl deckt den normalen Betrieb ab. Die vollständige Liste für das eigene Board gibt `--help` auf der Konsole aus.

### Anzeigen

| Befehl | Zeigt |
| --- | --- |
| `--info` | Knoten, Firmware, Grunddaten |
| `--pos` | Position und Zeit |
| `--lora` | Funkparameter |
| `--mheard` | gehörte Stationen, 12 Stunden |
| `--path` | Wege je Absender |
| `--neighbours` | Nachbarschaftsmatrix |
| `--weather` | Temperatur, Feuchte, Druck |
| `--nodeset`, `--wifiset`, `--seset`, `--aprsset` | Einstellungen von Knoten, Netz, Sensoren, APRS |

### Knoten

| Befehl | Wirkung |
| --- | --- |
| `--setcall <Rufzeichen>` | Rufzeichen mit SSID, startet neu |
| `--setname <Name>` | Name des Betreibers |
| `--setctry <Code>` | Land und Funkparameter, startet neu |
| `--setgrc <n;n;…>` | bis zu sechs Gruppen |
| `--settz <Regel>` | Zeitzone mit Sommerzeit |
| `--utcoff <Stunden>` | feste Abweichung zu UTC, löscht `--settz` |
| `--btcode <Code>` | Bluetooth-Code, `000000` schaltet den Schutz ab |
| `--reboot` | Neustart |
| `--deepsleep` | Tiefschlaf |
| `--cleanflash` | löscht alle Einstellungen, startet neu |

### Funk und Mesh

| Befehl | Wirkung |
| --- | --- |
| `--txpower <dBm>` | Sendeleistung, Bereich je nach Board |
| `--mesh on/off` | fremde Nachrichten weitergeben |
| `--maxhop 1-6` | Reichweite eigener Texte in Hops, Standard 4 |
| `--blockcall <Liste>` | Rufzeichen sperren, ersetzt die ganze Liste; `none` löscht sie |
| `--sendpos` | Position sofort senden |
| `--sendhey` | HEY-Bake sofort senden |
| `--spectrum` | Spektrum abtasten (nicht auf allen Boards, siehe [Spektrum](handbuch/04-funk-und-mesh.md#spektrum)) |

### APRS und Position

| Befehl | Wirkung |
| --- | --- |
| `--setlat`, `--setlon`, `--setalt` | feste Position und Höhe |
| `--gps on/off` | GPS-Empfänger |
| `--track on/off` | SmartBeaconing |
| `--postime <s>` | Sendeabstand der Position |
| `--symid <Zeichen>`, `--symcd <Zeichen>` | APRS-Symboltabelle und Symbol |
| `--aprscomment <Text>` | Kommentar, 25 Byte gehen auf Sendung |

### Netz

| Befehl | Wirkung |
| --- | --- |
| `--setssid`, `--setpwd` | WLAN-Zugang, `none` löscht |
| `--wifiap on/off` | eigener Access Point |
| `--webserver on/off` | Weboberfläche |
| `--webpwd <Passwort>` | Passwort der Weboberfläche |
| `--gateway on/off` | Gateway-Betrieb |
| `--gateway srv <Code>` | Gateway-Server |
| `--setnet auto/inet/hamnet` | Netz zum Server |
| `--passwd <Passwort>` | Knotenpasswort für Netzdienste und Fernwartung |

Einige Protokollwerte sind in Release-Versionen fest und lassen sich nicht ändern, etwa `--shortpath`, `--pingtime` und `--nbrrelay`. Der Knoten antwortet dann mit `[ERR];locked`.

## 8. Fehlersuche

Die meisten Probleme klären `--info`, `--lora` und `--mheard`.

| Problem | Prüfen |
| --- | --- |
| Keine Stationen in `--mheard` | Antenne, Ländercode mit `--lora`, richtige Firmware für Board und Band |
| Rufzeichen wird abgelehnt | höchstens 9 Zeichen samt SSID, Schreibweise wie `OE0XXX-1` |
| Nachricht wird nicht gesendet | auf der Konsole mit `::` beginnen; nicht an das eigene Rufzeichen |
| Befehl auf der Konsole ohne Wirkung | mit `--` beginnen und mit Eingabetaste enden; während des Sendens verworfene Befehle wiederholen |
| Gruppe bleibt leer | Gruppenliste in `--setgrc`; Gruppe 9 läuft nur über Funk |
| Weboberfläche nicht erreichbar | `--webserver on`, WLAN-Daten, Neustart, IP-Adresse mit `--wifiset` |
| App koppelt nicht | Bluetooth-Code; `--ble on`; es kann nur eine App verbunden sein |
| Gateway erscheint nicht im Dashboard | `--gateway on`, Server und `--setnet`, UDP-Port 1990 in der Firewall |
| Uhrzeit falsch | `--settz` setzen; Zeit kommt über GPS, Netz oder Funk |
| Update wird verweigert | Akku laden; bei `safeboot_too_old` oder `bootloader_dio` Web-Flasher verwenden |
| `No connection to GitHub` mit `tls -9984` | Version v4.41a.12.24 und älter kennt das neue Zertifikat von GitHub nicht, vor allem auf Boards ohne PSRAM wie dem Heltec V3. Einmal per Web-Flasher oder `--ota-update` auf eine neuere Version als v4.41a.12.24 aktualisieren; ein Neustart hilft nicht |

Fehler bitte als [Issue auf GitHub](https://github.com/icssw-org/MeshCom-Firmware/issues) melden, mit Board, Firmware-Version und der Ausgabe von `--info`. Passwörter und den Bluetooth-Code (Zeile `BTCODE`) vorher entfernen.

## Quellen

- [MeshCom-Firmware auf GitHub](https://github.com/icssw-org/MeshCom-Firmware): README, Dokumente in `docs/` und Quellcode, Commit `e5052ef` vom 28.12.2026
- [ICSSW: MeshCom-4.0-Anleitungen](https://icssw.org/en/meshcom-4-0-anleitungen/)
- [ICSSW: Gruppen](https://icssw.org/en/grc-gruppen-call)
- [ICSSW: Fernverwaltung](https://icssw.org/en/remote-fernverwaltung/)
- [Anleitung zur MeshCom-App (PDF)](https://icssw.org/wp-content/uploads/2025/03/MeshCom-App-Manual-German.pdf)

Die Angaben zu Befehlen stammen aus dem Quellcode und wurden nicht an einem Knoten erprobt.
