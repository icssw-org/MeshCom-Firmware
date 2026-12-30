# Geräte, Anzeige und Stromsparen

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 30.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zu den Abschnitten [Taste am Gerät](../BENUTZERHANDBUCH.md#taste-am-gerät), [Akku und Stromsparen](../BENUTZERHANDBUCH.md#akku-und-stromsparen) und [Signalton](../BENUTZERHANDBUCH.md#signalton).

## Stromsparen

Seit [#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453) hat jeder Verbraucher einen eigenen Schalter, der auch nach einem Neustart gilt.

| Befehl | Wirkung |
| --- | --- |
| `--wifi off` | WLAN aus, damit auch Weboberfläche und Gateway |
| `--ble off` | Bluetooth aus, läuft nach jedem Neustart noch 5 Minuten |
| `--gps off` | GPS aus |
| `--display off` | Display aus, nicht nur dunkel |
| `--msgwake off` | Nachrichten wecken das Display nicht |
| `--lowpower on` | Prozessor mit 80 MHz (ESP32, nicht T-Deck) |

- Bliebe kein Zugang übrig, verlangt der Knoten eine Bestätigung, zum Beispiel `--ble off confirm`.
- Heltec V3, Wireless Stick V3, Wireless Paper, T-Beam, T-LoRa V2.1 und E22-S3 schlafen mit `--lowpower on` zusätzlich zwischen den Paketen. Dafür müssen WLAN und GPS aus sein, auf älteren ESP32 auch Bluetooth.
- RAK4631, T114, T-Echo und FakeTec schlafen von sich aus; `--lowpower` hat dort keine Funktion.

Relais am Akku, zum Beispiel mit Heltec V3:

```
--gps off
--display off
--msgwake off
--wifi off
--lowpower on
```

## Akku

- `--maxv` ist die Spannung bei 100 %. Beim T-Beam 1W mit zwei Zellen sind das 8,1 V. Zeigt er dauerhaft „USB“ statt Akku, `--maxv 8.1` setzen ([#1152](https://github.com/icssw-org/MeshCom-Firmware/pull/1152)).
- T-Beam-Boards zeigen, ob der Akku lädt, voll ist oder entladen wird. Der T-Beam v1.1 misst auch den Strom ([#1250](https://github.com/icssw-org/MeshCom-Firmware/pull/1250)).
- Ohne erkannten Akku sendet der Knoten keinen Ladestand ([#1115](https://github.com/icssw-org/MeshCom-Firmware/pull/1115)).
- **T-Beam 1W:** `--lowbattsleep on` schickt den Knoten in den Tiefschlaf, wenn der Akku 60 Sekunden unter 6,9 V liegt. Alle 10 Minuten prüft er und startet ab 7,2 V wieder.

## Tiefschlaf

`--deepsleep` oder ein langer Tastendruck schaltet Funk, Display und Bluetooth aus. Die Taste weckt den Knoten. Der T-Beam geht nach 3 Sekunden Druck in den Tiefschlaf ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).

## Heltec T114

| Klick | Seite |
| --- | --- |
| 1. | ungelesene Direktnachrichten, falls vorhanden |
| danach | Nachrichten, Status, GPS mit Himmelsansicht, zuletzt gehörte Positionen, Wetter |

- Die letzten 6 Direktnachrichten bleiben erhalten. `DM2` in der Statuszeile heißt: zwei ungelesen ([#1352](https://github.com/icssw-org/MeshCom-Firmware/pull/1352)).
- Die Liste der letzten 8 Positionen zeigt Entfernung und Messwerte, sofern gesendet ([#1322](https://github.com/icssw-org/MeshCom-Firmware/pull/1322)).
- `--theme dark` schaltet auf dunkel ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).
- Mit `--display off` dimmt das Licht nach 15 Sekunden und geht nach 30 Sekunden aus ([#1352](https://github.com/icssw-org/MeshCom-Firmware/pull/1352)).
- Der ausgeschaltete Bildschirm schläft seit [#1392](https://github.com/icssw-org/MeshCom-Firmware/pull/1392) wirklich. In einem Vergleich hatte ein Akku nach sieben Messungen im Abstand von zwei Stunden noch 76 % statt 46 %.
- Einen Piezo-Summer nachrüsten: [t114-beeper.md](../t114-beeper.md).

## T-Deck und T-Deck Plus

| Tasten | Funktion |
| --- | --- |
| SYM+K | Tastensperre |
| SYM+B | Helligkeit |
| SYM+M | Ton ein oder aus |
| SYM+L | Dauerlicht ein oder aus |
| SYM+I, SYM+O | Karte vergrößern, verkleinern |

- **Antworten:** Der Pfeil ↵ neben einer Nachricht setzt den Absender als Ziel ein ([#1214](https://github.com/icssw-org/MeshCom-Firmware/pull/1214)).
- **Darstellung:** `--theme auto|dark|light`, `--chatfont s|m|l` und die Helligkeit stehen auch im Setup-Reiter ([#1277](https://github.com/icssw-org/MeshCom-Firmware/pull/1277)). `--bl auto on` wechselt nach dem Sonnenstand.
- **Symbole für WLAN und Bluetooth:** weiß = verbunden, gelb = eingeschaltet ohne Verbindung, grau = aus ([#1277](https://github.com/icssw-org/MeshCom-Firmware/pull/1277)).
- **Zustellung:** Die Nachrichtenblase zeigt dieselben Zeichen wie die [Weboberfläche](../BENUTZERHANDBUCH.md#zustellstatus-in-der-weboberfläche) ([#1208](https://github.com/icssw-org/MeshCom-Firmware/pull/1208)).

### Offline-Karten von der SD-Karte

Die Karten bestehen aus Kacheln im OpenStreetMap-Schema (PNG, 256 × 256, Zoom 0 bis 13). Jeder Ordner unter `/maps/` ist eine wählbare Karte, höchstens fünf ([#1087](https://github.com/icssw-org/MeshCom-Firmware/pull/1087)):

```
/maps/Europe/8/133/86.png
```

Getestet wurde mit `atlas.zip` aus dem Projekt [meshtastic/device-ui](https://github.com/meshtastic/device-ui). Dessen Ordner `/map/atlas/` in `/maps/<Name>/` umbenennen. Die Karte öffnet sich um die eigene Position ([#1440](https://github.com/icssw-org/MeshCom-Firmware/pull/1440)).

## E-Paper-Boards

- `--rotate 0|90|180|270` dreht die Anzeige, je nach Build auch auf OLED-Boards ([#1034](https://github.com/icssw-org/MeshCom-Firmware/pull/1034), [#1462](https://github.com/icssw-org/MeshCom-Firmware/pull/1462)).
- Der **E290** blättert durch bis zu 9 Nachrichten ([#1240](https://github.com/icssw-org/MeshCom-Firmware/pull/1240)) und zeigt mit der BOOT-Taste die Wetterseite ([#1386](https://github.com/icssw-org/MeshCom-Firmware/pull/1386)).
- Den passenden E290-Build nennt die Tabelle [Unterstützte Hardware](../BENUTZERHANDBUCH.md#unterstützte-hardware). Schatten auf dem Bild deuten auf den falschen Build hin.

## OLED-Boards

Nach dem Senden zeigt das Display Empfänger, Text und Zustand der eigenen Nachricht: `sent`, `held`, `heard`, `ACK` oder `failed`. Der RAK4631 hat diese Anzeige nicht ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)).

## Signalton und Alarm

| Befehl | Wirkung |
| --- | --- |
| `--beep dm on/off` | Ton bei Direktnachrichten |
| `--beep group on/off` | Ton bei Gruppennachrichten |
| `--beep melody dm 0..3` | Melodie, ebenso für `group` und `alarm` |
| `--beep test 0..3` | Melodie probehören |
| `--beep alarm on` | Alarm wiederholen, bei Direktnachricht oder Notfallgruppe |
| `--beep emgrp <Gruppe>` | Notfallgruppe |
| `--beep time 10..3600` | Dauer des Alarms in Sekunden |

Auf ESP32-Boards zuerst `--beep pin <GPIO>` setzen ([#1386](https://github.com/icssw-org/MeshCom-Firmware/pull/1386), [#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)).

## LEDs

- `--board led on` blinkt alle 2 Sekunden, `steady` leuchtet dauerhaft, `off` schaltet ab ([#1281](https://github.com/icssw-org/MeshCom-Firmware/pull/1281)).
- `--charge led off` schaltet die Lade-LED dauerhaft aus, `on` folgt dem Laden ([#1196](https://github.com/icssw-org/MeshCom-Firmware/pull/1196)).

## Hinweise zu einzelnen Boards

Diese Funktionen wurden laut PR nicht auf Hardware geprüft. Rückmeldungen bitte als [Issue](https://github.com/icssw-org/MeshCom-Firmware/issues):

- Heltec V4: GPS-Anschluss ([#1277](https://github.com/icssw-org/MeshCom-Firmware/pull/1277))
- Heltec V4.3: Umschaltung der Verstärker ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453))
- T-Deck Pro: Tastatur, Touch und Himmelsansicht ([#1277](https://github.com/icssw-org/MeshCom-Firmware/pull/1277))
- T-ETH-Elite: Ethernet-Korrektur ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453))
- EoRa-S3-400TB: läuft; längere Pakete kamen an einem Testboard beschädigt an ([#1462](https://github.com/icssw-org/MeshCom-Firmware/pull/1462))

---

← [Sensoren, Telemetrie und Wetter](07-sensoren-telemetrie-wetter.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md)
