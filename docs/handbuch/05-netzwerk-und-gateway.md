# Netzwerk, Gateway und Fernwartung

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 30.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zu [Kapitel 5, Netzwerk, Gateway und HAMNET](../BENUTZERHANDBUCH.md#5-netzwerk-gateway-und-hamnet).

## Wann gilt ein Gateway als verbunden?

Nur wenn in den letzten 65 Sekunden eine Antwort vom Server kam. Eine IP-Adresse allein genügt nicht ([#1329](https://github.com/icssw-org/MeshCom-Firmware/pull/1329)). `--info` und die Info-Seite zeigen in der Zeile `Server:` den Weg (Internet oder HAMNET) und ob der Server antwortet.

Fällt der Server aus, geschieht Folgendes:

| Nach | Reaktion |
| --- | --- |
| 65 s | Das Gateway meldet sich bei den Nachbarn ab und arbeitet als normaler Knoten weiter ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)). |
| 3 Minuten | Es öffnet die Verbindung mit einem anderen lokalen Port neu, danach in wachsendem Abstand bis 30 Minuten ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)). |
| bis 20 Minuten | Textnachrichten werden gehalten und nach der Rückkehr einmal nachgesendet ([#1328](https://github.com/icssw-org/MeshCom-Firmware/pull/1328)). |

Der Portwechsel hilft gegen Router, die nach einer Störung eine tote NAT-Zuordnung behalten. Ausgehendes UDP zum Server-Port 1990 muss dafür von beliebigen lokalen Ports erlaubt sein. Positionen und Messwerte werden nicht gehalten.

## Netzmodus

| Befehl | Weg zum Server |
| --- | --- |
| `--setnet auto` | HAMNET bei eigener Adresse 44.x.x.x, sonst Internet |
| `--setnet hamnet` | immer HAMNET |
| `--setnet inet` | immer Internet |

`--sethamnet` und `--setinet` funktionieren noch, gelten aber als veraltet ([#1213](https://github.com/icssw-org/MeshCom-Firmware/pull/1213)). Bei fester IP-Adresse auf dem RAK4631 wirkt `--setowndns` seit [#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316).

## WLAN

- **Offenes WLAN:** `--setpwd none`.
- **Überwachung:** Der Knoten prüft alle 30 Sekunden, ob der Router antwortet. Bleibt das aus, verbindet er neu, startet später das Netz und zuletzt sich selbst neu ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
- **Name im Router:** Der Knoten meldet sich mit seinem Rufzeichen ([#1157](https://github.com/icssw-org/MeshCom-Firmware/pull/1157)).
- **MTU:** Standard 1280. `--mtu` nur ändern, wenn Seiten im Tunnel oder HAMNET hängen bleiben ([#1207](https://github.com/icssw-org/MeshCom-Firmware/pull/1207)).
- **WLAN-Sendeleistung:** `--wifitxpower 2-20`, Standard 15 dBm ([#1355](https://github.com/icssw-org/MeshCom-Firmware/pull/1355)).

## Weboberfläche

- **Anmeldung:** Das Passwort geht nicht im Klartext über das Netz. Fünf Fehlversuche in einer Minute sperren die Anmeldung für 60 Sekunden; nach 4 Stunden ohne Zugriff endet die Sitzung ([#1245](https://github.com/icssw-org/MeshCom-Firmware/pull/1245)).
- **Ohne `--webpwd`** kann jeder im LAN Einstellungen ändern. Auch eine fremde Webseite kann das über den Browser eines Benutzers im LAN tun ([#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349)). Deshalb immer ein Passwort setzen.
- **Pins-Seite:** zeigt die Belegung aller Pins und weist Sensoren zu ([#1281](https://github.com/icssw-org/MeshCom-Firmware/pull/1281)).
- **Darstellung:** heller und dunkler Modus auf allen Seiten ([#1281](https://github.com/icssw-org/MeshCom-Firmware/pull/1281)).

## Netzkonsole

Die Konsole auf TCP 2323 verlangt mit gesetztem `--passwd` eine verschlüsselte Anmeldung. Ein einfaches Telnet genügt dann nicht. Das Programm dafür liegt im Repository:

```
python3 tools/hmac_connect.py <IP-Adresse> --ask
```

Nur die Anmeldung ist geschützt, der weitere Verkehr läuft im Klartext. Eine neue Anmeldung übernimmt eine hängende alte Sitzung ([#1235](https://github.com/icssw-org/MeshCom-Firmware/pull/1235)).

## AppLink: App über das LAN

```
--passwd <Kennwort>
--applink on
```

Ohne `--passwd` bleibt AppLink gestoppt; `--applink` meldet dann `no password` ([#1404](https://github.com/icssw-org/MeshCom-Firmware/pull/1404)). ESP32-Knoten erscheinen in der LAN-Suche der App von selbst. Bei Anmeldeproblemen zeigt `--applinkdebug on` den Grund auf der USB-Konsole.

## Externes UDP

Programme im LAN tauschen über Port 1799 JSON-Nachrichten mit dem Knoten aus. Beispiele:

- Messwerte einspeisen: [ext_udp_telemetry_guide.md](../ext_udp_telemetry_guide.md). Hat der Knoten eigene Sensoren, ignoriert er fremde Werte ([#1063](https://github.com/icssw-org/MeshCom-Firmware/pull/1063)).
- Nachrichten senden. Sie erscheinen seit [#1244](https://github.com/icssw-org/MeshCom-Firmware/pull/1244) auch im Web-Chat des Knotens.
- Zustellstatus abfragen: [ack-status-extudp.html](../ack-status-extudp.html).

Das Ziel darf auf ESP32 ein Name sein. Rundsendeadressen werden abgelehnt ([#1207](https://github.com/icssw-org/MeshCom-Firmware/pull/1207), [#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349)).

## KISS

KISS über TCP 8001 bindet APRS- und Packet-Programme an ([#1151](https://github.com/icssw-org/MeshCom-Firmware/pull/1151)).

- `--kiss tx on` erlaubt dem Programm zu senden. Der Knoten drosselt es, damit es das Netz nicht belegt ([#1386](https://github.com/icssw-org/MeshCom-Firmware/pull/1386)).
- `--kiss auth on` braucht ein gesetztes `--passwd`.
- Einzelheiten: [kiss_tcp_protocol.md](../kiss_tcp_protocol.md).

## Fernwartung über Funk

Voraussetzung am Zielknoten:

```
--passwd <Kennwort>
--remotemgmt on
--rmstrictsecurity on
```

Danach die Seite „Remote“ des eigenen Knotens öffnen, Rufzeichen und Kennwort des Ziels eingeben und Befehl wählen. Bis zu drei Knoten lassen sich merken ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).

| Gruppe | Möglich |
| --- | --- |
| Aktionen | Neustart, Status, Position oder Track senden |
| Schalten | GPS, Track, Display, LED, Gateway, Mesh, Relaisausgang und freie Pins |
| Einstellen | Sendeleistung, Name, APRS-Text, Position, Sperrliste, Update |
| Lesen | Funk, Sensoren, Warteschlange, Postfach, gehörte Stationen, Netz |

- Befehle sind signiert und gegen Wiederholung geschützt, ihr Inhalt ist aber für alle lesbar. Das passt zu den Regeln des Amateurfunks.
- `--rmstrictsecurity on` sperrt einen Absender nach drei Fehlversuchen.
- Wer das Gateway eines entfernten Knotens abschaltet, erreicht ihn danach nur noch über Funk.

---

← [Funk, Mesh und Nachbarschaft](04-funk-und-mesh.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Position, GPS und Track-Modus](06-position-gps-track.md) →
