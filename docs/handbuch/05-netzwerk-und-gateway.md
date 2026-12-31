# Netzwerk, Gateway und Fernwartung

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 31.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zu [Kapitel 5, Netzwerk, Gateway und HAMNET](../BENUTZERHANDBUCH.md#5-netzwerk-gateway-und-hamnet).

## Wann gilt ein Gateway als verbunden?

Was anderswo iGate heißt, ist in MeshCom das Gateway. Als verbunden gilt es nur, wenn in den letzten 65 Sekunden eine Antwort vom Server kam. Eine IP-Adresse allein genügt nicht ([#1329](https://github.com/icssw-org/MeshCom-Firmware/pull/1329)). `--info` und die Info-Seite zeigen in der Zeile `Server:` den Weg (Internet oder HAMNET) und ob der Server antwortet.

Fällt der Server aus, geschieht Folgendes:

| Nach | Reaktion |
| --- | --- |
| 65 s | Das Gateway meldet sich bei den Nachbarn ab und arbeitet als normaler Knoten weiter ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)). |
| 3 Minuten | Es öffnet die Verbindung mit einem anderen lokalen Port neu, danach nach weiteren 6, 12 und 24 Minuten, dann alle 30 Minuten ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)). |
| bis 20 Minuten | Textnachrichten werden gehalten und nach der Rückkehr einmal nachgesendet ([#1328](https://github.com/icssw-org/MeshCom-Firmware/pull/1328)). |

Der Portwechsel hilft gegen Router, die nach einer Störung eine tote NAT-Zuordnung behalten. Ausgehendes UDP zum Server-Port 1990 muss dafür von beliebigen lokalen Ports erlaubt sein. Positionen, Messwerte, Zustellbestätigungen und Fernwartungsbefehle werden nicht gehalten. Der Speicher ist klein: auf älteren ESP32-Boards rund 10 Nachrichten, auf ESP32-S3 und RAK4631 etwa das Sechsfache. Ist er voll, entfallen die ältesten.

## Server antwortet nicht

**Zeigt die Zeile `Server:` länger als 65 Sekunden keine Antwort (`no response`), ist die Verbindung zum Server unterbrochen.** Funk und Mesh laufen weiter.

1. Zeigt die Zeile `no IP address`, zuerst [WLAN](#wlan-verbindet-nicht) oder Ethernet prüfen.
2. Das eigene Internet oder HAMNET prüfen, zum Beispiel mit einem anderen Gerät im selben Netz.
3. Im [MeshCom-Dashboard](https://meshcom.oevsv.at) nachsehen, ob andere Gateways am selben Server noch erscheinen. Fehlen auch sie, liegt es vermutlich am Server.

Der Knoten versucht es selbst weiter, wechselt aber nie von sich aus auf einen anderen Server.

## Netzmodus

| Befehl | Weg zum Server |
| --- | --- |
| `--setnet auto` | HAMNET bei eigener Adresse 44.x.x.x, sonst Internet |
| `--setnet hamnet` | immer HAMNET |
| `--setnet inet` | immer Internet |

Nach jedem dieser Befehle startet der Knoten neu, außer T-Deck und T-Deck Plus. Hat ein Server im gewählten Netz keine Adresse, nimmt der Knoten eine andere: `IT` und `SP` gehen immer über das Internet, `HC` wird im Internet zu `DL`, `DL` im HAMNET zu `HC`.

`--sethamnet` und `--setinet` sind die alten Namen für `--setnet hamnet` und `--setnet inet` und wirken genauso ([#1213](https://github.com/icssw-org/MeshCom-Firmware/pull/1213)). Im Release `v4.41a.12.24` ist der Server `PA` nur mit `--setnet hamnet` erreichbar; neuere Firmware kennt seine Adresse auch für das Internet. Bei fester IP-Adresse auf dem RAK4631 wirkt `--setowndns` seit [#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316).

## WLAN

- **Offenes WLAN:** `--setssid <Name>`, `--setpwd none`, danach `--reboot`.
- **Überwachung:** Der Knoten prüft alle 30 Sekunden, ob der Router antwortet. Bleibt das aus, verbindet er neu, startet später das Netz und zuletzt sich selbst neu ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
- **Name im Router:** Der Knoten meldet sich mit seinem Rufzeichen ([#1157](https://github.com/icssw-org/MeshCom-Firmware/pull/1157)).
- **MTU:** Standard 1280. `--mtu` nur ändern, wenn Seiten im Tunnel oder HAMNET hängen bleiben ([#1207](https://github.com/icssw-org/MeshCom-Firmware/pull/1207)).
- **WLAN-Sendeleistung:** `--wifitxpower 2-20`, Standard 15 dBm ([#1355](https://github.com/icssw-org/MeshCom-Firmware/pull/1355)).

### WLAN verbindet nicht

**Meist stimmen Netzname oder Kennwort nicht, oder der Router passt nicht zum Knoten.**

- Die ESP32-Boards können nur 2,4 GHz, kein 5 GHz.
- Ein Router auf „nur WPA3“ oder mit vorgeschriebenem PMF (geschützte Verwaltungsrahmen) lässt den Knoten nicht hinein. WPA2 oder den gemischten Modus WPA2/WPA3 einstellen.
- `--setssid` und `--setpwd` beide neu setzen und den [Neustart](02-konsole-uhr-einstellungen.md#verhalten-der-konsole) abwarten. Groß- und Kleinschreibung zählt.
- Ohne Rufzeichen oder nach `--wifiap on` öffnet der Knoten sein eigenes WLAN, statt sich im Router anzumelden. `--wifiap off` beendet das, `--wifi on` schaltet ein abgeschaltetes WLAN wieder ein.
- IP-Adresse, aber keine Webseite: `--webserver on` setzen; die Adresse zeigt `--wifiset`.
- Aufruf über einen DNS-Namen meldet „403“: Die Versionen 4.40a.10.28 bis 4.40a.12.02 lehnen manche Namen ab. Aktualisieren.

## Weboberfläche

- **Anmeldung:** Das Passwort geht nicht im Klartext über das Netz. Fünf Fehlversuche in einer Minute sperren die Anmeldung für 60 Sekunden; nach 4 Stunden ohne Zugriff endet die Sitzung ([#1245](https://github.com/icssw-org/MeshCom-Firmware/pull/1245)).
- **Ohne `--webpwd`** kann jeder im LAN Einstellungen ändern. Auch eine fremde Webseite kann das über den Browser eines Benutzers im LAN tun ([#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349)). Deshalb immer ein Passwort setzen.
- **Pins-Seite:** zeigt die Belegung aller Pins und weist Sensoren zu ([#1281](https://github.com/icssw-org/MeshCom-Firmware/pull/1281)).
- **Darstellung:** heller und dunkler Modus auf allen Seiten ([#1281](https://github.com/icssw-org/MeshCom-Firmware/pull/1281)).

## Netzkonsole

`--netconsole on` öffnet auf ESP32-Boards die Konsole auf TCP 2323. Zuerst `--passwd` setzen: Ohne dieses Kennwort hat jeder im Netz vollen Zugriff ohne Anmeldung. Mit Kennwort verlangt der Knoten eine Anmeldung, bei der das Kennwort selbst nicht übertragen wird; ein einfaches Telnet genügt dann nicht. Das Programm dafür liegt im Repository:

```
python3 tools/hmac_connect.py <IP-Adresse> --ask
```

Nur die Anmeldung ist geschützt, der weitere Verkehr läuft im Klartext. Eine neue Anmeldung übernimmt eine hängende alte Sitzung ([#1235](https://github.com/icssw-org/MeshCom-Firmware/pull/1235)).

## AppLink: App über das LAN

```
--passwd <Kennwort>
--applink on
```

Ohne `--passwd` bleibt AppLink gestoppt; `--applink` meldet dann `no password` ([#1404](https://github.com/icssw-org/MeshCom-Firmware/pull/1404)). ESP32-Knoten erscheinen in der LAN-Suche der App von selbst. Bei Anmeldeproblemen zeigt `--applinkdebug on` den Grund auf der USB-Konsole. Auf dem RAK4631 schließen sich AppLink und externes UDP aus: vor dem Einschalten des einen das andere mit `--extudp off` oder `--applink off` abschalten.

## Externes UDP

Programme im LAN tauschen über Port 1799 JSON-Nachrichten mit dem Knoten aus. Eingerichtet wird das auf ESP32-Boards und auf dem RAK4631 mit Ethernet in zwei Schritten:

```
--extudpip <IP-Adresse des Rechners mit dem Programm>
--extudp on
```

- Einzutragen ist die Adresse des Rechners, auf dem zum Beispiel MeshDash oder WebDesk läuft, nicht die des Knotens.
- Es gibt genau ein Ziel.
- Eine gesendete Nachricht darf höchstens 150 Bytes lang sein, das Ziel (Rufzeichen oder Gruppe) höchstens 9 Zeichen.
- Hören sich zwei eigene Knoten per Funk, reicht meist das Ziel auf einem: Er gibt auch weiter, was er vom anderen hört.

Beispiele:

- Messwerte einspeisen: [ext_udp_telemetry_guide.md](../ext_udp_telemetry_guide.md). Hat der Knoten einen eingeschalteten und erkannten BME280, BMP280, BMP390, AHT20 oder SHT21, weist er alle fremden Werte ab. BME680, CCS811, DS18B20 und DHT sperren nicht: Eigene und eingespeiste Werte überschreiben sich dann gegenseitig. Dort nichts einspeisen, was der Sensor selbst misst ([#1063](https://github.com/icssw-org/MeshCom-Firmware/pull/1063)).
- Nachrichten senden. Sie erscheinen seit [#1244](https://github.com/icssw-org/MeshCom-Firmware/pull/1244) auch im Web-Chat des Knotens.
- Zustellstatus abfragen: [ack-status-extudp.html](../ack-status-extudp.html).

Das Ziel darf auf ESP32 ein Name sein. Rundsendeadressen werden abgelehnt ([#1207](https://github.com/icssw-org/MeshCom-Firmware/pull/1207), [#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349)).

## KISS

KISS über TCP 8001 bindet APRS- und Packet-Programme an ([#1151](https://github.com/icssw-org/MeshCom-Firmware/pull/1151)).

- `--kiss tx on` erlaubt dem Programm zu senden. Der Knoten drosselt es, damit es das Netz nicht belegt ([#1386](https://github.com/icssw-org/MeshCom-Firmware/pull/1386)).
- `--kiss auth on` braucht ein gesetztes `--passwd`.
- Einzelheiten: [kiss_tcp_protocol.md](../kiss_tcp_protocol.md).

## Fernwartung über Funk

**Zuerst den Zielknoten vorbereiten, solange er noch greifbar ist, dann von der Weboberfläche des eigenen Knotens aus steuern.** Das Ziel braucht dafür kein WLAN und kann auch ein nRF52-Board wie der T114 sein.

1. Am Zielknoten über USB oder App eingeben:

```
--passwd <Kennwort>
--remotemgmt on
```

2. Am eigenen Knoten (ESP32 oder RAK4631 mit Ethernet) die Seite „Remote“ öffnen.
3. Unter „Choose a node“ das Rufzeichen und das Kennwort des Ziels eingeben. „Remember“ merkt sich beides, für bis zu drei Knoten ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
4. Zuerst „Refresh status“ drücken. Kommt eine Antwort, stimmen Kennwort und Funkweg. Meldet das Ziel, die Zähler passten nicht zusammen, hilft „Re-sync counter“.
5. Befehl wählen und auf die Antwort warten. Zwischen zwei Befehlen mindestens 10 Sekunden lassen.

Kennwort ändern geht nicht über Funk, ein Firmware-Update bei nRF52-Boards auch nicht. Ein ESP32-Ziel kann sich nur dann selbst aktualisieren, wenn es eigenen Internetzugang hat.

| Gruppe | Möglich |
| --- | --- |
| Aktionen | Neustart, Status, Position oder Track senden |
| Schalten | GPS, Track, Display, LED, Gateway, Mesh, Relaisausgang und freie Pins |
| Einstellen | Sendeleistung, Name, APRS-Text, Position, Sperrliste, Update |
| Lesen | Funk, Sensoren, Warteschlange, Postfach, gehörte Stationen, Netz |

- Befehle sind signiert und gegen Wiederholung geschützt, ihr Inhalt ist aber für alle lesbar. Das passt zu den Regeln des Amateurfunks.
- `--rmstrictsecurity on` ist ein optionaler Zusatzschutz und im Standard aus. Er sperrt einen Absender nach drei abgelehnten Befehlen für 5 Minuten.
- Wer das Gateway eines entfernten Knotens abschaltet, erreicht ihn danach nur noch über Funk.

---

← [Funk, Mesh und Nachbarschaft](04-funk-und-mesh.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Position, GPS und Track-Modus](06-position-gps-track.md) →
