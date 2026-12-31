# Konsole, Uhrzeit und Einstellungen

[← Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Alle Vertiefungen](README.md) · Stand: 31.12.2026 · Firmware 4.41a (`dev`)

Vertiefung zu [Kapitel 3, Erste Inbetriebnahme](../BENUTZERHANDBUCH.md#3-erste-inbetriebnahme).

## Verhalten der Konsole

- **Automatischer Neustart:** Nach `--setcall`, `--setctry` und `--setnet` startet der Knoten nach 5 bis 15 Sekunden von selbst neu. Nach `--setssid` und `--setpwd` tut er das nur, wenn Netzname und Passwort beide gesetzt oder beide leer sind; bei einem offenen WLAN also `--reboot` eingeben. Bei `--setcall` und `--setnet` sagt er das nicht an. T-Deck und T-Deck Plus starten nicht selbst: dort `--reboot` eingeben. `--info` zeigt `REBOOT pending in N s`. Wer viele Zeilen nacheinander einfügt, sieht mehrere Neustarts; das ist keine Startschleife ([#1399](https://github.com/icssw-org/MeshCom-Firmware/pull/1399)).
- **Verworfene Befehle:** Sendet der Knoten gerade auf LoRa, geht ein Befehl der USB-Konsole verloren. Die Meldung lautet `command dropped while LoRa was transmitting`. Dann den Befehl wiederholen ([#1399](https://github.com/icssw-org/MeshCom-Firmware/pull/1399)).
- **Ungültige Werte** werden mit Begründung abgelehnt, auch in der App. Der alte Wert bleibt bestehen ([#1404](https://github.com/icssw-org/MeshCom-Firmware/pull/1404), [#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).
- **Gedankenstrich statt `--`:** Handytastaturen machen aus zwei Strichen oft einen langen. Am Zeilenanfang erkennt die Firmware das ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).
- **Öffnen der USB-Konsole** startet manche Boards neu, zum Beispiel den Heltec V3.
- **Eigene Aussendungen:** `--sendpos`, `--sendtele`, `--sendtrack` und `--sendhey` senden höchstens alle 30 Sekunden ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).

## Rufzeichen

- Das Rufzeichen wird so gespeichert, wie es eingegeben wurde. Führende Nullen der SSID entfallen: `-01` wird `-1`, `-0` wird ganz entfernt ([#1149](https://github.com/icssw-org/MeshCom-Firmware/pull/1149)). Jeder Knoten braucht eine eigene SSID, zum Beispiel `-1`.
- Dasselbe Rufzeichen noch einmal zu setzen, löst keinen Neustart aus ([#1165](https://github.com/icssw-org/MeshCom-Firmware/pull/1165)).
- Rufzeichen mit Länderpräfix wie `SV/OE0XXX` werden abgelehnt ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).

## Land

- `EU` wird seit [#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349) als `EU8` behandelt. Die Präambel ist damit 8 statt 32 Symbole lang; Frequenz, Bandbreite, Spreizfaktor und Coderate bleiben gleich.
- Bei `868` und `MAN` prüft die Firmware den Abstand zum Bandrand und nennt ihn bei einer Ablehnung ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).

## Uhrzeit

Der Knoten nimmt die Zeit aus mehreren Quellen. Die bessere Quelle hat Vorrang:

1. GPS mit gültiger Position
2. NTP über das Netz
3. App, Uhrenbaustein
4. Zeitbaken `{CET}` anderer Knoten über Funk

- **Zeitbaken** springen nicht mehr zurück, wenn verschiedene Gateways leicht abweichen. Ein Sprung nach vorn um mehr als 10 Minuten braucht zwei übereinstimmende Baken ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316), [#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).
- **Eigener NTP-Server:** `--setownntp <IP>`, zum Beispiel im HAMNET.
- **Zeitzone:** `--settz` stellt Sommer- und Winterzeit selbst um. `--utcoff` setzt einen festen Abstand und löscht die Regel ([#1207](https://github.com/icssw-org/MeshCom-Firmware/pull/1207)). Manche Apps senden beim Zeitabgleich `--utcoff`. Springt die Zeit im Sommer oder Winter um eine Stunde, zuerst das prüfen.

## Kennwörter und Datenschutz

- `--info` und `--dumpsettings` zeigen Kennwörter maskiert ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)). Der Konfigurations-Export der Weboberfläche enthält sie im Klartext.
- `--posprec 0.01`, `0.1`, `1` oder `10` rundet die eigene Position auf so viele Bogenminuten. Das gilt für Bake, Track und APRS-IS-Wetter ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)). Eine Bogenminute sind in Nord-Süd-Richtung rund 1,9 km.

## Einstellungen sichern und übertragen

**Die Weboberfläche speichert die meisten Einstellungen in eine Datei und spielt sie wieder ein.** Das geht auf ESP32-Boards und auf dem RAK4631 mit Ethernet.

1. Auf der Seite „Setup“ die Karte „Config backup / restore“ öffnen.
2. Sichern: „download“ lädt die Datei `meshcom-<Rufzeichen>.json`.
3. Einspielen: Datei wählen, „restore“ drücken und bestätigen. Der Knoten prüft die Datei, ersetzt seine Einstellungen und startet neu.

- Die Datei enthält die Kennwörter für WLAN, Weboberfläche und Knoten und den Bluetooth-Code im Klartext. Sicher aufbewahren und nicht weitergeben.
- **Nicht in der Datei** und nach dem Löschen neu zu setzen: Store-Knoten (`--store…`), Sperrliste, Signalton (`--beep…`), DHT-Typ, UV- und Windsensor, Wetterstation auf APRS-IS samt Passcode, `--gpiocontrol`, `--lowbattsleep`, `--lowpower`, `--wifi`, `--ble` sowie Anzeige und Töne des T-Deck. Diese Werte vorher notieren.
- **Auf einen zweiten Knoten übertragen:** Die Datei enthält auch Rufzeichen, Name, Position und eine feste IP-Adresse. Den ersten Knoten ausgeschaltet lassen, bis der zweite ein eigenes Rufzeichen (`--setcall`) und gegebenenfalls eine eigene Adresse hat. Danach auch Name, Position und ein mit `--setudpcall` gesetztes Rufzeichen anpassen.
- Am besten zwischen gleichen Boards mit gleicher Firmware übertragen. Passt der Aufbau der Datei nicht zur Firmware oder ein Wert nicht zum Board, lehnt der Knoten sie ab.
- T114, T-Echo, Faketec und RAK4631 ohne Ethernet haben keine Weboberfläche. Dort die Einstellungen notieren.

## Alles löschen

`--cleanflash` löscht seit [#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453) wirklich alle Einstellungen, auch WLAN-Daten und Kennwörter. Nur die Nachrichtenzähler bleiben. Danach beginnt die Einrichtung wieder bei [Kapitel 3](../BENUTZERHANDBUCH.md#grundeinstellung).

---

← [Firmware aktuell halten](01-firmware-update.md) · [Benutzerhandbuch](../BENUTZERHANDBUCH.md) · [Nachrichten, Zustellung und Store-Knoten](03-nachrichten-und-store-knoten.md) →
