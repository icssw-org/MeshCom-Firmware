#pragma once
// Cards of the WX page that live in web_page_setup.cpp (it owns the card helpers and the telemetry sensor rules).
// Both write inside #content_inner of sub_page_wx(); webAprsWxCard() writes nothing on boards other than ESP32.
void webTelemetryCard();   // "Telemetry over LoRa" (TELE-JS block of mc.js)
void webAprsWxCard();      // "Weather to APRS-IS over Wi-Fi" (APRSWX-JS block of mc.js), ESP32 only
