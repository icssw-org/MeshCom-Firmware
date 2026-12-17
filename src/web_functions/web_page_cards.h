#pragma once
// Cards of the Position and WX pages that live in web_page_setup.cpp (it owns the card helpers and the telemetry sensor rules).
// Both write inside #content_inner of their page; webAprsWxCard() writes nothing on boards other than ESP32.
void webTelemetryCard();   // "Telemetry over LoRa", Position page, below the position frame card (TELE-JS block of mc.js)
void webAprsWxCard();      // "Weather to APRS-IS over Wi-Fi", WX page (APRSWX-JS block of mc.js), ESP32 only
