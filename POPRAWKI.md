# FakeTec v4 — port MeshCom, ID 62 — paczka poprawiona

Podstawa: paczka `Faketec_v4_MeshCom_Port_ID62_1.zip`.
Zmieniony jest jeden plik: `src/nrf52/api_functions.cpp`. Pozostałe 11 plików jest bez zmian.

## Co było źle w `api_functions.cpp`

1. **Plik się nie kompilował.** Z funkcji `lora_rak4630_meshcom_init()` (RAK4631) wypadło 25 wierszy:
   `TimerConfig()`, `SX126xIoInit()`, odczyt i sprawdzenie sync word oraz `start_lora_task()`.
   Zostały same ustawienia pinów i urwane zakończenie. Nawiasy klamrowe: 26 otwierających, 28 zamykających;
   `#if`: 24, `#endif`: 25.
2. **Heltec T114 i T-Echo miały ustawienia radia FakeTeca:** `RADIO_RXEN = 17`, `TCXO_CTRL_VOLTAGE = TCXO_CTRL_1_8V`,
   `USE_RXEN_ANT_PWR = true`. Na T114 pin 17 to linia BUSY układu radiowego, więc ta płytka przestałaby działać.
   (W pierwszej paczce to samo dotyczyło też RAK4631.)
3. **`SPIClass SPI_LORA(NRF_SPIM2, 2, 43, 47)` stało poza warunkiem** — osobna magistrala SPI z pinami FakeTeca
   była tworzona dla wszystkich płytek nRF52, nie tylko dla FakeTeca.

## Co zmieniliśmy

- `lora_rak4630_meshcom_init()` — przywrócona cała, jak w oryginalnym MeshCom.
- RAK4631, T114, T-Echo — z powrotem `RADIO_RXEN = -1`, `USE_RXEN_ANT_PWR = false`, bez wymuszonego napięcia TCXO.
- `SPI_LORA` — w `#if defined(BOARD_FAKETEC_V4) ... #endif`.
- `lora_faketec_v4_init()` — te same wartości co w Twojej wersji (piny 9/45/43/2/10/29/47, RXEN 17, DIO2 jako
  przełącznik anteny, TCXO 1,8 V, RXEN jako zasilanie przełącznika, bez LDO), tylko uporządkowane wcięcia
  i komentarze z nazwami pinów. Zachowanie FakeTeca bez zmian.

Po tej zmianie wszystko, co dotyczy FakeTeca, jest w jednej funkcji i w jednym `#if`, a inicjalizacja
pozostałych płytek jest taka jak w oryginale. Zdanie w `FAKETEC_V4_PORT.md` o pełnej izolacji innych płytek
jest teraz zgodne z kodem.

## Co sprawdzone, a co nie

- Plik jest wzięty z naszego forka, gdzie środowisko `faketec_v4` buduje się z ID 62.
- W Twoim drzewie nie był kompilowany (mamy tylko pliki z paczki) — po podmianie zbuduj `faketec_v4`
  i dla pewności jedną inną płytkę nRF52, np. RAK4631.
- Na sprzęcie FakeTec nie był testowany przez nas.
