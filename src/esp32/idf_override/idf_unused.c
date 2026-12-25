/* Parts of the prebuilt ESP-IDF libraries that this firmware links but never needs. Defining the entry function here keeps
 * the linker from taking the library object: about 22 KB less image and 6 KB more
 * RAM on every ESP32 board. The Auto Update area holds the
 * running image and the packed new one together, and the T-Beams are at its limit (AU-SLOT-02). See README.md. */
#if defined(ESP_PLATFORM) || defined(ESP32)

#include <stdio.h>
#include "esp_err.h"
#include "mbedtls/ssl.h"

/* The TLS server handshake (ssl_srv.c). The node only connects out: src/esp32/mc_tls sets MBEDTLS_SSL_IS_CLIENT. */
int mbedtls_ssl_handshake_server_step(mbedtls_ssl_context *ssl)
{
    (void)ssl;
    return MBEDTLS_ERR_SSL_FEATURE_UNAVAILABLE;
}

/* The table of error names (esp_err_to_name.c). The log shows the number instead, for example 0x3001; the names are in
 * Espressif's error code reference. The buffer is shared: two tasks at once may mix up a digit, never the length. */
const char *esp_err_to_name(esp_err_t code)
{
    static char text[12];
    if (code == ESP_OK)
        return "ESP_OK";
    snprintf(text, sizeof(text), "0x%x", (unsigned)code);
    return text;
}

const char *esp_err_to_name_r(esp_err_t code, char *buf, size_t buflen)
{
    snprintf(buf, buflen, "0x%x", (unsigned)code);
    return buf;
}

/* Core dump to flash (core_dump_*.c). Its partition has 4 KB in every table of ours, and one task alone needs more, so no dump
 * was ever stored. The panic handler still prints registers and backtrace on the serial port before it calls this. */
void esp_core_dump_init(void)
{
}

void esp_core_dump_to_flash(void *info)
{
    (void)info;
}

#endif
