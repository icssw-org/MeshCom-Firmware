#ifndef _EXTERN_TELE_JSON_H_
#define _EXTERN_TELE_JSON_H_

#include <stddef.h>
#include <ArduinoJson.h>
#include "ble_json_frame.h"   // jsonDocFits (LIVE-FU-03)

// TLM-04: the EXTUDP "tele" datagram, built here rather than inline in
// sendExtern() (extudp_functions.cpp) so the key contract is native-testable
// (test/test_extern_tele_json). Same pattern as extern_notice_json.h.
//
// Both shapes carry the same keys with the same physical meaning:
//   qfe  station pressure in hPa (APRS /P=)
//   qnh  pressure reduced to mean sea level in hPa (APRS /Q=)
//   uv   UV index (APRS /S=, "lora" only, key omitted when absent)
// The "lora" shape additionally carries pressure_alt, the barometric
// altitude in metres anchored to the node's base (stored/GPS altitude with the
// base pressure, same meaning on every sensor; APRS /F=, 0 = no base). Before TLM-04
// the /F= altitude was written under "qfe", so a relayed BME680 node showed
// e.g. 191 "hPa" on a dashboard.
//
// Both shapes can additionally carry "din": the MCP23017 port A inputs as an
// eight-character bit string, GPA0 first (mcp17_bits.h convention). For
// "lora" it comes from the relayed node's APRS /D= field; for "node" it comes
// from the gateway's own MCP23017 via mcp17PortABits(). The key is omitted
// entirely -- not even an empty string -- when the sender has no MCP23017,
// so the JSON stays byte-identical to pre-din firmware for those senders.
//
// Rueckgabe: Anzahl geschriebener Bytes; die Schranke ist die Puffergroesse,
// nicht measureJson() (JSN-01, siehe ble_json_frame.h).

// "node": the gateway's own sensor values.
static inline size_t externTeleJsonNode(char *out, size_t out_len,
                                        const char *src,
                                        float temp1, float temp2, float hum,
                                        float qfe, float qnh,
                                        float gas, float co2,
                                        const char *din)
{
    if(out == nullptr || out_len == 0)
        return 0;

    JsonDocument ctJson;

    ctJson["src_type"] = "node";
    ctJson["type"] = "tele";
    ctJson["src"] = src;
    ctJson["temp1"] = temp1;
    ctJson["temp2"] = temp2;
    ctJson["hum"] = hum;
    ctJson["qfe"] = qfe;
    if(qnh > 0.0f) // 0 = QNH unknown: key omitted
        ctJson["qnh"] = qnh;
    ctJson["gas"] = gas;
    ctJson["co2"] = co2;
    if(din != nullptr && din[0] != 0)
        ctJson["din"] = din;

    static bool warned = false;
    if(!jsonDocFits(ctJson, out_len, "extern_tele_node", warned))
    {
        out[0] = 0;
        return 0;
    }

    return serializeJson(ctJson, out, out_len);
}

// "lora": a relayed node's values as parsed from its position frame.
static inline size_t externTeleJsonLora(char *out, size_t out_len,
                                        const char *src, int batt,
                                        float temp1, float temp2, float hum,
                                        float qfe, float qnh,
                                        int pressure_alt,
                                        float gas, float co2,
                                        const char *din, float uv = -1.0f)
{
    if(out == nullptr || out_len == 0)
        return 0;

    JsonDocument ctJson;

    ctJson["src_type"] = "lora";
    ctJson["type"] = "tele";
    ctJson["src"] = src;
    ctJson["batt"] = batt;
    ctJson["temp1"] = temp1;
    ctJson["temp2"] = temp2;
    ctJson["hum"] = hum;
    ctJson["qfe"] = qfe;
    if(qnh > 0.0f) // 0 = QNH unknown: key omitted
        ctJson["qnh"] = qnh;
    ctJson["pressure_alt"] = pressure_alt;
    ctJson["gas"] = gas;
    ctJson["co2"] = co2;
    if(din != nullptr && din[0] != 0)
        ctJson["din"] = din;
    if(uv >= 0.0f)   // /S= UV index (POS-CFG-01 wave 3); the key is omitted when the frame had none
        ctJson["uv"] = uv;

    static bool warned = false;
    if(!jsonDocFits(ctJson, out_len, "extern_tele_lora", warned))
    {
        out[0] = 0;
        return 0;
    }

    return serializeJson(ctJson, out, out_len);
}

#endif // _EXTERN_TELE_JSON_H_
