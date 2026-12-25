#ifndef _BLE_JSON_FRAME_H_
#define _BLE_JSON_FRAME_H_

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <ArduinoJson.h>
#ifndef NATIVE_BUILD
#include <Arduino.h>
#include <mesh_log.h>
#endif

// LIVE-FU-03 (c): ArduinoJson 7 documents are elastic; when the heap cannot
// grow them they set overflowed() and silently drop members. A document that
// is longer than its output buffer is truncated by serializeJson(). Both give
// a wrong frame without any trace, so every builder asks jsonDocFits() and
// does not emit a document that failed. Logs sys.fail what=json once
// per site (warned = the site's own static flag).
// cap = output buffer size including the terminating NUL.
static inline bool jsonDocFits(const JsonDocument &doc, size_t cap, const char *site, bool &warned)
{
    if (!doc.overflowed() && measureJson(doc) < cap)
        return true;
    if (!warned)
    {
        warned = true;
#ifdef NATIVE_BUILD
        printf("[JSON];overflow;%s\n", site);
#else
        mlog('E', "sys.fail what=json why=full site=%s", site);
#endif
    }
    return false;
}

// Serialisiert ein JSON-Dokument in einen BLE-Rahmenpuffer: buf[0] ist das
// Typbyte (z.B. 0x44 'D'), das JSON beginnt bei buf+1.
//
// Die Schranke ist die Puffergroesse, nicht die gemessene JSON-Laenge:
// serializeJson() schreibt hoechstens bufsize-1 Bytes und liefert die
// tatsaechlich geschriebene Anzahl. Mit measureJson()+1 als Schranke waere ein
// Dokument, das laenger ist als der Puffer, ein Stack-Ueberlauf (BND-03).
//
// Rueckgabe: Rahmenlaenge (Typbyte + JSON), nie groesser als bufsize. Ein
// abgeschnittenes Dokument ist kein gueltiges JSON mehr - das ist dieselbe
// Eigenschaft, die addBLEComToOutBuffer() beim Klemmen auf 245 Byte ohnehin
// hat, aber ohne Speicherverletzung.
static inline uint16_t bleJsonFrame(const JsonDocument &doc, uint8_t *buf, size_t bufsize)
{
    if (buf == nullptr || bufsize < 2)
        return 0;
    size_t json_len = serializeJson(doc, (char *)buf + 1, bufsize - 1);
    return (uint16_t)(json_len + 1);
}

// JSN-01: fail-soft variant of bleJsonFrame() for a document that may not
// fit payload_max characters of JSON. Buffer-overflow safety alone
// (bleJsonFrame() above) is not enough here: a document that does not fit
// gets serialised up to the buffer limit and the byte stream is cut wherever
// that limit falls -- typically mid string, mid escape sequence, or mid
// object -- producing bytes that are no longer valid JSON at all. This
// truncates the *document* instead: it drops trailing members (everything
// but "TYP", which every consumer switches on to know what the document is)
// and re-measures until the document fits payload_max, then hands the now
// smaller-or-equal document to bleJsonFrame(). What comes out is always a
// complete, parseable JSON object -- possibly missing optional fields, never
// missing a closing quote or brace. Used by the MH frames to the phone
// (src/mh_phone.h, MeshCom 5 wave 4).
static inline uint16_t bleJsonFrameFailSoft(JsonDocument &doc, uint8_t *buf, size_t bufsize, size_t payload_max)
{
    static bool warned_doc = false;
    if (doc.overflowed())
    {
        // members were lost while building: do not send a partial document
        bool w = warned_doc;
        jsonDocFits(doc, 0, "ble_failsoft", w);
        warned_doc = w;
        return 0;
    }

    JsonObject obj = doc.as<JsonObject>();

    while (measureJson(doc) > payload_max && obj.size() > 1)
    {
        const char *drop = nullptr;
        for (JsonPair kv : obj)
        {
            if (strcmp(kv.key().c_str(), "TYP") != 0)
                drop = kv.key().c_str();
        }
        if (drop == nullptr)
            break;
        obj.remove(drop);
    }

    return bleJsonFrame(doc, buf, bufsize);
}

#endif
