#pragma once

// Gate in startNetwork(): ohne SSID wird der WiFi-Start abgebrochen.
//
// Die Pruefung lag vor dem bWIFIAP-Zweig. Ein frischer oder geloeschter
// ESP32-Knoten hat node_ssid = "none" (esp32_flash.cpp); nach `--wifiap on`
// kam der softAP dadurch nie hoch, das Display zeigte "AP : <call>" ohne IP.
// Im AP-Modus ist die SSID irrelevant -- das Gate gilt nur fuer STA.

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/**
 * @brief Blockiert eine fehlende SSID den WiFi-Start?
 *
 * @param apMode  true wenn der softAP gestartet werden soll (bWIFIAP).
 * @param ssid    node_ssid, darf NULL sein.
 * @return true nur im STA-Modus bei NULL, leerer SSID oder exakt "none"
 *         (Gross-/Kleinschreibung wie bei is_equ()).
 */
static inline bool wifiSsidMissingBlocksStart(bool apMode, const char *ssid)
{
    if(apMode)
        return false;

    return ssid == NULL || ssid[0] == 0x00 || strcmp(ssid, "none") == 0;
}

/**
 * @brief D15: soll WiFi fuer das Firmware-Auto-Update (alleine) gestartet werden?
 *
 * Nur mit gesetzter SSID und nicht im AP-Modus: ein Knoten ohne SSID (oder als softAP)
 * hat keinen STA-Link, auf dem AU laufen koennte; WiFi bliebe nur ohne Nutzen an.
 *
 * @param autoupd  node_autoupd (0 off, 1 notify, 2 auto).
 * @param apMode   bWIFIAP.
 * @param ssid     node_ssid, darf NULL sein.
 */
static inline bool wifiAutoUpdateWantsStart(int autoupd, bool apMode, const char *ssid)
{
    return autoupd > 0 && !apMode && !wifiSsidMissingBlocksStart(apMode, ssid);
}

/**
 * @brief MCFW-WX1: APRS-IS weather needs the STA link on its own (like AU): only with an SSID, not in AP mode.
 */
static inline bool wifiAprsWxWantsStart(bool aprswx, bool apMode, const char *ssid)
{
    return aprswx && !apMode && !wifiSsidMissingBlocksStart(apMode, ssid);
}

/**
 * @brief AppLink (phone app over the LAN) needs the STA link on its own: only with an SSID, not in AP mode.
 */
static inline bool wifiAppLinkWantsStart(bool applink, bool apMode, const char *ssid)
{
    return applink && !apMode && !wifiSsidMissingBlocksStart(apMode, ssid);
}

/**
 * @brief WIFI-OFF-01: the stored WiFi switch (--wifi on|off, node_wifion) keeps the radio off.
 *        Only in WiFi mode: with netmode 1 (Ethernet) the node's network does not use the WiFi radio.
 */
static inline bool wifiSwitchBlocksStart(bool wifiOn, int netmode)
{
    return !wifiOn && netmode == 0;
}

// WIFI-OFF-01: "--wifi off" stops the radio this long after the command, so a web page still gets its answer.
#define WIFI_OFF_DELAY_MS 1500u

/**
 * @brief WIFI-OFF-01: is the delayed switch-off due? Wrap-safe.
 */
static inline bool wifiOffDue(bool pending, uint32_t nowMs, uint32_t requestMs)
{
    return pending && (uint32_t)(nowMs - requestMs) >= WIFI_OFF_DELAY_MS;
}

/**
 * @brief Braucht ein Dienst WiFi? Gilt beim Boot und in der Hauptschleife. Die vier Dienste (Gateway, Ext-UDP,
 *        Web, Net-Konsole) wie bisher, AU nur nach wifiAutoUpdateWantsStart().
 */
static inline bool wifiStartWanted(bool gateway, bool extudp, bool webserver, bool netconsole,
                                   int autoupd, bool apMode, const char *ssid, bool aprswx = false,
                                   bool applink = false)
{
    return gateway || extudp || webserver || netconsole || wifiAutoUpdateWantsStart(autoupd, apMode, ssid)
           || wifiAprsWxWantsStart(aprswx, apMode, ssid)
           || wifiAppLinkWantsStart(applink, apMode, ssid);
}
