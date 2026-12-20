#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // web GUI is reachable over Ethernet only on nRF52
#include "web_page_common.h"
#include "gps_functions.h"   // nodeAltNow()
#include "alt_qnh.h"   // ALT_UNSET, altKnown()
#include "pos_temp_slots.h"   // TEMP-DISP-01: tempReadingText
#include "web_page_cards.h"   // webTelemetryCard(), webAprsWxCard()
#include "sensor_refresh.h"   // SENS-07: sensorRefreshNow()

/**
 * one sensor row of the WX table, in the order of the setup Sensors card: only an enabled sensor gets a row, its value is
 * the found / error state (the on/off switches live on the setup page). Returns true when a row was written.
 */
static bool _wx_sensor_row(const char *label, bool on, bool found)
{
    if (!on)
        return false;
    web_client.printf("<tr><td>%s</td><td>%s</td></tr>\n", label, (found ? "found" : "error"));
    return true;
}

/**
 * ###########################################################################################################################
 * delivers the wx-page to be injected into the scaffold
 */
void sub_page_wx()
{
    sensorRefreshNow(millis());   // SENS-07: one fresh read of every present sensor (rate-limited); BMx280 and DS18B20 are only armed (value 1-2 s later)
    _create_meshcom_subheader("WX Information");
    web_client.println("<div id=\"content_inner\">");
    web_client.println("<table class=\"table mw-600\">");
    web_client.println("<thead><tr class=\"font-bold\"><td>Item</td><td>Value</td></tr></thead>");
    // sensors, alphabetical as the setup Sensors card (WEB-UI-02)
    int nrows = 0;
    #if defined(ENABLE_AHT20)
    nrows += _wx_sensor_row("AHT20", bAHT20ON, aht20_found);
    #endif
    #if defined(ENABLE_WIND)
    if (bWINDON)
    {
        float fwm = 0.0f, fwg = 0.0f;
        char swm[12] = "-", swg[12] = "-";
        if (wxMeanGet(&wx_wind_mean, &fwm))
            snprintf(swm, sizeof(swm), "%.1f", fwm);
        if (wxGustGet(&wx_wind_gust, &fwg))
            snprintf(swg, sizeof(swg), "%.1f", fwg);
        web_client.printf("<tr><td>Anemometer</td><td>%.1f km/h, mean %s, gust %s</td></tr>\n", wx_wind_last_kmh, swm, swg);
        nrows++;
    }
    #endif
    nrows += _wx_sensor_row("BME280", bBMEON, bmx_found);
    nrows += _wx_sensor_row("BME680", bBME680ON, bme680_found);
    nrows += _wx_sensor_row("BMP280", bBMPON, bmx_found);
    #if defined(ENABLE_BMP390)
    nrows += _wx_sensor_row("BMP390", bBMP3ON, bmp3_found);
    #endif
    #if defined(ENABLE_INA226)
    nrows += _wx_sensor_row("INA226", bINA226ON, ina226_found);
    #endif
    nrows += _wx_sensor_row("LPS33 (RAK)", bLPS33, true);
    nrows += _wx_sensor_row("MCU811", bMCU811ON, mcu811_found);
    #if defined(ENABLE_SHT21)
    nrows += _wx_sensor_row("SHT21", bSHT21ON, sht21_found);
    #endif
    #if defined(ENABLE_LTR390)
    if (bUVON)
    {
        float fuv = 0.0f;
        if (wxMeanGet(&wx_uv_mean, &fuv))
            web_client.printf("<tr><td>UV (LTR390)</td><td>%s, UVI %.1f, mean %.1f</td></tr>\n", (ltr390_found ? "found" : "error"), wx_uv_last, fuv);
        else
            web_client.printf("<tr><td>UV (LTR390)</td><td>%s, UVI %.1f</td></tr>\n", (ltr390_found ? "found" : "error"), wx_uv_last);
        nrows++;
    }
    #endif
    if (bONEWIRE)
    {
        web_client.printf("<tr><td>1-Wire / DHT</td><td>DS18B20, DHT%i on GPIO %i</td></tr>\n", meshcom_settings.node_dht_type, meshcom_settings.node_owgpio); // SENS-05(c): DHT11 or DHT22 (--dht)
        nrows++;
    }
    if (nrows == 0)
        web_client.println("<tr><td>Sensors</td><td>none enabled</td></tr>");
    // WEB-UI-02: a value row shows only when a sensor that delivers it is switched on
    bool wxSht = false, wxAht = false, wxB390 = false;
    #if defined(ENABLE_SHT21)
    wxSht = bSHT21ON;
    #endif
    #if defined(ENABLE_AHT20)
    wxAht = bAHT20ON;
    #endif
    #if defined(ENABLE_BMP390)
    wxB390 = bBMP3ON;
    #endif
    const bool wxPress = bBMPON || bBMEON || bBME680ON || wxB390 || bLPS33;
    const bool wxTemp  = wxPress || wxSht || wxAht;
    const bool wxHum   = bBMEON || bBME680ON || wxSht || wxAht;
    // the air format carries one I2C and one 1-Wire temperature; the offsets are --tempoff in / out
    // TEMP-DISP-01: "--" after a failed read, not the stale value
    char ct[12], ct2[12];
    if (wxTemp)
        web_client.printf("<tr><td>Temperature (I2C)</td><td>%s &deg;C</td></tr>\n", tempReadingText(ct, sizeof(ct), node_temp_ok, meshcom_settings.node_temp));
    if (bONEWIRE)
        web_client.printf("<tr><td>Tout (1-Wire)</td><td>%s &deg;C</td></tr>\n", tempReadingText(ct2, sizeof(ct2), node_temp2_ok, meshcom_settings.node_temp2));
    if (wxHum)
        web_client.printf("<tr><td>Humidity</td><td>%.1f%% rH</td></tr>\n", meshcom_settings.node_hum);
    if (wxPress)
    {
        // Right after boot there is no pressure reading yet (first WX read ~50 s); say so instead
        // of "0.0 hPa" and "altitude unknown" while the altitude is known.
        if (meshcom_settings.node_press <= 0.0f)
        {
            web_client.print("<tr><td>QFE</td><td>waiting for the first reading</td></tr>\n");
            web_client.print("<tr><td>QNH</td><td>waiting for the first reading</td></tr>\n");
        }
        else
        {
            web_client.printf("<tr><td>QFE</td><td>%.1f hPa</td></tr>\n", meshcom_settings.node_press);
            if (meshcom_settings.node_press_asl > 0.0f)
                web_client.printf("<tr><td>QNH</td><td>%.1f hPa</td></tr>\n", meshcom_settings.node_press_asl);
            else
                web_client.print("<tr><td>QNH</td><td>not set (altitude unknown)</td></tr>\n");
        }
        // GPS nodes: the node altitude; nodes without GPS: the barometric altitude when a base exists, else the stored altitude
        int altAsl = bGPSON ? nodeAltNow() : ((baroBaseKnown() && meshcom_settings.node_press_alt != 0) ? meshcom_settings.node_press_alt : nodeAltNow());
        if (altKnown(altAsl))
            web_client.printf("<tr><td>Altitude asl</td><td>%i m</td></tr>\n", altAsl);
        else
            web_client.print("<tr><td>Altitude asl</td><td>not set</td></tr>\n");
    }
    if (bBME680ON)
        web_client.printf("<tr><td>Gas</td><td>%.1f kOhm</td></tr>\n", meshcom_settings.node_gas_res);
    if (bMCU811ON)
        web_client.printf("<tr><td>eCO2</td><td>%.1f ppm</td></tr>\n", meshcom_settings.node_co2);
    #if defined(NTC_PIN) && defined(FAN_CTRL) // BOARD_TBEAM_1W
    web_client.printf("<tr><td>NTC / FAN %s</td><td>%.1f &deg;C</td></tr>\n", digitalRead(FAN_CTRL) ? "on" : "off", meshcom_settings.node_ntctemp);
    #endif
    web_client.println("</table>");
    webTempCard();   // WEB-UI-02: offsets next to the temperatures (Telemetry card: Position page, POSFRAME-BUILDER D15)
    webAprsWxCard();      // ESP32 only (empty elsewhere)
    web_client.println("</div>");
    web_client.println(); // The HTTP response ends with another blank line
}

#endif
