#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // web GUI is reachable over Ethernet only on nRF52
#include "web_page_common.h"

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
    _create_meshcom_subheader("WX Information");
    web_client.println("<div id=\"content_inner\">");
    web_client.println("<table class=\"table mw-600\">");
    web_client.println("<thead><tr class=\"font-bold\"><td>Item</td><td>Value</td></tr></thead>");
    // sensors, alphabetical as the setup Sensors card (WEB-UI-02, operator 2026-12-12)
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
    if (nrows > 0)  // WEB-UI-02: without an enabled sensor the value rows would only show 0.0
    {
        web_client.printf("<tr><td>Temperature swap</td><td>%s</td></tr>\n", (meshcom_settings.node_temp_swap ? "on" : "off")); // TEMP-SWAP-01
        // the air format carries one I2C and one 1-Wire temperature; the offsets are --tempoff in / out
        web_client.printf("<tr><td>Temperature (I2C)</td><td>%.1f &deg;C</td></tr>\n", meshcom_settings.node_temp);
        web_client.printf("<tr><td>Tout (1-Wire)</td><td>%.1f &deg;C</td></tr>\n", meshcom_settings.node_temp2);
        web_client.printf("<tr><td>Humidity</td><td>%.1f%% rH</td></tr>\n", meshcom_settings.node_hum);
        web_client.printf("<tr><td>QFE</td><td>%.1f hPa</td></tr>\n", meshcom_settings.node_press);
        web_client.printf("<tr><td>QNH</td><td>%.1f hPa</td></tr>\n", meshcom_settings.node_press_asl);
        web_client.printf("<tr><td>Altitude asl</td><td>%i m</td></tr>\n", meshcom_settings.node_press_alt);
        web_client.printf("<tr><td>Gas</td><td>%.1f kOhm</td></tr>\n", meshcom_settings.node_gas_res);
        web_client.printf("<tr><td>eCO2</td><td>%.1f ppm</td></tr>\n", meshcom_settings.node_co2);
    }
    #if defined(NTC_PIN) && defined(FAN_CTRL) // BOARD_TBEAM_1W
    web_client.printf("<tr><td>NTC / FAN %s</td><td>%.1f &deg;C</td></tr>\n", digitalRead(FAN_CTRL) ? "on" : "off", meshcom_settings.node_ntctemp);
    #endif
    web_client.println("</table></div>");
    web_client.println(); // The HTTP response ends with another blank line
}

#endif
