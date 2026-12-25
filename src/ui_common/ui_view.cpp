// Texts that every T-Deck shows, see ui_view.h.
#include <Arduino.h>
#include "ui_view.h"
#include "clock_valid.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "posinfo_next.h"   // POSINFO-NEXT-01: clamped NEXT countdown
#include "time_functions.h"

void uiTimeOrAge(uint16_t age_min, char *out, size_t outlen)
{
    if (!mcClockYearValid(meshcom_settings.node_date_year, mcBuildYear(__DATE__)))
    {
        snprintf(out, outlen, "%um", (unsigned)age_min);
        return;
    }

    // getUnixClock() is the raw UTC epoch; the screen shows local time.
    // float->uint32_t is undefined for a negative utcoff, hence the int32_t step.
    uint32_t local_now = getUnixClock() + (uint32_t)(int32_t)(meshcom_settings.node_utcoff * 3600.0);
    uint32_t age_s = (uint32_t)age_min * 60u;
    uint32_t local_epoch = (local_now > age_s) ? (local_now - age_s) : 0;

    String s = convertUNIXtoString(local_epoch);
    snprintf(out, outlen, "%s", s.substring(11, 16).c_str());
}

bool uiMhRow(int idx, uint16_t now_min, UiMhRow *row)
{
    NbrMhView v;
    if (!nbrMhGet(nbrMatrix, idx, now_min, &v))
        return false;

    snprintf(row->call, sizeof(row->call), "%s", v.call);
    uiTimeOrAge(v.age_min, row->time, sizeof(row->time));
    snprintf(row->type, sizeof(row->type), "%s", nbrPayloadTypeName(v.plt));
    snprintf(row->hw, sizeof(row->hw), "%s", nbrHardwareName(v.hw));

    if (v.rssi == NBR_MH_RSSI_UNKNOWN)
        snprintf(row->rssi, sizeof(row->rssi), "   -");
    else
        snprintf(row->rssi, sizeof(row->rssi), "%4d", (int)v.rssi);

    if (v.snr == NBR_SNR_UNKNOWN)
        snprintf(row->snr, sizeof(row->snr), "   -");
    else
        snprintf(row->snr, sizeof(row->snr), "%4d", (int)v.snr);

    snprintf(row->count, sizeof(row->count), "%4u", (unsigned)v.ncnt);
    return true;
}

void uiTrackText(char *out, size_t outlen, bool nextOwnLine)
{
    const int pos_seconds = posinfoNextSeconds(millis(), (uint32_t)posinfo_timer, (uint32_t)posinfo_interval);

    char cDatum[20];
    snprintf(cDatum, sizeof(cDatum), "%04i-%02i-%02i",
        meshcom_settings.node_date_year,
        meshcom_settings.node_date_month,
        meshcom_settings.node_date_day);
    char cZeit[20];
    snprintf(cZeit, sizeof(cZeit), "%02i:%02i:%02i",
        meshcom_settings.node_date_hour,
        meshcom_settings.node_date_minute,
        meshcom_settings.node_date_second);

    // without GPS or without a fix
    if (!bGPSON || !posinfo_fix)
    {
        snprintf(out, outlen, "%s %s %i\n%s\nDATE :%s\nTIME :%s\nLAT  :%08.4lf %c\nLON  :%08.4lf %c\nALT  :%i m\nAGE  :%u\nSAT  :%u",
            bGPSON ? "GPS  :on" : "GPS  :off",
            posinfo_fix ? "fix" : "nofix",
            (int)fposinfo_hdop,
            bDisplayTrack ? "TRACK:on" : "TRACK:off",
            cDatum,
            cZeit,
            meshcom_settings.node_lat,
            meshcom_settings.node_lat_c,
            meshcom_settings.node_lon,
            meshcom_settings.node_lon_c,
            meshcom_settings.node_alt,
            (unsigned)posinfo_age,
            (unsigned)posinfo_satcount);
        return;
    }

    // with a fix: the lines around the RATE line
    char first[32];
    char last[64];
    char rate[48];
    if (bDisplayTrack)
    {
        snprintf(first, sizeof(first), "DIST :%.0lf m", posinfo_distance);
        snprintf(last, sizeof(last), "DIR  :old %.0lf\nDIR  :new %.0lf", posinfo_last_direction, posinfo_direction);
    }
    else
    {
        snprintf(first, sizeof(first), "ALT  :%i", meshcom_settings.node_alt);
        snprintf(last, sizeof(last), "SAT  :%u\nDIR  :%.0lf", (unsigned)posinfo_satcount, posinfo_direction);
    }

    if (nextOwnLine)
        snprintf(rate, sizeof(rate), "RATE :%4lisec\nNEXT :%isec", posinfo_interval, pos_seconds);
    else if (bDisplayTrack)
        snprintf(rate, sizeof(rate), "RATE :%4li %4isec", posinfo_interval, pos_seconds);
    else
        snprintf(rate, sizeof(rate), "RATE :%4li %isec", posinfo_interval, pos_seconds);

    snprintf(out, outlen, "%s fix %i\nDATE :%s\nTIME :%s\nLAT  :%08.4lf %c\nLON  :%08.4lf %c\n%s\n%s\n%s",
        bDisplayTrack ? "TRACK:on" : "GPS  :on",
        (int)fposinfo_hdop,
        cDatum,
        cZeit,
        meshcom_settings.node_lat,
        meshcom_settings.node_lat_c,
        meshcom_settings.node_lon,
        meshcom_settings.node_lon_c,
        first,
        nextOwnLine ? last : rate,
        nextOwnLine ? rate : last);
}
