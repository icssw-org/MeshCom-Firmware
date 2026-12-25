#include "configuration.h"
#include "mesh_log.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"

#include <Arduino.h>
#include <Wire.h>               


#if defined(ENABLE_RTC)

#include <rtc_functions.h>
#include <num_parse.h>
#include "i2c_bus.h"
#include "clock_valid.h"

DateTime now;

// judged on every read of the chip into `now`, so a write turns it true without a reboot.
static bool s_rtcTimeOk = false;

static void rtcReadNow();

bool rtcTimeValid()
{
    return bRTCON && s_rtcTimeOk;
}

// IDEE-08: remember whether the chip now holds a GPS/NTP time; save only on change.
static void rtcNoteSource(bool fromGpsNtp)
{
    if (meshcom_settings.node_rtctrust != fromGpsNtp)
    {
        meshcom_settings.node_rtctrust = fromGpsNtp;
        save_settings();
    }
}

#if defined (BOARD_TBEAM_V3)
    RTC_PCF8563 rtc;
#elif defined (BOARD_T5_EPAPER)
    extern RTC_PCF8563 rtc;
#else
    RTC_DS3231 rtc; 
#endif


char daysOfTheWeek[7][12] = {"Sunday", "Monday", "Tuesday", "Wednesday", "Thursday", "Friday", "Saturday"};

static void rtcReadNow()
{
    now = rtc.now();
    s_rtcTimeOk = mcClockYearValid(now.year(), mcBuildYear(__DATE__));
}

bool setupRTC()
{  
    #if defined(BOARD_TBEAM_V3) || defined(BOARD_E22_S3)
        Wire.end();
        i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
    #endif

    if (!rtc.begin(&Wire))
    {
        mlog('W', "clock.fail what=rtc why=not_found");
        Serial.flush();
        s_rtcTimeOk = false;
        return false;
    }

    const bool lostPower = rtc.lostPower();
    if (lostPower)
    {
        mlog('W', "clock.fail what=rtc why=lost_power");
        // When time needs to be set on a new device, or after a power loss, the
        // following line sets the RTC to the date & time this sketch was compiled
        rtc.adjust(DateTime(2014, 1, 1, 0, 0, 0));
        // This line sets the RTC with an explicit date & time, for example to set
        // January 21, 2014 at 3am you would call:
        // rtc.adjust(DateTime(2014, 1, 21, 3, 0, 0));
    }

    // When time needs to be re-set on a previously configured device, the
    // following line sets the RTC to the date & time this sketch was compiled
    // rtc.adjust(DateTime(F(__DATE__), F(__TIME__)));
    // This line sets the RTC with an explicit date & time, for example to set
    // January 21, 2014 at 3am you would call:
    // rtc.adjust(DateTime(2014, 1, 21, 3, 0, 0));


    bRTCON = true;

    rtcReadNow();
    if (lostPower)
        s_rtcTimeOk = false;

    return true;
}


bool loopRTC()
{
    if(!bRTCON)
        return false;

    #if defined(BOARD_TBEAM_V3) || defined(BOARD_E22_S3)
        Wire.end();
        i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
    #endif

    rtcReadNow();

    return true;
}

void setRTCNow(String strDate, bool fromGpsNtp)
{
    #if defined(BOARD_TBEAM_V3) || defined(BOARD_E22_S3)
        Wire.end();
        i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
    #endif

    const char *ds = strDate.c_str();
    size_t dn = strlen(ds);
    mcTrimSpan(&ds, &dn);

    McDateTime dt;
    if(!mcParseDotDateTime(ds, dn, &dt))
    {
        mlog('W', "clock.skip src=rtc why=format");
        return;
    }

    rtc.adjust(DateTime(dt.y, dt.mo, dt.d, dt.h, dt.mi, dt.s));
    rtcNoteSource(fromGpsNtp);

    rtcReadNow();
}

void setRTCNow(int year, int month, int day, int hour, int minute, int second, bool fromGpsNtp)
{
    #if defined(BOARD_TBEAM_V3) || defined(BOARD_E22_S3)
        Wire.end();
        i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
    #endif

    rtc.adjust(DateTime(year, month, day, hour, minute, second));
    rtcNoteSource(fromGpsNtp);

    rtcReadNow();
}

DateTime getRTCNow()
{
    return now;
}

String getStringRTCNow()
{
    char cdate[40];
    snprintf(cdate, sizeof(cdate), "%02i.%02i.%i %02i:%02i:%02i", now.day(), now.month(), now.year(), now.hour(), now.minute(), now.second());
    
    String strDate = cdate;

    return strDate;
}
#else

bool rtcTimeValid()
{
    return false;
}

#endif
