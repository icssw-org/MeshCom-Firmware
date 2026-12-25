
#include "utilities.h"
#include "peripheral.h"
#include <TinyGPS++.h>
#include "mesh_log.h"

#include "loop_functions.h"
#include "loop_functions_extern.h"

// DRY-Kampagne D4-01/02: setupGPS()/GPS_Recovery() sind nach
// src/ui_common/gps_protocol.cpp ausgelagert -- siehe dort fuer die
// Begruendung und den Zwilling src/t5-epaper/peri_gps.cpp.
#include "../ui_common/gps_protocol.h"
#include "../gps_skyplot.h"

/* clang-format off */

extern TinyGPSPlus gps;
void displayInfo();

static TaskHandle_t gps_handle;
// Guards the sky table: gps_task writes, LVGL loop reads. A spinlock, not a mutex: gps_task is
// suspended from outside (exit3). A suspended mutex holder would block the loop forever; inside a
// critical section the holder cannot be switched out before it leaves, so the lock is never held by
// a suspended task. Sections are short (one GSV sentence or one 40-slot copy).
static portMUX_TYPE gps_sky_mux = portMUX_INITIALIZER_UNLOCKED;
static bool gps_sky_lock_set = false;
static void gps_sky_lock(void)   { taskENTER_CRITICAL(&gps_sky_mux); }
static void gps_sky_unlock(void) { taskEXIT_CRITICAL(&gps_sky_mux); }
static double gps_lat=0, gps_lng=0, gps_altitude=0, gps_speed=0;
static uint16_t gps_year=0;
static uint8_t gps_month=0, gps_day=0, gps_fix=0;
static uint8_t gps_hour=0, gps_minute=0, gps_second=0;
static uint32_t gps_vsat=0;
static int gps_hdop=0;

bool gps_init(void)
{
    bool result = false;
    // L76K GPS USE 9600 BAUDRATE
    // result = gps_protocol_setupGPS(SerialGPS, BOARD_GPS_RXD, BOARD_GPS_TXD);
    if(!result) {
        // Set u-blox m10q gps baudrate 38400
        SerialGPS.begin(38400, SERIAL_8N1, BOARD_GPS_RXD, BOARD_GPS_TXD);
        result = gps_protocol_GPS_Recovery(SerialGPS);
        if (!result) {
            SerialGPS.updateBaudRate(9600);
            result = gps_protocol_GPS_Recovery(SerialGPS);
            if (!result) {
                mlog('E', "gps.fail why=connect");
                result = false;
            }
            SerialGPS.updateBaudRate(38400);
        }
    }
    if(result) {
        // GSV on UART1 (UBX-CFG-VALSET, RAM layer only) for the sky plot; ACK not awaited
        static const uint8_t gsv_on[] = {0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 0x00, 0x01, 0x00, 0x00,
                                         0xC5, 0x00, 0x91, 0x20, 0x01, 0x11, 0xFE};
        SerialGPS.write(gsv_on, sizeof(gsv_on));

        if(!gps_sky_lock_set)
        {
            gpsSkySetLock(gps_sky_lock, gps_sky_unlock);
            gps_sky_lock_set = true;
        }
        gps_task_create();
    }
    return result;
}

void gps_task(void *param)
{
    while(1)
    {
        //while (Serial.available()) {
        //    SerialGPS.write(Serial.read());
        //}

        while (SerialGPS.available()) {
            int c = SerialGPS.read();
            // Serial.write(c);
            gpsSkyFeed((char)c, millis());
            if (gps.encode(c)) {
                displayInfo();
            }
        }

        if (millis() > 30000 && gps.charsProcessed() < 10) {
            mlog('E', "gps.fail why=no_answer what=wiring");
            delay(1000);
        }
        delay(1);
    }
}

void gps_task_create(void)
{
    xTaskCreate(gps_task, "gps_task", 1024 * 3, NULL, GPS_PRIORITY, &gps_handle);
    vTaskSuspend(gps_handle);
}

void gps_task_suspend(void)
{
    vTaskSuspend(gps_handle);
}

void gps_task_resume(void)
{
    vTaskResume(gps_handle);
}

void gps_get_coord(double *lat, double *lng, double *alt)
{
    *lat = gps_lat;
    *lng = gps_lng;
    *alt = gps_altitude;
}

void gps_get_data(uint16_t *year, uint8_t *month, uint8_t *day)
{
    *year = gps_year;
    *month = gps_month;
    *day = gps_day;
}

void gps_get_time(uint8_t *hour, uint8_t *minute, uint8_t *second)
{
    *hour = gps_hour;
    *minute = gps_minute;
    *second = gps_second;
}

void gps_get_satellites(uint32_t *vsat, int *hdop)
{
    *vsat = gps_vsat;   // Visible Satellites
    *hdop = gps_hdop;
}

void gps_get_speed(double *speed)
{
    *speed = gps_speed;
}

void gps_get_fix(uint8_t *fix)
{
    *fix = gps_fix;
}

/* clang-format on */
void displayInfo()
{

    gps_fix = 1;

    if (gps.location.isValid())
    {
        gps_lat = gps.location.lat();
        gps_lng = gps.location.lng();
        gps_altitude = (int)gps.altitude.meters();
        if(gps_altitude < 0)
            gps_altitude = 0;

    }
    else
    {
    
        gps_fix = 0;
    }

    if (gps.date.isValid())
    {
        gps_year = gps.date.year();
        gps_month = gps.date.month();
        gps_day = gps.date.day();

    }
    else
    {

        gps_fix = 0;
    }

    if (gps.time.isValid())
    {
        gps_hour = gps.time.hour();
        gps_minute = gps.time.minute();
        gps_second = gps.time.second();

    }
    else
    {
            
        gps_fix = 0;
    }

    if(gps.satellites.isValid())
    {
        gps_vsat = gps.satellites.value();
        gps_hdop = gps.hdop.value();

    }
    else
    {
            
        gps_vsat = 0;
        gps_hdop = 9999;
        gps_fix = 0;
    }

    if(gps.speed.isValid())
    {
        gps_speed = gps.speed.kmph();

    }
    else
    {
            
        gps_speed = 0;
        gps_fix = 0;
    }

    if(iGPSDEBUG > 0)
    {
        char pos[32] = "INVALID", day[16] = "INVALID", utc[16] = "INVALID", vsat[12] = "INVALID", spd[16] = "INVALID";
        if(gps.location.isValid())
            snprintf(pos, sizeof(pos), "%.6f,%.6f", gps_lat, gps_lng);
        if(gps.date.isValid())
            snprintf(day, sizeof(day), "%u/%u/%u", (unsigned)gps_month, (unsigned)gps_day, (unsigned)gps_year);
        if(gps.time.isValid())
            snprintf(utc, sizeof(utc), "%02u:%02u:%02u", (unsigned)gps_hour, (unsigned)gps_minute, (unsigned)gps_second);
        if(gps.satellites.isValid())
            snprintf(vsat, sizeof(vsat), "%lu", (unsigned long)gps_vsat);
        if(gps.speed.isValid())
            snprintf(spd, sizeof(spd), "%.2f", (double)gps_speed);
        mlog('D', "gps.fix pos=%s date=%s utc=%s vsat=%s spd=%s", pos, day, utc, vsat, spd);
    }
}
/* clang-format on */
/* setupGPS()/getAck()/GPS_Recovery() -- siehe src/ui_common/gps_protocol.cpp */
