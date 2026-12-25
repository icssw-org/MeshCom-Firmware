// GPS driver shared by T-Deck Pro and T5 e-paper, see peri_gps.h.
#include "peri_gps.h"

#include <TinyGPS++.h>

#include "gps_protocol.h"
#include "mesh_log.h"

// loop_functions.h must come before loop_functions_extern.h
#include "loop_functions.h"
#include "loop_functions_extern.h"

extern TinyGPSPlus gps;   // the one object, owned by gps_functions.cpp

#define GPS_PRIORITY (configMAX_PRIORITIES - 1)

static GpsBoard gps_board = {};
static TaskHandle_t gps_handle = NULL;
static double gps_lat=0, gps_lng=0, gps_altitude=0, gps_speed=0;
static uint16_t gps_year=0;
static uint8_t gps_month=0, gps_day=0, gps_fix=0;
static uint8_t gps_hour=0, gps_minute=0, gps_second=0;
static uint32_t gps_vsat=0;
static int gps_hdop=0;

static void displayInfo(void);

bool gps_init(const GpsBoard &board)
{
    gps_board = board;
    HardwareSerial &port = *gps_board.serial;

    bool result = false;
    if(gps_board.probe)
        result = gps_board.probe(port, gps_board.rxPin, gps_board.txPin);
    if(!result) {
        // Set u-blox m10q gps baudrate 38400
        port.begin(gps_board.baud, SERIAL_8N1, gps_board.rxPin, gps_board.txPin);
        result = gps_protocol_GPS_Recovery(port);
        if (!result) {
            port.updateBaudRate(9600);
            result = gps_protocol_GPS_Recovery(port);
            if (!result) {
                mlog('E', "gps.fail why=connect");
            }
            port.updateBaudRate(gps_board.baud);
        }
    }
    if(result) {
        if(gps_board.ready)
            gps_board.ready(port);
        gps_task_create();
    }
    return result;
}

static void gps_task(void *param)
{
    (void)param;
    HardwareSerial &port = *gps_board.serial;

    while(1)
    {
        while (port.available()) {
            int c = port.read();
            if(gps_board.feed)
                gps_board.feed((char)c, millis());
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
    gps_task_suspend();
}

// A NULL handle means "the calling task" to FreeRTOS: without the check, a board whose
// GPS did not answer would suspend the main loop.
void gps_task_suspend(void)
{
    if(gps_handle != NULL)
        vTaskSuspend(gps_handle);
}

void gps_task_resume(void)
{
    if(gps_handle != NULL)
        vTaskResume(gps_handle);
}

uint32_t gps_get_charsProcessed(void)
{
    return gps.charsProcessed();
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

void ui_gps_task_suspend(void) { gps_task_suspend(); }
void ui_gps_task_resume(void) { gps_task_resume(); }
void ui_gps_get_data(uint16_t *year, uint8_t *month, uint8_t *day) { gps_get_data(year, month, day); }
void ui_gps_get_time(uint8_t *hour, uint8_t *minute, uint8_t *second) { gps_get_time(hour, minute, second); }
void ui_gps_get_speed(double *speed) { gps_get_speed(speed); }

static void displayInfo(void)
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
