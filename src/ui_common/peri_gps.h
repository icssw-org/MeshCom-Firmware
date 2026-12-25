// GPS driver shared by T-Deck Pro and T5 e-paper (both u-blox on the same pins).
// What differs between the boards is passed to gps_init() in a GpsBoard.
// Do not include utilities.h or peripheral.h here or in peri_gps.cpp: the T5 build has
// -I src/t-deck-pro and would silently take the T-Deck Pro headers.
#pragma once

#include <Arduino.h>

struct GpsBoard
{
    HardwareSerial *serial;
    int rxPin;
    int txPin;
    uint32_t baud;                                  // u-blox m10q rate; 9600 is tried too
    bool (*probe)(HardwareSerial &, int, int);      // optional: tried before the u-blox path (T5: L76K)
    void (*ready)(HardwareSerial &);                // optional: module found, before the task starts
    void (*feed)(char c, uint32_t now_ms);          // optional: gets every received byte
};

bool gps_init(const GpsBoard &board);
void gps_task_create(void);
void gps_task_suspend(void);                        // no-op without a task
void gps_task_resume(void);                         // no-op without a task
void gps_values_update(void);                       // takes the values of the getters below from the parser
uint32_t gps_get_charsProcessed(void);
void gps_get_coord(double *lat, double *lng, double *alt);
void gps_get_data(uint16_t *year, uint8_t *month, uint8_t *day);
void gps_get_time(uint8_t *hour, uint8_t *minute, uint8_t *second);
void gps_get_satellites(uint32_t *vsat, int *hdop);
void gps_get_speed(double *speed);
void gps_get_fix(uint8_t *fix);

// screen wrappers that are the same on both boards; C linkage as in ui_deckpro_port.h
extern "C" {
void ui_gps_task_suspend(void);
void ui_gps_task_resume(void);
void ui_gps_get_data(uint16_t *year, uint8_t *month, uint8_t *day);
void ui_gps_get_time(uint8_t *hour, uint8_t *minute, uint8_t *second);
void ui_gps_get_speed(double *speed);
}
