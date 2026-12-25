// T-Deck Pro part of the GPS driver (src/ui_common/peri_gps.cpp): satellite message for the
// sky plot, sky table lock and feed.
#include "utilities.h"
#include "peripheral.h"
#include "../gps_skyplot.h"

// The GPS page reads the parser that the main loop feeds (WZ_GPS_Feed); gps_task stays suspended on this board, two
// readers of one port would split the sentences. Should it run again: the lock guards the sky table, gps_task writes, LVGL loop reads. A spinlock, not a mutex: gps_task is
// suspended from outside (exit3). A suspended mutex holder would block the loop forever; inside a
// critical section the holder cannot be switched out before it leaves, so the lock is never held by
// a suspended task. Sections are short (one GSV sentence or one 40-slot copy).
static portMUX_TYPE gps_sky_mux = portMUX_INITIALIZER_UNLOCKED;
static bool gps_sky_lock_set = false;
static void gps_sky_lock(void)   { taskENTER_CRITICAL(&gps_sky_mux); }
static void gps_sky_unlock(void) { taskEXIT_CRITICAL(&gps_sky_mux); }

static void gps_sky_ready(HardwareSerial &port)
{
    // GSV on UART1 (UBX-CFG-VALSET, RAM layer only) for the sky plot; ACK not awaited
    static const uint8_t gsv_on[] = {0xB5, 0x62, 0x06, 0x8A, 0x09, 0x00, 0x00, 0x01, 0x00, 0x00,
                                     0xC5, 0x00, 0x91, 0x20, 0x01, 0x11, 0xFE};
    port.write(gsv_on, sizeof(gsv_on));

    if(!gps_sky_lock_set)
    {
        gpsSkySetLock(gps_sky_lock, gps_sky_unlock);
        gps_sky_lock_set = true;
    }
}

// No L76K probe: this board takes the u-blox path only.
const GpsBoard gps_board_deckpro = {&SerialGPS, BOARD_GPS_RXD, BOARD_GPS_TXD, 38400,
                                    nullptr, gps_sky_ready, gpsSkyFeed};
