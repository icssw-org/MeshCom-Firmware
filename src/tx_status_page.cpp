// tx_status_page.cpp -- see tx_status_page.h.
#include <Arduino.h>
#include <configuration.h>

#if HAS_TX_STATUS_PAGE

#include <U8g2lib.h>

#include "crc32_util.h"
#include "loop_functions.h"          // sendDisplayHead(), oledInvalidate()
#include "loop_functions_extern.h"   // bDisplayOff, bDisplayIsOff, bDisplayTrack, bDisplayDirty, pageHold
#include "tx_status_page.h"

extern U8G2 *u8g2;

// TX_STATUS_PAGE_NARROW (variant flag): a 64x32 panel shown as a window of the 128x64 buffer.
#if defined(TX_STATUS_PAGE_NARROW)
static const int TXS_PAGE_COLS = 10, TXS_PAGE_ROWS = 3, TXS_PAGE_X = 36;
static const uint8_t TXS_PAGE_Y[TXS_PAGE_ROWS] = {42, 52, 62};
#else
static const int TXS_PAGE_COLS = TXS_COLS, TXS_PAGE_ROWS = TXS_ROWS, TXS_PAGE_X = 0;
static const uint8_t TXS_PAGE_Y[TXS_PAGE_ROWS] = {10, 23, 33, 43, 62};
#endif

static TxStatusPage s_page;
static uint32_t s_crc;       // the buffer as we drew it: a different one means somebody else drew
static uint32_t s_checked;   // millis() of the last poll

static_assert(sizeof(s_page) + sizeof(s_crc) + sizeof(s_checked) <= 160, "static RAM budget");

static uint32_t bufferCrc(void)
{
    return crc32_buf(u8g2->getBufferPtr(),
                     (size_t)u8g2->getBufferTileHeight() * (size_t)u8g2->getBufferTileWidth() * 8u);
}

static void draw(void)
{
    char lines[TXS_ROWS][TXS_COLS + 1];
    txStatusLayout(s_page, TXS_PAGE_COLS, TXS_PAGE_ROWS, lines);

    u8g2->firstPage();
    do
    {
        u8g2->setFont(u8g2_font_6x10_tf);
        for (int i = 0; i < TXS_PAGE_ROWS - 1; i++)
            u8g2->drawStr(TXS_PAGE_X, TXS_PAGE_Y[i], lines[i]);   // Latin-1 bytes, as the message display
#if !defined(TX_STATUS_PAGE_NARROW)
        u8g2->setFont(u8g2_font_10x20_mr);                        // ASCII state word, already linked by DisplayPong
#endif
        u8g2->drawStr(TXS_PAGE_X, TXS_PAGE_Y[TXS_PAGE_ROWS - 1], lines[TXS_PAGE_ROWS - 1]);
    } while (u8g2->nextPage());

    s_crc = bufferCrc();
    oledInvalidate();   // the next normal frame must be transferred again
}

void txStatusPageSent(uint32_t msg_id, const char *dst, const char *text, bool dm, MsgOrigin origin, bool kiss)
{
    if (!txStatusWanted(origin, kiss, text))
        return;
    txStatusNote(s_page, msg_id, dst, text, dm);
    s_checked = millis() - 200;   // draw on the next pass
}

void txStatusPageSuperseded(void)
{
    txStatusSupersede(s_page);
}

bool txStatusPageOnScreen(void)
{
    return s_page.visible;
}

void txStatusPageLoop(void)
{
    if (s_page.id == 0 || u8g2 == NULL)
        return;

    const uint32_t now = millis();
    if ((uint32_t)(now - s_checked) < 200)
        return;
    s_checked = now;

    TxStatusInputs in;
    in.now = now;
    in.status = ownMsgStatusGet(s_page.id);
    in.displayOff = bDisplayOff || bDisplayIsOff;
    in.busy = pageHold > 0 && !bDisplayTrack;   // track mode never counts pageHold down
    in.overdrawn = s_page.visible && bufferCrc() != s_crc;

    switch (txStatusStep(s_page, in))
    {
    case TXS_DRAW:
        draw();
        break;
    case TXS_LEAVE:
        if (bDisplayTrack)
            bDisplayDirty = true;    // the track page rebuilds on the next clock pass
        else
            sendDisplayHead(true);
        break;
    default:
        break;
    }
}

#endif // HAS_TX_STATUS_PAGE
