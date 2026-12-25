#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "serial_command.h"
#include "printfdeb_functions.h"
#include "command_functions.h"
#include "serial_line_guard.h"
#include "debug_gate.h"  // DBG_GEN: debug lines compiled out on normal nRF52

// The one serial command reader for ESP32 and nRF52 (see serial_command.h).

// Real nRF52 builds define NRF52_SERIES; the native nRF52 test env only BOARD_RAK4630.
#if defined(NRF52_SERIES) || defined(BOARD_RAK4630)
  #define SERIAL_CMD_NRF52 1
#else
  #define SERIAL_CMD_NRF52 0
#endif

// CheckSerialConsole
static String strTextWork;
static char strText[600] = {0};
static int iTxtPos = 0;
static int iTxtLen = 0;

#ifdef UNIT_TEST
// Test-only accessors: strText/iTxtPos are otherwise file-static, with no
// header declaring them extern. UNIT_TEST is defined
// only by the native test environments, never by a firmware build, so these
// never ship. Added for test_serial_command_twin.cpp's 600-byte overflow
// case, which needs to see whether the terminator actually survived rather
// than infer it from behavior alone.
const char *test_get_strText(void) { return strText; }
int test_get_iTxtPos(void) { return iTxtPos; }
#endif

// Check capacity before writing, not after: strText[599] must stay the
// terminator once iTxtPos saturates there, or a 600-byte line with no
// NUL/CR/LF overwrites it and strlen() runs into adjacent BSS.
static void appendChar(char rd)
{
    if(iTxtPos < (int)sizeof(strText) - 1)
    {
        strText[iTxtPos] = rd;
        iTxtPos++;
    }
}

void checkSerialCommand(void)
{
#if !SERIAL_CMD_NRF52
    // SER-JUNK-01 step 2: no UART reading while the node transmits; what arrived meanwhile is discarded at TX end,
    // with the line it would have been appended to. The net console below is not affected (no UART noise there).
    static bool s_txWasBusy = false;
    const SerialTxGate gate = serialTxGateStep(serialLoraTxBusy(), &s_txWasBusy);
    if(gate == SERIAL_TX_FLUSH && Serial)
    {
        int dropped = 0;
        while(Serial.available() > 0 && dropped < 1024)
        {
            (void)Serial.read();
            dropped++;
        }
        if(dropped > 0)
        {
            printfdeb("\n...command dropped while LoRa was transmitting (%d byte(s)), please send it again\n", dropped);
            memset(strText, 0x00, sizeof(strText));
            iTxtPos = 0;
        }
    }
    const bool readSerial = (gate == SERIAL_TX_READ);
#else
    const bool readSerial = true;   // no TX gate: UART noise is an ESP32 issue
#endif

    // Serial available
    if(readSerial && Serial)
    {
        // Check USB Serial input (Serial == MSerial after telnet_functions.h include)
        if(Serial.available() > 0)
        {
            char rd = (char)Serial.read();
            // Drop NUL bytes: UART RX noise (e.g. unpowered USB-UART bridge on battery
            // supply) delivers 0x00 which strlen() cannot see and wedges the parser.
            if(rd != 0x00)
            {
                printdeb(rd);   // echo to USB + net console via MSerial
                appendChar(rd);
            }
        }
    }
    // Check net console input
    #if !SERIAL_CMD_NRF52 && !defined(DISABLE_NET_CONSOLE)
    if(netConsoleAvailable())
    {
        char rd = (char)netConsoleRead();
        // Skip Telnet IAC negotiation bytes (0xFF and following 2 bytes)
        if((uint8_t)rd == 0xFF)
        {
            // Consume the 2 option bytes that follow IAC
            if(netConsoleAvailable()) netConsoleRead();
            if(netConsoleAvailable()) netConsoleRead();
        }
        else if(rd != '\r' && rd != 0x00)   // strip CR, keep LF; drop NUL (see above)
        {
            printdeb(rd);       // echo back via MSerial (server-side echo)
            appendChar(rd);
        }
    }
    #endif

    iTxtLen = strlen(strText);

    // Self-healing: normally every stored byte is non-NUL, so strlen == iTxtPos.
    // A stray NUL in the buffer breaks that invariant and would block command
    // processing forever (early return below never reaches the memset). Discard.
    if(iTxtLen != iTxtPos)
    {
        memset(strText, 0x00, sizeof(strText));
        iTxtPos = 0;
        return;
    }

    if(iTxtLen == 0)
        return;

    if(strText[0] == ':' || strText[0] == '-' || strText[0] == '{')
    {
        if(strText[iTxtLen-1] == '\n' || strText[iTxtLen-1] == '\r')
        {
            // SER-JUNK-01: a line with control bytes or invalid UTF-8 is supply/UART noise (E22 1-2 W PA spikes),
            // not typed text. Drop it whole: it must neither go out over LoRa nor run as a command.
            if(!serialLineIsClean(strText, (size_t)iTxtLen))
            {
                printfdeb("\n...input dropped: control or invalid bytes\n");
                memset(strText, 0x00, sizeof(strText));
                iTxtPos = 0;
                return;
            }

            strTextWork = strText;
            strTextWork.trim();
            snprintf(strText, sizeof(strText), "%s", strTextWork.c_str());

            strncpy(msg_text, strText, sizeof(msg_text) - 1);
            msg_text[sizeof(msg_text) - 1] = '\0';

            int inext=0;
            // N-22 / DR-10, decided per platform: static on nRF52 (4 KB loop-task stack, sendMessage() -> sendExtern()
            // runs below this), on the stack on ESP32 (roomy stack, scarce static RAM).
            #if SERIAL_CMD_NRF52
            static
            #endif
            char msg_buffer[600];
            iTxtLen = strlen(strText);
            for(int itx=0; itx<iTxtLen; itx++)
            {
                if(msg_text[itx] == 0x08 || msg_text[itx] == 0x7F)
                {
                    inext--;
                    if(inext < 0)
                        inext=0;

                    msg_buffer[inext]=0x00;
                }
                else
                {
                    msg_buffer[inext]=msg_text[itx];
                    msg_buffer[inext+1]=0x00;
                    inext++;

                    // buffer size reached
                    if(inext > (int)sizeof(msg_buffer)-2)
                        break;
                }
            }

            if(strText[0] == ':' && strText[1] == ':')
            {
                // BP-01: origin serial -- the notice comes back on the console.
                setMsgOrigin(ORIGIN_SERIAL);
                (void)sendMessage(msg_buffer, inext);
                setMsgOrigin(ORIGIN_NONE);
            }
            else
                if(strText[0] == '-' && strText[1] == '-')
                    commandAction(msg_buffer, isPhoneReady, false);
                else
                    printfdeb("\n...wrong command %s\n", strText);

            memset(strText, 0x00, sizeof(strText));
            iTxtPos = 0;
        }
    }
    else
    {
        if(DBG_GEN)
        {
            if(strText[0] != '\n' && strText[0] != '\r')
            {
                printfdeb("MSG:%02X..not sent\n", (unsigned char)strText[0]);
            }
        }

        memset(strText, 0x00, sizeof(strText));
        iTxtPos = 0;
    }
}
