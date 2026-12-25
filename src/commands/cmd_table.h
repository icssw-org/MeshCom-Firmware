// The command table: one row per command name, one handler per command.
//
// How a line runs (commandAction() in src/command_functions.cpp): gates and production lock, then the on/off table
// (COMMAND_TOGGLES), then the rows below, then cmdReply(). The first row that matches wins, so the order matters only
// between rows that can match the same input ("bl" and "bl mode "); test/golden/toggle_table_lint.py checks those.
//
// A new command: write the handler in the family file, add its row there, add a case to test/cmd_golden/corpus/.
#ifndef _CMD_TABLE_H_
#define _CMD_TABLE_H_

#include <stdint.h>

// One command line on its way through handler and reply. A handler sets the want... flags for what is sent back
// afterwards; one reply per line, in the order of cmdReply().
struct CmdCtx
{
    char *msg;                    // the whole line with the leading "--", trimmed, 299 characters at most
    bool ble;                     // from the phone (BLE or App Link)
    bool handled = false;         // done, no reply needed; without it and without a want... flag: "wrong command"
    bool wantTelemetry = false;
    bool wantWeather = false;
    bool wantIo = false;
    bool wantInfo = false;
    bool wantPos = false;
    bool wantPosText = false;     // with wantPos: also the text block on the console
    bool wantSens = false;        // from here on: JSON registers for the phone only
    bool wantWifi = false;
    bool wantNode = false;
    bool wantAnalog = false;
};

enum CmdEnd : uint8_t
{
    CMD_DONE,   // finished, nothing more is sent
    CMD_TAIL    // go on to cmdReply()
};

// How a name is compared (src/command_match.h): "pos" is the word, alone or followed by a space and more; "setalt " with
// its space takes the rest of the line as the argument.
struct CmdRow
{
    const char *name;
    CmdEnd (*run)(CmdCtx &ctx);
};

// One list per family file, ended by a row without a name.
extern const CmdRow CMD_ROWS_RADIO[], CMD_ROWS_MESH[], CMD_ROWS_POSITION[], CMD_ROWS_APRS[], CMD_ROWS_DISPLAY[],
    CMD_ROWS_SENSORS[], CMD_ROWS_IO[], CMD_ROWS_NETWORK[], CMD_ROWS_SERVICES[], CMD_ROWS_MANAGE[], CMD_ROWS_SYSTEM[],
    CMD_ROWS_GETSET[], CMD_ROWS_BENCH[], CMD_ROWS_HELP[];

void cmdReply(CmdCtx &ctx);   // cmd_replies.cpp

#endif // _CMD_TABLE_H_
