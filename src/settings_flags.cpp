// The settings bits both platforms load into the same flag. Callers: setup of both main files.
#include <Arduino.h>
#include <configuration.h>   // sizes used by loop_functions_extern.h

#include "settings_flags.h"

#include "capture_functions.h"   // bTXCAPTURE
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "meshcom_settings.h"

void settingsToFlags(void)
{
    bDisplayVolt = meshcom_settings.node_sset & 0x0001;
    bDisplayOff = meshcom_settings.node_sset & 0x0002;
    bPosDisplay = meshcom_settings.node_sset & 0x0004;
    bDEBUG = meshcom_settings.node_sset & 0x0008;
    bButtonCheck = meshcom_settings.node_sset & 0x0010;
    bDisplayTrack = meshcom_settings.node_sset & 0x0020;
    bGPSON = meshcom_settings.node_sset & 0x0040;
    bBMPON = meshcom_settings.node_sset & 0x0080;
    bBMEON = meshcom_settings.node_sset & 0x0100;
    bLORADEBUG = meshcom_settings.node_sset & 0x0200;
    bSHORTPATH = meshcom_settings.node_sset & 0x0400;
    bGATEWAY = meshcom_settings.node_sset & 0x1000;
    bEXTUDP = meshcom_settings.node_sset & 0x2000;
    bDisplayCont = meshcom_settings.node_sset & 0x4000;
    bMsgWake = (meshcom_settings.node_sset & 0x8000) == 0;   // T114-DARK-01: --msgwake, stored inverted (set = off)

    bONEWIRE = meshcom_settings.node_sset2 & 0x0001;
    bLPS33 = meshcom_settings.node_sset2 & 0x0002;
    bBME680ON = meshcom_settings.node_sset2 & 0x0004;
    bMCU811ON = meshcom_settings.node_sset2 & 0x0008;
    iGPSDEBUG = meshcom_settings.node_gpsdebug;
    bMESH = !(meshcom_settings.node_sset2 & 0x0020);
    bWEBSERVER = meshcom_settings.node_sset2 & 0x0040;
    bWIFIAP = meshcom_settings.node_sset2 & 0x0080;
    bGATEWAY_NOPOS = meshcom_settings.node_sset2 & 0x0100;
    bSOFTSERON = meshcom_settings.node_sset2 & 0x0400;
    bBOOSTEDGAIN = meshcom_settings.node_sset2 & 0x0800;
    bVIA = meshcom_settings.node_sset2 & 0x4000;

    bNoMSGtoALL = meshcom_settings.node_sset3 & 0x0002;
    bBLEDEBUG = meshcom_settings.node_sset3 & 0x0004;
    bAnalogCheck = meshcom_settings.node_sset3 & 0x0008;
    bBMP3ON = meshcom_settings.node_sset3 & 0x0010;
    bAHT20ON = meshcom_settings.node_sset3 & 0x0020;
    bUSER_BOARD_LED = meshcom_settings.node_sset3 & 0x0080;   // LED-07: --board led
    bWXDEBUG = meshcom_settings.node_sset3 & 0x0200;
    bGPSAutosymbol = meshcom_settings.node_sset3 & 0x1000;    // --gps autosymbol
    bGPSUBLOX = meshcom_settings.node_sset3 & 0x2000;         // --setublox
    bGPSL76K = meshcom_settings.node_sset3 & 0x4000;          // --setl76k

    bDEBUGCSV = meshcom_settings.node_sset4 & 0x0001;
    bDEBUGEN = meshcom_settings.node_sset4 & 0x0002;
    bDisplayLog = meshcom_settings.node_sset4 & 0x0004;
    bTXCAPTURE = meshcom_settings.node_sset4 & 0x0008;
    bNBRDEBUG = meshcom_settings.node_sset4 & 0x0400;
    nbrDebugApply();
    // --nbrrelay off|count|on: 0x0800 compute and count, 0x1000 apply.
    bNBRRELAY  = (meshcom_settings.node_sset4 & 0x1800) != 0;
    bNBRCANCEL = (meshcom_settings.node_sset4 & 0x1000) != 0;
    // --nbrsym on|off: 0x2000 is stored inverted, see the command code.
    bNBRSYM = (meshcom_settings.node_sset4 & 0x2000) == 0;
}
