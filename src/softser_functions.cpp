#include "configuration.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include <clock.h>
#include <num_parse.h>
#include <softser_rx.h>

#include <Arduino.h>

#if defined(ENABLE_SOFTSER)

#include <softser_functions.h>
#include <tinyxml_functions.h>

#ifdef ESP32
#include "SoftwareSerial.h"
SoftwareSerial SOFTSER;
#else
#include "Wire.h"
#endif

static SoftserRecv softserRecv = { {{0}, 0, 0, false}, 0, false };   // LIVE-FU-03
static void pollSOFTSER();
static bool softserPending = false;   // an app/timer query arrived during a receive

bool setupSOFTSER()
{  
    if(!bSOFTSERON)
    {
        return false;
    }

    if(meshcom_settings.node_ss_baud == 0)
    {
        return false;
    }

#ifdef ESP32
    SOFTSER.begin((uint32_t)meshcom_settings.node_ss_baud, EspSoftwareSerial::SWSERIAL_8N1, (int8_t)meshcom_settings.node_ss_rx_pin, (int8_t)meshcom_settings.node_ss_tx_pin,
                   false, SOFTSER_ESP_RXBUF, SOFTSER_ESP_ISRBUF);
    SOFTSER.setTimeout(50);
#else
    Serial1.begin((unsigned long)meshcom_settings.node_ss_baud);
    Serial1.setTimeout(50);
#endif

    Serial.printf("[INIT]...SOFTSER RX:%i TX:%i BAUD:%i\n", meshcom_settings.node_ss_rx_pin, meshcom_settings.node_ss_tx_pin, meshcom_settings.node_ss_baud);

    return true;
}

bool loopSOFTSER(int ID)
{
    if(!bSOFTSERON)
        return false;
        
    // reply of the last query still being received: remember the query, appSOFTSER runs it afterwards
    if(softserRecv.active)
    {
        softserPending = true;
        Serial.println("[SOFTSER]...query deferred, receive still active");
        return false;
    }

    // last query running
    if(softserFunktion == 0 && strSOFTSER_BUF.length() > 0)
    {
        Serial.printf("[APP]...last query running %i\n", strSOFTSER_BUF.length());
        return false;
    }

    char cText[100] = {0};

    // Pegestandsmesser
    if(ID == 1)
    {
        if(softserFunktion == 0)
        {
            snprintf(cText, sizeof(cText), "%s", "/cl/time/get");

            softserFunktion = 1;
        }
        else
        if(softserFunktion == 1)
        {
            if(strSOFTSER_BUF.compareTo("<0x03>") == 0)
                snprintf(cText, sizeof(cText), "/cl/data/get/%s", strSOFTSER_BUF.substring(6, 20).c_str());
            else
            {
                int i02 = strSOFTSER_BUF.indexOf("<0x02>");
                if(i02 < 0)
                {
                    softserFunktion = 0;
                    return false;
                }

                snprintf(cText, sizeof(cText), "/cl/data/get/%s", strSOFTSER_BUF.substring(i02+6, 20).c_str());
            }

            char ctime_buf[30];

            snprintf(ctime_buf, sizeof(ctime_buf), "%s", strSOFTSER_BUF.substring(6, 20).c_str());

            McDateTime mcdt;
            if(mcParseCompactDateTime(ctime_buf, strlen(ctime_buf), &mcdt))
            {
                CLK_SRC("SER");
                MyClock.setCurrentTime(meshcom_settings.node_utcoff, mcdt.y, mcdt.mo, mcdt.d, mcdt.h, mcdt.mi, mcdt.s);
                snprintf(cTimeSource, sizeof(cTimeSource), (char*)"SER");
            }
            else
                Serial.printf("[SOFTSER]...time stamp reject: <%s>\n", ctime_buf);

            softserFunktion = 2;
        }

        strSOFTSER_BUF = "";

        if(bSOFTSERDEBUG)
        {
            Serial.print("[APP]...");
            Serial.println(cText);
        }
        
        sendSOFTSER(cText);

    }

    if(strSOFTSER_BUF.length() > 1)
        appSOFTSER(SOFTSER_APP_ID);

    return true;
}

String strSOFTSERAPP_FIXPEGEL="";
String strSOFTSERAPP_FIXPEGEL2="";
String strSOFTSERAPP_FIXTEMP="";

String strTELE_PARM="";
String strTELE_UNIT="";
String strTELE_VALUES="";
String strTELE_DATETIME="";
String strTELE_CH_ID="";
String strTELE_UTCOFF="";

unsigned long  lTELE_TIMER = 0;

bool appSOFTSER(int ID)
{
    if(!bSOFTSERON)
        return false;

    pollSOFTSER();

    // a query that arrived during the receive runs now (the finished reply belongs to the older query)
    if(softserPending && !softserRecv.active)
    {
        softserPending = false;
        strSOFTSER_BUF = "";
        softserFunktion = 0;
        return loopSOFTSER(ID);
    }

    // no query running
    if(strSOFTSER_BUF.length() < 1)
        return false;

    ////////////////////////////////////////////////////////////////////////
    // Pegestandsmesser

    // got time
    if(ID == 1) // Pegelmesser
    {
#if defined(ENABLE_XML)

    // just for test
        if(softserFunktion == 1)
        {
            if(bSOFTSERDEBUG)
                Serial.printf("strSOFTSER_BUF>>%s<<\n", strSOFTSER_BUF.c_str());

            if(strSOFTSER_BUF.indexOf("<0x03>") < 0)
            {
                softserFunktion = 0; // restart
                return false;
            }

            loopSOFTSER(ID);
        }
        else
        {
            // got Data
            if(strSOFTSER_BUF.indexOf("<StationDataList>") >= 0)
            {
                int sindex = strSOFTSER_BUF.indexOf("<StationDataList>");

                if(sindex >= 0)
                {
                    strSOFTSER_BUF = strSOFTSER_BUF.substring(sindex);

                    int dindex = strSOFTSER_BUF.indexOf("</StationDataList>");

                    if(dindex > 0)
                    {
                        strSOFTSER_BUF = strSOFTSER_BUF.substring(0, dindex+18);

                        if(bSOFTSERDEBUG)
                        {
                            Serial.println("decode String..............................");
                            Serial.println(strSOFTSER_BUF);
                            Serial.println("decode String..............................");
                        }

                        if(decodeTinyXML(strSOFTSER_BUF))
                        {
                            sendTelemetry(ID);

                            softserFunktion = 0;
                        }
                    }

                }
            }
        }

#endif
        strSOFTSER_BUF = "";
    }
    else
    {
        strSOFTSER_BUF = "";
    }

    return true;
}

// LIVE-FU-03: non-blocking receive. getSOFTSER() only arms the receiver;
// pollSOFTSER() (called every loop pass from appSOFTSER()) reads what is
// available and hands the finished line to strSOFTSER_BUF.
static int softserReadByte(void *)
{
#ifdef ESP32
    if (!SOFTSER.available())
        return -1;
    int c = SOFTSER.read();
#else
    if (!Serial1.available())
        return -1;
    int c = Serial1.read();
#endif
    if (c >= 0 && bSOFTSERDEBUG)
        Serial.print((char)c);
    return c;
}

static void pollSOFTSER()
{
    if (!softserRecv.active)
        return;

    SoftserPollState st = softserRecvPoll(&softserRecv, millis(), softserReadByte, NULL, SOFTSER_POLL_MAX_BYTES);
    if (st == SOFTSER_POLL_PENDING || st == SOFTSER_POLL_IDLE)
        return;

    if (softserRecv.rx.dropped > 0)
        Serial.printf("[SOFTSER]...rx overflow, %u bytes dropped\n", (unsigned)softserRecv.rx.dropped);

    strSOFTSER_BUF = "";
    strSOFTSER_BUF.concat(softserRecv.rx.buf);
    strSOFTSER_BUF.concat("\r\n");

    if(bSOFTSERDEBUG)
    {
        Serial.println("------------Buffer filled-----------");
        Serial.print(strSOFTSER_BUF);
        Serial.println("------------Buffer filled-----------");
    }
}

// drop stale bytes of an earlier, cut-off reply (bounded, never waits). Runs
// before the command is written, never after: the reply may already be coming in.
static void softserDrainStale()
{
    for (int i = 0; i < 512 && softserReadByte(NULL) >= 0; i++)
        ;
}

bool getSOFTSER()
{
    if(!bSOFTSERON)
    {
        return false;
    }

    if(meshcom_settings.node_ss_baud == 0)
    {
        return false;
    }

    strSOFTSER_BUF = "";

    softserRecvStart(&softserRecv, millis());
    return true;
}

bool sendSOFTSER(char cText[100])
{
    if(!bSOFTSERON)
    {
        return false;
    }

    if(meshcom_settings.node_ss_baud == 0)
    {
        return false;
    }

    if(bSOFTSERDEBUG)
        Serial.printf("writeSOFTSER...<%s>\n", cText);

    char cSend[100];
    
    snprintf(cSend, sizeof(cSend), "\r");

#ifdef ESP32
    SOFTSER.write(cSend);
#else
    Serial1.write(cSend);
#endif

    delay(500);

    softserDrainStale();

    snprintf(cSend, sizeof(cSend), "%s\r", cText);

#ifdef ESP32
    SOFTSER.write(cSend);
#else
    Serial1.write(cSend);
#endif

    getSOFTSER();
    
    return true;
}

/*
2025-05-15 10:05:37 CEST: OE3XIR-81>APRSMC,TCPIP*,qAR,OE1KBC-86::077234567:PARM.60 Wasserstand,65 Wassertemperatur,50 Batteriespannung
2025-05-15 08:08:35 CEST: OE3XIR-81>APRSMC,TCPIP*,qAR,OE1KBC-86::007723456:UNIT.cm,C,V
2025-05-15 10:05:57 CEST: OE3XIR-81>APRSMC,TCPIP*,qAR,OE1KBC-86::077234567:EQNS.0,1,0,0,1,0,0,1,0,0,1,0,0,1,0
2025-05-15 10:06:12 CEST: OE3XIR-81>APRSMC,TCPIP*,qAR,OE1KBC-86::077234567:BITS.00000000DemoStationNetDL500
2025-05-15 10:06:28 CEST: OE3XIR-81>APRSMC,TCPIP*,qAR,OE1KBC-86::077234567:T#249,28.5,25.0,13.4,0,0,00000000,2025-04-22T13:00:00,60,65,50
*/

#define MAX_ID 10

// R3-10 (DRY audit): NOT converted to const char*[] like R2-07/R3-06.
// These are runtime state, not constant tables -- getSOFTSER_ID() writes
// strSID[next_id] = ID (below), and setSOFTSER_PARM()/setSOFTSER_UNIT()/
// setSOFTSER_SNAME() assign parsed telemetry field names/units into
// strPARM[]/strPARM_ID[]/strUNIT[]/strSNAME[] at runtime. A const char*
// table cannot hold that; leaving these as String is correct.
String strSID[MAX_ID];

String strSNAME[MAX_ID];
String strPARM[MAX_ID][5];
String strPARM_ID[MAX_ID][5];
String strUNIT[MAX_ID][5];

int next_id = 0;

int getSOFTSER_ID(String ID)
{
    for(int iid=0; iid<MAX_ID; iid++)
    {
        if(strSID[iid].compareTo(ID) == 0)
            return iid;
    }

    int retid = next_id;

    strSID[next_id] = ID;

    next_id++;
    if(next_id >= MAX_ID)
        next_id=0;

    return retid;
}

String getSOFTSER_PARM(int iID, int icd)
{
    return strPARM[iID][icd];
}

String getSOFTSER_UNIT(int iID, int icd)
{
    return strUNIT[iID][icd];
}

void setSOFTSER_PARM(int iID, int icd, String val, String valname)
{
    strPARM[iID][icd] = valname;
    strPARM_ID[iID][icd] = val;
}

void setSOFTSER_UNIT(int iID, int icd, String sDecode)
{
    strUNIT[iID][icd] = sDecode;
}

void setSOFTSER_SNAME(int iID, String sDecode)
{
    strSNAME[iID] = sDecode;
}

void displaySOFTSER(struct aprsMessage &aprsmsg)
{
    if(!bSOFTSERON)
    {
        return;
    }

    strSOFTSERAPP_ID = String(aprsmsg.msg_payload).substring(0, 9);
    strSOFTSERAPP_ID.trim();

    int iID = getSOFTSER_ID(strSOFTSERAPP_ID);

    if(iID < 0)
        return;

    int ipos=0;
    int impos=0;
    String sDecode="";

    if(aprsmsg.msg_payload[10] == 'P')
    {
        ipos=15;
        for(int icd=0; icd<5; icd++)
        {
            sDecode = String(aprsmsg.msg_payload).substring(ipos);
            impos = sDecode.indexOf(',');
            if(impos >= 0)
            {
                sDecode = sDecode.substring(0, impos);
            }

            if(sDecode.length() <= 0)
                break;
                
            setSOFTSER_PARM(iID, icd, sDecode.substring(0, 2), sDecode.substring(3));

            ipos = ipos + sDecode.length() + 1;
        }

        return;
    }
    else
    if(aprsmsg.msg_payload[10] == 'U')
    {
        ipos=15;
        for(int icd=0; icd<5; icd++)
        {
            sDecode = String(aprsmsg.msg_payload).substring(ipos);
            impos = sDecode.indexOf(',');
            if(impos >= 0)
            {
                sDecode = sDecode.substring(0, impos);
            }

            if(sDecode.length() <= 0)
                break;

            setSOFTSER_UNIT(iID, icd, sDecode);

            ipos = ipos + sDecode.length() + 1;
        }

        return;
    }
    else
    if(aprsmsg.msg_payload[10] == 'E')
    {
        return;
    }
    else
    if(aprsmsg.msg_payload[10] == 'B')
    {
        ipos=23;
        sDecode = String(aprsmsg.msg_payload).substring(ipos);

        setSOFTSER_SNAME(iID, sDecode);

        return;
    }
    else
    // VALUES receiced
    if(aprsmsg.msg_payload[10] == 'T')
    {
        String strValue[12] = {""};

        ipos=16;
        for(int icd=0; icd<12; icd++)
        {
            sDecode = String(aprsmsg.msg_payload).substring(ipos);
            impos = sDecode.indexOf(',');
            if(impos >= 0)
            {
                sDecode = sDecode.substring(0, impos);
            }

            if(sDecode.length() <= 0)
                break;
                
            strValue[icd] = sDecode;

            ipos = ipos + sDecode.length() + 1;
        }

        //2025-05-15 10:06:28 CEST: OE3XIR-81>APRSMC,TCPIP*,qAR,OE1KBC-86::077234567:T#249,28.5,25.0,13.4,0,0,00000000,2025-04-22T13:00:00,60,65,50

        Serial.printf("\n<SD Id=\"0%s\" name=\"%s\">\n", strSOFTSERAPP_ID.c_str(), strSNAME[iID].c_str());
        for(int icd=0;icd<5;icd++)
        {
            if(strValue[icd+7].length() > 0)
                Serial.printf("<CD id=\"00%s\" name=\"%s\" unit=\"%s\"><VT t=\"%s\">%s</VT></CD>\n", strValue[icd+7].c_str(), getSOFTSER_PARM(iID, icd).c_str(), getSOFTSER_UNIT(iID, icd).c_str(), strValue[6].c_str(), strValue[icd].c_str());
        }
        Serial.printf("</SD>\n\n");
    }
}

#endif