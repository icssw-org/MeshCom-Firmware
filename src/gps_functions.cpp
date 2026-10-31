/**
 * @file WZ_GPS.cpp
 * @author W.Zelinka (OE3WAS, https://github.com/karamo)
 * @brief 
 * @version 0.1
 * @date 2026-04-03
 * 
 * @copyright Copyright (c) 2026
 */

#include "Arduino.h"

#include "configuration.h"

#include "gps_functions.h"

#include <clock.h>

#include <loop_functions.h>
#include <loop_functions_extern.h>

#define GPS_BAUDRATE_SOFTCHECK        // GPS Baudratenermittlung wird mit Software Loop geprüft

#include <TinyGPSPlus.h>

// TinyGPS++ Objekt
TinyGPSPlus gps;

#ifdef ENABLE_GPS

bool on_L76K;
bool on_UBLOX;

//SFE_UBLOX_GNSS myGPS;

#if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO) or defined(NRF52_SERIES) or defined(ARDUINO_ARCH_NRF52)
extern Uart Serial1;
#define GPSSerial Serial1
#elif defined(GPS_SOFTWARE_SERIAL)
no more in use
#else
// Eigene UART fuer GPS -- NICHT Serial0 (ist USB-CDC)!
// Serial1 auf die GPS-Pins legen
static HardwareSerial GPSSerial(1);  // UART1
#endif

GPSData gpsData;

// Baudrate-Erkennung: Viele Module starten mit 9600, manche mit 38400/115200
static const unsigned long GPS_BAUDS[] = {1200, 2400, 4800, 9600, 19200, 38400, 57600, 115200};
static const size_t   GPS_BAUD_COUNT = sizeof(GPS_BAUDS) / sizeof(GPS_BAUDS[0]);
int GPS_BAUDS_RX[GPS_BAUD_COUNT];

bool updateGPSdata;

#define maxNMEAline MAX_MSG_LEN_PHONE * 2
int NMEAlineIndex = 0;
char c;

unsigned long detectedBaud = 0;
String ver = "";
uint32_t startTimeout;

const int WAIT_DURATION = 2000;   // max. Wartedauer

#if defined(GPS_BAUDRATE_SOFTCHECK)

unsigned long detectBaudrate()
{
    #if defined(GPS_BAUDRATE_SETFIX)
        return GPS_BAUDRATE_SETFIX;
    #endif

    unsigned long detectedBaud=0;

    for(int iGpsBaud=0; iGpsBaud < (int)GPS_BAUD_COUNT; iGpsBaud++)
    {
        GPS_BAUDS_RX[iGpsBaud] = 0;

        detectedBaud =  GPS_BAUDS[iGpsBaud];

        #if defined(NRF52_SERIES) or defined(ARDUINO_ARCH_NRF52)
        GPSSerial.begin(GPS_BAUDS[iGpsBaud]);
        GPSSerial.flush();
        #elif defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
        Serial1.begin(GPS_BAUDS[iGpsBaud]);
        Serial1.flush();
        #else
        GPSSerial.begin(GPS_BAUDS[iGpsBaud], SERIAL_8N1, GPS_RX_PIN, GPS_TX_PIN);
        GPSSerial.flush();
        #endif

        uint32_t start = millis();

        NMEAlineIndex = 0;
        memset(msg_text, 0x00, maxNMEAline);

         // 2 Sekunden lang auf gueltige NMEA-Daten warten
        while (millis() - start < 1500)
        {
            while (GPSSerial.available())
            {
                c = char(GPSSerial.read());

                // A-Z 0-9 $ , * CR LF
                if((c >='A' && c <='Z') || (c >='0' && c<= '9') || c=='!' || c=='$' || c=='*' || c==',' || c=='\\' || c==0x0A || c==0x0D)
                {
                  if(iGPSDEBUG == 3)
                  {
                      if (NMEAlineIndex < (int)maxNMEAline-2) {
                          msg_text[NMEAlineIndex] = c;
                          NMEAlineIndex++;
                      }
                  }

                  GPS_BAUDS_RX[iGpsBaud]++;
                }
            }
        }

        if(iGPSDEBUG >= 2 && GPS_BAUDS_RX[iGpsBaud] > 0)
          Serial.printf("[GPS ]...%lu baud --> %i chars\n", GPS_BAUDS[iGpsBaud], GPS_BAUDS_RX[iGpsBaud]);

        GPSSerial.end();
    }

    int itxt = 0;
    int ipos = -1;

    gpsDetected = false;

    for(int iGpsBaud=0; iGpsBaud < (int)GPS_BAUD_COUNT; iGpsBaud++)
    {
        if(GPS_BAUDS_RX[iGpsBaud] > itxt)
        {
          itxt = GPS_BAUDS_RX[iGpsBaud];
          ipos = iGpsBaud;
        }
    }

    if(ipos >= 0)
    {
        Serial.printf("[GPS ]...found with %lu baud (%i chars)\n", GPS_BAUDS[ipos], itxt);

        gpsDetected = true;

        detectedBaud = GPS_BAUDS[ipos];

        return detectedBaud;
    }

    detectedBaud = 0;
    
    return detectedBaud;
}
#else

const int SAMPLE_COUNT = 50;      // Anzahl der zu messenden Signalflanken
const int SAMPLE_DURATION = 5000; // max. Messdauer 5s
volatile unsigned long pulseTimes[SAMPLE_COUNT];
volatile int pulseIndex = 0;
volatile unsigned long lastMicros = 0;
volatile unsigned long currentMicros = 0;
volatile unsigned long duration = 0;
volatile unsigned long startWait = 0;

void IRAM_ATTR handleRxInterrupt() {
  currentMicros = micros();
  duration = currentMicros - lastMicros;
  
  if (pulseIndex < SAMPLE_COUNT && duration > 2) {
    pulseIndex = pulseIndex+1;
    pulseTimes[pulseIndex] = duration;
  }
  lastMicros = currentMicros;
}

unsigned long detectBaudrate() {
  pulseIndex = 0;
  lastMicros = micros();

  attachInterrupt(GPS_RX_PIN, handleRxInterrupt, CHANGE);
  startWait = millis();
  while (pulseIndex < SAMPLE_COUNT && (millis() - startWait < SAMPLE_DURATION)) { delay(10); }
  detachInterrupt(GPS_RX_PIN);

  Serial.printf("[GPS ]...messured %u\n", pulseIndex);
  long minDiff = 1000000;
  if (pulseIndex < 5) return -1;
  unsigned long minDuration = minDiff;
  for (int i = 1; i < pulseIndex; i++) {
    if (pulseTimes[i] < minDuration && pulseTimes[i] > 2) {
      minDuration = pulseTimes[i];
    }
  }
 
  long calculatedBaud = minDiff / minDuration;
  if(iGPSDEBUG >= 2)
    Serial.printf("[GPS ]...1st attempt: %lu Baud of %i\n", calculatedBaud, GPS_BAUD_COUNT);

  long bestMatch = 0;
  if ((calculatedBaud > (GPS_BAUDS[GPS_BAUD_COUNT-1]+1000)) || (calculatedBaud < (GPS_BAUDS[0]-100)) )
  {
     return -1;
  }
  
  for (long b : GPS_BAUDS)
  {
    long diff = abs(calculatedBaud - b);
    if (diff < minDiff)
    {
      minDiff = diff;
      bestMatch = b;
    }
  }

  return bestMatch;
}

#endif

/* 38400 */
unsigned long new_baud = 38400;
const uint8_t UBX_CFG_PRT[] = {
0xB5, 0x62, 0x06, 0x00, 0x14, 0x00, 0x01, 0x00, 0x00, 0x00, 0xD0, 0x08, 0x00, 0x00, 0x00, 0x96, 0x00, 0x00, 0x07, 0x00, 0x02, 0x00, 0x00, 0x00, 0x00, 0x00, 0x92, 0x8A
};

void sendUBX_CFG_PRT() {
  if(iGPSDEBUG >= 2)
    Serial.printf("[GPS ]...UBX_CFG_PRT %li\n", new_baud);

  for (size_t i = 0; i < sizeof(UBX_CFG_PRT); i++)
  {
    GPSSerial.write(UBX_CFG_PRT[i]);
  }
  delay(100);
}

const uint8_t UBX_CFG_RATE[] = {
  0xB5, 0x62,
  0x06, 0x08,
  0x06, 0x00,
  0xE8, 0x03,
  0x01, 0x00,
  0x01, 0x00,
  0x01, 0x39
};

void sendUBX_CFG_RATE() {
  if(iGPSDEBUG >= 2)
    Serial.println("[GPS ]...Sende UBX_CFG_RATE");

  for (size_t i = 0; i < sizeof(UBX_CFG_RATE); i++)
  {
    GPSSerial.write(UBX_CFG_RATE[i]);
  }
  delay(100);
}

const uint8_t UBX_MON_VER[] = {
  0xB5, 0x62,
  0x0A, 0x04,
  0x00, 0x00,
  0x0E, 0x34
};

void sendUBX_MON_VER() {
  if(iGPSDEBUG >= 2)
    Serial.println("[GPS ]...Sende UBX_MON_VER");

  for (size_t i = 0; i < sizeof(UBX_MON_VER); i++)
  {
    GPSSerial.write(UBX_MON_VER[i]);
  }
  delay(100);
}

const uint8_t UBX_CFG_CFG[] = {
  0xB5, 0x62,
  0x06, 0x09,
  0x0D, 0x00,
  0, 0, 0, 0, 0xFF, 0xFF, 0, 0, 0, 0, 0, 0, 0x17,
  0x31, 0xBF
};

void sendUBX_CFG_CFG() {
  if(iGPSDEBUG >= 2)
    Serial.println("[GPS ]...Sende UBX_CFG_CFG");
  
  for (size_t i = 0; i < sizeof(UBX_CFG_CFG); i++)
  {
    GPSSerial.write(UBX_CFG_CFG[i]);
  }
  delay(100);
}

String readUBX() {
  startTimeout = millis() + 500;
  ver = "";
  while (millis() < startTimeout) {
    while (GPSSerial.available()) {
      if (ver.length() > 500) { break; }
      ver = ver + char(GPSSerial.read());
      startTimeout = millis() + 500;
    }
  }
  return ver;
}

String readUBXbin() {
  startTimeout = millis() + 500;
  ver = "";
  while (millis() < startTimeout) {
    while (GPSSerial.available()) {
      int c = GPSSerial.read();
      if ((ver.length() > 500) || (c == 0x0D)) { break; }
      if (c == 0xB5) { c = 0x75; }
      if ((c < 0x20) || (c > 0x7E)) { c = 0x2E; }
      ver = ver + char(c);
      startTimeout = millis() + 500;
    }
  }
  return ver;
}

void WaitPause() {
  startTimeout = millis() + 1000;
  while ((!GPSSerial.available()) && (millis() < startTimeout)) { delay(5); }
  if(iGPSDEBUG >= 2)
    Serial.printf("[GPS ]...wait");
  startTimeout = millis() + 50;
  while (millis() < startTimeout) {
    if (GPSSerial.available()) {
      GPSSerial.read();
      startTimeout = millis() + 50;
    }
  }
}

void sendUBXCommand(String cmd)
{
  GPSSerial.println(cmd);
  delay(100);
}

void SetupUBLOX()
{
  sendUBX_CFG_PRT();

  if (detectedBaud != new_baud) {
    GPSSerial.end();
    delay(250);
    GPSSerial.begin(new_baud);
    delay(250);
    if(iGPSDEBUG >= 2)
      Serial.printf("[GPS ]...UBLOX changed to %li baud\n", new_baud);
  }

  sendUBXCommand("$PUBX,40,GSV,0,0,0,0,0,0*59");
  sendUBXCommand("$PUBX,40,VTG,0,0,0,0,0,0*5E");
  sendUBXCommand("$PUBX,40,GSA,0,0,0,0,0,0*4E");
  sendUBXCommand("$PUBX,40,GLL,0,0,0,0,0,0*5C");
  
  sendUBXCommand("$PUBX,40,GGA,0,1,0,0,0,0*5B");
  sendUBXCommand("$PUBX,40,RMC,0,1,0,0,0,0*47");

  sendUBX_CFG_RATE();

  sendUBX_CFG_CFG();
  if(iGPSDEBUG >= 2)
  {
    Serial.printf("[GPS ]...UBLOX Flash save\n");
    Serial.printf("[GPS ]...UBLOX config finished\n");
  }

  WaitPause();

  sendUBX_MON_VER();
  ver = readUBXbin();
  if(iGPSDEBUG >= 2)
    Serial.printf("[GPS_VER] %s\n", ver.c_str());
}

void SetupL76K() {
  Serial.printf("[GPS ]>>> $PCAS04,D,D,9*10\n");
  GPSSerial.write("$PCAS04,D,D,9*10\r\n");
  delay(250);
  
  Serial.printf("[GPS ]>>> $PCAS02,1000*2E\n");
  GPSSerial.write("$PCAS02,1000*2E\r\n");
  delay(250);

  Serial.printf("[GPS ]>>> $PCAS11,0*1D\n");
  GPSSerial.write("$PCAS11,0*1D\r\n");
  delay(250);

  Serial.printf("[GPS ]>>> $PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0*02\n");
  GPSSerial.write("$PCAS03,1,0,0,0,1,0,0,0,0,0,,,0,0*02\r\n");
  Serial.printf("[GPS ]...L76K config finished\n");

  if (detectedBaud != 38400) {
    GPSSerial.write("$PCAS01,3*1F\r\n");
    delay(250);
    GPSSerial.end();
    delay(250);
    GPSSerial.begin(38400);
    delay(250);
    GPSSerial.write("$PCAS00*01\r\n");

    Serial.printf("[GPS ]...L76K set to 38400 baud & Flash saved\n");
  }
}

bool GPSprobe() {

  on_L76K = false;
  on_UBLOX = false;

  #if defined(ENABLE_L76K)
    on_L76K = true;
    Serial.printf("[GPS ]...set fix to L76K\n");
    return true;
  #elif defined(ENABLE_UBLOX)
    on_UBLOX = true;
    Serial.printf("[GPS ]...set fix to UBLOX\n");
    return true;
  #else

  Serial.printf("[GPS ]...Try to init L76K/UBLOX\n");
  ver = "";
  startTimeout = millis() + WAIT_DURATION;
  if(iGPSDEBUG >= 2)
    Serial.printf("[GPS ]...clear NMEA-Buffer\n");

  while (GPSSerial.available()) {
    ver = ver + char(GPSSerial.read());

    if (millis() > startTimeout) {
      Serial.printf("[GPS_ERR] wait stop NMEA timeout!\n");
      return false;
    }
  }

  if (bGPSL76K)
  {
    Serial.printf("[GPS ]...set L76K GNSS\n");
    on_L76K = true;
    SetupL76K();
    return true;
  }

  if (bGPSUBLOX)
  {
    Serial.printf("[GPS ]...set UBLOX\n");
    on_UBLOX = true;
    SetupUBLOX();
    return true;
  }
  
  Serial.printf("[GPS ]>>> $PCAS06,0*1B\n");
  WaitPause();
  GPSSerial.write("$PCAS06,0*1B\r\n");

  ver = readUBX();

  Serial.printf("[GPS ]<<< %s ...\n", ver.c_str());
  Serial.printf("check Input\n");

  if (ver.indexOf("TXT,01,01,02") >= 0) {
    Serial.printf("[GPS ]...L76K GNSS erfolgreich getestet\n");
    SetupL76K();
    on_L76K = true;
    return true;
  }

  if (ver.indexOf("TXT,01,01,01,PCAS") >= 0) {
    Serial.printf("[GPS ]...UBLOX connected\n");
    SetupUBLOX();
    on_UBLOX = true;
    return true;
  }

  Serial.printf("[GPS_ERR] unbekanntes GPS Modul\n");
  on_UBLOX = false;
  on_L76K = false;

  return false;

  #endif
}

void WZ_GPS_Deactivate() {
    #if defined(BOARD_TBEAM_1W)
        #if defined(HAS_GPS) && defined(GPS_EN_PIN)
            pinMode(GPS_EN_PIN, OUTPUT);
            digitalWrite(GPS_EN_PIN, LOW);
        #endif
    #endif
}

void WZ_GPS_Reset() {
    #if defined(BOARD_TBEAM_1W)
        #if defined(HAS_GPS) && defined(GPS_EN_PIN)
            pinMode(GPS_EN_PIN, OUTPUT);
            digitalWrite(GPS_EN_PIN, LOW);
            delay(200);
            digitalWrite(GPS_EN_PIN, HIGH);
            delay(100);
        #endif
    #endif

    #if defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
        pinMode(PIN_VEXT_CTL, OUTPUT);
        digitalWrite(PIN_VEXT_CTL, VEXT_ENABLE);
        delay(10);

        pinMode(RST_GPS, OUTPUT);
        digitalWrite(RST_GPS, LOW);
        delay(100);
        digitalWrite(RST_GPS, HIGH);
    #endif
}

void WZ_GPS_Init()
{
  if(gpsInitDone)
      return;

  WZ_GPS_Reset();

  gpsInitDone = true;
  
  Serial.printf("[GPS ]...Init GPIO RX=%d TX=%d\n", GPS_RX_PIN, GPS_TX_PIN);
  
  #if defined(NRF52_SERIES) or defined(ARDUINO_ARCH_NRF52)
  GPSSerial.setPins(GPS_RX_PIN, GPS_TX_PIN);
  #elif defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
  Serial1.setPins(GPS_RX_PIN, GPS_TX_PIN);
  #else
  pinMode(GPS_RX_PIN, INPUT);
  pinMode(GPS_TX_PIN, OUTPUT);
  #endif

  GPSSerial.end();
  
  detectedBaud = detectBaudrate();
  
  if (detectedBaud > 0)
  {
    Serial.printf("[GPS ]...erkannte Baudrate: %ld\n", detectedBaud);

    #if defined(NRF52_SERIES) or defined(ARDUINO_ARCH_NRF52) or defined(USE_HELTEC_T114) or defined(BOARD_T_ECHO)
    GPSSerial.begin(detectedBaud);
    #else
    GPSSerial.begin(detectedBaud,SERIAL_8N1,GPS_RX_PIN,GPS_TX_PIN);
    #endif

    gpsDetected = true;

    if (GPSprobe())
    {
      if(on_L76K)
        Serial.printf("[GPS ]...L76K erkannt\n");
      if(on_UBLOX)
        Serial.printf("[GPS ]...UBLOX erkannt\n");
    }
  }
  else
  {
    Serial.println("[GPS_ERR] Erkennung fehlgeschlagen (Timeout oder kein Signal)");
    gpsDetected = false;
  }
}

int WZ_GPS_Loop() {

    int igps = POSINFO_INTERVAL;

    if(iGPSDEBUG > 2)
    {
      Serial.printf("[GPS ]...igps: %i\n", igps);
    }

    if (!gpsDetected) return igps;

    NMEAlineIndex = 0;
    memset(msg_text, 0x00, maxNMEAline);

    while (GPSSerial.available())
    {
        int ic = GPSSerial.read();

        if (gps.encode(char(ic))) { updateGPSdata = true; }

        if(iGPSDEBUG > 2)
        {
          if (NMEAlineIndex < (int)maxNMEAline-2) {
              msg_text[NMEAlineIndex] = char(ic);
              NMEAlineIndex++;
          }
        }
    }

    if (updateGPSdata)
    {
        if(iGPSDEBUG > 2)
        {
            Serial.printf("[GPS ]...NMEABuffer size:%i\n%s\n", NMEAlineIndex, msg_text);
        }

        gpsData.valid      = gps.location.isValid();
        gpsData.latitude   = gps.location.lat();
        gpsData.longitude  = gps.location.lng();
        gpsData.altitude   = gps.altitude.meters();
        gpsData.satellites = gps.satellites.value();
        gpsData.hdop       = gps.hdop.hdop();
        gpsData.speed_kmh  = gps.speed.kmph();
        gpsData.course     = gps.course.deg();
        gpsData.age_ms     = gps.location.age();

        if (gps.date.isValid()) {
            gpsData.year  = gps.date.year();
            gpsData.month = gps.date.month();
            gpsData.day   = gps.date.day();
        }

        if (gps.time.isValid()) {
            gpsData.hour   = gps.time.hour();
            gpsData.minute = gps.time.minute();
            gpsData.second = gps.time.second();
        }

        updateGPSdata = false;

        posinfo_satcount = gpsData.satellites;
        posinfo_hdop = gpsData.hdop;
        fposinfo_hdop= gpsData.hdop;

        bool has_gnss_location=false;

        if ((posinfo_hdop < 6.0) && (posinfo_satcount > 5))
        {
            has_gnss_location = true;
            posinfo_fix = true;
        }
        else
        {
            posinfo_fix = false;
        }
        
        if (WZ_GPS_HasFix() && has_gnss_location)
        {
            if(gpsData.year > 2023)
            {
                MyClock.setCurrentTime(meshcom_settings.node_utcoff, gpsData.year, gpsData.month, gpsData.day, gpsData.hour, gpsData.minute, gpsData.second);
                snprintf(cTimeSource, sizeof(cTimeSource), (char*)"GPS");
            }
                
            meshcom_settings.node_date_year = MyClock.Year();
            meshcom_settings.node_date_month = MyClock.Month();
            meshcom_settings.node_date_day = MyClock.Day();
        
            meshcom_settings.node_date_hour = MyClock.Hour();
            meshcom_settings.node_date_minute = MyClock.Minute();
            meshcom_settings.node_date_second = MyClock.Second();

            double dlat, dlon;

            dlat = cround4abs(gpsData.latitude);
            dlon = cround4abs(gpsData.longitude);

            double slat = 100.0;
            slat = dlat*slat;
            double slon = 100.0;
            slon=dlon*slon;
            
            double slatr=60.0;
            double slonr=60.0;
            
            slat = (int)dlat;
            slatr = (dlat - slat) * slatr;
            slat = (slat * 100.) + slatr;
            
            slon = (int)dlon;
            slonr = (dlon - slon) * slonr;
            slon = (slon * 100.) + slonr;
        
            meshcom_settings.node_lat = cround4(dlat);
            meshcom_settings.node_lon = cround4(dlon);

            if(gps.location.rawLng().negative)
                meshcom_settings.node_lon_c='W';
            else
                meshcom_settings.node_lon_c='E';

            if(gps.location.rawLat().negative)
                meshcom_settings.node_lat_c='S';
            else
                meshcom_settings.node_lat_c='N';

            meshcom_settings.node_alt = (int)gpsData.altitude;
            if(meshcom_settings.node_alt < 0)
                meshcom_settings.node_alt = 0;

            posinfo_age = gpsData.age_ms;

            igps = setSMartBeaconing(dlat, dlon);
        }
        else
        {
            if(gpsData.year > 2024)
            {
                MyClock.setCurrentTime(meshcom_settings.node_utcoff, gpsData.year, gpsData.month, gpsData.day, gpsData.hour, gpsData.minute, gpsData.second);
                snprintf(cTimeSource, sizeof(cTimeSource), (char*)"GPS");
                
                meshcom_settings.node_date_year = MyClock.Year();
                meshcom_settings.node_date_month = MyClock.Month();
                meshcom_settings.node_date_day = MyClock.Day();
            
                meshcom_settings.node_date_hour = MyClock.Hour();
                meshcom_settings.node_date_minute = MyClock.Minute();
                meshcom_settings.node_date_second = MyClock.Second();
            }

            posinfo_direction = 0;
            posinfo_distance = 0;
            posinfo_age = 0;

            igps = POSINFO_INTERVAL;
        }
    }

    return igps;
}

bool WZ_GPS_HasFix() {
    return gpsInitDone && gpsData.valid && gpsData.age_ms < 5000;
}

String WZ_GPS_GetMaidenhead() {
    if (!WZ_GPS_HasFix()) return "------";

    double lon = gpsData.longitude + 180.0;
    double lat = gpsData.latitude + 90.0;

    char loc[7];
    loc[0] = 'A' + (int)(lon / 20);
    loc[1] = 'A' + (int)(lat / 10);
    loc[2] = '0' + (int)(fmod(lon, 20) / 2);
    loc[3] = '0' + (int)(fmod(lat, 10));
    loc[4] = 'a' + (int)(fmod(lon, 2) * 12);
    loc[5] = 'a' + (int)(fmod(lat, 1) * 24);
    loc[6] = '\0';

    return String(loc);
}

#endif // ENABLE_GPS