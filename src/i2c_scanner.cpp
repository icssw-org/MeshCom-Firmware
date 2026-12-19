#include "i2c_scanner.h"

#include <Arduino.h>

#include <Wire.h>
#include "i2c_bus.h"

// I2C Scanner Function
String scanI2C()
{
    //byte buffer[1];

    String strInfo = "";

    uint8_t error, address;
    int nDevices = 0;

    char cInfo[100] = {0};

    int idw=1;

    TwoWire *w = NULL;

    Serial.printf("[I2C ]...Scanner started\n");

    #ifdef BOARD_TBEAM_V3
        Wire.end();
        i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
        idw=2;
    #endif

    #ifdef BOARD_E22_S3
        Wire.end();
        i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
    #endif

    for(int i2=0; i2<idw; i2++)
    {
        if(i2 == 0)
        {
            w = &Wire;
        }
        else
        {
            #ifdef PMU_USE_WIRE1    // use on ESP S3
                w = &Wire1;
            #else
                break;
            #endif
        }


        snprintf(cInfo, sizeof(cInfo), "[I2C-%i]...start\n", i2);
        strInfo.concat(cInfo);

        int is=1;
        int ie=126;

        //if(i2 == 0)
        //    is=ie=0x3c;

        for (address = is; address <= ie; address++)
        {
            // The i2c_scanner uses the return value of
            // the Write.endTransmisstion to see if
            // a device did acknowledge to the address.
            
            w->beginTransmission(address);
            error = w->endTransmission();

            if (error == 0)
            {

                String strDev="";
                if(address == 0x1C)strDev="QMC6310 MAG";
                if(address == 0x20)strDev="MCP23017/0";
                if(address == 0x21)strDev="MCP23017/1";
                if(address == 0x34)strDev="AXP192/2101";
                if(address == 0x3C)
                {
                    uint8_t buffer[1] = {0};

                    // failed probe: keep the plain "OLED" label, do not guess a controller from stale data
                    char olabel[32];
                    bool rok = i2cReadReg(*w, address, (uint8_t)0x00, buffer, 1);
                    i2cOledLabel(rok, buffer[0], olabel, sizeof(olabel));
                    strDev = olabel;
                }

                if(address == 0x38)strDev="AHT20";
                if(address == 0x40)strDev="INA226/T-DECK";
                if(address == 0x44)strDev="SHT21";
                if(address == 0x51)strDev="RTC PCF8563";
                if(address == 0x55)strDev="T-DECK KEYBOARD";
                if(address == 0x57)strDev="[RTC DS3231 EPROM]";
                if(address == 0x5A)strDev="MCU-811";
                if(address == 0x5D)strDev="T-DECK ?";
                if(address == 0x68)strDev="RTC DS3231";
                if(address == 0x70)strDev="TCA9548A/0";
                if(address == 0x71)strDev="TCA9548A/1";
                if(address == 0x76)strDev="BME280/BMP280/BME680";
                if(address == 0x77)strDev="BME280/BMP280/BME680/BMP390";
                snprintf(cInfo, sizeof(cInfo), "[I2C-%i]...0x%02X %s\n", i2, address, strDev.c_str());
                strInfo.concat(cInfo);

                nDevices++;
            }
            else if (error == 4)
            {
                snprintf(cInfo, sizeof(cInfo), "[I2C-%i]...unknown error at 0x%02X\n", i2, address);
                strInfo.concat(cInfo);
            }
        }
    }

    if (nDevices == 0)
    {
        snprintf(cInfo, sizeof(cInfo), "[I2C-X]...no devices found\n");
        strInfo.concat(cInfo);
    }

    return strInfo;

}