#include "debug_gate.h"  // DBG_GEN/DBG_BLE/DBG_WX: debug lines compiled out on normal nRF52
#include <mesh_log.h>
#include "configuration.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "alt_qnh.h"
#include "sens_range.h"

#if defined (ENABLE_BMP390)

/***************************************************************************
 This is a library for the BMP3XX temperature & pressure sensor

Designed specifically to work with the Adafruit BMP388 Breakout
----> http://www.adafruit.com/products/3966

These sensors use I2C or SPI to communicate, 2 or 4 pins are required
to interface.

Adafruit invests time and resources providing this open source code,
please support Adafruit and open-source hardware by purchasing products
from Adafruit!

Written by Limor Fried & Kevin Townsend for Adafruit Industries.
BSD license, all text above must be included in any redistribution
***************************************************************************/

#include "bmp390.h"

unsigned long BMP3TimeWait = 0;

#include <Wire.h>
#include "i2c_bus.h"
#include <SPI.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_BMP3XX.h"

//#define BMP_SCK 13
//#define BMP_MISO 12
//#define BMP_MOSI 11
//#define BMP_CS 10

Adafruit_BMP3XX bmp;

double dTemp = 0.0;
double dPress = 0.0;
// ALT-QNH wave 6b rework: /F= is the barometric altitude anchored to a base (same as BMx280/BME680), never an
// altitude against 1013.25 hPa. The base is set by bmp390BaseSet() (baroBaseRelatch()); the base pressure is the
// first reading after it.
static float fBaseAlt390 = 0.0f;
static float fBasePress390 = 0.0f;
static bool fBaseSet390 = false;

void setupBMP390(bool bInit)
{
    (void)bInit;
    bmp3_found = false;

    if(!bBMP3ON)
		return;
		
    #if MC_I2C_NEEDS_BUS_RESET
        Wire.end();
        i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
    #endif

    if (!bmp.begin_I2C(0x77, &Wire))
    {
        mlog('W', "wx.fail chip=bmp390 why=not_found");
        return;
    }

    // Set up oversampling and filter initialization
    bmp.setTemperatureOversampling(BMP3_OVERSAMPLING_8X);
    bmp.setPressureOversampling(BMP3_OVERSAMPLING_4X);
    bmp.setIIRFilterCoeff(BMP3_IIR_FILTER_COEFF_3);
    bmp.setOutputDataRate(BMP3_ODR_50_HZ);

    mlog('I', "wx.sensor chip=bmp390");

    bmp3_found = true;
}

bool loopBMP390()
{
	if(!bBMP3ON)
		return false;

	if(!bmp3_found)
		return false;

    #if MC_I2C_NEEDS_BUS_RESET
        Wire.end();
        i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
    #endif

    static bool readFailed = false;
    if (!bmp.performReading())
    {
        // the caller keeps the old values, so this line is the only report: once per failure, each time with --wxdebug
        if(!readFailed || DBG_WX)
            mlog('W', "wx.fail chip=bmp390 why=read");
        readFailed = true;

        return false;
    }
    readFailed = false;

    // a value outside the sensor's range is no reading; the callers test isfinite() and > 0
    const bool tempOk = sensTempPlausible((float)bmp.temperature);
    const bool pressOk = sensPressPlausible((float)(bmp.pressure / 100.0), (float)bmp.temperature, SENS_BMP390_PRESS_MAX_HPA);
    static bool rangeFailed = false;
    if((!tempOk || !pressOk) && !rangeFailed)
        mlog('W', "wx.fail chip=bmp390 why=bad_value t_c=%.1f press_hpa=%.1f", bmp.temperature, bmp.pressure / 100.0);
    rangeFailed = !tempOk || !pressOk;

    dTemp = tempOk ? bmp.temperature + meshcom_settings.node_tempi_off : (double)NAN;
    dPress = pressOk ? bmp.pressure / 100.0 : 0.0;

    if(DBG_WX)
    {	
        mlog('D', "wx.read chip=bmp390 t_c=%.2f press_hpa=%.2f alt_m=%.2f", dTemp, dPress, getPressALT3f());
    }

    return true;
}

double getTemp3()
{
	return dTemp;
}

double getPress3()
{
	return dPress;
}

// Barometric altitude against the base pair; 0.0 = no base yet (the page decides what to show).
float getPressALT3f()
{
    if (fBasePress390 == 0.0f && fBaseSet390 && dPress > 0.0)
        fBasePress390 = (float)dPress;

    const float a = baroAltFromBase((float)dPress, fBasePress390, fBaseAlt390);
    return isfinite(a) ? a : 0.0f;
}

int getPressALT3()
{
    return (int)lroundf(getPressALT3f());
}

void bmp390BaseSet(float alt_m)
{
    fBaseAlt390 = alt_m;
    fBasePress390 = 0.0f;
    fBaseSet390 = true;
}

void bmp390BaseClear(void)
{
    fBaseAlt390 = 0.0f;
    fBasePress390 = 0.0f;
    fBaseSet390 = false;
}

#endif
