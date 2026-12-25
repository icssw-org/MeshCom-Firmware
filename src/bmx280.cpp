#include "debug_gate.h"  // DBG_GEN/DBG_BLE/DBG_WX: debug lines compiled out on normal nRF52
#include <mesh_log.h>
#include "configuration.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"
#include "gps_functions.h"
#include "alt_qnh.h"
#include "sens_range.h"

#if defined (ENABLE_BMX280)

#include <Arduino.h>

#include <Wire.h>
#include "i2c_bus.h"

#include <BMx280MI.h>

#define I2C_ADDRESS_BMP 0x77
#define I2C_ADDRESS_BME 0x76

uint8_t bmx_i2c_address = 0;

#include "bmx280.h"

unsigned long BMXTimeWait = 0;

float fTemp = 0.0;
bool fTempOk = false;   // concept B.8: fTemp is a real reading (NaN from the chip -> fallback 0.0, not ok)
float fPress = 0.0;
float fHum = 0.0;

float fBaseAltidude = 0;
float fBasePress = 0;
static bool fBaseSet = false;   // a base altitude was handed in by bmxBaseSet() (0 m is a real base)

int maxValideCount=0;


//class derived from BMx280MI that implements communication via an interface other than native I2C or SPI. 
class BMx280Wire : public BMx280MI
{
	public:	
		//constructor of the derived class. 
		//@param address i2c address of the sensor.
		BMx280Wire(uint8_t bmx_i2c_address):
		address_(bmx_i2c_address)	//initialize the BMx280Wire classes private member address_ to the i2c address provided
		{
			//nothing else to do here...
		}
	
	private:
		//this function must be implemented by derived classes. it is used to initialize the interface or check the sensor for example. 
		//@return true on success, false otherwise. 
		bool beginInterface()
		{
			return true;
		}

		//this function must be implemented by derived classes. this function is responsible for reading data from the sensor. 
		//@param reg register to read. 
		//@return read data (1 byte).
		uint8_t readRegister(uint8_t reg)
		{
			uint8_t v = 0;
			if (!i2cReadReg(Wire, address_, reg, &v, 1))
			{
				io_ok_ = false;
				return 0;
			}
			return v;
		}
		
		//this function can be implemented by derived classes. implementing this function is optional, but readings may be incorrect if 
		//it is not (see BMP280 / BME280 datasheet). 
		//@param reg register to read. 
		//@param length number of registers to read (max: 4)
		//@return read data. LSB = last register read. 
		uint32_t readRegisterBurst(uint8_t reg, uint8_t length)
		{
			if (length > 4)
				return 0L;

			uint32_t data = 0L;

			uint8_t b[4];
			if (!i2cReadReg(Wire, address_, reg, b, length))
			{
				io_ok_ = false;
				return 0L;
			}

			for (uint8_t i = 0; i < length; i++)
			{
				data <<= 8;
				data |= b[i];
			}

			return data;
		}

		//this function must be implemented by derived classes. this function is responsible for sending data to the sensor. 
		//@param reg register to write to.
		//@param data data to write to register.
		void writeRegister(uint8_t reg, uint8_t data)
		{
			if (!i2cWriteReg(Wire, address_, reg, &data, 1))
				io_ok_ = false;
		}
	
  public:
		uint8_t address_;		//i2c address of sensor
		bool io_ok_ = true;		//false once any register access failed since the last clear (LIVE-I2C-01)
};

//create an BMx280 object using the I2C interface, I2C address 0x01 and IRQ pin number 2
BMx280Wire bmx280(0x00);

void setupBMX280(bool bNewStart)
{
	if(!bBMPON && !bBMEON)
		return;
		

	// Don't mix BME280 or BMP280 and BME680 they share same addresses
	if(bBME680ON && (bBMPON || bBMEON))
	{
		mlog('E', "wx.fail why=conflict chip=bme680");
		bBMPON=false;
		bBMEON=false;
		bmx_found=false;
		return;
	}

  	if(bBMPON)
	{
		#if MC_I2C_NEEDS_BUS_RESET
			Wire.end();
			i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
		#else
			Wire.endTransmission(true);
		#endif

		#ifdef BMP280_I2C_ADDRESS
			bmx_i2c_address = BMP280_I2C_ADDRESS;
		#else
			bmx_i2c_address = I2C_ADDRESS_BMP;
		#endif
	}
  	else
    	if(bBMEON)
		{
			#if MC_I2C_NEEDS_BUS_RESET
				Wire.end();
				i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
			#else
				Wire.endTransmission(true);
			#endif

			#ifdef BME280_I2C_ADDRESS
				bmx_i2c_address = BME280_I2C_ADDRESS;
			#else
				bmx_i2c_address = I2C_ADDRESS_BME;
			#endif
		}
    	else
      		return;

	if(!bNewStart)
		Wire.endTransmission(true);


	bmx280.address_ = bmx_i2c_address;	//initialize the BMx280Wire classes private member address_ to the i2c address provided


	bmx_found = false;

	fTemp = 0.0;
	fTempOk = false;
	fPress = 0.0;
	fHum = 0.0;

	#if MC_I2C_NEEDS_BUS_RESET
		Wire.end();
		i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
	#endif

	//begin() checks the Interface, reads the sensor ID (to differentiate between BMP280 and BME280)
	//and reads compensation parameters.
	if (!bmx280.begin())
	{
		mlog('E', "wx.fail chip=bmx280 why=init");
		return;
	}

	//reset sensor to default parameters.
	bmx280.resetToDefaults();

	//by default sensing is disabled and must be enabled by setting a non-zero
	//oversampling setting.
	//set an oversampling setting for pressure and temperature measurements.
	bmx280.writeOversamplingPressure(BMx280MI::OSRS_P_x16);
	bmx280.writeOversamplingTemperature(BMx280MI::OSRS_T_x16);

	//if sensor is a BME280, set an oversampling setting for humidity measurements.
	if (bmx280.isBME280())
		bmx280.writeOversamplingHumidity(BMx280MI::OSRS_H_x16);

	if(bmx280.isBME280())
		mlog('I', "wx.sensor chip=bme280 i2c=%02X", bmx_i2c_address);
	else
		mlog('I', "wx.sensor chip=bmp280 i2c=%02X", bmx_i2c_address);

	bmx_is_bme = bmx280.isBME280();
	bmx_found = true;
}

bool loopBMX280(void)
{
	if(!bBMEON && !bBMPON)
		return false;

	if(!bmx_found)
		return false;

	#if MC_I2C_NEEDS_BUS_RESET
		Wire.end();
		i2cBusBegin(Wire, I2C_SDA, I2C_SCL, 100000, 50);
	#endif

	//start a measurement
	if(bmx_start == 0)
	{
		static bool measureFailed = false;
		if (!bmx280.measure())
		{
			// the caller keeps the old values, so this line is the only report: once per failure, each time with --wxdebug
			if(!measureFailed || DBG_WX)
				mlog('W', "wx.fail chip=bmx280 why=start");
			measureFailed = true;
		}
		else
		{
			measureFailed = false;
			bmx_start++;
		}

		return false;
	}

	//wait for the measurement to finish
	bmx280.io_ok_ = true;
	bool bmx_has_value = bmx280.hasValue();
	static bool readFailed = false;
	if(!bmx280.io_ok_)
	{
		// LIVE-I2C-01: a failed bus access fed no real data; keep the previous values, report no fresh reading
		if(!readFailed || DBG_WX)
			mlog('W', "wx.fail chip=bmx280 why=read");
		readFailed = true;
		bmx_start = 0;
		return false;
	}
	readFailed = false;

	if(!bmx_has_value)
	{
		bmx_start++;

		if(bmx_start > 5)
		{
			mlog('W', "wx.fail chip=bmx280 why=bad_value");
			bmx_start = 0;
			return false;
		}
	}

	//important: measurement data is read from the sensor in function hasValue() only. 
	//make sure to call get*() functions only after hasValue() has returned true.
	const float rawPress = bmx280.getPressure() / 100.0f;
	const bool tempOk = sensTempPlausible(bmx280.getTemperature());   // false for NaN too
	const bool pressOk = sensPressPlausible(rawPress, bmx280.getTemperature(), SENS_BMX_PRESS_MAX_HPA);

	// once per failure, with the raw values
	static bool rangeFailed = false;
	if((!tempOk || !pressOk) && !rangeFailed)
		mlog('W', "wx.fail chip=bmx280 why=bad_value t_c=%.1f press_hpa=%.1f", bmx280.getTemperature(), rawPress);
	rangeFailed = !tempOk || !pressOk;

	if(!tempOk)
	{
		fTemp = 0.0;
		fTempOk = false;   // failed read: the 0.0 fallback is not a reading
	}
	else
	{
		fTemp = bmx280.getTemperature() + meshcom_settings.node_tempi_off;
		fTempOk = true;
	}


	fPress = pressOk ? rawPress : 0.0f;   // 0 = no reading

	if(DBG_WX)
	{
		mlog('D', "wx.read chip=bmx280 press_hpa=%.2f t_c=%.2f", fPress, fTemp);
	}

	if (bmx280.isBME280())
	{
	  	if(!tempOk || isnan(bmx280.getHumidity()))   // computed with the temperature of the same measurement
			fHum = 0.0;
		else
			fHum = bmx280.getHumidity();

		if(DBG_WX)
		{
			mlog('D', "wx.read chip=bmx280 hum=%.2f", fHum);
		}
	}
	else
		fHum = 0.0;

	return true;
}

float getTemp()
{
	return fTemp;
}

bool getTempOk()
{
	return fTempOk;
}

float getPress()
{
	return fPress;
}

float getHum()
{
	return fHum;
}

float getPressALTf()
{
	// GPS-08: Selbst-Latch statt Persistierung. Ein Struct-Feld wuerde
	// FLASH_STRUCT_VERSION kippen und damit die Settings der ganzen Flotte
	// zuruecksetzen -- und ein alter Druck nach langem Stromlos-Sein waere
	// schlimmer als gar keiner. fBaseAltidude wird ohnehin binnen eines
	// 60s-WX-Ticks ueber bmxBaseSet() gesetzt -- hier wird nur der dazu
	// passende Druck nachgezogen. Ohne Basishoehe bleibt die Hoehe 0. --setpress bleibt der manuelle Override.
	if(fBasePress == 0.0f && fBaseSet && fPress != 0.0f)
		fBasePress = fPress;

	// One meaning of /F= on every sensor: altitude anchored to the base pair (baroAltFromBase), 0.0 = no base yet.
	const float a = baroAltFromBase(fPress, fBasePress, fBaseAltidude);
	return isfinite(a) ? a : 0.0f;
}

int getPressALT()
{
	// GPS-09: float-Praezision ist fuer die GPS-05b-Fusion da;
	// node_press_alt bleibt bewusst int (siehe bug doc §9).
	return (int)lround(getPressALTf());
}

// ALT-QNH wave 6b: the only way to set the base altitude (typed value, GPS settle, relatch). The base
// pressure is cleared so getPressALTf() re-anchors it on the next pressure read, always together.
void bmxBaseSet(float alt_m)
{
	fBaseAltidude = alt_m;
	fBasePress = 0;
	fBaseSet = true;
}

// Altitude "not set": no base, no barometric altitude (getPressALTf() returns 0.0 until bmxBaseSet() again).
void bmxBaseClear(void)
{
	fBaseAltidude = 0;
	fBasePress = 0;
	fBaseSet = false;
}

#endif
