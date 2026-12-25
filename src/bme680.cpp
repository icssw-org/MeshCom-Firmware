#include "debug_gate.h"  // DBG_GEN/DBG_BLE/DBG_WX: debug lines compiled out on normal nRF52
#include "configuration.h"
#include "loop_functions_extern.h"
#include "gps_functions.h"
#include "alt_qnh.h"
#include "sens_valid.h"   // APP-SENS-01

#if defined (ENABLE_BMX680)

#include <Arduino.h>

#include <Wire.h>

#include <Adafruit_BME680.h> 
#include <Adafruit_Sensor.h>
#ifdef NRF52_SERIES
#include <WisBlock-API.h>
#else
#include "esp32/esp32_flash.h"
#endif

#include "bme680.h"

Adafruit_BME680 bme;

#define SEALEVELPRESSURE_HPA (1013.25)

// BME680 I2C addresses
#define I2C_ADDRESS_BME680_1 0x76
#define I2C_ADDRESS_BME680_2 0x77


float fBaseAltidude680 = 0;
float fBasePress680 = 0;   // 0 = re-anchor with the next read (bme680BaseSet)
static bool fBaseSet680 = false;   // a base altitude was handed in by bme680BaseSet() (0 m is a real base)



void setupBME680()
{

	if(DBG_WX && bDisplayCont)	
		Serial.printf("bBME680ON:%i\n", bBME680ON);

  // Don't mix BME280 or BMP280 and BME680 they share same addresses
  if(bBME680ON && (bBMEON || bBMPON))
  {
    Serial.println("[INIT]...BME680 and BMx280 can't be used together!");
    bBME680ON=false;
    bme680_found=false;
  }

  if(!bBME680ON)
    return;

  uint8_t foundAddr = 0; // 1 = 0x76, 2 = 0x77, 3 = both

  // check if the sensor is found on the I2C bus
  Wire.beginTransmission(I2C_ADDRESS_BME680_1);
  int error = Wire.endTransmission();

  if (error == 0) {
    Serial.println("[INIT]...BME680 sensor found at 0x76");
    foundAddr = 1;
  } else {
    Serial.println("[INIT]...BME680 sensor not found at 0x76");
  }
  Wire.beginTransmission(I2C_ADDRESS_BME680_2);
  error = Wire.endTransmission();
  if (error == 0) {
    Serial.println("[INIT]...BME680 sensor found at 0x77");
    foundAddr += 2;
  } else {
    Serial.println("[INIT]...BME680 sensor not found at 0x77");
  }

  // if none found or there is another sensor on the other address return for now!!! TODO: fix this
  if (foundAddr == 0 || foundAddr == 3)
  {
    Serial.println("[INIT]...Could not find BME680 sensor or Address conflict!");
    return;
  }

  // N-27: Ein ACK auf die Adresse beweist nur, dass dort UEBERHAUPT jemand
  // antwortet -- nicht, dass es ein BME680 ist. 0x76 und 0x77 teilen sich
  // BME280, BMP280 und BME680, wie der Kommentar oben selbst festhaelt.
  // Erst begin() liest die Chip-ID und ist damit die einzige Stelle, die die
  // drei auseinanderhaelt. Der Rueckgabewert wurde bisher verworfen und
  // bme680_found allein aus dem ACK gesetzt: auf einem Board mit BME280 an
  // 0x76 meldete der Node dann "BME680 sensor found", "--wx" zeigte
  // "BME680: on (found)", und jeder Lesezyklus druckte dauerhaft
  // "Failed to complete reading :(", ohne dass irgendetwas den Zustand
  // zuruecksetzte.
  bool bme680_begin_ok = false;

  switch (foundAddr)
  {
    case 1:
      bme680_begin_ok = bme.begin(I2C_ADDRESS_BME680_1);
      break;
    case 2:
      bme680_begin_ok = bme.begin(I2C_ADDRESS_BME680_2);
      break;
  }

  if(!bme680_begin_ok)
  {
    Serial.printf("[INIT]...BME680 an 0x%02X antwortet, ist aber keiner (Chip-ID passt nicht) - BME680 aus\n",
                  (foundAddr == 1) ? I2C_ADDRESS_BME680_1 : I2C_ADDRESS_BME680_2);
    Serial.println("[INIT]...Vermutlich ein BME280/BMP280 - mit --bme on bzw. --bmp on aktivieren");

    bme680_found = false;
    bBME680ON = false;   // wie im Konflikt-Zweig oben: nur Laufzeit, nicht gespeichert

    return;
  }

  bme680_found = true;

  // Set up oversampling and filter initialization
  bme.setTemperatureOversampling(BME680_OS_8X);
  bme.setHumidityOversampling(BME680_OS_2X);
  bme.setPressureOversampling(BME680_OS_4X);
  bme.setIIRFilterSize(BME680_FILTER_SIZE_3);
  bme.setGasHeater(320, 150); // 320*C for 150 ms

}


// get the time when the sensor reading will be completed
int bme680_get_endTime()
{
  if(!bBME680ON || !bme680_found)
    return 0;

  return bme.beginReading();
}


// get the sensor reading
void getBME680()
{
  
  if(!bBME680ON || !bme680_found)
    return;

  if (!bme.endReading()) {
    Serial.println(F("Failed to complete reading :("));
    return;
  }

  // APP-SENS-01: endReading() succeeded, but a value can still be NaN or 0: a bad value never overwrites a quantity that a
  // good read of any sensor stamped within the limit (sensMayWrite), and only a good one stamps
  const uint32_t t_now = (uint32_t)millis();
  const float temp680 = bme.temperature + meshcom_settings.node_tempi_off;
  const float press680 = bme.pressure / 100.0;
  const bool temp_good = isfinite(temp680);
  const bool hum_good = isfinite(bme.humidity);
  const bool press_good = isfinite(press680) && press680 > 0.0f;   // a pressure of 0 is no reading
  if (sensMayWrite(SENSQ_TEMP, temp_good, t_now))
  {
    meshcom_settings.node_temp = temp680;
    node_temp_ok = temp_good;   // concept B.8: endReading() succeeded above
    if (temp_good)
      sensStamp(SENSQ_TEMP, t_now);
  }
  if (sensMayWrite(SENSQ_HUM, hum_good, t_now))
  {
    meshcom_settings.node_hum = bme.humidity;
    if (hum_good)
      sensStamp(SENSQ_HUM, t_now);
  }
  if (sensMayWrite(SENSQ_PRES, press_good, t_now))
  {
    meshcom_settings.node_press = press680;
    if (press_good)
      sensStamp(SENSQ_PRES, t_now);
  }
  // ALT-QNH wave 6b: QNH from QFE, temperature and the current altitude (0 = unknown); the barometric
  // altitude exists only against a base altitude (bme680BaseSet), else 0 and the page decides.
  float qnh680 = qnhFromQfe(press680, temp680, nodeAltNow());
  if (sensMayWrite(SENSQ_QNH, press_good && isfinite(qnh680), t_now))
  {
    meshcom_settings.node_press_asl = isfinite(qnh680) ? qnh680 : 0.0f;
    if (press_good && isfinite(qnh680))
      sensStamp(SENSQ_QNH, t_now);
  }
  baroBaseEnsure();   // a stored altitude anchors the base here (no GPS needed)
  if (fBasePress680 == 0.0f && fBaseSet680 && press_good)
    fBasePress680 = press680;
  const float bme_altf = baroAltFromBase(press680, fBasePress680, fBaseAltidude680);
  int bme_alt = isfinite(bme_altf) ? (int)lroundf(bme_altf) : 0;
  if (sensMayWrite(SENSQ_ALT, press_good && bme_alt != 0, t_now))   // 0 = no base yet
  {
    meshcom_settings.node_press_alt = bme_alt;
    if (press_good && bme_alt != 0)
      sensStamp(SENSQ_ALT, t_now);
  }
  const float gas680 = bme.gas_resistance / 1000.0;
  const bool gas_good = isfinite(gas680);
  if (sensMayWrite(SENSQ_GAS, gas_good, t_now))
  {
    meshcom_settings.node_gas_res = gas680;
    if (gas_good)
      sensStamp(SENSQ_GAS, t_now);
  }
  // QFE not ready implemented

  if (Serial && DBG_WX)
  {
    Serial.print("BME680: ");
    Serial.print(F("Temperature = "));
    Serial.print(meshcom_settings.node_temp);
    Serial.println(F(" °C"));

    Serial.print(F("Pressure = "));
    Serial.print(meshcom_settings.node_press);
    Serial.println(F(" hPa"));

    Serial.print(F("Humidity = "));
    Serial.print(meshcom_settings.node_hum);
    Serial.println(F(" %rH"));

    Serial.print(F("Gas = "));
    Serial.print(meshcom_settings.node_gas_res);
    Serial.println(F(" KOhm"));

    Serial.print(F("Approx. Altitude = "));
    Serial.print(bme_alt);
    Serial.println(F(" m"));
    
    Serial.println();
  }
}

void bme680BaseSet(float alt_m)
{
	fBaseAltidude680 = alt_m;
	fBasePress680 = 0;
	fBaseSet680 = true;
}

void bme680BaseClear(void)
{
	fBaseAltidude680 = 0;
	fBasePress680 = 0;
	fBaseSet680 = false;
}

#endif
