#include "configuration.h"
#include "loop_functions_extern.h"
#include "gps_functions.h"
#include "alt_qnh.h"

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

	if(bWXDEBUG && bDisplayCont)	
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

  meshcom_settings.node_temp = bme.temperature + meshcom_settings.node_tempi_off;
  node_temp_ok = true;   // concept B.8: endReading() succeeded above
  meshcom_settings.node_hum = bme.humidity;
  meshcom_settings.node_press = bme.pressure / 100.0;
  // ALT-QNH wave 6b: QNH from QFE, temperature and the current altitude (0 = unknown); the barometric
  // altitude exists only against a base altitude (bme680BaseSet), else 0 and the page decides.
  float qnh680 = qnhFromQfe(meshcom_settings.node_press, meshcom_settings.node_temp, nodeAltNow());
  meshcom_settings.node_press_asl = isfinite(qnh680) ? qnh680 : 0.0f;
  baroBaseEnsure();   // a stored altitude anchors the base here (no GPS needed)
  if (fBasePress680 == 0.0f && fBaseSet680 && meshcom_settings.node_press > 0.0f)
    fBasePress680 = meshcom_settings.node_press;
  const float bme_altf = baroAltFromBase(meshcom_settings.node_press, fBasePress680, fBaseAltidude680);
  int bme_alt = isfinite(bme_altf) ? (int)lroundf(bme_altf) : 0;
  meshcom_settings.node_press_alt = bme_alt;
  meshcom_settings.node_gas_res = bme.gas_resistance / 1000.0;
  // QFE not ready implemented

  if (Serial && bWXDEBUG)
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
