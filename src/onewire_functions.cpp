#include "debug_gate.h"  // DBG_GEN/DBG_BLE/DBG_WX: debug lines compiled out on normal nRF52
#include "loop_functions.h"
#include "loop_functions_extern.h"

#include "onewire_functions.h"
#include "sens_valid.h"         // APP-SENS-01: sensStamp() after a good read
#include "settings_sanitize.h"   // SENS-04: dht_type_valid / sanitize_dht_type / dht_probe_step

byte i;
byte present = 0;
//byte type_s;
byte data[9];
byte addr[8];
float celsius, fahrenheit;

// SENS-03: a DS18x20 delivered a CRC-valid reading (set with node_temp2). Unlike one_found, which only says
// the pin was opened, this tells RM `sens` a DS18B20 really sits on the bus (a DHT leaves it false).
bool ds18_found = false;
#define DHT_TEMP_MIN_C (-40.0f)   // DHT22 range; the DHT11 (0..50 C) stays inside it
#define DHT_TEMP_MAX_C 80.0f
bool dht_ok = false;   // SENS-03: last DHT read gave valid T and H
// DHT-PROBE-01: dht_found latches on the first valid read (dht_probe_step); until then up to DHT_PROBE_TRIES reads are tried.
uint8_t dht_probe_left = 0;

#ifdef OneWire_GPIO
//--------------------------------------------------------------------------

#include <DHT.h>
#include <DHT_U.h>

// Feather HUZZAH ESP8266 note: use pins 3, 4, 5, 12, 13 or 14 --
// Pin 15 can work but DHT must be disconnected during program upload.

// SENS-04: the sensor type is the persisted setting node_dht_type (--dht 11|22, default 11). The library has no
// type setter, so the object is created in init_onewire_dht() after the settings are loaded, with the
// configured pin and type (DHT11 == 11, DHT22 == 22 in DHT.h).

// See guide for details on sensor wiring and usage:
//   https://learn.adafruit.com/dht/overview

uint32_t delayMS;
static DHT_Unified *dht = nullptr;

void init_onewire_dht()
{
    dht_found = false;
    dht_ok = false;
    dht_probe_left = 0;
    
    if(!bONEWIRE)
        return;

    meshcom_settings.node_temp = 0;
    node_temp_ok = false;   // concept B.8: the 0 is not a reading
    meshcom_settings.node_hum = 0;
    
    #ifdef BOARD_TBEAM
        if(meshcom_settings.node_owgpio == 16)
        {
            meshcom_settings.node_owgpio = 0;
        }
    #endif

    sanitize_dht_type(meshcom_settings.node_dht_type, nullptr);

    Serial.printf("[INIT]...ONEWIRE - DHT GPIO:%i TYPE:%i\n", meshcom_settings.node_owgpio, meshcom_settings.node_dht_type);

    if(meshcom_settings.node_owgpio <= 0)
    {
        #ifdef OneWire_GPIO
            // R3-03: Der Makro-Rueckfall lief UNGEPRUEFT. Acht Varianten
            // trugen `OneWire_GPIO 99` -- auf keinem dieser Boards ein
            // gueltiger GPIO -- und der Wert ging trotzdem bis hierher.
            // Der Laufzeitweg prueft laengst: --owgpio weist <= 2 zurueck
            // (command_functions.cpp:1984). Dieselbe Pruefung fehlte auf
            // dem Makro-Weg, und im DS18-Zweig setzte er zusaetzlich
            // one_found = true -- der Knoten meldete also einen Sensor an
            // einem Pin, den es nicht gibt.
            if(OneWire_GPIO <= 0)
                return;

            meshcom_settings.node_owgpio = OneWire_GPIO;
        #else
            return;
        #endif
    }

    // SENS-04: the former block-local objects never reached dht.begin(), which ran on a global built with the
    // compile-time pin; build the one object here with the configured pin and type.
    // Invariant: `dht` is created, read and deleted from the loop task only (readDHT/--dht/init run there);
    // no other task holds the pointer, so the delete needs no lock. Do not touch it from another task.
    if(dht != nullptr)
        delete dht;
    dht = new DHT_Unified(meshcom_settings.node_owgpio, (uint8_t)meshcom_settings.node_dht_type);

    dht->begin();

    // DHT-PROBE-01: begin() only arms the pin; "found" is decided by the first valid read in loop_onewire_dht().
    sensor_t sensor;
    dht->temperature().getSensor(&sensor);

    // Set delay between sensor readings based on sensor details.
    delayMS = sensor.min_delay / 1000;

    dht_probe_left = DHT_PROBE_TRIES;
}

bool loop_onewire_dht()
{
    if(dht == nullptr || !(dht_found || dht_probe_left > 0))
    {
        dht_ok = false;
        return false;
    }
    bool read_ok = true;   // SENS-03

    // Delay between measurements.
    /* defined by mainloop
    delay(delayMS);
    
    if(DBG_WX)
        Serial.printf("delayMS: %u\n", delayMS);
    */

    // Get temperature event and print its value.
    sensors_event_t event;
    dht->temperature().getEvent(&event);
    // APP-SENS-01: a reading outside the DHT's range (-40..80 C, 0..100 %) is a bad read like a NaN
    if (isnan(event.temperature) || event.temperature < DHT_TEMP_MIN_C || event.temperature > DHT_TEMP_MAX_C)
    {
        if(DBG_WX)
            Serial.println(F("Error reading temperature (DHT)!"));

        read_ok = false;
        // concept B.8: the DHT delivered nothing, the old node_temp is stale - unless another sensor's good temperature
        // is current (sensMayWrite), which a failed DHT must not mark as stale
        if(sensMayWrite(SENSQ_TEMP, false, (uint32_t)millis()))
            node_temp_ok = false;
    }
    else
    {
        meshcom_settings.node_temp = event.temperature + meshcom_settings.node_tempi_off;
        node_temp_ok = true;    // concept B.8
        sensStamp(SENSQ_TEMP, (uint32_t)millis());   // APP-SENS-01

        if(DBG_WX)
        {
            Serial.print(F("Temperature (DHT) = "));
            Serial.print(meshcom_settings.node_temp);   // corrected, like the other drivers
            Serial.println(F("°C"));
        }
    }

    // Get humidity event and print its value.
    dht->humidity().getEvent(&event);
    if (isnan(event.relative_humidity) || event.relative_humidity < 0.0f || event.relative_humidity > 100.0f)
    {
        if(DBG_WX)
            Serial.println(F("Error reading humidity (DHT)!"));

        read_ok = false;
    }
    else
    {
        meshcom_settings.node_hum = event.relative_humidity;
        sensStamp(SENSQ_HUM, (uint32_t)millis());   // APP-SENS-01

        if(DBG_WX)
        {
            Serial.print(F("Humidity (DHT) = "));
            Serial.print(event.relative_humidity);
            Serial.println(F("%"));
        }
    }

    const bool was_found = dht_found;
    dht_probe_step(dht_found, dht_probe_left, read_ok);
    dht_ok = read_ok;

    if(!was_found && dht_found)
        Serial.printf("[INIT]...DHT%i found\n", meshcom_settings.node_dht_type);
    else
    if(!dht_found && dht_probe_left == 0)
        Serial.printf("[INIT]...DHT%i not found\n", meshcom_settings.node_dht_type);

    return true;
}

//--------------------------------------------------------------------------

#include <OneWire.h>

unsigned long onewireTimeWait = 0;

OneWire ds;

void PrintBytes(const uint8_t* addr, uint8_t count, bool newline=false)
{
  for (uint8_t i = 0; i < count; i++) {
    Serial.print(addr[i]>>4, HEX);
    Serial.print(addr[i]&0x0f, HEX);
  }
  if (newline)
    Serial.println();
}

void init_onewire_ds18(void)
{
    one_found = false;
    ds18_found = false;

    if(!bONEWIRE)
        return;

    #ifdef BOARD_TBEAM
        if(meshcom_settings.node_owgpio == 16)
        {
            meshcom_settings.node_owgpio = 0;
        }
    #endif

    Serial.printf("[INIT]...ONEWIRE - DS18 GPIO:%i\n", meshcom_settings.node_owgpio);

    if(meshcom_settings.node_owgpio > 0)
    {
        ds.begin(meshcom_settings.node_owgpio);
        one_found=true;
    }
    else
    {
        #ifdef OneWire_GPIO
            // R3-03: Der Makro-Rueckfall lief UNGEPRUEFT. Acht Varianten
            // trugen `OneWire_GPIO 99` -- auf keinem dieser Boards ein
            // gueltiger GPIO -- und der Wert ging trotzdem bis hierher.
            // Der Laufzeitweg prueft laengst: --owgpio weist <= 2 zurueck
            // (command_functions.cpp:1984). Dieselbe Pruefung fehlte auf
            // dem Makro-Weg, und im DS18-Zweig setzte er zusaetzlich
            // one_found = true -- der Knoten meldete also einen Sensor an
            // einem Pin, den es nicht gibt.
            if(OneWire_GPIO <= 0)
                return;

            meshcom_settings.node_owgpio = OneWire_GPIO;
            ds.begin(meshcom_settings.node_owgpio);
            one_found=true;
        #endif
    }
}

// concept B.8: a DS18 dropout makes node_temp2 stale, unless another sensor's good outdoor temperature (SHT21) is current
static void ds18Dropout(void)
{
    if(sensMayWrite(SENSQ_TOUT, false, (uint32_t)millis()))
        node_temp2_ok = false;
}

bool loop_onewire_ds18()
{
    if(!one_found)
    {
        ds18_found = false;
        meshcom_settings.node_temp2 = 0;
        node_temp2_ok = false;   // concept B.8
        return false;
    }

    if(one_start == 0)
    {
        if (!ds.search(addr))
        {
            if(DBG_WX && bDisplayCont)
            {
                Serial.println("No more OneWire addresses.");
            }
            ds.reset_search();
            ds18_found = false;
            ds18Dropout();   // concept B.8: dropout
            return false;
        }

        if(DBG_WX && bDisplayCont)
        {
            Serial.print("ROM =");
            for( i = 0; i < 8; i++)
            {
                Serial.write(' ');
                Serial.print(addr[i], HEX);
            }
        }

        if (OneWire::crc8(addr, 7) != addr[7])
        {
            Serial.println("OneWire CRC is not valid!");
            one_found=false;
            ds18_found = false;
            ds18Dropout();   // concept B.8: dropout
            return false;
        }

        if(DBG_WX && bDisplayCont)
        {
            Serial.println();
        }

        // the first ROM byte indicates which chip
        switch (addr[0])
        {
            case 0x10:
                if(DBG_WX && bDisplayCont)
                    Serial.println("  Chip = DS18S20");  // or old DS1820
                //type_s = 1;
                break;
            case 0x28:
                if(DBG_WX && bDisplayCont)
                    Serial.println("  Chip = DS18B20");
                //type_s = 0;
                break;
            case 0x22:
                if(DBG_WX && bDisplayCont)
                    Serial.println("  Chip = DS1822");
                //type_s = 0;
                break;
            default:
                if(DBG_WX && bDisplayCont)
                    Serial.println("Device is not a DS18x20 family device.");
                one_found=false;
                ds18_found = false;
                ds18Dropout();   // concept B.8: dropout
                return false;
        } 

        ds.reset();
        ds.select(addr);
        ds.write(0x44, 1);        // start conversion, with parasite power on at the end

        //delay(1000);     // maybe 750ms is enough, maybe not
        one_start++;

        return false;
    }
    // we might do a ds.depower() here, but the reset will take care of it.

    present = ds.reset();
    ds.select(addr);    
    ds.write(0xBE);         // Read Scratchpad

    if(DBG_WX && bDisplayCont)
    {
        Serial.print("  Data = ");
        Serial.print(present, HEX);
        Serial.print(" ");
    }

    for ( i = 0; i < 9; i++)
    {
        // we need 9 bytes
        data[i] = ds.read();
        if(DBG_WX && bDisplayCont)
        {
            Serial.print(data[i], HEX);
            Serial.print(" ");
        }
    }

    ds.reset_search();

    if(DBG_WX && bDisplayCont)
    {
        Serial.print(" CRC=");
        Serial.print(OneWire::crc8(data, 8), HEX);
        Serial.println();
    }

    if(OneWire::crc8(data, 8) == (uint8_t)data[8])
    {
        // Convert the data to actual temperature
        // because the result is a 16 bit signed integer, it should
        // be stored to an "int16_t" type, which is always 16 bits
        // even when compiled on a 32 bit processor.
        
        byte MSB = data[1];
        byte LSB = data[0];

        float tempRead = (int16_t)((MSB << 8) | LSB); //using two's compliment
        float TemperatureSum = tempRead / 16.0;
    
    /*
        if (type_s)
        {
            raw = raw << 3; // 9 bit resolution default
            if (data[7] == 0x10)
            {
                // "count remain" gives full 12 bit resolution
                raw = (raw & 0xFFF0) + 12 - data[6];
            }
        }
        else
        {
            byte cfg = (data[4] & 0x60);
            // at lower res, the low bits are undefined, so let's zero them
            if (cfg == 0x00) raw = raw & ~7;  // 9 bit resolution, 93.75 ms
            else if (cfg == 0x20) raw = raw & ~3; // 10 bit res, 187.5 ms
            else if (cfg == 0x40) raw = raw & ~1; // 11 bit res, 375 ms
            //// default is 12 bit resolution, 750 ms conversion time
        }
    */
        celsius = TemperatureSum + meshcom_settings.node_tempo_off;
        fahrenheit = celsius * 1.8 + 32.0;

        if(DBG_WX)
        {
            Serial.print("Temperature (DS18) = ");
            Serial.print(celsius);
            Serial.print(" Celsius, ");
            Serial.print(fahrenheit);
            Serial.println(" Fahrenheit");
        }

        meshcom_settings.node_temp2 = celsius;
        node_temp2_ok = true;    // concept B.8
        ds18_found = true;
        sensStamp(SENSQ_TOUT, (uint32_t)millis());   // APP-SENS-01 (a DS18B20 that never converted reads 85.0: not told apart)
    }
    else
    {
        ds18_found = false;
        ds18Dropout();   // concept B.8: dropout, the old node_temp2 is stale
        if(DBG_WX)
        {
            Serial.println("Temperature (DS18) = CRC ERROR");
        }
    }

    return true;
}
//--------------------------------------------------------------------------
#endif