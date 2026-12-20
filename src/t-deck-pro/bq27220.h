

#ifndef BQ27227_H
#define BQ27227_H

#include <stddef.h>
#include <stdint.h>
#include <i2c_bus.h>

// IMPL-1217 W3 / LIVE-I2C-01: checked register helpers, pure (no Arduino types) so
// a host test can run them against a fake bus. The gauge read stays stop-then-read
// (endTransmission(true), then requestFrom), the sequence the driver always used;
// i2c_bus.h's i2cReadReg uses a repeated start and is deliberately not used for reads.
// Writes are exactly i2cWriteReg (reg byte, payload, stop).

// False on NACK, on fewer than count bytes, or on any read() < 0. dest is unspecified on failure.
template <class W>
bool bq27220ReadBytes(W &w, uint8_t addr, uint8_t reg, uint8_t *dest, uint8_t count)
{
    w.beginTransmission(addr);
    w.write(reg);
    if (w.endTransmission(true) != 0)
        return false;
    if ((size_t)w.requestFrom(addr, count) != (size_t)count)
        return false;
    for (uint8_t i = 0; i < count; i++)
    {
        int v = w.read();
        if (v < 0)
            return false;
        dest[i] = (uint8_t)v;
    }
    return true;
}

template <class W>
bool bq27220WriteBytes(W &w, uint8_t addr, uint8_t reg, const uint8_t *src, uint8_t count)
{
    return i2cWriteReg(w, addr, reg, src, count);
}

// Last good value per command code, so a failed read shows the previous value
// instead of stack garbage (the UI getters return plain uint16_t).
#define BQ27220_CACHE_SLOTS 16
struct Bq27220Cache {
    uint8_t reg[BQ27220_CACHE_SLOTS];
    uint16_t val[BQ27220_CACHE_SLOTS];
    uint8_t n;
};

inline void bq27220CacheInit(Bq27220Cache *c) { c->n = 0; }

// Little-endian 16-bit read. *ok (optional) tells whether the read succeeded; on failure the
// last good value of that register is returned (0 when there is none).
template <class W>
uint16_t bq27220ReadU16(W &w, uint8_t addr, uint8_t reg, Bq27220Cache *c, bool *ok)
{
    uint8_t d[2];
    uint8_t slot = c->n;
    for (uint8_t i = 0; i < c->n; i++)
        if (c->reg[i] == reg) { slot = i; break; }

    if (bq27220ReadBytes(w, addr, reg, d, 2))
    {
        uint16_t v = (uint16_t)(((uint16_t)d[1] << 8) | d[0]);
        if (slot == c->n && c->n < BQ27220_CACHE_SLOTS)
        {
            c->reg[c->n] = reg;
            c->n++;
        }
        if (slot < c->n)
            c->val[slot] = v;
        if (ok) *ok = true;
        return v;
    }
    if (ok) *ok = false;
    return slot < c->n ? c->val[slot] : 0;
}

#ifndef BQ27220_PURE_ONLY

#include "Arduino.h"
#include <Wire.h>
#include "bq27220_def.h"
#include "bq27220_data_memory.h"

#ifndef DEFAULT_SCL
#define DEFAULT_SCL  40
#endif

#ifndef DEFAULT_SDA
#define DEFAULT_SDA  39
#endif

typedef union ControlStatus{
    struct __reg
    {
        // Low byte, Low bit first
        uint8_t BATT_ID : 3; /**< Battery Identification */
        bool SNOOZE     : 1; /**< SNOOZE mode is enabled */
        bool BCA        : 1; /**< fuel gauge board calibration routine is active */
        bool CCA        : 1; /**< Coulomb Counter Calibration routine is active */
        uint8_t RSVD0   : 2; /**< Reserved */
        // High byte, Low bit first
        uint8_t RSVD1; /**< Reserved */
    } reg;
    uint16_t full;
} BQ27220ControlStatus;

typedef union BatteryStatus {
    struct __reg
    {
        // Low byte, Low bit first
        uint16_t DSG        : 1; /**< The device is in DISCHARGE */
        uint16_t SYSDWN     : 1; /**< System down bit indicating the system should shut down */
        uint16_t TDA        : 1; /**< Terminate Discharge Alarm */
        uint16_t BATTPRES   : 1; /**< Battery Present detected */
        uint16_t AUTH_GD    : 1; /**< Detect inserted battery */
        uint16_t OCVGD      : 1; /**< Good OCV measurement taken */
        uint16_t TCA        : 1; /**< Terminate Charge Alarm */
        uint16_t RSVD       : 1; /**< Reserved */
        // High byte, Low bit first
        uint16_t CHGING     : 1; /**< Charge inhibit */
        uint16_t FC         : 1; /**< Full-charged is detected */
        uint16_t OTD        : 1; /**< Overtemperature in discharge condition is detected */
        uint16_t OTC        : 1; /**< Overtemperature in charge condition is detected */
        uint16_t SLEEP      : 1; /**< Device is operating in SLEEP mode when set */
        uint16_t OCVFALL    : 1; /**< Status bit indicating that the OCV reading failed due to current */
        uint16_t OCVCOMP    : 1; /**< An OCV measurement update is complete */
        uint16_t FD         : 1; /**< Full-discharge is detected */
    } reg;
    uint16_t full;
}BQ27220BatteryStatus;

typedef enum {
    Bq27220OperationStatusSecSealed = 0b11,
    Bq27220OperationStatusSecUnsealed = 0b10,
    Bq27220OperationStatusSecFull = 0b01,
} Bq27220OperationStatusSec;

typedef union OperationStatus{
    struct __reg
    {
        // Low byte, Low bit first
        bool CALMD      : 1; /**< Calibration mode enabled */
        uint8_t SEC     : 2; /**< Current security access */
        bool EDV2       : 1; /**< EDV2 threshold exceeded */
        bool VDQ        : 1; /**< Indicates if Current discharge cycle is NOT qualified or qualified for an FCC updated */
        bool INITCOMP   : 1; /**< gauge initialization is complete */
        bool SMTH       : 1; /**< RemainingCapacity is scaled by smooth engine */
        bool BTPINT     : 1; /**< BTP threshold has been crossed */
        // High byte, Low bit first
        uint8_t RSVD1   : 2; /**< Reserved */
        bool CFGUPDATE  : 1; /**< Gauge is in CONFIG UPDATE mode */
        uint8_t RSVD0   : 5; /**< Reserved */
    } reg;
    uint16_t full;
} BQ27220OperationStatus;

typedef union GaugingStatus{
    struct __reg
    {
        // Low byte, Low bit first
        bool FD       : 1; /**< Full Discharge */
        bool FC       : 1; /**< Full Charge */
        bool TD       : 1; /**< Terminate Discharge */
        bool TC       : 1; /**< Terminate Charge */
        bool RSVD0    : 1; /**< Reserved */
        bool EDV      : 1; /**< Cell voltage is above or below EDV0 threshold */
        bool DSG      : 1; /**< DISCHARGE or RELAXATION */
        bool CF       : 1; /**< Battery conditioning is needed */
        // High byte, Low bit first
        uint8_t RSVD1 : 2; /**< Reserved */
        bool FCCX     : 1; /**< fcc1hz clock going into CC: 0 = 1 Hz, 1 = 16 Hz*/
        uint8_t RSVD2 : 2; /**< Reserved */
        bool EDV1     : 1; /**< Cell voltage is above or below EDV1 threshold */
        bool EDV2     : 1; /**< Cell voltage is above or below EDV2 threshold */
        bool VDQ      : 1; /**< Charge cycle FCC update qualification */
    } reg;
    uint16_t full;
} BQ27220GaugingStatus;

class BQ27220{
public:
    BQ27220() : wire(&Wire), addr{BQ27220_I2C_ADDRESS}, scl(DEFAULT_SCL), sda(DEFAULT_SDA)
    {}

    bool begin()
    {
        return wire->begin(DEFAULT_SDA, DEFAULT_SCL);
    }

    bool getIsCharging(void){
        BQ27220BatteryStatus batt;
        if(getBatteryStatus(&batt)) {
            return !batt.reg.DSG;
        }
        return false;
    }

    bool getCharingFinish(void)
    {
        BQ27220BatteryStatus batt;
        if(!getBatteryStatus(&batt))
            return false;   // LIVE-FU-02: failed bus read -- not "finished" from an uninitialised union
        if(!(batt.reg.DSG || getCurrent()) )
            return true;
        return false;
    }

    bool parameterCheck(uint16_t address, uint32_t value, size_t size, bool update);
    bool dateMemoryCheck(const BQ27220DMData *data_memory, bool update);

    bool init(const BQ27220DMData *data_memory = gauge_data_memory);
    bool reset(void);

    // Sealed Access
    bool sealAccess(void);
    bool unsealAccess(void);
    bool fullAccess(void);

    // get
    uint16_t getDeviceNumber(void);  // sub-commands
    uint16_t getVoltage(void);
    int16_t getCurrent(void);
    bool getControlStatus(BQ27220ControlStatus *ctrl_sta);
    bool getBatteryStatus(BQ27220BatteryStatus *batt_sta);
    bool getOperationStatus(BQ27220OperationStatus *oper_sta);
    bool getGaugingStatus(BQ27220GaugingStatus *gauging_sta);
    uint16_t getTemperature(void);
    uint16_t getFullChargeCapacity(void);
    uint16_t getDesignCapacity(void);
    uint16_t getRemainingCapacity(void);
    uint16_t getStateOfCharge(void);
    uint16_t getStateOfHealth(void);
    uint16_t getChargeVoltageMax(void);

    // i2c
    // LIVE-14: checked read; false leaves *out untouched
    bool readRegU16Checked(uint16_t reg, uint16_t *out) {
        uint8_t data[2];
        if(!i2cReadBytes(reg, data, 2)) return false;
        *out = ((uint16_t) data[1] << 8) | data[0];
        return true;
    }
    // On a failed read: last good value of this register (0 when none), see Bq27220Cache.
    uint16_t readRegU16(uint16_t reg) {
        return bq27220ReadU16(*wire, addr, (uint8_t)reg, &cache, NULL);
    }

    // uint16_t readCtrlWord(uint16_t fun) {
    //     uint8_t msb = (fun >> 8);
    //     uint8_t lsb = (fun & 0x00FF);
    //     uint8_t cmd[2] = { lsb, msb };
    //     uint8_t data[2] = {0};

    //     i2cWriteBytes((uint8_t)BQ27220_COMMAND_CONTROL, cmd, 2);

    //     if (i2cReadBytes((uint8_t) 0, data, 2)) {
    //         return ((uint16_t)data[1] << 8) | data[0];
    //     }
    //     return 0;
    // }

    bool controlSubCmd(uint16_t sub_cmd)
    {
        uint8_t msb = (sub_cmd >> 8);
        uint8_t lsb = (sub_cmd & 0x00FF);
        uint8_t buf[2] = { lsb, msb };
        return i2cWriteBytes(CommandControl, buf, 2);
    }

    bool i2cReadBytes(uint8_t reg, uint8_t * dest, uint8_t count) {
        return bq27220ReadBytes(*wire, addr, reg, dest, count);
    }

    bool i2cWriteBytes(uint8_t reg, uint8_t * src, uint8_t count) {
        return bq27220WriteBytes(*wire, addr, reg, src, count);
    }

private:
    TwoWire *wire = NULL;
    uint8_t addr = 0;
    int scl = -1;
    int sda = -1;
    BQ27220BatteryStatus bat_st;
    Bq27220Cache cache = { {0}, {0}, 0 };
};

#endif  // BQ27220_PURE_ONLY

#endif
