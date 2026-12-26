#include "configuration.h"
#include "loop_functions.h"
#include "loop_functions_extern.h"

#include <Arduino.h>

#include <Wire.h>

#include <ina226_functions.h>

#include "INA226.h"
#include "ina226_cal.h"
#include <mesh_log.h>


unsigned long INA226TimeWait = 0;

INA226 INA0(0x40);

float vBUS=0.0;
float vSHUNT=0.0;
float vCURRENT=0.0;
float vPOWER=0.0;
static bool ina226_read_ok = false;   // last loopINA226() read without a bus error

bool setupINA226()
{
    ina226_found = false;

    if (!INA0.begin() )
    {
        bINA226ON = false;
        mlog('W', "wx.fail chip=ina226 why=not_found");
        meshcom_settings.node_vbus=0;
        meshcom_settings.node_vshunt=0;
        meshcom_settings.node_vcurrent=0;
        meshcom_settings.node_vpower=0;
        return false;
    }

    // INA226-CAL-01: imax * shunt must stay <= 81.9 mV, otherwise the library writes no calibration and
    // the current reads 0. A stored pair that does not fit (e.g. --shunt 0.1 with the default imax 20 A,
    // or a config import) runs with imax lowered to the shunt's limit (ina226_cal.h).
    float shunt = meshcom_settings.node_shunt;
    if(!ina226cal::shuntInRange(shunt))
        shunt = 0.002f; // Rshunt 0.002 Ω --> iMax 20A
    float imax = ina226cal::effectiveImax(meshcom_settings.node_imax, shunt);
    if(imax != meshcom_settings.node_imax)
        mlog('W', "wx.fail chip=ina226 why=bad_imax imax=%.3f shunt=%.3f max_a=%.2f", meshcom_settings.node_imax, shunt, imax);

    int calErr = INA0.setMaxCurrentShunt(imax, shunt);
    if(calErr != INA226_ERR_NONE)
        mlog('W', "wx.fail chip=ina226 why=calibration cal_err=%04X", calErr);

    if(meshcom_settings.node_isamp > 0 && meshcom_settings.node_isamp <= 7)
        INA0.setAverage(meshcom_settings.node_isamp);
    else
        INA0.setAverage(INA226_1024_SAMPLES);

    INA0.setShuntVoltageConversionTime(7);
    INA0.setBusVoltageConversionTime(7);

    mlog('I', "wx.sensor chip=ina226 shunt=%.3f max_a=%.3f samples=%i", shunt, imax, meshcom_settings.node_isamp);

    bINA226ON = true;

    ina226_found = true;

    return true;
}


// INA226-01: the setup call of the boot. A chip that answers is used without "--ina226 on" (auto detection), except when
// the user switched it off.
void bootINA226()
{
    if(meshcom_settings.node_ina226off)
    {
        bINA226ON = false;
        ina226_found = false;
        return;
    }

    setupINA226();
}


bool loopINA226()
{
    if(!bINA226ON || !ina226_found)
        return false;

    /*
    Serial.println("\nBUS\tSHUNT\tCURRENT\tPOWER");

    for (int i = 0; i < 10; i++)
    {
        Serial.print(INA0.getBusVoltage(), 2);
        Serial.print("\t");
        Serial.print(INA0.getShuntVoltage_mV(), 2);
        Serial.print("\t");
        Serial.print(INA0.getCurrent_mA(), 2);
        Serial.print("\t");
        Serial.print(INA0.getPower_mW(), 2);
        Serial.print("\t");
        Serial.println();
    }
    */

    // APP-SENS-01: the library returns 0 when the bus access fails; its error code (cleared by every read) tells that
    // zero from a real 0. The stored values stay as they were (the zeros), only ina226ReadOk() reports the fault.
    int err = 0;
    vBUS = INA0.getBusVoltage();
    err |= INA0.getLastError();
    vSHUNT = INA0.getShuntVoltage_mV();
    err |= INA0.getLastError();
    vCURRENT = INA0.getCurrent_mA();
    err |= INA0.getLastError();
    vPOWER = INA0.getPower_mW();
    err |= INA0.getLastError();
    ina226_read_ok = (err == 0);

    return true;
}

bool ina226ReadOk()
{
    return ina226_read_ok;
}

float getvBUS()
{
    return vBUS;
}

float getvSHUNT()
{
    return vSHUNT;
}

float getvCURRENT()
{
    return vCURRENT;
}

float getvPOWER()
{
    return vPOWER;
}
