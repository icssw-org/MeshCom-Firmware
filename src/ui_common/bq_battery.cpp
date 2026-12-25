// BQ27220 gauge values for the battery screens of T-Deck Pro and T5 e-paper, see bq_battery.h.
#include "bq_battery.h"

#include "../t-deck-pro/bq27220.h"   // the driver both boards build
#include "lvgl.h"

extern BQ27220 bq27220;   // the board's main file

bool ui_battery_27220_is_vaild(void) {return bqBatteryFound(); }
bool ui_battery_27220_get_input(void) { return bq27220.getIsCharging();}
bool ui_battery_27220_get_charge_finish(void) { return bq27220.getCharingFinish();}
uint16_t ui_battery_27220_get_status(void)
{
    BQ27220BatteryStatus batt;
    if(!bq27220.getBatteryStatus(&batt))
        return 0;   // LIVE-FU-02: failed bus read -- no status bits instead of an uninitialised union
    return batt.full;
}
uint16_t ui_battery_27220_get_voltage(void) { return bq27220.getVoltage(); }
int16_t ui_battery_27220_get_current(void) { return bq27220.getCurrent(); }
uint16_t ui_battery_27220_get_temperature(void) { return bq27220.getTemperature(); }
uint16_t ui_battery_27220_get_full_capacity(void) { return bq27220.getFullChargeCapacity(); }
uint16_t ui_battery_27220_get_design_capacity(void) { return bq27220.getDesignCapacity(); }
uint16_t ui_battery_27220_get_remain_capacity(void) { return bq27220.getRemainingCapacity(); }
uint16_t ui_battery_27220_get_percent(void) { return bq27220.getStateOfCharge(); }
uint16_t ui_battery_27220_get_health(void) { return bq27220.getStateOfHealth(); }
const char * ui_battert_27220_get_percent_level(void)
{
    int percent = bq27220.getStateOfCharge();
    const char * str = NULL;
    if(percent < 20)      str =  LV_SYMBOL_BATTERY_EMPTY;
    else if(percent < 40) str =  LV_SYMBOL_BATTERY_1;
    else if(percent < 65) str =  LV_SYMBOL_BATTERY_2;
    else if(percent < 90) str =  LV_SYMBOL_BATTERY_3;
    else                  str =  LV_SYMBOL_BATTERY_FULL;
    return str;
}
