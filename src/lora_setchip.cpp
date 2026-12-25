//#ifndef BOARD_TLORA_OLV216

#include "loop_functions.h"
#include "loop_functions_extern.h"

#include "lora_setchip.h"
#include "lora_syncword.h"   // one-byte -> SX126x two-byte sync word (nRF52)
#include "radio_units.h"   // RF-01..RF-03 unit conversions
#include "rf_pa.h"   // TBEAM1W-PWR-01: same PA setup as the boot path
#include "tbeam1w_pa_cap.h"   // TBEAM1W-PWR-02: supply voltage cap (T-Beam 1W only)
#include "country_profile.h"   // C5: the country table

#if defined(EXTERNAL_RADIO)
#include "esp32/external_radio_glue.h"   // externalRadioConfigChanged() re-sync hook
#endif

#if defined(BOARD_RAK4630) || defined(USE_HELTEC_T114) || defined(BOARD_T_ECHO)
#include <nrf52/nrf52_radio.h>
#endif

#ifdef SX127X
    #include <RadioLib.h>
    extern SX1278 radio;
    extern int transmissionState;
#endif

#ifdef SX1262X
    #include <RadioLib.h>
    extern SX1262 radio;
    extern int transmissionState;
#endif

//#endif

#ifdef SX126X
    #include <RadioLib.h>
    extern SX1268 radio;
    extern int transmissionState;
#endif

#if defined(SX1262_E22) || defined(USING_SX1262)
    #include <RadioLib.h>
    extern SX1262 radio;
    extern int transmissionState;
#endif

#ifdef SX1268_E22
    #include <RadioLib.h>
    extern SX1268 radio;
    extern int transmissionState;
#endif

#if defined(SX1262_V3) || defined(SX1262_E290) || defined(SX1262_WIRELESS_PAPER) || defined(SX1262_V4)
    #include <RadioLib.h>
    extern SX1262 radio;
    extern int transmissionState;
#endif

#if defined(BOARD_T5_EPAPER)
#include <t5-epaper/t5epaper_extern.h>
#endif

bool rf_crc = true;
uint16_t rf_preamble_length = LORA_PREAMBLE_LENGTH;

//0...EU  1...UK, 2...ON, 3...EA, 4...OM, 8...EU8, 10...US, ..... 5...868, 6...915, 7...MAN
// R3-06 (DRY audit): pure constant lookup table, converted from String[] to
// const char*[] -- was 17 heap-backed String objects, now 17 pointers into
// .rodata plus zero allocations. getCountry() still returns String
// (unchanged call contract); the const char* -> String conversion happens
// once, at that single return, not once per table entry at startup.
const char* const strCountry[max_country] = {"EU", "UK", "ON", "EA", "LA", "868", "915", "MAN", "EU8", "UK8", "US", "VR2", "435", "436", "442", "PL", "none"};

String getCountry(int iCtry)
{
    if(iCtry < 0 || iCtry >= max_country)
    {
        return "none";
    }

    return strCountry[iCtry];
}

int getCountryID(String strCtry)
{
    for(int ic=0;ic<max_country;ic++)
    {
        // Comparison kept String-member-side (strCtry == const char*) rather
        // than the other way around: String::operator==(const char*) is a
        // guaranteed member overload, whereas const char* == String relies
        // on an implicit String temporary being constructed for the left
        // operand, which is not guaranteed to resolve the same way.
        if(strCtry == strCountry[ic])
            return ic;
    }

    return -1;
}

float getFreq()
{
    float freq = meshcom_settings.node_freq;
    if(freq <= 0)
    {
        freq = RF_FREQUENCY;
    }

    #if defined(BOARD_RAK4630) || defined(USE_HELTEC_T114) || defined(BOARD_T_ECHO)
        freq=freq/1000000;
    #endif

    return freq;
}

float getBW()
{
    float bw = meshcom_settings.node_bw;

    #if defined(BOARD_RAK4630) || defined(USE_HELTEC_T114) || defined(BOARD_T_ECHO)
        if(bw == 0)
            bw = 125.0;
        else
        if(bw == 1)
            bw = 250.0;
        else
        if(bw == 2)
            bw = 500.0;
    #else
        if(bw == 0)
            bw = LORA_BANDWIDTH;
    #endif

    return bw;
}

int getSF()
{
    int sf = meshcom_settings.node_sf;
    if(sf == 0)
        sf = LORA_SF;

    return sf;
}

int getCR()
{
    int rf_cr_info = meshcom_settings.node_cr;
    if(rf_cr_info == 0)
        rf_cr_info = LORA_CR;

    #if defined(BOARD_RAK4630) || defined(USE_HELTEC_T114) || defined(BOARD_T_ECHO)
        if(meshcom_settings.node_cr == 1)
            rf_cr_info=5;
        else
        if(meshcom_settings.node_cr == 2)
            rf_cr_info=6;
        else
        if(meshcom_settings.node_cr == 3)
            rf_cr_info=7;
        else
        if(meshcom_settings.node_cr == 4)
            rf_cr_info=8;
    #endif
    
    return rf_cr_info;
}

#if defined(BOARD_TBEAM_1W) && !defined(EXTERNAL_RADIO)
// TBEAM1W-PWR-02: runtime band change -> only the output power is applied again (caller defers while a TX runs)
void tbeam1wReapplyPower(void)
{
    const int16_t st = rfApplyOutputPower(radio, tbeam1wCappedPower(getPower()));
    if (st == RADIOLIB_ERR_INVALID_OUTPUT_POWER)
        Serial.println(F("[LoRa]...TX power re-apply failed (invalid output power)"));
}
#endif

int8_t getPower()
{
    int power = meshcom_settings.node_power;

    if(bLORADEBUG)
        Serial.printf("...POWER (FLASH): %i dBm\n", power);

    if(power > TX_POWER_MAX)
        power= TX_POWER_MAX;

    if(power < TX_POWER_MIN)
        power = TX_POWER_MIN;

    return power;
}

int getMOD()
{

    int iMod = 3; // MeshCom SF 11 CR 4/6 BW 250 ... medium


    if(getSF() == 12 && getCR() == 8 && getBW() == 125.0)
        iMod = 4; // MeshCom SF 12 CR 4/8 BW 125 ... slow

    if(getSF() == 12 && getCR() == 6 && getBW() == 125.0)
        iMod = 5; // MeshCom SF 12 CR 4/6 BW 125 ... longslow

    if(getSF() == 10 && getCR() == 6 && getBW() == 125.0)
        iMod = 6; // MeshCom SF 10 CR 4/6 BW 125 ... smallslow

    if(getSF() == 11 && getCR() == 5 && getBW() == 250.0)
        iMod = 7; // MeshCom SF 11 CR 4/5 BW 250 ... fast

    if(getSF() == 11 && getCR() == 6 && getBW() == 250.0)
        iMod = 8; // MeshCom SF 11 CR 4/6 BW 250 ... fastslow

    return iMod;
}

void lora_setcountry(int iCtry)
{

    // RF-EU-RETIRE-01: EU (0) runs as EU8, and the stored code follows.
    if(countryCanonical(iCtry) != iCtry)
    {
        iCtry = countryCanonical(iCtry);
        meshcom_settings.node_country = iCtry;
    }

    CountryProfile p;

    if(countryProfile(iCtry, p))
    {
        meshcom_settings.node_freq = p.freq;
        meshcom_settings.node_bw = p.bw;
        meshcom_settings.node_sf = p.sf;
        meshcom_settings.node_cr = p.cr;
        meshcom_settings.node_track_freq = p.track_freq;
        meshcom_settings.node_preamplebits = p.preamble;
    }
    else
    {
        // Country 7 (MAN, manual) is the one code that is not a table entry:
        // it validates what the user already set rather than assigning
        // literals, so it cannot move into the pure countryProfile().
        // RF-03: this block validates what the user set by hand, and it
        // used to compare the stored values against literals written in
        // ESP32 units -- kHz for bw, a 4/N denominator for cr, MHz for
        // the frequency window. On the SX126x path those fields hold an
        // index, an index and Hz, so none of the comparisons could ever
        // match: every --setcountry 7 there forced freq, bw and cr back
        // to the defaults and kept only sf. The one case whose whole
        // purpose is to preserve manual settings preserved nothing.
        //
        // Normalize first, decide in one unit, write back in the
        // platform's unit. getBW()/getCR()/getFreq() already return kHz,
        // 4/N and MHz on both platforms.
        const bool indexed = radioUnitsIndexed();

        // bandwith
        float bw_khz = getBW();

        if(bw_khz != 125 && bw_khz != 250)
            bw_khz = radioBwStoredToKhz(LORA_BANDWIDTH, indexed);

        meshcom_settings.node_bw = radioBwKhzToStored(bw_khz, indexed);

        // frequency
        float freq_mhz = getFreq();

        // RF-04: this used to be /100.0, which for 250 kHz yields a 1.25 MHz
        // guard band -- half the bandwidth is 0.125 MHz, so /100.0 was a
        // factor of ten too wide. /1000.0 converts kHz to MHz correctly:
        // the 70cm window widens from 431.25..437.75 to 430.125..438.875,
        // and the SRD860 window (869.4..869.65, itself only one 250 kHz
        // channel wide) narrows to its physically correct single centre
        // frequency, 869.525. This widens what --setcountry 7 accepts on
        // both platforms; see command_functions.cpp's --txfreq site for the
        // matching fix.
        // radioFreqInBand() is the one band check (same as --txfreq): a float-vs-double
        // bound dropped an accepted 869.525 @ 250 kHz back to RF_FREQUENCY at every boot
        if(!radioFreqInBand((double)freq_mhz, bw_khz))
            freq_mhz = radioFreqStoredToMhz(RF_FREQUENCY, indexed);

        meshcom_settings.node_freq = radioFreqMhzToStored(freq_mhz, indexed);

        // set spreading factor
        int sf = getSF();

        if(sf < 6 || sf > 12)
            sf = LORA_SF;

        meshcom_settings.node_sf = sf;

        // set coding rate
        int cr_denom = getCR();

        if(cr_denom < 5 || cr_denom > 8)
            cr_denom = radioCrStoredToDenom(LORA_CR, indexed);

        meshcom_settings.node_cr = radioCrDenomToStored(cr_denom, indexed);

        meshcom_settings.node_track_freq = LORA_APRS_FREQUENCY;

        meshcom_settings.node_preamplebits = LORA_PREAMBLE_LENGTH;
    }

    save_settings();
}

#if defined(BOARD_RAK4630) || defined(USE_HELTEC_T114) || defined(BOARD_T_ECHO)
void RadioInit();
#endif

bool lora_setchip_meshcom()
{

#if defined(BOARD_RAK4630) || defined(USE_HELTEC_T114) || defined(BOARD_T_ECHO)

    #define MCP_SF   (uint32_t)meshcom_settings.node_sf
    #define MCP_CR   (uint8_t)meshcom_settings.node_cr
    #define MCP_PRE  (uint16_t)meshcom_settings.node_preamplebits
    #define MCP_SYNC SYNC_WORD_SX127x

    //  Initialize the LoRa Transceiver
    RadioInit();

    // MeshCom sync word (SX126x-Arduino writes the two-byte register form raw)
    Radio.SetCustomSyncWord(loraSyncWordSx126x(SYNC_WORD_SX127x));

    if(bLORADEBUG)
        Serial.printf("[LoRa]...RF_FREQUENCY: %.4f kHz\n", getFreq());

    uint32_t ifreq=(getFreq()*1000.)+0.5;
    ifreq = ifreq * 1000;

    //  Set the LoRa Frequency
    Radio.SetChannel(ifreq);

    //  Configure the LoRa Transceiver for receiving messages
    Radio.SetRxConfig(
        MODEM_LORA,
        (uint32_t)meshcom_settings.node_bw,
        (uint32_t)meshcom_settings.node_sf,
        (uint8_t)meshcom_settings.node_cr,
        0, //  AFC bandwidth: Unused with LoRa
        (uint16_t)meshcom_settings.node_preamplebits,
        LORA_SYMBOL_TIMEOUT,
        LORA_FIX_LENGTH_PAYLOAD_ON,
        0,    //  Fixed payload length: N/A
        true, //  CRC enabled
        0,    //  Frequency hopping disabled
        0,    //  Hop period: N/A
        LORA_IQ_INVERSION_ON,
        true //  Continuous receive mode
    );

    // Set Radio TX configuration
    if(bLORADEBUG)
        Serial.printf("[LoRa]...RF_POWER: %d dBm\n", getPower());

    Radio.SetTxConfig(
        MODEM_LORA,
        getPower(),
        0, // fsk only
        (uint32_t)meshcom_settings.node_bw,
        (uint32_t)meshcom_settings.node_sf,
        (uint8_t)meshcom_settings.node_cr,
        (uint16_t)meshcom_settings.node_preamplebits,
        LORA_FIX_LENGTH_PAYLOAD_ON,
        true, // CRC ON
        0,    // fsk only frequ hop
        0,    // fsk only frequ hop period
        LORA_IQ_INVERSION_ON,
        TX_TIMEOUT_VALUE);

    //  Start receiving LoRa packets
    startRadioReceive();

    // Configure CAD parameters: 4 symbols, DETPEAK/DETMIN from config, CAD_ONLY mode
    Radio.SetCadParams(LORA_CAD_04_SYMBOL, RADIOLIB_SX126X_DETPEAK, RADIOLIB_SX126X_DETMIN, LORA_CAD_ONLY, 0);
    
#else
    // Set MeshCom parameter
    float rf_freq = meshcom_settings.node_freq;
    float rf_bw = meshcom_settings.node_bw;
    int rf_sf = meshcom_settings.node_sf;
    int rf_cr = meshcom_settings.node_cr;
    uint16_t rf_preamble_length = meshcom_settings.node_preamplebits;
    bool rf_crc = true;
    #if defined(EXTERNAL_RADIO)
    // External radio: the bridge owns the RF chip. Accept the normal MeshCom
    // settings WITHOUT touching local RadioLib, then re-sync the bridge. The
    // bridge validates and applies the new normalized config; readiness is gated
    // by the exact CONFIG_RESULT echo inside the transport, never claimed here.
    (void)rf_freq; (void)rf_bw; (void)rf_sf; (void)rf_cr;
    (void)rf_preamble_length; (void)rf_crc;
    externalRadioConfigChanged();
    return true;
    #else
    return lora_setchip_new(rf_freq, rf_bw, rf_sf, rf_cr, SYNC_WORD_SX127x, rf_preamble_length, rf_crc);
    #endif
#endif

    return true;

}

#if defined(BOARD_RAK4630) || defined(USE_HELTEC_T114) || defined(BOARD_T_ECHO)
void RadioInit();
#endif

bool lora_setchip_aprs()
{
#if defined(BOARD_RAK4630) || defined(USE_HELTEC_T114) || defined(BOARD_T_ECHO)
    //  Initialize the LoRa Transceiver
    RadioInit();

    // LoRa APRS sync word. RadioInit() resets the chip, which already restores 0x1424; set it
    // explicitly so it does not depend on that reset and matches the ESP32 path below.
    Radio.SetCustomSyncWord(loraSyncWordSx126x(SYNC_WORD_LORA_APRS));

    if(bLORADEBUG)
        Serial.printf("[LoRa]...RF_FREQUENCY: %.4f kHz\n", meshcom_settings.node_track_freq/1000000.);

    //  Set the LoRa Frequency
    Radio.SetChannel((uint32_t)LORA_APRS_FREQUENCY);

    //  Configure the LoRa Transceiver for receiving messages
    Radio.SetRxConfig(
        MODEM_LORA,
        LORA_APRS_BANDWIDTH,
        LORA_APRS_SPREADING_FACTOR,
        LORA_APRS_CODINGRATE,
        0, //  AFC bandwidth: Unused with LoRa
        LORA_APRS_PREAMBLE_LENGTH,
        LORA_SYMBOL_TIMEOUT,
        LORA_FIX_LENGTH_PAYLOAD_ON,
        0,    //  Fixed payload length: N/A
        true, //  CRC enabled
        0,    //  Frequency hopping disabled
        0,    //  Hop period: N/A
        LORA_IQ_INVERSION_ON,
        true //  Continuous receive mode
    );

    // Set Radio TX configuration
    if(bLORADEBUG)
        Serial.printf("[LoRa]...RF_POWER: %d dBm\n", getPower());

    // issue #902
    // "US" LoRa_APRS
    if(meshcom_settings.node_country == 10)
    {
        Radio.SetTxConfig(
            MODEM_LORA,
            getPower(),
            0, // fsk only
            LORA_APRS_BANDWIDTH,
            7,  // SF
            2,  // CR
            LORA_APRS_PREAMBLE_LENGTH,
            LORA_FIX_LENGTH_PAYLOAD_ON,
            true, // CRC ON
            0,    // fsk only frequ hop
            0,    // fsk only frequ hop period
            LORA_IQ_INVERSION_ON,
            TX_TIMEOUT_VALUE);
    }
    else
    {
        Radio.SetTxConfig(
            MODEM_LORA,
            getPower(),
            0, // fsk only
            LORA_APRS_BANDWIDTH,
            LORA_APRS_SPREADING_FACTOR,
            LORA_APRS_CODINGRATE,
            LORA_APRS_PREAMBLE_LENGTH,
            LORA_FIX_LENGTH_PAYLOAD_ON,
            true, // CRC ON
            0,    // fsk only frequ hop
            0,    // fsk only frequ hop period
            LORA_IQ_INVERSION_ON,
            TX_TIMEOUT_VALUE);
    }

    //  Start receiving LoRa packets
    startRadioReceive();

    // Configure CAD parameters: 4 symbols, DETPEAK/DETMIN from config, CAD_ONLY mode
    Radio.SetCadParams(LORA_CAD_04_SYMBOL, RADIOLIB_SX126X_DETPEAK, RADIOLIB_SX126X_DETMIN, LORA_CAD_ONLY, 0);

#else
    // Set LoRaAPRS parameter
    float rf_freq = meshcom_settings.node_track_freq;
    float rf_bw = 125.0;
    int rf_sf = 12;
    int rf_cr = 5;
    uint16_t rf_preamble_length = 8;
    bool rf_crc = true;

    // issue #902
    // "US" LoRa_APRS
    if(meshcom_settings.node_country == 10)
    {
        rf_sf = 7;
        rf_cr = 6;
    }

    // "PL" LoRa_APRS
    if(meshcom_settings.node_country == 15)
    {
        rf_sf = 9;
        rf_cr = 7;
    }

    return lora_setchip_new(rf_freq, rf_bw, rf_sf, rf_cr, SYNC_WORD_LORA_APRS, rf_preamble_length, rf_crc);
#endif

    return true;
}

bool lora_setchip_new(float rf_freq, float rf_bw, int rf_sf, int rf_cr, int rf_syncword, uint16_t rf_preamble_length, bool rf_crc)
{
    // Only the ESP32/RadioLib branch below actually uses these — on every other
    // platform (e.g. nRF52, which configures its SX126x driver elsewhere) this
    // function compiles down to a no-op, leaving all seven parameters unused.
    (void)rf_freq; (void)rf_bw; (void)rf_sf; (void)rf_cr;
    (void)rf_syncword; (void)rf_preamble_length; (void)rf_crc;

#if defined(EXTERNAL_RADIO)
    // External radio mode never drives the local RF chip. Accept as a no-op so any
    // residual caller cannot touch RadioLib hardware.
    return true;
#endif

#if defined(BOARD_T5_EPAPER)
//extra source

#elif defined (ESP32)

    if(bLORADEBUG)
        Serial.printf("[LoRa]...RF_FREQUENCY: %.3f MHz\n", rf_freq);

    if (radio.setFrequency(rf_freq) == RADIOLIB_ERR_INVALID_FREQUENCY)
    {
        Serial.println(F("Selected frequency is invalid for this module!"));
        return false;
    }

    if(bLORADEBUG)
        Serial.printf("[LoRa]...RF_BANDWIDTH: %.0f kHz\n", rf_bw);

    if (radio.setBandwidth(rf_bw) == RADIOLIB_ERR_INVALID_BANDWIDTH)
    {
        Serial.println(F("Selected bandwidth is invalid for this module!"));
        return false;
    }

    if(bLORADEBUG)
        Serial.printf("[LoRa]...RF_SF: %i\n", rf_sf);

    if (radio.setSpreadingFactor(rf_sf) == RADIOLIB_ERR_INVALID_SPREADING_FACTOR)
    {
        Serial.println(F("Selected spreading factor is invalid for this module!"));
        return false;
    }

    if(bLORADEBUG)
        Serial.printf("[LoRa]...RF_CR: 4/%i\n", rf_cr);

    if (radio.setCodingRate(rf_cr) == RADIOLIB_ERR_INVALID_CODING_RATE)
    {
        Serial.println(F("Selected coding rate is invalid for this module!"));
        return false;
    }

    if (radio.setSyncWord(rf_syncword) != RADIOLIB_ERR_NONE)
    {
        Serial.println(F("Unable to set sync word!"));
        return false;
    }

    // set LoRa preamble length to 15 symbols (accepted range is 6 - 65535)
    if (radio.setPreambleLength(rf_preamble_length) == RADIOLIB_ERR_INVALID_PREAMBLE_LENGTH)
    {
        Serial.println(F("Selected preamble length is invalid for this module!"));
        return false;
    }

    // set output power to 10 dBm (accepted range is -3 - 17 dBm)
    // NOTE: 20 dBm value allows high power operation, but transmission
    //       duty cycle MUST NOT exceed 1%
    
    int8_t tx_power = getPower();
    
    // Set Radio TX configuration
    if(bLORADEBUG)
        Serial.printf("[LoRa]...RF_POWER: %d dBm\n", tx_power);

    if (rfApplyOutputPower(radio, tbeam1wCappedPower(tx_power)) == RADIOLIB_ERR_INVALID_OUTPUT_POWER)
    {
        Serial.println(F("Selected output power is invalid for this module!"));
        return false;
    }

    // CRC
    #if defined(SX127X) || defined(SX1262_V3) || defined(SX1262_E290) || defined(SX1262_WIRELESS_PAPER) || defined(SX126X) || defined(SX126x_V3) || defined(SX1262X) || defined(USING_SX1262) || defined(SX1262_V4)
    uint8_t icrc = 0;
    #if defined(SX127X)
        icrc = rf_crc;
    #else
        if(rf_crc)
            icrc = 2;
    #endif

    if (radio.setCRC(icrc) == RADIOLIB_ERR_INVALID_CRC_CONFIGURATION) {
        Serial.println(F("Selected CRC is invalid for this module!"));
        return false;
    }
    #endif

#endif

    return true;
}

//#endif