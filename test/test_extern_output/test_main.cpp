// getExtern(): what a node has handed out on EXTUDP is not sent on when it comes back. Run: pio test -e native_extern_output
#include <unity.h>
#include <cmath>
#include <cstdint>
#include <string>

// Stand-ins for Arduino.h, loop_functions.h, loop_functions_extern.h and aprs_functions.h
typedef std::string String;
#define _LOOP_FUNCTIONS_H_
#define _LOOP_FUNCTIONS_EXTERN_H_
#define _APRS_FUNCTIONS_H_
#include "configuration_global.h"
#include "aprs_structures.h"
#include "backpressure.h"
struct
{
    float node_temp, node_temp2, node_hum, node_press, node_press_asl, node_press_alt, node_gas_res, node_co2;
    float node_lat, node_lon, node_lat_c, node_lon_c, node_alt;
} meshcom_settings;
bool bEXTUDP, posinfo_shot, node_temp_ok, node_temp2_ok, bmx_found, bmp3_found, aht20_found, sht21_found;
unsigned long posinfo_timer_min;
static int sent;
unsigned long millis() { return 3600000; }
bool haveOwnPosTx() { return false; }
unsigned long lastOwnPosTxMs() { return 0; }
bool CheckOwnGroup(String) { return false; }
void initAPRS(aprsMessage &, char) {}
void mlog(char, const char *, ...) {}
void externTestJsonSink(const uint8_t *, uint16_t) {}
template<class... A> void sendPosition(A...) { sent++; }
int sendMessage(const char *, int, const char *, unsigned int *) { sent++; return BP_SEND_OK; }
#include "../../src/extudp_functions.cpp"

static int sends(std::string json)
{
    sent = 0;
    getExtern((unsigned char *)&json[0], (int)json.size());
    return sent;
}

void setUp() {}
void tearDown() {}

void test_output_of_a_node_is_not_sent_on()
{
    char json[500];
    TEST_ASSERT_TRUE(externMsgJson(json, sizeof(json), "lora", "XX1AAA-1", "260", "hello", "9F2B012C", "4.42", 0, "a", 0, 0, 39, 8, 4) > 0);
    TEST_ASSERT_EQUAL(0, sends(json));
    TEST_ASSERT_TRUE(externTeleJsonLora(json, sizeof(json), "XX9ZZZ-9", 88, 21.5f, 0, 47, 990, 1013.2f, 200, 0, 612, nullptr) > 0);
    TEST_ASSERT_EQUAL(0, sends(json));
    // what a program sends still goes out
    TEST_ASSERT_EQUAL(1, sends("{\"src_type\":\"lora\",\"type\":\"msg\",\"dst\":\"260\",\"msg\":\"hello\"}"));
    TEST_ASSERT_EQUAL(1, sends("{\"type\":\"tele\",\"temp\":23.3}"));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_output_of_a_node_is_not_sent_on);
    return UNITY_END();
}
