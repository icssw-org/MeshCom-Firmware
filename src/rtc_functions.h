#ifndef _RTC_FUNCTIONS_H_
#define _RTC_FUNCTIONS_H_

#include <Arduino.h>

#include "RTClib.h"

bool setupRTC();
bool loopRTC();

// IDEE-08: fromGpsNtp states the source of the written time. true only for a GPS or NTP write-back; every
// other writer (--settime, --setrtc, phone) keeps the default false. The flag is persisted (node_rtctrust).
void setRTCNow(String strDate, bool fromGpsNtp = false);
void setRTCNow(int year, int month, int day, int hour, int minute, int second, bool fromGpsNtp = false);

String getStringRTCNow();
DateTime getRTCNow();

#endif
