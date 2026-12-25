// date_format.h -- the three fixed date formats of the firmware without strftime() (IMAGE-SLIM-01:
// strftime pulls 3 kB of locale code into the nRF52 image). Output equals strftime() in the "C" locale
// for a valid struct tm; test/test_date_format compares both. Pure C++, no Arduino.
#ifndef _DATE_FORMAT_H_
#define _DATE_FORMAT_H_

#include <stddef.h>
#include <stdio.h>
#include <time.h>

// Fields are reduced modulo their printed width so the output length is bounded (-Wformat-truncation);
// a valid struct tm (year 1900..9999) is unaffected.
#define DATEFMT_U(v, m) ((unsigned)(v) % (m))

// "%Y<sep>%m<sep>%d %H:%M:%S", sep '.' or '-'.
inline void fmtDateTime(char *buf, size_t n, const struct tm *t, char sep)
{
    snprintf(buf, n, "%04u%c%02u%c%02u %02u:%02u:%02u", DATEFMT_U(t->tm_year + 1900, 10000u), sep,
             DATEFMT_U(t->tm_mon + 1, 100u), sep, DATEFMT_U(t->tm_mday, 100u), DATEFMT_U(t->tm_hour, 100u),
             DATEFMT_U(t->tm_min, 100u), DATEFMT_U(t->tm_sec, 100u));
}

// "%e. %b. %Y": day space padded to 2, English month abbreviation.
inline void fmtDateShort(char *buf, size_t n, const struct tm *t)
{
    static const char *const mon[] = {"Jan", "Feb", "Mar", "Apr", "May", "Jun", "Jul", "Aug", "Sep", "Oct", "Nov", "Dec"};
    snprintf(buf, n, "%2u. %s. %04u", DATEFMT_U(t->tm_mday, 100u), (t->tm_mon >= 0 && t->tm_mon < 12) ? mon[t->tm_mon] : "?",
             DATEFMT_U(t->tm_year + 1900, 10000u));
}

#endif
