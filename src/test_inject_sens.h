// test_inject_sens.h -- bench instrument "--inject sens": measured sensor values fed in over the console (USB serial or the
// 2323 net console, both reach test_inject_command()), so position frames can be tested on nodes without the sensors.
// Pure (no Arduino, no globals): name table, strict value parser, command grammar.
// The one state instance and the Serial output live in test_inject.cpp.
//
//   --inject sens                     list the active values
//   --inject sens <name>=<value> ...  inject (decimal point, negative allowed); all pairs or none
//   --inject sens <name>=off          drop one; "--inject sens off" drops all
// Reply lines: [INJ];sens;<name>;<value|off>   [INJ];sens;all;off   [INJ];sens;none   [INJ];sens;err;<reason>
// RAM only: never written to the settings, gone after a reboot.
#pragma once

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "wx_avg.h"

enum TiSensId : uint8_t
{
    TI_WIND, TI_GUST, TI_POWER, TI_SHUNT, TI_NTC, TI_ANALOG,                                   // wind, gust, power, shunt, NTC, analog input
    TI_TEMP, TI_TEMP2, TI_HUM, TI_PRESS, TI_QFE, TI_QNH, TI_GAS, TI_CO2, TI_UV, TI_VBUS, TI_VCURRENT,   // MeshCom 4 tags T O H P F Q G C S U I
    TI_COUNT
};

struct TiSensName
{
    const char *name;   // the first name of an id is the canonical one (listing, reply)
    uint8_t id;
};

static const TiSensName TI_SENS_NAMES[] = {
    {"wind", TI_WIND},       {"gust", TI_GUST},       {"power", TI_POWER},       {"shunt", TI_SHUNT},
    {"ntc", TI_NTC},         {"analog", TI_ANALOG},   {"temp", TI_TEMP},         {"temp2", TI_TEMP2},
    {"out", TI_TEMP2},       {"onewire", TI_TEMP2},   {"hum", TI_HUM},           {"press", TI_PRESS},
    {"qfe", TI_QFE},         {"baroalt", TI_QFE},     {"qnh", TI_QNH},           {"gas", TI_GAS},
    {"gasres", TI_GAS},      {"co2", TI_CO2},         {"uv", TI_UV},             {"uvindex", TI_UV},
    {"vbus", TI_VBUS},       {"vcurrent", TI_VCURRENT},
};

struct TiSensState
{
    uint32_t mask;          // bit per TiSensId: injected
    float v[TI_COUNT];
};

#define TI_SENS_MAX_PAIRS 24    // pairs per command; more is refused whole

static inline int tiSensFind(const char *name, size_t len)
{
    for(size_t i = 0; i < sizeof(TI_SENS_NAMES) / sizeof(TI_SENS_NAMES[0]); i++)
        if(strlen(TI_SENS_NAMES[i].name) == len && strncmp(TI_SENS_NAMES[i].name, name, len) == 0)
            return TI_SENS_NAMES[i].id;
    return -1;
}

static inline const char *tiSensCanon(int id)
{
    for(size_t i = 0; i < sizeof(TI_SENS_NAMES) / sizeof(TI_SENS_NAMES[0]); i++)
        if(TI_SENS_NAMES[i].id == id)
            return TI_SENS_NAMES[i].name;
    return "?";
}

// Plain decimal only: [+-]digits[.digits][e[+-]digits]. No hex, "nan", "inf", comma, units, blanks. Finite and within float.
static inline bool tiSensParseValue(const char *s, size_t len, float *out)
{
    if(s == NULL || len == 0 || len > 24)
        return false;
    char b[25];
    bool digit = false;
    for(size_t i = 0; i < len; i++)
    {
        const char c = s[i];
        if(c >= '0' && c <= '9')
            digit = true;
        else if(c != '.' && c != '-' && c != '+' && c != 'e' && c != 'E')
            return false;
        b[i] = c;
    }
    b[len] = 0;
    if(!digit)
        return false;
    char *end = NULL;
    const double d = strtod(b, &end);
    if(end == b || *end != 0 || !isfinite(d) || fabs(d) > 3.0e38)
        return false;
    *out = (float)d;
    return true;
}

typedef void (*TiSensEmit)(void *ctx, const char *line);

static inline void tiSensEmitErr(TiSensEmit emit, void *ctx, const char *reason, const char *tok, size_t tlen)
{
    char l[80];
    if(tok != NULL)
        snprintf(l, sizeof(l), "[INJ];sens;err;%s:%.*s", reason, (int)(tlen > 24 ? 24 : tlen), tok);
    else
        snprintf(l, sizeof(l), "[INJ];sens;err;%s", reason);
    emit(ctx, l);
}

static inline void tiSensList(const TiSensState *st, TiSensEmit emit, void *ctx)
{
    char l[64];
    bool any = false;
    for(int id = 0; id < TI_COUNT; id++)
        if(st->mask & (1u << id))
        {
            snprintf(l, sizeof(l), "[INJ];sens;%s;%.7g", tiSensCanon(id), (double)st->v[id]);
            emit(ctx, l);
            any = true;
        }
    if(!any)
        emit(ctx, "[INJ];sens;none");
}

// args: what follows "sens" (leading blanks allowed). All pairs are checked first; one bad pair changes nothing.
static inline void tiSensCommand(TiSensState *st, const char *args, TiSensEmit emit, void *ctx)
{
    struct Pair { int id; bool off; float v; } pend[TI_SENS_MAX_PAIRS];
    size_t np = 0;
    const char *p = args == NULL ? "" : args;
    while(*p == ' ')
        p++;
    if(*p == 0 || *p == '\r' || *p == '\n')
    {
        tiSensList(st, emit, ctx);
        return;
    }
    if(strncmp(p, "off", 3) == 0 && (p[3] == 0 || p[3] == ' ' || p[3] == '\r' || p[3] == '\n'))
    {
        st->mask = 0;
        emit(ctx, "[INJ];sens;all;off");
        return;
    }
    while(*p != 0 && *p != '\r' && *p != '\n')
    {
        while(*p == ' ')
            p++;
        if(*p == 0 || *p == '\r' || *p == '\n')
            break;
        const char *t = p;
        while(*p != 0 && *p != ' ' && *p != '\r' && *p != '\n')
            p++;
        const size_t tl = (size_t)(p - t);
        const char *eq = (const char *)memchr(t, '=', tl);
        if(eq == NULL)
        {
            tiSensEmitErr(emit, ctx, "usage", t, tl);
            return;
        }
        const int id = tiSensFind(t, (size_t)(eq - t));
        if(id < 0)
        {
            tiSensEmitErr(emit, ctx, "unknown_name", t, (size_t)(eq - t));
            return;
        }
        if(np >= TI_SENS_MAX_PAIRS)
        {
            tiSensEmitErr(emit, ctx, "too_many", NULL, 0);
            return;
        }
        const char *vs = eq + 1;
        const size_t vl = tl - (size_t)(vs - t);
        Pair q = {id, false, 0.0f};
        if(vl == 3 && strncmp(vs, "off", 3) == 0)
            q.off = true;
        else if(!tiSensParseValue(vs, vl, &q.v))
        {
            tiSensEmitErr(emit, ctx, "bad_value", t, tl);
            return;
        }
        pend[np++] = q;
    }
    for(size_t i = 0; i < np; i++)
    {
        char l[64];
        if(pend[i].off)
        {
            st->mask &= ~(1u << pend[i].id);
            snprintf(l, sizeof(l), "[INJ];sens;%s;off", tiSensCanon(pend[i].id));
        }
        else
        {
            st->mask |= 1u << pend[i].id;
            st->v[pend[i].id] = pend[i].v;
            snprintf(l, sizeof(l), "[INJ];sens;%s;%.7g", tiSensCanon(pend[i].id), (double)pend[i].v);
        }
        emit(ctx, l);
    }
}

static inline bool tiSensHas(const TiSensState *st, int id)
{
    return id >= 0 && id < TI_COUNT && (st->mask & (1u << id)) != 0;
}

static inline float tiSensOr(const TiSensState *st, int id, float real)
{
    return tiSensHas(st, id) ? st->v[id] : real;
}

// MeshCom 4 position inputs, as PositionToAPRS() holds them after its own temperature gate; an injected value replaces it.
static inline void tiSensPosArgs(const TiSensState *st, float *press, float *hum, float *temp, float *temp2, float *gas, float *co2, int *qfe, float *qnh)
{
    if(st->mask == 0)
        return;
    *press = tiSensOr(st, TI_PRESS, *press);
    *hum = tiSensOr(st, TI_HUM, *hum);
    *temp = tiSensOr(st, TI_TEMP, *temp);
    *temp2 = tiSensOr(st, TI_TEMP2, *temp2);
    *gas = tiSensOr(st, TI_GAS, *gas);
    *co2 = tiSensOr(st, TI_CO2, *co2);
    *qnh = tiSensOr(st, TI_QNH, *qnh);
    if(tiSensHas(st, TI_QFE))
        *qfe = (int)lroundf(st->v[TI_QFE]);
}
