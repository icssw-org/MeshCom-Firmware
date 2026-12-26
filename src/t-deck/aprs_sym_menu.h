#ifndef TDECK_APRS_SYM_MENU_H
#define TDECK_APRS_SYM_MENU_H

// APRS symbol menu of the T-Deck SET page (TD-SYM-01): one table for the menu text, the stored symbol code and the
// way back, so a chosen entry is shown again. No Arduino or LVGL includes.

#include <cstring>

struct AprsSymEntry
{
    const char *label;
    char code;       // node_symcd, table '/'
};

static const AprsSymEntry APRS_SYM_MENU[] = {
    {"Runner", '['},
    {"Car", '>'},
    {"Cycle", '<'},
    {"Bike", 'b'},
    {"WX", '_'},
    {"Phone", '$'},
    {"Bulli", 'V'},
    {"House", '-'},
    {"Node", 'n'},
};
static const int APRS_SYM_MENU_N = (int)(sizeof(APRS_SYM_MENU) / sizeof(APRS_SYM_MENU[0]));

// lv_dropdown_set_options() text: the labels in table order
#define APRS_SYM_MENU_OPTIONS "Runner\nCar\nCycle\nBike\nWX\nPhone\nBulli\nHouse\nNode"

// Symbol code of a menu label, '&' for an unknown one.
static inline char aprsSymMenuCode(const char *label)
{
    for (int i = 0; i < APRS_SYM_MENU_N; i++)
        if (strcmp(label, APRS_SYM_MENU[i].label) == 0)
            return APRS_SYM_MENU[i].code;
    return '&';
}

// Menu index of a stored symbol code, 0 for a symbol that is not in the menu.
static inline int aprsSymMenuIndex(char code)
{
    for (int i = 0; i < APRS_SYM_MENU_N; i++)
        if (APRS_SYM_MENU[i].code == code)
            return i;
    return 0;
}

#endif // TDECK_APRS_SYM_MENU_H
