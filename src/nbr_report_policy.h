// HN-RELAY-01 (operator decision 2026-12-17): who sends the periodic HN
// neighbourhood report. Standalone (no Arduino includes) so the native suite
// test_nbr_report can pin the rule.
#pragma once

// NBR_REPORT_FROM_RELAYS 1 (default, set in configuration_global.h): every
// node sends HN, mesh relays and gateways included. 0 = old BL-01 rule (only
// without mesh relay and without gateway). Defaulted here too, so the header stands alone.
#ifndef NBR_REPORT_FROM_RELAYS
#define NBR_REPORT_FROM_RELAYS 1
#endif

static inline bool nbrReportShouldSend(bool mesh, bool gateway)
{
#if NBR_REPORT_FROM_RELAYS
    (void)mesh;
    (void)gateway;
    return true;
#else
    return !mesh && !gateway;
#endif
}
