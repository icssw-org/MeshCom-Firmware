// IP addresses, NTP client and nRF52 Ethernet, for the few command files that need them.
// Not part of cmd_common.h: IPAddress.h puts a constructor and four bytes of RAM into every file that includes it.
#ifndef _CMD_NET_H_
#define _CMD_NET_H_

#include "ntp_async.h"
#if defined(NRF52_SERIES)
#if HAS_NRF_ETH
#include <RAK13800_W5100S.h>            // IPAddress for nrf_eth.h
#endif
#include <nrf_eth.h>                    // ethIsStaticConfigured() for the GWU status helpers
#endif

#endif // _CMD_NET_H_
