// ip_change_notify.h -- resend the SW JSON to the phone when the node IP changes.
// Header-only, Arduino-free (host-testable, test/test_ip_change_notify).
//
// Semantics of ipNotifyDue(s, now_ip, phone_ready):
//  - now_ip NULL, empty or "0.0.0.0" never fires and does not change state
//    (a lost lease keeps the last good IP, so the same IP coming back is no change).
//  - The first usable IP after boot primes the state. It fires once only when a
//    phone is already ready (that session's config burst ran before the lease and
//    carried an empty IP); a session that starts later gets the IP in its burst.
//  - A usable IP different from the last seen one becomes pending. It fires
//    exactly once, on the first call where phone_ready is true; an IP seen
//    while no phone is ready stays pending until then.
//  - A change back to an earlier IP is a change like any other.
//  - A session that starts while an IP is pending gets SW from the config burst
//    as well; the extra resend is harmless (SW is idempotent).
#pragma once

#include <string.h>

struct IpNotify
{
    char last[40];   // last usable IP seen (same size as meshcom_settings.node_ip)
    bool primed;     // a first usable IP has been recorded
    bool pending;    // a change was seen and not yet sent
};

inline void ipNotifyInit(IpNotify *s)
{
    memset(s, 0, sizeof(*s));
}

inline bool ipNotifyUsable(const char *ip)
{
    return ip && ip[0] && strcmp(ip, "0.0.0.0") != 0;
}

inline bool ipNotifyDue(IpNotify *s, const char *now_ip, bool phone_ready)
{
    if (ipNotifyUsable(now_ip))
    {
        if (!s->primed)
        {
            s->primed = true;
            strncpy(s->last, now_ip, sizeof(s->last) - 1);
            s->last[sizeof(s->last) - 1] = 0;
            // A phone session that is already up got its config burst before the first lease (SW with an
            // empty IP): send SW once now. A session that starts later gets the IP in its own burst.
            if (phone_ready)
                s->pending = true;
        }
        else if (strncmp(s->last, now_ip, sizeof(s->last) - 1) != 0)
        {
            strncpy(s->last, now_ip, sizeof(s->last) - 1);
            s->last[sizeof(s->last) - 1] = 0;
            s->pending = true;
        }
    }

    if (s->pending && phone_ready)
    {
        s->pending = false;
        return true;
    }
    return false;
}
