#if !defined(NRF52_SERIES) || HAS_NRF_ETH   // web GUI is reachable over Ethernet only on nRF52
#include "web_page_common.h"

#if defined(ENABLE_MSGSTORE)
/**
 * ###########################################################################################################################
 * Formats a millisecond duration as "Ns" / "N min" / "Nh NNmin" into a caller-supplied stack
 * buffer -- stage 3 mailbox page helper, kept out of sub_page_mailbox() only so every one of
 * its six call sites (age, hold left, jitter/next) stays a single line. No heap, no String
 * concatenation, matching the rest of this file's per-row discipline.
 */
static void mbxFormatDuration(char *buf, size_t n, uint32_t ms)
{
    uint32_t secs = ms / 1000UL;
    if (secs < 60UL)
        snprintf(buf, n, "%lus", (unsigned long)secs);
    else if (secs < 3600UL)
        snprintf(buf, n, "%lu min", (unsigned long)(secs / 60UL));
    else
        snprintf(buf, n, "%lu h %02lu min", (unsigned long)(secs / 3600UL), (unsigned long)((secs % 3600UL) / 60UL));
}

/**
 * ###########################################################################################################################
 * delivers the mailbox (store node) page to be injected into the scaffold. Stage 3,
 * docs/dm-stage3-wave-plan-20260914.md -- read-only list of what this node is holding for
 * other stations plus operator actions (deliver now / purge); the stored message TEXT is
 * never rendered, only its stripped length (plen). Owner-gated like every other page: the
 * password check already ran in work_webpage() before this is ever called.
 */
void sub_page_mailbox()
{
    _create_meshcom_subheader("Mailbox");
    web_client.println("<div id=\"content_inner\">");


    char buf_next[24];
    uint32_t next_in_ms = msgstoreNextActionInMs();
    if (next_in_ms == 0) // msgstore_api.h: 0 == nothing due, not "due now"
        snprintf(buf_next, sizeof(buf_next), "none due");
    else
        mbxFormatDuration(buf_next, sizeof(buf_next), next_in_ms);

    enum MsgStoreMode mode = msgstoreMode();
    int used = msgstoreUsed();

    // operator 2026-12-13: status chips, table and legend in one card like the rest of the page
    web_client.println("<div class=\"cardlayout\">");
    web_client.println("<span class=\"cardlabel\">Stored messages</span>");
    web_client.println("<div class=\"mbx-toolbar\">");
    web_client.printf("<span class=\"mctab mctab-on\">store node: %s<span class=\"mcbadge\">%s</span></span>\n",
                       msgstoreModeName(mode), mode == MSGSTORE_OFF ? "OFF" : "ON");
    web_client.printf("<span class=\"mctab\">notice %s</span>\n", msgstoreNotice() ? "on" : "off");
    web_client.printf("<span class=\"mctab\">slots %d / %u</span>\n", used, (unsigned)msgstoreSlots());
    web_client.printf("<span class=\"mctab\">actions this hour %u / %u</span>\n", (unsigned)msgstoreActionsLastHour(), (unsigned)MSGSTORE_ACTIONS_PER_HOUR);
    web_client.printf("<span class=\"mctab\">next action in %s</span>\n", buf_next);
    web_client.println("<span class=\"spacer\"></span>");
    web_client.println("<button type=\"button\" onclick=\"loadPage('mailbox',csender,false)\" title=\"Reload the list\">Refresh</button>\n");
    web_client.printf("<button type=\"button\" title=\"Drop every stored message\" onclick=\"mcConfirm('Purge all?','Purge all %d stored messages? The senders are not told. This cannot be undone.','Purge all',function(){callfunction('mboxpurge','all');},1);\">Purge all</button>\n", used);
    web_client.println("</div>");

    // The table sits in the card's scroll box; mc.css gives `.tblscroll > table` the page table look.
    web_client.println("<div class=\"tblscroll\"><table><thead><tr>");   // WEB-UI-02: ten columns scroll inside the card on narrow screens
    web_client.println("<th>Destination</th><th>Last heard</th><th>Source</th><th>NNN</th><th>Size</th><th>Age</th><th>Hold left</th><th>State</th><th>Attempts</th><th>Notified</th><th>Actions</th>");
    web_client.println("</tr></thead><tbody>");

    uint32_t now_ms = millis();
    uint32_t hold_total_ms = (uint32_t)msgstoreHoldHours() * 3600000UL;
    int nslots = (int)msgstoreSlots();

    for (int slot = 0; slot < nslots; slot++)
    {
        const struct MsgStoreEntry *e = msgstoreEntry(slot);
        if (e == NULL)
            continue;

        char buf_heard[24], buf_age[24], buf_hold[24], buf_attempt[48];

        // feature-snf port: fork-main reads mheardAgeMs(), which does not exist on this
        // branch (mheard_functions.* removed by ccb3ec23) -- same replacement as
        // msgstore_glue.cpp's glueHeardAgeMs(), the neighbour-matrix topology directly.
        int32_t heard_ms;
        {
            uint16_t now_min = uptimeMin16();
            int row = nbrFind(nbrMatrix, e->dst);
            NbrMhView v;
            heard_ms = nbrMhGet(nbrMatrix, row, now_min, &v) ? (int32_t)v.age_min * 60000L : -1;
        }
        bool stale = false;
        if (heard_ms < 0)
        {
            snprintf(buf_heard, sizeof(buf_heard), "never");
        }
        else
        {
            mbxFormatDuration(buf_heard, sizeof(buf_heard), (uint32_t)heard_ms);
            stale = ((uint32_t)heard_ms >= MSGSTORE_HEARD_WINDOW_MS);
        }

        uint32_t age_ms = now_ms - e->stored_ms; // monotonic, wraps the same way millis() does
        mbxFormatDuration(buf_age, sizeof(buf_age), age_ms);

        uint32_t held_ms = (age_ms >= hold_total_ms) ? hold_total_ms : age_ms;
        mbxFormatDuration(buf_hold, sizeof(buf_hold), hold_total_ms - held_ms);

        // advisor F3 (docs/review/fable-dm-stage3-verdict-20260914.md): millis-wrap
        // safe "time left" -- plain > misreports across the 49.7-day wrap.
        int32_t remain_signed = (int32_t)(e->next_ms - now_ms);
        uint32_t remain_ms = (remain_signed > 0) ? (uint32_t)remain_signed : 0;
        if (e->state == MSGSTORE_ARMED)
        {
            char buf_remain[16];
            mbxFormatDuration(buf_remain, sizeof(buf_remain), remain_ms);
            snprintf(buf_attempt, sizeof(buf_attempt), "%u.%u of %u &middot; jitter %s", e->cycles, e->attempt, MSGSTORE_LADDER_STEPS, buf_remain);
        }
        else if (e->state == MSGSTORE_LADDER || e->state == MSGSTORE_COOLDOWN)
        {
            char buf_remain[16];
            mbxFormatDuration(buf_remain, sizeof(buf_remain), remain_ms);
            snprintf(buf_attempt, sizeof(buf_attempt), "%u.%u of %u &middot; next %s", e->cycles, e->attempt, MSGSTORE_LADDER_STEPS, buf_remain);
        }
        else
        {
            snprintf(buf_attempt, sizeof(buf_attempt), "%u.%u of %u", e->cycles, e->attempt, MSGSTORE_LADDER_STEPS);
        }

        const char *state_class;
        switch (e->state)
        {
        case MSGSTORE_HELD: state_class = "mbx-held"; break;
        case MSGSTORE_ARMED: state_class = "mbx-armed"; break;
        case MSGSTORE_LADDER: state_class = "mbx-ladder"; break;
        case MSGSTORE_COOLDOWN: state_class = "mbx-cooldown"; break;
        default: state_class = ""; break;
        }

        web_client.printf("<tr><td class=\"font-bold no-wrap\">%s</td>", htmlEscape(String(e->dst)).c_str());
        if (stale)
            web_client.printf("<td class=\"no-wrap mbx-stale\" title=\"Older than the store set window\">%s</td>", buf_heard);
        else
            web_client.printf("<td class=\"no-wrap\">%s</td>", buf_heard);
        web_client.printf("<td class=\"no-wrap\">%s</td>", htmlEscape(String(e->src)).c_str());
        web_client.printf("<td class=\"num\">%03u</td>", (unsigned)e->nnn);
        web_client.printf("<td class=\"num\">%u B</td>", (unsigned)e->plen);
        web_client.printf("<td class=\"no-wrap\">%s</td>", buf_age);
        web_client.printf("<td class=\"no-wrap\">%s</td>", buf_hold);
        web_client.printf("<td><span class=\"mbx-state %s\">%s</span></td>", state_class, msgstoreStateName(e->state));
        web_client.printf("<td>%s</td>", buf_attempt);
        web_client.printf("<td>%s</td>", (e->notice == 2) ? "sent" : (e->notice == 1) ? "pending" : "-");

        web_client.println("<td class=\"mbx-actions\">");
        if (e->state == MSGSTORE_ARMED || e->state == MSGSTORE_LADDER)
        {
            web_client.printf("<button type=\"button\" disabled title=\"%s\">Deliver</button>",
                               (e->state == MSGSTORE_ARMED) ? "Delivery is already scheduled" : "A ladder is already running");
        }
        else
        {
            // callsigns travel in HTML-escaped data attributes and are read back via the DOM, never spliced into a JS string
            web_client.printf("<button type=\"button\" data-src=\"%s\" data-dst=\"%s\" onclick=\"mcConfirm('Deliver now?','Start a delivery ladder now for '+this.dataset.src+' to '+this.dataset.dst+' (NNN %03u)? Ignores the cooldown, still subject to the node caps.','Deliver',function(){callfunction('mboxdeliver','%d');});\">Deliver</button>",
                               htmlEscape(String(e->src)).c_str(), htmlEscape(String(e->dst)).c_str(), (unsigned)e->nnn, slot);
        }
        web_client.printf("<button type=\"button\" data-src=\"%s\" data-dst=\"%s\" onclick=\"mcConfirm('Purge message?','Purge the message for '+this.dataset.dst+' from '+this.dataset.src+' (NNN %03u)? The sender is not told.','Purge',function(){callfunction('mboxpurge','%d');},1);\">Purge</button>",
                           htmlEscape(String(e->src)).c_str(), htmlEscape(String(e->dst)).c_str(), (unsigned)e->nnn, slot);
        web_client.println("</td></tr>");
    }

    web_client.println("</tbody></table></div>");

    web_client.println("<p class=\"mbx-legend\">");
    web_client.println("<span class=\"mbx-state mbx-held\">HELD</span>waiting for the destination to be heard directly");
    web_client.println("<span class=\"mbx-state mbx-armed\">ARMED</span>heard, random 5-60 s wait, cancelled if another store node delivers first");
    web_client.println("<span class=\"mbx-state mbx-ladder\">LADDER</span>9 sends over 9 min at hop 0");
    web_client.println("<span class=\"mbx-state mbx-cooldown\">COOLDOWN</span>ladder done without ack, 1 h before the next");
    web_client.println("<br>Attempts read cycle.attempt. Last heard in red is older than the 12 h store-set window: the entry is kept until hold runs out, but delivery needs a fresh direct sighting. Message text is never shown here.");
    web_client.println("</p>");
    web_client.println("</div>"); // card Stored messages

    const struct MsgStoreCounters *cnt = msgstoreCounters();
    web_client.println("<div class=\"cardlayout\">");
    web_client.println("<span class=\"cardlabel\">Counters since boot</span>");
    web_client.println("<div class=\"mbx-counters\">");
    web_client.printf("<div><span>stored</span><b>%u</b></div>", (unsigned)cnt->stored);
    web_client.printf("<div><span>refreshed</span><b>%u</b></div>", (unsigned)cnt->refreshed);
    web_client.printf("<div><span>delivered</span><b>%u</b></div>", (unsigned)cnt->delivered);
    web_client.printf("<div><span>purged by ack</span><b>%u</b></div>", (unsigned)cnt->purged_ack);
    web_client.printf("<div><span>dropped storetime</span><b>%u</b></div>", (unsigned)cnt->dropped_storetime);
    web_client.printf("<div><span>dropped by cap</span><b>%u</b></div>", (unsigned)cnt->dropped_cap);
    web_client.printf("<div><span>dropped no slot</span><b>%u</b></div>", (unsigned)cnt->dropped_slots);
    web_client.printf("<div><span>cancelled by peer</span><b>%u</b></div>", (unsigned)cnt->cancelled_peer);
    web_client.printf("<div><span>blocked by caps</span><b>%u</b></div>", (unsigned)cnt->blocked_bp);
    web_client.printf("<div><span>notices sent</span><b>%u</b></div>", (unsigned)cnt->notified);
    web_client.printf("<div><span>notices blocked</span><b>%u</b></div>", (unsigned)cnt->notice_blocked);
    web_client.printf("<div><span>refused, already acked</span><b>%u</b></div>", (unsigned)cnt->dropped_acked);   // SNF-ACK-01
    web_client.println("</div>");
    web_client.println("<p class=\"font-small\" style=\"margin:7px;\">Same numbers as the <code>MBOX</code> setlog line. Dropped by cap and dropped no slot are two counters on purpose: the first means the 20-per-hour ceiling ate a hold time, the second means the mailbox was full.</p>");
    web_client.println("</div>");

    // Store node card, below the counters (operator 2026-12-13) (stage 3, docs/dm-stage3-wave-plan-20260914.md / M7). The mode select is
    // hand-built like --maxhop above rather than _create_setup_switch_element, because it has
    // four states and switching away from "off" must confirm first (mcConfirm, the select shows the old mode until "Store messages")
    // and stay on cancel -- a plain on/off switch can't carry that. storecall/storetime/storeslots are
    // ordinary text settings and do fit _create_setup_textinput_element.
    web_client.println("<div class=\"cardlayout collapsablecard\">");
    web_client.println("<label class=\"cardlabel\">Store node</label>");
    web_client.println("<span>Open this for the message store node settings.</span>\n");
    web_client.println("<button class=\"cardtoggle\" aria-label=\"Open/close Store node\" aria-expanded=\"false\" onclick=\"togglecard(this);\"><i></i></button>\n");
    web_client.println("<div class=\"cardbody\">"); // one body div: the sub-grids below live inside it
    web_client.println("<div class=\"grid grid2\">");
    {
        static const char *s_storemode_val[4] = {"off", "own", "list", "heard"};
        static const char *s_storemode_lbl[4] = {"off", "own callsign, all SSIDs", "callsign list", "every station heard directly (12 h)"};
        const char *cur_mode = msgstoreModeName(msgstoreMode());

        web_client.println("<label for=\"storemode\">Store messages for</label>");
        web_client.printf("<select id=\"storemode\" name=\"storemode\" data-prev=\"%s\" onchange=\"var s=this,v=s.value,go=function(){s.value=v;s.setAttribute('data-prev',v);setvalue('store',v,true);};if(v=='off'){go();return;}s.value=s.getAttribute('data-prev');mcConfirm('Store messages?','This node must run 24/7 on continuous power. Stored messages live in RAM only; a reboot discards all of them without notice.','Store messages',go,1);\">\n", cur_mode);
        for (int im = 0; im < 4; im++)
        {
            web_client.printf("\t<option value=\"%s\" %s>%s</option>\n", s_storemode_val[im], (strcmp(s_storemode_val[im], cur_mode) == 0) ? "selected" : "", s_storemode_lbl[im]);
        }
        web_client.println("</select>");
    }
    // Textfelder liefern Label + Feld + Knopf, brauchen also grid3 (wie die Node-Karte oben).
    web_client.println("</div><div class=\"grid grid3\">");
    _create_setup_textinput_element("storecall", "Callsign list (list mode, up to 16)", msgstoreListCsv(), "OE1KBC-4,DK5EN-14", "storecall", MSGSTORE_LIST_MAX * MSGSTORE_CALL_MAX, false, false);
    _create_setup_textinput_element("storetime", "Hold time in hours (1 to 168)", String(msgstoreHoldHours()), "24", "storetime", 3, false, false);
    _create_setup_textinput_element("storeslots", "Slots (1 to 50)", String(msgstoreSlots()), "50", "storeslots", 3, false, false);
    web_client.println("</div><div class=\"grid grid2\">");
    _create_setup_switch_element("storenotice", "Notify sender", "tell the sender when a message is held", msgstoreNotice()); // stage 4: --storenotice on|off
    web_client.println("</div>");
    web_client.printf("<div class=\"mbx-warn\"><b>Before you switch this on.</b> This node must run 24/7 on continuous power. Stored messages live in RAM only; a reboot discards all of them without notice, and nobody is told. About %.1f kB of RAM is reserved for %u slots.</div>\n",
                       (float)(msgstoreSlots() * sizeof(struct MsgStoreEntry)) / 1024.0f, (unsigned)msgstoreSlots());
    web_client.println("</div>"); // cardbody
    web_client.println("</div>");

    web_client.println("</div>");
    web_client.println(); // The HTTP response ends with another blank line
}
#endif // ENABLE_MSGSTORE

#endif
