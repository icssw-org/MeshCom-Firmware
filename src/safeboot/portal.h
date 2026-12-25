// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Captive portal of the update mode: every name resolves to the node (DNS in
// main.cpp), and this header decides what an HTTP request gets. A connectivity
// check gets a small page that names the address for the browser, so the phone
// opens it by itself; once a client has seen it, the checks succeed, because
// iOS drops the network when its sheet is closed without a successful check.
// iOS asks twice: its automatic probe (agent "CaptiveNetworkSupport") follows
// redirects, and the sheet then asks the same path with a browser's agent. So
// Apple checks are never redirected, and only the probe is ever told "Success".
// Pure (no Arduino, no heap)

#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

namespace safeboot {
namespace portal {

constexpr const char *AP_HOST = "192.168.4.1";
constexpr size_t HOST_MAX = 80; // anything longer is not one of our names
constexpr const char *PORTAL_URL = "http://192.168.4.1/portal";
constexpr size_t UA_MAX = 256;  // the words looked for stand near the start
constexpr size_t SHOWN_NAME_MAX = 20; // hostname characters shown on the page

enum class Check : uint8_t { None, Apple, Android, WindowsConnect, WindowsNcsi, FirefoxCanonical, FirefoxSuccess };
enum class Kind : uint8_t { Own, Check, Foreign };

inline Check checkForPath(const char *path) {
  static const struct {
    const char *path;
    Check check;
  } table[] = {
      {"/hotspot-detect.html", Check::Apple},
      {"/library/test/success.html", Check::Apple},
      {"/generate_204", Check::Android},
      {"/gen_204", Check::Android},
      {"/connecttest.txt", Check::WindowsConnect},
      {"/ncsi.txt", Check::WindowsNcsi},
      {"/canonical.html", Check::FirefoxCanonical},
      {"/success.txt", Check::FirefoxSuccess},
  };
  if (path) {
    for (const auto &e : table) {
      if (strcmp(path, e.path) == 0) return e.check;
    }
  }
  return Check::None;
}

inline char lowerAscii(char c) { return (c >= 'A' && c <= 'Z') ? (char)(c - 'A' + 'a') : c; }

// Whether host[0..len) is `name` followed by `suffix`, ignoring case.
inline bool hostIs(const char *host, size_t len, const char *name, const char *suffix = "") {
  if (!name || !name[0]) return false;
  size_t n = strlen(name), s = strlen(suffix);
  if (len != n + s) return false;
  for (size_t i = 0; i < len; ++i) {
    char want = i < n ? name[i] : suffix[i - n];
    if (lowerAscii(host[i]) != lowerAscii(want)) return false;
  }
  return true;
}

// Own names: the AP address, the STA address, hostname and hostname.local,
// each with an optional port. A missing or overlong Host is not ours.
inline bool isOwnHost(const char *host, const char *staIp, const char *hostname) {
  if (!host) return false;
  size_t len = 0;
  while (len <= HOST_MAX && host[len]) ++len;
  if (len == 0 || len > HOST_MAX) return false;
  size_t p = len;
  while (p > 0 && host[p - 1] >= '0' && host[p - 1] <= '9') --p;
  if (p > 0 && host[p - 1] == ':') len = p - 1;
  return hostIs(host, len, AP_HOST) || hostIs(host, len, staIp) || hostIs(host, len, hostname) ||
         hostIs(host, len, hostname, ".local");
}

inline Kind classify(const char *host, const char *path, const char *staIp, const char *hostname) {
  if (checkForPath(path) != Check::None) return Kind::Check;
  return isOwnHost(host, staIp, hostname) ? Kind::Own : Kind::Foreign;
}

// Whether word stands in the first UA_MAX characters of the User-Agent.
inline bool agentHas(const char *agent, const char *word) {
  if (!agent) return false;
  size_t n = strlen(word);
  for (size_t i = 0; i < UA_MAX && agent[i]; ++i) {
    if (strncmp(agent + i, word, n) == 0) return true;
  }
  return false;
}

struct Reply {
  int status;
  const char *type;
  const char *body;
};

// The answer each system takes for "this network is fine".
inline Reply successReply(Check check) {
  switch (check) {
    case Check::Apple:
      return {200, "text/html", "<HTML><HEAD><TITLE>Success</TITLE></HEAD><BODY>Success</BODY></HTML>"};
    case Check::WindowsConnect: return {200, "text/plain", "Microsoft Connect Test"};
    case Check::WindowsNcsi: return {200, "text/plain", "Microsoft NCSI"};
    case Check::FirefoxCanonical:
      return {200, "text/html",
              "<meta http-equiv=\"refresh\" content=\"0;url=https://support.mozilla.org/kb/captive-portal\"/>"};
    case Check::FirefoxSuccess: return {200, "text/plain", "success\n"};
    default: return {204, "text/plain", ""};
  }
}

// Client addresses that have loaded the page; the oldest one drops out. Not
// thread safe: main.cpp holds g_ota_mux (requests and AP events are two tasks).
class ClientMemory {
public:
  static constexpr int SIZE = 4;
  // A DHCP renewal raises the same event as a new lease: a page loaded this
  // recently keeps its address known.
  static constexpr uint32_t KEEP_MS = 60000;

  bool loaded(uint32_t ip) const { return find(ip) >= 0; }
  void markLoaded(uint32_t ip, uint32_t now) {
    int i = find(ip);
    if (i < 0) {
      if (count_ == SIZE) drop(0);
      i = count_++;
      ip_[i] = ip;
    }
    at_[i] = now;
  }
  // The AP handed the address out, possibly to another phone.
  void forget(uint32_t ip, uint32_t now) {
    int i = find(ip);
    if (i >= 0 && (uint32_t)(now - at_[i]) >= KEEP_MS) drop(i);
  }

private:
  int find(uint32_t ip) const {
    for (int i = 0; i < count_; ++i) {
      if (ip_[i] == ip) return i;
    }
    return -1;
  }
  void drop(int i) {
    for (--count_; i < count_; ++i) {
      ip_[i] = ip_[i + 1];
      at_[i] = at_[i + 1];
    }
  }

  uint32_t ip_[SIZE] = {};
  uint32_t at_[SIZE] = {};
  int count_ = 0;
};

enum class Answer : uint8_t {
  Pass,     // the web server's normal handling
  Redirect, // 302 to PORTAL_URL
  Success,  // successReply(check)
  Portal,   // 200, renderPage()
};

struct Request {
  bool read_only;       // GET or HEAD
  bool on_ap;           // arrived over the node's own AP
  uint32_t client_ip;
  const char *host;
  const char *path;     // after the server's rewrite, "/" arrives as "/update"
  const char *sta_ip;   // "" without an address
  const char *hostname;
  const char *user_agent; // may be null
};

struct Decision {
  Answer answer = Answer::Pass;
  portal::Check check = portal::Check::None;
  bool page_request = false; // a page of the update mode over the AP: pauses the search
};

// The request that opens an upload session, matched the way the server routes it.
inline bool startsUpload(const char *path) {
  return path && strncmp(path, "/ota/start", 10) == 0 && (path[10] == '\0' || path[10] == '/');
}

inline Decision decide(const Request &r, ClientMemory &clients, uint32_t now) {
  Decision d;
  // Apple's automatic probe never counts as somebody looking at a page.
  const bool probe = agentHas(r.user_agent, "CaptiveNetworkSupport");
  const Check check = checkForPath(r.path);
  if (check != Check::None) {
    // Only on the AP; a client from the home network is served as before.
    if (!r.on_ap || !r.read_only) return d;
    d.check = check;
    if (check != Check::Apple) {
      d.answer = clients.loaded(r.client_ip) ? Answer::Success : Answer::Redirect;
    } else if (probe) {
      d.answer = clients.loaded(r.client_ip) ? Answer::Success : Answer::Portal;
    } else {
      d.answer = Answer::Portal;
      if (agentHas(r.user_agent, "Mozilla/")) clients.markLoaded(r.client_ip, now);
    }
    return d;
  }
  if (r.read_only && strcmp(r.path, "/portal") == 0) {
    d.answer = Answer::Portal;
    // The redirect target: whatever follows it without a browser's agent
    // (Windows NCSI) has shown nothing to anybody.
    if (r.on_ap && !probe && agentHas(r.user_agent, "Mozilla/")) clients.markLoaded(r.client_ip, now);
    return d;
  }
  if (!probe && isOwnHost(r.host, r.sta_ip, r.hostname)) {
    d.page_request = r.on_ap; // only there can a search disturb the page
    if (r.on_ap && r.read_only && (strcmp(r.path, "/") == 0 || strcmp(r.path, "/update") == 0)) {
      clients.markLoaded(r.client_ip, now);
    }
  }
  return d;
}

// The page of the portal. No script and nothing from outside: the sheet of a
// phone shows it, and its file button may not work there.
constexpr const char *PAGE_HEAD =
    "<!DOCTYPE html><html lang=\"en\"><head><meta charset=\"utf-8\">"
    "<meta name=\"viewport\" content=\"width=device-width,initial-scale=1\">"
    "<link rel=\"icon\" href=\"data:,\">" // no /favicon.ico request, which would count as a page request
    "<title>MeshCom update ";
constexpr const char *PAGE_STYLE =
    "</title><style>:root{color-scheme:light dark}"
    "body{font:18px/1.4 sans-serif;max-width:26em;margin:0 auto;padding:16px;text-align:center}"
    "h1{font-size:22px}"
    ".u{font-size:24px;font-weight:bold;-webkit-user-select:all;user-select:all}"
    "a{display:block;margin:14px 0;padding:14px;border:2px solid;border-radius:10px;"
    "font-weight:bold;text-decoration:none}"
    "</style></head><body><h1>MeshCom update ";
// iOS opens an x-safari-http address in Safari, out of the sheet (tested on an
// iPhone, 2026-12-25; not documented by Apple).
constexpr const char *PAGE_BODY_APPLE =
    "</h1><p>To install firmware, open the update page in Safari and stay connected to this WiFi.</p>"
    "<a class=\"u\" href=\"x-safari-http://192.168.4.1/\">Open in Safari<br>http://192.168.4.1</a>"
    "<p>If Safari warns that the connection is not secure, tap Continue.</p>";
constexpr const char *PAGE_BODY_OTHER =
    "</h1><p>To install firmware, open this address in the browser and stay connected to this WiFi:</p>"
    "<p class=\"u\">http://192.168.4.1</p>";
constexpr const char *PAGE_END = "<a href=\"http://192.168.4.1/update\">Continue here</a></body></html>";

// Whether the client is an iPhone, iPad or Mac: by its check or its agent.
inline bool isApple(const Request &r) {
  return checkForPath(r.path) == Check::Apple || agentHas(r.user_agent, "iPhone") || agentHas(r.user_agent, "iPad");
}

// Writes the page and returns its length; 0 and an empty string if it does not
// fit. Of the hostname only letters, digits and "-" reach the HTML.
inline size_t renderPage(char *out, size_t cap, const char *hostname, bool apple) {
  char name[SHOWN_NAME_MAX + 1];
  size_t len = 0;
  for (const char *c = hostname ? hostname : ""; *c && len < SHOWN_NAME_MAX; ++c) {
    const char l = lowerAscii(*c);
    if ((l >= 'a' && l <= 'z') || (l >= '0' && l <= '9') || l == '-') name[len++] = *c;
  }
  name[len] = '\0';
  int n = snprintf(out, cap, "%s%s%s%s%s%s", PAGE_HEAD, name, PAGE_STYLE, name,
                   apple ? PAGE_BODY_APPLE : PAGE_BODY_OTHER, PAGE_END);
  if (n > 0 && (size_t)n < cap) return (size_t)n;
  if (cap) out[0] = '\0';
  return 0;
}

// Where a request for an unknown path goes. A foreign host on the AP is some app
// of a connected phone: it gets the portal page, which neither pauses the search
// nor marks the client. /ota/ requests are answered as before.
inline const char *notFoundTarget(const Request &r) {
  const bool foreign = r.on_ap && strncmp(r.path, "/ota/", 5) != 0 &&
                       classify(r.host, r.path, r.sta_ip, r.hostname) == Kind::Foreign;
  return foreign ? PORTAL_URL : "/";
}

} // namespace portal
} // namespace safeboot
