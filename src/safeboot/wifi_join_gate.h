// SPDX-License-Identifier: GPL-3.0-or-later
#pragma once
// Decides when Safeboot searches for the home network while its own AP is up.
// One radio: a search takes the AP off its channel, so an upload over the AP
// stalls. An upload over the home network is the opposite case: it needs the
// link back at once. Pure (no Arduino); main.cpp
// feeds the inputs and executes the actions. All times are millis() values and
// wrap safe.

#include <stdint.h>

namespace safeboot {

class WifiJoinGate {
public:
  static constexpr uint32_t INTERVAL_MS = 20000;
  static constexpr uint32_t UPLOAD_RETRY_MS = 3000; // an upload over the home network lost it
  static constexpr uint32_t ATTEMPT_MAX_MS = 10000; // lost event: give up
  static constexpr uint32_t PAGE_ACTIVE_MS = 60000;
  static constexpr uint32_t PAGE_PAUSE_MAX_MS = 300000;

  enum class AutoReconnect : uint8_t { Keep, Off, On };
  enum class Log : uint8_t { None, PausedUpload, PausedPage, Resumed };

  struct Inputs {
    uint32_t now;
    bool sta_configured; // false in the AP-only mode
    bool ap_up;
    bool got_ip;
    bool scan_running;
    bool ota_busy;       // Receiving / Verifying / Applying
    bool upload_on_ap;   // the upload came in over our own AP
  };
  struct Actions {
    AutoReconnect auto_reconnect = AutoReconnect::Keep;
    bool start_attempt = false;
    Log log = Log::None;
  };

  Actions tick(const Inputs &in) {
    Actions out;
    // Dropped once stale, so a millis() wrap cannot make an old request recent.
    if (has_page_ && (uint32_t)(in.now - page_at_) >= PAGE_ACTIVE_MS) has_page_ = false;
    if (running_ && (uint32_t)(in.now - started_) >= ATTEMPT_MAX_MS) running_ = false;

    // Before the AP opens, and in the AP-only mode, there is nothing to gate.
    if (!in.sta_configured || (!in.ap_up && !searching_)) return out;

    if (in.got_ip) {
      if (searching_) {
        searching_ = false;
        running_ = false;
        page_pause_ = false;
        logged_ = Log::None;
        out.auto_reconnect = AutoReconnect::On;
      }
      return out;
    }

    const bool ap_upload = in.ota_busy && in.upload_on_ap;
    const bool sta_upload = in.ota_busy && !in.upload_on_ap;

    if (!searching_) {
      // AP just opened, or the address was lost: an auto-reconnect attempt may
      // be in flight, and the first timed one is due one interval from now.
      // With an upload over the home network it is due at once.
      searching_ = true;
      running_ = !sta_upload;
      started_ = in.now;
      last_ = sta_upload ? in.now - UPLOAD_RETRY_MS : in.now;
      out.auto_reconnect = AutoReconnect::Off;
    }

    Log why = ap_upload ? Log::PausedUpload : (!sta_upload && has_page_) ? Log::PausedPage : Log::None;

    bool overdue = false; // a page pause reached its limit: one attempt
    if (why != Log::PausedPage) {
      page_pause_ = false;
    } else if (!page_pause_) {
      page_pause_ = true;
      page_pause_at_ = in.now;
    } else {
      overdue = (uint32_t)(in.now - page_pause_at_) >= PAGE_PAUSE_MAX_MS;
    }

    if (why != logged_) {
      out.log = (why == Log::None) ? Log::Resumed : why;
      logged_ = why;
    }

    const uint32_t interval = sta_upload ? UPLOAD_RETRY_MS : INTERVAL_MS;
    bool due = (why == Log::None) ? (uint32_t)(in.now - last_) >= interval : overdue;
    if (due && !running_ && !in.scan_running) {
      running_ = true;
      started_ = in.now;
      last_ = in.now;
      if (overdue) page_pause_at_ = in.now;
      out.start_attempt = true;
    }
    return out;
  }

  // A page of the update mode was requested (not a connectivity check).
  void onPageRequest(uint32_t now) {
    has_page_ = true;
    page_at_ = now;
  }
  // The driver reported the end of a join: disconnected or got_ip.
  void onAttemptEnded() { running_ = false; }
  bool attemptRunning() const { return running_; }

private:
  bool searching_ = false; // AP up without an address
  bool running_ = false;
  bool has_page_ = false;
  bool page_pause_ = false;
  Log logged_ = Log::None;
  uint32_t started_ = 0;
  uint32_t last_ = 0;
  uint32_t page_at_ = 0;
  uint32_t page_pause_at_ = 0;
};

// A scan the page or a new address asked for. Only loop() takes it and starts
// the driver scan in the same pass, so a claimed scan always exists in the
// driver. Not thread safe: main.cpp holds g_ota_mux.
class ScanRequest {
public:
  void ask() { pending_ = true; }
  bool pending() const { return pending_; }
  // True once, when the scan may start now.
  bool take(bool scan_running, bool join_running, bool ota_busy) {
    if (!pending_ || scan_running || join_running || ota_busy) return false;
    pending_ = false;
    return true;
  }

private:
  bool pending_ = false;
};

} // namespace safeboot
