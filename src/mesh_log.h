#pragma once

// LOG-FORMAT-01: the one function that writes a structured log line.
//
//   mlog('I', "rx.drop why=crc rssi=%d snr=%d", rssi, snr);
//
// level is E, W, I or D; the format is a literal "<area>.<event> name=value ...";
// event and names as in tools/meshlog/events.tsv, a quoted text value last.
// The caller keeps its bDEBUG... gate: a switched-off line takes no number.
// A message text goes into one single "%s": what follows "{MCP}" is masked per
// argument, so a text split over several conversions would leak the rest.
// Not callable from an ISR.

void mlog(char level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));

// sys.clock: call at boot once the time is known, at every clock change and hourly.
void mlogSysClock(int year, int month, int day, int hour, int minute, int second, const char *src);
