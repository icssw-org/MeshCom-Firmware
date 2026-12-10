#ifndef _SPECTRAL_SWEEP_H_
#define _SPECTRAL_SWEEP_H_

// FORMAL-02 wave 8 (B8): the spectrum sweep as ONE blocking run started by the guarded "Scan now"
// action; the Spectrum page only renders the stored last result. The pure section below (range,
// step count, level/alpha, nibble packing, SVG text) has no Arduino dependency and is tested
// natively (test/test_spectral_sweep). The glue (spectral_sweep.cpp) is SX126x boards only.

#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <math.h>

class Print;

enum SpecSweepRc : int8_t {
    SPS_OK = 0,
    SPS_UNSUPPORTED = -1,  // board without the SX126x scan patch (T-Deck Pro, nRF52, other radios)
    SPS_BUSY = -2,         // a TX or RX is in flight, nothing was touched
    SPS_INIT = -3,         // FSK init / patch upload failed
    SPS_TIMEOUT = -4,      // a step did not finish in time (or no memory per step)
    SPS_NOMEM = -5,        // result store not allocatable
    SPS_REINIT = -6,       // the radio could not be restored after the scan (begin/extras/setchip/rx failed)
    SPS_NORADIO = -7       // no local radio came up (bRadio false)
};

#define SPS_BINS      33   // RADIOLIB_SX126X_SPECTRAL_SCAN_RES_SIZE
#define SPS_MAX_STEPS 81
#define SPS_BYTES_PER_STEP ((SPS_BINS + 1) / 2)

struct SpecSweepRange {
    float start;
    float end;
    float step;
    int samples;
};

// Scan window for the node's channel (SPECTRUM-RANGE-01). The two windows of the old page stay where the
// channel fits: 432-434 MHz in 25 kHz steps, 863-870 MHz in 100 kHz steps. A channel outside them (UK, UK8,
// VR2, 435, 436, 442, 915, MAN) gets a window of the same width centred on it, so the scan always shows
// the node's own channel. bw_khz is the channel bandwidth (getBW()); 0 or less counts as 250 kHz.
static inline SpecSweepRange specSweepRangeFor(float freq_mhz, float bw_khz = 250.0f)
{
    const float half_ch = (bw_khz > 0 ? bw_khz : 250.0f) / 2000.0f;
    SpecSweepRange r = {432.0f, 434.0f, 0.025f, 2048};
    float width = 2.0f;
    if (freq_mhz > 860)
    {
        r.start = 863.0f;
        r.end = 870.0f;
        r.step = 0.100f;
        width = 7.0f;
    }
    if (freq_mhz - half_ch < r.start || freq_mhz + half_ch > r.end)
    {
        // start on the step grid (clean axis labels); one step lower at most, so the channel stays inside
        r.start = floorf((freq_mhz - width / 2.0f) / r.step + 0.001f) * r.step;
        r.end = r.start + width;
    }
    return r;
}

// Number of scanned frequencies: the very float loop of the old page (while (cur < end) cur += step).
static inline uint8_t specSweepStepCount(const SpecSweepRange &r)
{
    unsigned n = 0;
    float cur = r.start;
    while (cur < r.end && n < SPS_MAX_STEPS)
    {
        n++;
        cur += r.step;
    }
    return (uint8_t)n;
}

// 0 = nothing seen, else 1..15 proportional to res/samples.
static inline uint8_t specSweepLevel(uint16_t res, int samples)
{
    if (res == 0 || samples <= 0)
        return 0;
    long l = lroundf(15.0f * (float)res / (float)samples);
    if (l < 1)
        l = 1;
    if (l > 15)
        l = 15;
    return (uint8_t)l;
}

// Transparency of a bin, minimum 0.2 so faint bins stay visible. The old page divided two
// integers here (always 0, so always 0.2): shading was lost.
static inline float specSweepAlpha(uint8_t level)
{
    float a = (float)level / 15.0f;
    return a < 0.2f ? 0.2f : a;
}

static inline void specSweepSetNibble(uint8_t *row, uint8_t bin, uint8_t level)
{
    uint8_t &b = row[bin / 2];
    if (bin & 1)
        b = (uint8_t)((b & 0x0F) | ((level & 0x0F) << 4));
    else
        b = (uint8_t)((b & 0xF0) | (level & 0x0F));
}

static inline uint8_t specSweepGetNibble(const uint8_t *row, uint8_t bin)
{
    return (bin & 1) ? (uint8_t)(row[bin / 2] >> 4) : (uint8_t)(row[bin / 2] & 0x0F);
}

struct SpecSweepResult {
    float start, end, step;
    int samples;
    uint8_t steps;
    float own_freq;
    float own_bw_khz;
    uint32_t scanned_at_ms;
    uint8_t packed[SPS_MAX_STEPS * SPS_BYTES_PER_STEP];
};

// SPECTRUM-AUTOSCALE-01 (operator 2026-12-05): the Y axis covers the measured levels plus a margin
// instead of the whole -11..-139 dBm scan range (the noise floor filled only the bottom rows).
// Bin i is the level -11 - 4*i dBm (RadioLib); it is drawn as the 4 dB band around that level.
#define SPS_BIN0_DBM   (-11)
#define SPS_BIN_DB     4
#define SPS_MARGIN_DB  10
// Fixed receive filter of the SX126x scan patch (no narrower value works). One value for the scan
// (src/spectral_scan.cpp) and the page text, so the two cannot drift apart.
#define SPS_RX_BW_KHZ  234.3f
#define SPS_AXIS_TOP_DBM    (SPS_BIN0_DBM + SPS_BIN_DB / 2)                                  // -9
#define SPS_AXIS_BOTTOM_DBM (SPS_BIN0_DBM - (SPS_BINS - 1) * SPS_BIN_DB - SPS_BIN_DB / 2)   // -141

static inline int specSweepBinDbm(uint8_t bin)
{
    return SPS_BIN0_DBM - SPS_BIN_DB * (int)bin;
}

struct SpecSweepWindow {
    int top_dbm;     // level at the top of the plot
    int bottom_dbm;  // level at the bottom of the plot, always below top_dbm
    bool autoscaled; // false: no bin had a sample, the full scan range is shown
};

// 10 dB above the strongest and 10 dB below the weakest bin with any sample, over all steps,
// clamped to the scan range. No sample at all: the full scan range.
static inline SpecSweepWindow specSweepWindow(const SpecSweepResult &r)
{
    int strongest = -1, weakest = -1;  // bin indices; bin 0 is the strongest level
    for (uint16_t s = 0; s < r.steps && s < SPS_MAX_STEPS; s++)
    {
        const uint8_t *row = r.packed + (size_t)s * SPS_BYTES_PER_STEP;
        for (uint8_t i = 0; i < SPS_BINS; i++)
        {
            if (specSweepGetNibble(row, i) == 0)
                continue;
            if (strongest < 0 || i < strongest)
                strongest = i;
            if (weakest < 0 || i > weakest)
                weakest = i;
        }
    }
    SpecSweepWindow w = {SPS_AXIS_TOP_DBM, SPS_AXIS_BOTTOM_DBM, false};
    if (strongest < 0)
        return w;
    w.autoscaled = true;
    const int top = specSweepBinDbm((uint8_t)strongest) + SPS_MARGIN_DB;
    const int bottom = specSweepBinDbm((uint8_t)weakest) - SPS_MARGIN_DB;
    if (top < SPS_AXIS_TOP_DBM)
        w.top_dbm = top;
    if (bottom > SPS_AXIS_BOTTOM_DBM)
        w.bottom_dbm = bottom;
    return w;
}

// Grid spacing for the window: about 4..9 labelled lines on the 330 px plot.
static inline int specSweepTickDb(const SpecSweepWindow &w)
{
    const int span = w.top_dbm - w.bottom_dbm;
    if (span <= 40)
        return 5;
    if (span <= 80)
        return 10;
    return 20;
}

// Pixel row of a level inside the plot [y0, y0 + h], clamped to the plot.
static inline int specSweepY(const SpecSweepWindow &w, float dbm, int y0, int h)
{
    if (dbm > (float)w.top_dbm)
        dbm = (float)w.top_dbm;
    if (dbm < (float)w.bottom_dbm)
        dbm = (float)w.bottom_dbm;
    return y0 + (int)lroundf(((float)w.top_dbm - dbm) * (float)h / (float)(w.top_dbm - w.bottom_dbm));
}

// Console name of a SpecSweepRc ("--spectrum" prints it as "SCAN ERR <name>").
static inline const char *specSweepRcName(int8_t rc)
{
    switch (rc)
    {
    case SPS_OK:          return "ok";
    case SPS_UNSUPPORTED: return "unsupported";
    case SPS_BUSY:        return "busy";
    case SPS_INIT:        return "init";
    case SPS_TIMEOUT:     return "timeout";
    case SPS_NOMEM:       return "nomem";
    case SPS_REINIT:      return "reinit";
    case SPS_NORADIO:     return "noradio";
    default:              return "unknown";
    }
}

// One console line for step s: "SCAN <freq MHz> <level0>,...,<level32>, END" (levels 0..15 as stored,
// same shape as the old RadioLib-style "SCAN <res>, ... END" line). Returns the length, 0 when s is out of range.
static inline size_t specSweepConsoleLine(char *out, size_t cap, const SpecSweepResult &r, uint8_t s)
{
    if (out == nullptr || cap == 0 || s >= r.steps || s >= SPS_MAX_STEPS)
        return 0;
    size_t n = 0;
    int w = snprintf(out, cap, "SCAN %.3f ", (double)(r.start + r.step * (float)s));
    if (w < 0 || (size_t)w >= cap)
        return 0;
    n = (size_t)w;
    const uint8_t *row = r.packed + (size_t)s * SPS_BYTES_PER_STEP;
    for (uint8_t i = 0; i < SPS_BINS; i++)
    {
        w = snprintf(out + n, cap - n, "%u,", (unsigned)specSweepGetNibble(row, i));
        if (w < 0 || (size_t)w >= cap - n)
            return 0;
        n += (size_t)w;
    }
    w = snprintf(out + n, cap - n, " END");
    if (w < 0 || (size_t)w >= cap - n)
        return 0;
    return n + (size_t)w;
}

typedef void (*SpecSweepEmit)(void *ctx, const char *text);

// The SVG plus the two explanatory paragraphs, same element order, attributes and number
// formats as the old page. Every line goes to emit() as one string.
static inline void specSweepRenderText(SpecSweepEmit emit, void *ctx, const SpecSweepResult &r)
{
    char b[400];
    const uint16_t pw = 10, ph = 10;  // ph: the 330 px plot height is SPS_BINS * ph
    const float spec_step = r.step;
    const uint16_t num_fsteps = (uint16_t)roundf((r.end - r.start) / spec_step);
    const uint16_t start_x = 60, start_y = 10;
    const uint16_t end_x = start_x + ((num_fsteps + 1) * pw);
    const uint16_t end_y = start_y + (SPS_BINS * ph);
    const uint16_t mw = (uint16_t)round(((r.own_bw_khz / 1000) / spec_step) * pw);
    const uint16_t mc = start_x + (((r.own_freq - r.start) / spec_step) * pw);
    const uint16_t ms = mc - (mw / 2);

    snprintf(b, sizeof b, "<svg viewbox=\"0, 0, %d, %d\" id=\"spectrum_display\" style=\"font-size:var(--fs-s);\">", end_x + 40, end_y + 60);
    emit(ctx, b);
    snprintf(b, sizeof b, "<line x1=\"%d\" y1=\"%d\" x2=\"%d\" y2=\"%d\" style=\"stroke:black;stroke-width:1\"/>\n", start_x, end_y, end_x, end_y);
    emit(ctx, b);
    snprintf(b, sizeof b, "<line x1=\"%d\" y1=\"%d\" x2=\"%d\" y2=\"%d\" style=\"stroke:black;stroke-width:1\"/>\n", start_x, start_y, start_x, end_y);
    emit(ctx, b);
    snprintf(b, sizeof b, "<text x=\"%d\" y=\"%d\" style=\"color: black;\">Freq [MHz]</text>\n", start_x, end_y + 40);
    emit(ctx, b);
    snprintf(b, sizeof b, "<text x=\"0\" y=\"0\" f style=\"color: black;\" transform=\"translate(10, %d) rotate(-90)\")>RSSI [dBm]</text>\n", end_y);
    emit(ctx, b);
    snprintf(b, sizeof b, "<rect width=\"%d\" height=\"%d\" x=\"%d\" y=\"%d\" fill=\"rgba(0, 110, 129, 0.2)\" />", mw, end_y - start_y, ms, start_y);
    emit(ctx, b);
    snprintf(b, sizeof b, "<line x1=\"%d\" y1=\"%d\" x2=\"%d\" y2=\"%d\" style=\"stroke:rgba(114, 0, 129, 0.2); stroke-width:1\"/>\n", mc, start_y, mc, end_y);
    emit(ctx, b);

    // Y axis: grid on round levels inside the window (SPECTRUM-AUTOSCALE-01).
    const SpecSweepWindow win = specSweepWindow(r);
    const int plot_h = end_y - start_y;
    const int tick = specSweepTickDb(win);
    const int first = win.top_dbm - (((win.top_dbm % tick) + tick) % tick);  // highest multiple of tick <= top (% keeps the sign)
    for (int lv = first; lv >= win.bottom_dbm; lv -= tick)
    {
        const int y = specSweepY(win, (float)lv, start_y, plot_h);
        snprintf(b, sizeof b, "<line x1=\"%d\" y1=\"%d\" x2=\"%d\" y2=\"%d\" style=\"stroke:grey; stroke-width:1\"/>\n", start_x - 10, y, end_x, y);
        emit(ctx, b);
        snprintf(b, sizeof b, "<text x=\"%d\" y=\"%d\" style=\"color: black;\">%d</text>\n", start_x - 40, y + 6, lv);
        emit(ctx, b);
    }

    float cur = r.start;
    for (uint16_t s = 0; s < r.steps; s++)
    {
        const uint8_t *row = r.packed + (size_t)s * SPS_BYTES_PER_STEP;
        for (uint8_t i = 0; i < SPS_BINS; i++)
        {
            uint8_t lv = specSweepGetNibble(row, i);
            if (lv > 0)
            {
                const float c = (float)specSweepBinDbm(i);
                const int y1 = specSweepY(win, c + SPS_BIN_DB / 2.0f, start_y, plot_h);
                const int y2 = specSweepY(win, c - SPS_BIN_DB / 2.0f, start_y, plot_h);
                if (y2 > y1)  // a band outside the window has height 0 and is skipped
                {
                    snprintf(b, sizeof b, "<rect width=\"%d\" height=\"%d\" x=\"%d\" y=\"%d\" fill=\"rgba(0,0,0,%0.3f)\"/>", pw, y2 - y1, start_x + (s * pw), y1, (double)specSweepAlpha(lv));
                    emit(ctx, b);
                }
            }
        }
        if (s % 5 == 0)
        {
            snprintf(b, sizeof b, "<line x1=\"%d\" y1=\"%d\" x2=\"%d\" y2=\"%d\" style=\"stroke:grey; stroke-width:1\"/>\n", start_x + (s * pw), end_y, start_x + (s * pw), end_y + 10);
            emit(ctx, b);
        }
        if (s % 10 == 0)
        {
            snprintf(b, sizeof b, "<text x=\"%d\" y=\"%d\" style=\"color: black;\">%.3f</text>\n", start_x + (s * pw) - 10, end_y + 25, (double)cur);
            emit(ctx, b);
        }
        cur += r.step;
    }
    emit(ctx, "</svg>\r\n");  // println() of the old page: CRLF

    // The printed value is the step, not a bandwidth: every step is measured with the fixed SPS_RX_BW_KHZ filter,
    // so steps narrower than the filter overlap.
    if (r.step * 1000.0f < SPS_RX_BW_KHZ)
        snprintf(b, sizeof b, "<p>The node scans the frequency range (%.3f MHz - %.3f MHz) in steps of %.3f MHz. Each step is measured with a fixed %.0f kHz receive filter, so neighbouring columns overlap and a narrow signal appears about %.0f kHz wide.</p>\n",
                 (double)r.start, (double)r.end, (double)r.step, (double)SPS_RX_BW_KHZ, (double)SPS_RX_BW_KHZ);
    else
        snprintf(b, sizeof b, "<p>The node scans the frequency range (%.3f MHz - %.3f MHz) in steps of %.3f MHz. Each step is measured with a fixed %.0f kHz receive filter.</p>\n",
                 (double)r.start, (double)r.end, (double)r.step, (double)SPS_RX_BW_KHZ);
    emit(ctx, b);
    snprintf(b, sizeof b, "<p>It performs %i measurements each step and puts them into %i power-bins. That is why you will see several measurement-dots for each step. The darker the dot, the more measurements have been put into that certain power bin.</p>", r.samples, SPS_BINS);
    emit(ctx, b);
    if (win.autoscaled)
    {
        snprintf(b, sizeof b, "<p>The RSSI axis is scaled to the measured power bins plus %d dB margin, within the scan range: %d to %d dBm.</p>", SPS_MARGIN_DB, win.top_dbm, win.bottom_dbm);
        emit(ctx, b);
    }
}

// Glue (spectral_sweep.cpp).
// Returns SPS_*; on SPS_OK the new result is stored. The RX path is re-armed on every path that
// touched the radio. "Scan now" must be a guarded (non-GET-from-link) action; the page itself only renders.
int8_t spectralSweepRun(void);
// "--spectrum": runs spectralSweepRun() (same busy check, RX disarm and re-arm as the web action) and
// prints "SCAN <freq> <levels> END" per step then "SCAN END", or "SCAN ERR <name>" when the run failed.
// Returns the SPS_* code.
int8_t spectralSweepConsole(Print &out);
// Writes the stored result (SVG + two paragraphs) or one "No scan yet" paragraph. No subheader,
// no content div, no button.
void spectralSweepRender(Print &out);

// true on the boards whose radio runs the sweep (the page shows the "Scan now" button only there)
bool spectralSweepSupported(void);
// the code of the last spectralSweepRun() since boot; SPS_OK before the first run
int8_t spectralSweepLastRc(void);

#endif
