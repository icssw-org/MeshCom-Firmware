// HMAC console — raw TCP serial bridge with HMAC-SHA256 challenge-response auth
// Port 2323, single client, plaintext data, no TLS overhead.
// Uses mbedtls/md.h (already in ESP-IDF) — zero extra library, zero Flash overhead.
// RAM during active session: ~0 KB (vs 36 KB for TLS I/O buffers).
//
// Author: Ralf Altenbrand (DH1FR), 05/2026
//
// Protocol:
//   <- "NONCE: <32 hex chars>\r\n"
//   -> "<64 hex HMAC-SHA256(password, nonce)>\r\n"
//   <- "OK\r\n<banner>"  or  "FAIL\r\n" + disconnect
//
// Python helper (hmac_connect.py):
//   import sys, socket, hmac, hashlib
//   s = socket.create_connection((sys.argv[1], 2323))
//   nonce = bytes.fromhex(s.makefile().readline().split()[1].strip())
//   resp  = hmac.new(sys.argv[2].encode(), nonce, hashlib.sha256).hexdigest()
//   s.sendall((resp + chr(10)).encode()); print(s.makefile().readline())
//
// No password: connect with plain  nc <ip> 2323

#if defined(ESP32) && !defined(DISABLE_NET_CONSOLE)

// !! Include Arduino BEFORE net_console.h so we can capture the real
// HardwareSerial reference before #define Serial MSerial takes effect.
#include <Arduino.h>
#include <WiFi.h>
#include <netinet/in.h>
#include <netinet/tcp.h>   // TCP_KEEPIDLE/INTVL/CNT (lwIP)
#include <freertos/FreeRTOS.h>
#include <freertos/semphr.h>
#include <freertos/task.h>
#include <mbedtls/md.h>     // HMAC-SHA256 — already in ESP-IDF, no extra library
#include <sys/socket.h>
#include <fcntl.h>
#include <errno.h>
#include "hw_random.h"      // mcRandomFill (hardware TRNG)

// Capture real Serial reference — must happen before the #define Serial MSerial.
// Using auto& so the compiler deduces the exact type on each board:
// HardwareSerial on classic ESP32/S3-UART, USBCDC on S3/S2/C3 USB-CDC builds.
static auto& s_hwSerial = Serial;

#include "net_console.h"
#include "mesh_log_out.h"   // LOG-FORMAT-01: a log line starts at a line start
#include "net_console_gate.h"
#include "net_console_slot.h"
#include "instrument.h"
#include "configuration_global.h"
#include <configuration.h>        // board defines (HAS_ETHERNET)
#if defined(HAS_ETHERNET)
#include <esp32/esp32_flash.h>   // meshcom_settings (Ethernet mode check)
#endif
// From here: Serial == MSerial

// ── Password ──────────────────────────────────────────────────────────────────
static char s_password[15] = {0};

// ── Globals ───────────────────────────────────────────────────────────────────
MeshSerialClass MSerial;

static int               s_listen_fd      = -1;
static int               s_fd             = -1;
static SemaphoreHandle_t s_mutex          = nullptr;
static bool              s_started        = false;
static volatile bool     s_server_pending = false;
static bool              s_authenticated  = false;
static volatile bool     s_hs_running     = false;
// Handshake-slot takeover (F2-10-SLOT): a silent peer must not hold the single slot.
// Per generation, not a bool: a preempted task wakes later (EOF after shutdown) and must not mark the
// NEW holder as "sending". Each task stores its own generation; rxSeen = (s_hs_rx_gen == s_hs_gen).
static volatile uint32_t s_hs_rx_gen      = 0;       // generation of the holder that last sent a byte / left the receive phase
static volatile int      s_hs_fd          = -1;      // socket of the slot holder
static volatile uint32_t s_hs_startMs     = 0;       // when the slot was taken
static volatile uint32_t s_hs_gen         = 0;       // slot generation; a preempted task must not free the new holder's slot
// FORMAL-NETCON-MARK (#1339): the generation, the rx mark and the slot flag change together under this lock, so a
// task's "am I still the holder?" check and its store are one step (specs/tla/netconsole.tla, MarkGuard). Held for a
// few instructions only, never across a syscall.
static portMUX_TYPE      s_hs_mux         = portMUX_INITIALIZER_UNLOCKED;
static uint32_t          s_acceptErrLogMs = 0;   // rate limit for the accept() error log

// 1-byte lookahead for netConsoleAvailable()
static bool     s_peek_valid = false;
static uint8_t  s_peek_byte  = 0;

// LOG-FORMAT-01: per output, the last byte that went out was not '\n' (mesh_log_out.h).
// A plain flag: several tasks print, a wrong value costs one empty line.
static bool     s_hwMid  = false;
static bool     s_conMid = false;

// ── ISR check ─────────────────────────────────────────────────────────────────
static inline bool isInISR() { return xPortInIsrContext() == pdTRUE; }

// ── Hex encoding helpers ───────────────────────────────────────────────────────
static void bytes_to_hex(const uint8_t* in, size_t len, char* out)
{
    for (size_t i = 0; i < len; i++)
        snprintf(out + i * 2, 3, "%02x", in[i]);
    out[len * 2] = '\0';
}

static bool hex_to_bytes(const char* hex, size_t hexLen, uint8_t* out, size_t outLen)
{
    if (hexLen != outLen * 2) return false;
    for (size_t i = 0; i < outLen; i++) {
        unsigned int b;
        if (sscanf(hex + i * 2, "%02x", &b) != 1) return false;
        out[i] = (uint8_t)b;
    }
    return true;
}

// ── Constant-time compare (prevent timing attack) ─────────────────────────────
static bool ct_equal(const uint8_t* a, const uint8_t* b, size_t n)
{
    uint8_t diff = 0;
    for (size_t i = 0; i < n; i++) diff |= a[i] ^ b[i];
    return diff == 0;
}

// ── Raw write (non-blocking, best-effort) ─────────────────────────────────────
// Socket is O_NONBLOCK after authentication. On EAGAIN the TCP send buffer is
// full — do NOT spin here (main-loop context). Drop remaining bytes (best-effort).
static size_t raw_write_all(const uint8_t* buf, size_t size)
{
    if (s_fd < 0) return 0;
    size_t off = 0;
    while (off < size) {
        int r = ::send(s_fd, buf + off, size - off, MSG_DONTWAIT);
        if (r > 0) { off += r; }
        else        { break; }
    }
    mlogNoteSent(s_conMid, buf, off);
    return off;
}

// ── Disconnect cleanup (must be called under mutex) ───────────────────────────
static void teardownClient()
{
    s_authenticated = false;
    s_peek_valid    = false;
    if (s_fd >= 0) { ::close(s_fd); s_fd = -1; }
    s_hwSerial.printf("[CON ]...Client disconnected. free heap=%u\n",
                      (unsigned)esp_get_free_heap_size());

    xSemaphoreGive(s_mutex);
}

// Tear down only if fd is still the session socket: a takeover in authTask
// may have swapped s_fd since the caller read it (P-0168).
static void teardownIfCurrent(int fd, TickType_t wait)
{
    if (s_mutex && xSemaphoreTake(s_mutex, wait) == pdTRUE)
    {
        if (s_fd == fd) teardownClient();
        else            xSemaphoreGive(s_mutex);
    }
}

// ── Auth task — HMAC-SHA256 challenge-response ────────────────────────────────
struct AuthArgs { int fd; uint32_t gen; };

static void authTask(void* arg)
{
    AuthArgs* a = static_cast<AuthArgs*>(arg);
    int fd      = a->fd;
    const uint32_t myGen = a->gen;
    delete a;
    // A preempted task must not free the slot of the connection that took it over.
    auto freeSlot = [myGen]() {
        portENTER_CRITICAL(&s_hs_mux);
        if (netConsoleSlotMayFree(s_hs_gen, myGen))
            s_hs_running = false;
        portEXIT_CRITICAL(&s_hs_mux);
    };
    // Only the current holder marks (FORMAL-NETCON-MARK): a preempted task that wakes late must not make the new
    // holder look silent. Check and store under the lock that changes the generation.
    auto markRx = [myGen]() {
        portENTER_CRITICAL(&s_hs_mux);
        s_hs_rx_gen = netConsoleSlotMark(s_hs_rx_gen, s_hs_gen, myGen);
        portEXIT_CRITICAL(&s_hs_mux);
    };
    if (fd < 0) { freeSlot(); vTaskDelete(nullptr); return; }

    // Blocking mode for the auth exchange
    { int fl = fcntl(fd, F_GETFL, 0); fcntl(fd, F_SETFL, fl & ~O_NONBLOCK); }

    bool authOk = false;

    if (s_password[0] == '\0')
    {
        markRx();  // nothing to wait for: not preemptable
        authOk = true;  // no password configured — grant immediately
    }
    else
    {
        // 1. Generate 16-byte nonce via hardware TRNG
        uint8_t nonce[16] = {0};
        if (!mcRandomFill(nonce, sizeof(nonce)))
        {
            ::close(fd);
            s_hwSerial.println("[CON ]...TRNG failed, connection refused.");
            freeSlot();
            vTaskDelete(nullptr);
            return;
        }

        // 2. Send challenge: "NONCE: <32 hex chars>\r\n"
        char chalBuf[48];
        strcpy(chalBuf, "NONCE: ");
        bytes_to_hex(nonce, sizeof(nonce), chalBuf + 7);
        strcat(chalBuf, "\r\n");
        ::send(fd, chalBuf, strlen(chalBuf), 0);

        // 3. Receive response line. Total deadline 10 s: a per-recv timeout alone
        //    would let a slow peer (1 byte / 29 s) hold the single handshake slot.
        const uint32_t hsStart = millis();
        const uint32_t hsBudgetMs = 10000;

        char respBuf[72] = {0};
        uint8_t idx = 0;
        bool readOk = false;
        while (idx < sizeof(respBuf) - 1)
        {
            uint32_t elapsed = millis() - hsStart;
            if (elapsed >= hsBudgetMs) break;   // deadline hit: readOk stays false -> FAIL path
            uint32_t left = hsBudgetMs - elapsed;
            struct timeval tv = { (time_t)(left / 1000), (suseconds_t)((left % 1000) * 1000) };
            setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));

            char c;
            int r = ::recv(fd, &c, 1, 0);
            if (r <= 0) break;
            markRx();           // peer is sending: the slot is no longer preemptable
            if (c == '\r') { readOk = true; break; } //continue;
            if (c == '\n') { readOk = true; break; }
            respBuf[idx++] = c;
        }

        markRx();           // receive phase over (verify/deadline): never preempt from here
        if (readOk)
        {
            Serial.printf("[CON ]...s_password:<***> lng:%i resoBuf:<***>\n", strlen(s_password));

            // 4. Compute expected HMAC-SHA256(password, nonce)
            uint8_t expected[32];
            const mbedtls_md_info_t* md = mbedtls_md_info_from_type(MBEDTLS_MD_SHA256);
            if (md && mbedtls_md_hmac(md,
                                    (const uint8_t*)s_password, strlen(s_password),
                                    nonce, sizeof(nonce), expected) == 0)
            {
                // 5. Hex-decode response, constant-time compare
                uint8_t received[32];
                if (strlen(respBuf) == 64 &&
                    hex_to_bytes(respBuf, 64, received, 32) &&
                    ct_equal(expected, received, 32))
                {
                    authOk = true;
                }
            }
        }
    }

    if (!authOk)
    {
        ::send(fd, "FAIL\r\n", 6, 0);
        ::close(fd);
        s_hwSerial.println("[CON ]...Authentication failed.");
        freeSlot();
        vTaskDelete(nullptr);
        return;
    }

    const char* banner = "OK\r\nMeshCom Console\r\nType --help for commands\r\n";
    ::send(fd, banner, strlen(banner), 0);

    // Switch to non-blocking for main-loop polling
    { int fl = fcntl(fd, F_GETFL, 0); fcntl(fd, F_SETFL, fl | O_NONBLOCK); }

    bool installed = false;
    if (s_mutex && xSemaphoreTake(s_mutex, portMAX_DELAY) == pdTRUE)
    {
        // --netconsole off during the auth exchange: do not install a session
        // on a stopped console, it would block accept() after the next on (P-0168).
        if (s_started)
        {
            // A new authenticated client takes over the old session (P-0168).
            if (s_fd >= 0) ::close(s_fd);
            s_fd            = fd;
            s_peek_valid    = false;
            s_conMid        = false;   // the banner ended its line
            s_authenticated = true;
            installed       = true;
        }
        xSemaphoreGive(s_mutex);
    }
    if (!installed)
    {
        ::close(fd);
        s_hwSerial.println("[CON ]...Console stopped, session dropped.");
        freeSlot();
        vTaskDelete(nullptr);
        return;
    }
    s_hwSerial.printf("[CON ]...Client authenticated on port %d. free heap=%u\n",
                      NET_CONSOLE_PORT, (unsigned)esp_get_free_heap_size());
    freeSlot();
    vTaskDelete(nullptr);
}



// ── MeshSerialClass ───────────────────────────────────────────────────────────
void MeshSerialClass::begin(unsigned long baud)
{
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
    // CDC-02 (2026-09-06, DK5EN-14): HWCDC::begin() (arduino-esp32 2.0.14,
    // HWCDC.cpp:171-197) creates the 256 B TX ring buffer and enables the
    // SERIAL_IN_EMPTY ISR; setTxBufferSize() (HWCDC.cpp:228-241) frees that
    // buffer and briefly leaves tx_ring_buf NULL while allocating the new
    // one. The ISR (HWCDC.cpp:92) dereferences tx_ring_buf with no NULL
    // check, so calling setTxBufferSize() after begin() races a host
    // port-open against the ISR and hits "assert failed:
    // xRingbufferReceiveUpToFromISR ringbuf.c:1269". Sizing the buffer
    // before the first begin() is race-free, since no ISR exists yet. The
    // once-flag guards against T5-ePaper/T-Deck Pro, where begin() runs
    // twice per boot (esp32_main.cpp and again via idf_setup()/
    // initTDeck_pro()) -- the second call must not resize a live buffer.
    static bool s_txBufSized = false;
    if (!s_txBufSized)
    {
        s_hwSerial.setTxBufferSize(4096);
        s_txBufSized = true;
    }
#endif
#if !ARDUINO_USB_CDC_ON_BOOT
    // R2-F: UART console, TX ring before the real begin() (once-flag inside)
    console_txbuf_apply(s_hwSerial);
#endif
    s_hwSerial.begin(baud);
#if ARDUINO_USB_CDC_ON_BOOT && ARDUINO_USB_MODE
    // CDC-01 (2026-09-05, DK5EN-14): on the S3 boards s_hwSerial is the
    // native USB-JTAG/CDC (HWCDC). arduino-esp32 2.0.14 raises its TX
    // timeout from 0 to 100 ms on the first successful host read and never
    // lowers it again, so once the cable is pulled or the terminal closed,
    // every print that does not fit the 256 B ring buffer blocks the main
    // loop for 100 ms -- [BALL] per cursor step, GPS lines every 3 s, [LOG]
    // lines -- and the trackball cursor and the touch input freeze in that
    // rhythm. Asking for 0 explicitly is honoured by the core
    // (tx_timeout_change_request) and means "drop when full, never block".
    // The larger TX ring keeps bench logs intact under a connected host:
    // bursts (--redrawlog) that used to wait 100 ms for room now need the
    // room to exist. Bench proof: tdeck_harness.py --scenario cdc_backpressure.
    // (buffer sized above, before begin() -- see CDC-02.)
    s_hwSerial.setTxTimeoutMs(0);
#endif
}
int  MeshSerialClass::available()               { return s_hwSerial.available(); }
int  MeshSerialClass::read()                    { return s_hwSerial.read(); }
int  MeshSerialClass::peek()                    { return s_hwSerial.peek(); }
void MeshSerialClass::flush()                   { s_hwSerial.flush(); }
MeshSerialClass::operator bool()               { return (bool)s_hwSerial; }

// One output of the two: a log line ends a cut line first, anything else goes as it is.
static void hwWrite(const uint8_t* buf, size_t size, bool line)
{
    const auto out = [](const uint8_t* p, size_t n) { return (size_t)s_hwSerial.write(p, n); };
    if (line) mlogWriteLine(s_hwMid, out, buf, size);
    else      mlogNoteSent(s_hwMid, buf, out(buf, size));
}

static void meshWrite(const uint8_t* buf, size_t size, bool line)
{
#if INSTR_ONRX
    uint32_t _t0 = micros();
#endif
    hwWrite(buf, size, line);
#if INSTR_ONRX
    uint32_t _t1 = micros();
#endif
    if (!isInISR() && s_authenticated)
    {
        if (s_mutex && xSemaphoreTake(s_mutex, 0) == pdTRUE)
        {
            if (line) mlogWriteLine(s_conMid, raw_write_all, buf, size);
            else      raw_write_all(buf, size);
            xSemaphoreGive(s_mutex);
        }
    }
#if INSTR_ONRX
    {
        uint32_t _t2 = micros();
        if (!isInISR())     // the += in instrument_onrx_print is non-atomic
            instrument_onrx_print(_t2 - _t0, _t1 - _t0, _t2 - _t1, (uint32_t)size);
    }
#endif
}

size_t MeshSerialClass::write(uint8_t c)
{
    meshWrite(&c, 1, false);
    return 1;
}

size_t MeshSerialClass::write(const uint8_t* buf, size_t size)
{
    meshWrite(buf, size, false);
    return size;
}

void netConsoleWriteLine(const uint8_t* buf, size_t size)
{
    meshWrite(buf, size, true);
}

// ── Public API ────────────────────────────────────────────────────────────────
void netConsoleSetPassword(const char* pw)
{
    snprintf(s_password, sizeof(s_password), "%s", pw ? pw : "");
    // --passwd stores the value left-padded to 14 chars with spaces ("%-14.14s").
    // Strip trailing spaces so the user can type the password without them.
    char* end = s_password + strlen(s_password) - 1;
    while (end >= s_password && *end == ' ') *end-- = '\0';
}


void startNetConsole()
{
    if (s_started) return;
    s_started        = true;
    if (!s_mutex) s_mutex = xSemaphoreCreateMutex();   // once: authTask may still hold it after a stop
    s_server_pending = true;   // open socket on next loopNetConsole() call
    s_hwSerial.println("[CON ]...HMAC console init.");
}

void stopNetConsole()
{
    if (!s_started) return;
    s_started        = false;
    s_server_pending = false;   // open socket on next loopNetConsole() call

    // stop
    if(s_listen_fd >= 0)
    {
        ::close(s_listen_fd);
    }
    s_listen_fd = -1;

    if (s_mutex && xSemaphoreTake(s_mutex, portMAX_DELAY) == pdTRUE)
    {
        teardownClient();
    }

    s_hwSerial.println("[CON ]...HMAC console stopped.");
}

void loopNetConsole()
{
    // Die Netconsole ist eine TCP/IP-Konsole und benoetigt zwingend eine aktive WiFi-/IP-
    // Verbindung. Ohne verbundenes WiFi ist der lwIP-TCP/IP-Stack nicht bereit -> der folgende
    // ::socket()-Aufruf loest dann einen Assert aus (tcpip_send_msg_wait_sem -> __assert_func)
    // und damit einen Panic/Reboot. Daher hier frueh aussteigen, solange kein WiFi verbunden
    // ist. s_server_pending bleibt erhalten, sodass der Listening-Socket geoeffnet wird, sobald
    // die WiFi-Verbindung steht. (Ohne IP kann die Netconsole ohnehin nicht arbeiten.)
    // Im reinen AP-Modus ist WiFi.status() nie WL_CONNECTED; der softAP hat
    // trotzdem einen laufenden IP-Stack (P-0111).
    wifi_mode_t mode = WiFi.getMode();
    bool apActive    = (mode == WIFI_MODE_AP) || (mode == WIFI_MODE_APSTA);
    bool ethReady    = false;

    #if defined(HAS_ETHERNET)
    // Ethernet mode: WiFi never connects, the IP comes from the Ethernet interface.
    ethReady = (meshcom_settings.node_netmode == 1 && meshcom_settings.node_hasIPaddress);
    #endif

    bool networkReady = netConsoleNetworkReady(WiFi.status() == WL_CONNECTED, apActive, ethReady);

    if (!networkReady)
        return;

    // Open listening socket on first call (triggered by startNetConsole)
    if (s_server_pending)
    {
        s_server_pending = false;

        s_listen_fd = ::socket(AF_INET, SOCK_STREAM, 0);
        if (s_listen_fd < 0)
        {
            s_hwSerial.println("[CON ]...socket() failed.");
            return;
        }
        int opt = 1;
        setsockopt(s_listen_fd, SOL_SOCKET, SO_REUSEADDR, &opt, sizeof(opt));

        struct sockaddr_in addr;
        memset(&addr, 0, sizeof(addr));
        addr.sin_family      = AF_INET;
        addr.sin_port        = htons(NET_CONSOLE_PORT);
        addr.sin_addr.s_addr = INADDR_ANY;

        if (::bind(s_listen_fd, (struct sockaddr*)&addr, sizeof(addr)) < 0 ||
            ::listen(s_listen_fd, 1) < 0)
        {
            s_hwSerial.println("[CON ]...bind/listen failed.");
            ::close(s_listen_fd); s_listen_fd = -1;
            return;
        }
        int fl = fcntl(s_listen_fd, F_GETFL, 0);
        fcntl(s_listen_fd, F_SETFL, fl | O_NONBLOCK);
        s_hwSerial.printf("[CON ]...Console started on port %d\n", NET_CONSOLE_PORT);
    }

    if (s_listen_fd < 0) return;

    // Detect disconnect of active session
    if (s_authenticated)
    {
        char dummy;
        int fd = s_fd;
        int r = ::recv(fd, &dummy, 1, MSG_PEEK | MSG_DONTWAIT);
        if (r == 0 || (r < 0 && errno != EAGAIN && errno != EWOULDBLOCK))
        {
            teardownIfCurrent(fd, portMAX_DELAY);
        }
        // No return here: keep accepting while a session is up. A client that
        // vanished without FIN (sleep, roaming) left a dead session behind, and
        // every new connection then sat in the backlog without a NONCE (P-0168).
        // A successful login replaces the old session in authTask.
    }

    // Non-blocking accept
    struct sockaddr_in client_addr;
    socklen_t client_len = sizeof(client_addr);
    int client_fd = ::accept(s_listen_fd, (struct sockaddr*)&client_addr, &client_len);
    if (client_fd < 0)
    {
        if (errno != EAGAIN && errno != EWOULDBLOCK)
        {
            uint32_t now = millis();
            if ((int32_t)(now - s_acceptErrLogMs) >= 30000 || s_acceptErrLogMs == 0)
            {
                s_acceptErrLogMs = now ? now : 1;
                s_hwSerial.printf("[CON ]...accept() error: errno=%d\n", errno);
            }
        }
        return;
    }

    s_hwSerial.printf("[CON ]...accept() fd=%d free=%u\n", client_fd, (unsigned)esp_get_free_heap_size());

    if (s_hs_running)
    {
        // F2-10-SLOT: take the slot over from a holder that has sent nothing for NET_CONSOLE_HS_SILENT_MS.
        // shutdown() (not close()) wakes the old task's recv() with EOF; the task closes its own fd on the
        // FAIL path, so the fd number cannot be reused under it. A holder that is sending is never preempted.
        portENTER_CRITICAL(&s_hs_mux);
        const uint32_t gen0 = s_hs_gen;
        const int      fd0  = s_hs_fd;
        const bool     preempt = netConsoleSlotMayPreempt(s_hs_running, netConsoleSlotRxSeen(s_hs_rx_gen, gen0), millis(), s_hs_startMs);
        portEXIT_CRITICAL(&s_hs_mux);
        if (preempt)
        {
            s_hwSerial.println("[CON ]...Silent handshake peer dropped, slot taken over");
            // Check-then-act: the holder may have got EOF and freed the slot (closing fd0) since the check
            // above. Re-check the generation right before shutdown() so we do not hit a reused fd number.
            // Residual window (a few instructions between this re-check and the syscall, same core, task
            // switch only at a tick): a close+reuse inside it would shut down a foreign socket; the
            // consequence is one dropped connection, never a wrong grant. Only the task closes its own fd.
            if (s_hs_running && s_hs_gen == gen0 && fd0 >= 0)
                ::shutdown(fd0, SHUT_RDWR);
        }
        else
        {
            s_hwSerial.println("[CON ]...Rejected: auth already in progress");
            ::close(client_fd);
            return;
        }
    }

    // Detect a peer that vanished without FIN within ~90 s (P-0168).
    int ka = 1, idle = 60, intvl = 10, cnt = 3;
    setsockopt(client_fd, SOL_SOCKET,  SO_KEEPALIVE,  &ka,    sizeof(ka));
    setsockopt(client_fd, IPPROTO_TCP, TCP_KEEPIDLE,  &idle,  sizeof(idle));
    setsockopt(client_fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof(intvl));
    setsockopt(client_fd, IPPROTO_TCP, TCP_KEEPCNT,   &cnt,   sizeof(cnt));

    const uint32_t nowMs = millis();
    portENTER_CRITICAL(&s_hs_mux);
    s_hs_gen++;   // new generation: the previous holder's rx mark no longer counts (s_hs_rx_gen != s_hs_gen)
    const uint32_t newGen = s_hs_gen;
    s_hs_fd      = client_fd;
    s_hs_startMs = nowMs;
    s_hs_running = true;
    portEXIT_CRITICAL(&s_hs_mux);
    AuthArgs* args = new AuthArgs{ client_fd, newGen };
    BaseType_t rc = xTaskCreatePinnedToCore(authTask, "con_auth", 3072, args, 1, nullptr, 1);
    if (rc != pdPASS)
    {
        s_hwSerial.printf("[CON ]...xTaskCreate failed: %d\n", rc);
        delete args; ::close(client_fd);
        portENTER_CRITICAL(&s_hs_mux);
        s_hs_running = false;
        s_hs_gen++;
        portEXIT_CRITICAL(&s_hs_mux);
    }
}

bool isNetConsoleConnected()
{
    return s_authenticated;
}

int netConsoleRead()
{
    if (!isNetConsoleConnected()) return -1;

    if (s_peek_valid)
    {
        s_peek_valid = false;
        return (int)s_peek_byte;
    }

    // Under the mutex: a takeover in authTask may close s_fd at any time, and
    // lwIP could hand the number to another socket (P-0168). Busy: retry later.
    uint8_t c;
    if (!s_mutex || xSemaphoreTake(s_mutex, 0) != pdTRUE) return -1;
    int fd = s_fd;
    int r = ::recv(fd, &c, 1, MSG_DONTWAIT);
    int e = errno;
    xSemaphoreGive(s_mutex);
    if (r == 1) return (int)c;

    if (r == 0 || (r < 0 && e != EAGAIN && e != EWOULDBLOCK))
    {
        teardownIfCurrent(fd, 0);
    }
    return -1;
}

bool netConsoleAvailable()
{
    if (!isNetConsoleConnected()) return false;
    if (s_peek_valid) return true;

    // Under the mutex, see netConsoleRead(); the peek byte is set under it so
    // a takeover's s_peek_valid reset cannot be overwritten with an old byte.
    uint8_t c;
    if (!s_mutex || xSemaphoreTake(s_mutex, 0) != pdTRUE) return false;
    int fd = s_fd;
    int r = ::recv(fd, &c, 1, MSG_DONTWAIT);
    int e = errno;
    bool got = (r == 1);
    if (got) { s_peek_valid = true; s_peek_byte = c; }
    xSemaphoreGive(s_mutex);
    if (got) return true;

    if (r == 0 || (r < 0 && e != EAGAIN && e != EWOULDBLOCK))
    {
        teardownIfCurrent(fd, 0);
    }
    return false;
}

#endif // defined(ESP32) && !defined(DISABLE_NET_CONSOLE)
