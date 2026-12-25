/**
 * @file ble.cpp
 * @author Bernd Giesecke (bernd.giesecke@rakwireless.com)
 * @brief BLE initialization & device configuration
 * @version 0.1
 * @date 2021-01-10
 *
 * @copyright Copyright (c) 2021
 *
 */
#ifdef NRF52_SERIES

#include "debug_gate.h"  // DBG_GEN/DBG_BLE/DBG_WX: debug lines compiled out on normal nRF52
#include "WisBlock-API.h"
#include "ble_adv_ident.h"
#include "ble_policy.h"
#include "ble_settings_v1.h"
#include "ble_settings_stage.h"
#include <loop_functions.h>
#include <loop_functions_extern.h>
#include <phone_commands.h>
#include "ble_phone_drain.h"   // BLE-N1/N2: BlePhoneSend, g_blePhoneStats
#include "ble_session.h"       // BLC-02: BleStats, bleStatsOn*, bleReasonText
#include <debugconf.h>
#include <configuration.h>
#include <command_functions.h>
#include <maxhop.h>        // maxHopTextSanitize()
#include <settings_sanitize.h>   // sanitize_ping_target()
#include <instrument.h>     // INSTRUMENT_ENABLED
#include <mesh_log.h>

#if !defined(BOARD_FAKETEC_V4)
#include <nrf_soc.h>

// Supply the processor from its DC-DC converter instead of the linear regulator: less current for the same work.
// Needs the coil at the DCC pin. RAK4631, T114 and T-Echo have it (MeshCore runs all three this way); boards built
// around other nRF52840 modules may not. Goes through the SoftDevice, so it must run after Bluefruit.begin().
static void enableDcdc()
{
	const uint32_t rc = sd_power_dcdc_mode_set(NRF_POWER_DCDC_ENABLE);
	if(rc == NRF_SUCCESS)
		mlog('I', "sys.boot what=dcdc");
	else
		mlog('E', "sys.fail what=dcdc code=%lu", (unsigned long)rc);
}
#else
static void enableDcdc() {}
#endif

extern int isPhoneReady;
extern bool bAckInfo;
extern bool ble_busy_flag;
extern uint16_t swap2bytes(uint16_t value);
extern void commandAction(char *msg_text, int len, bool ble);
extern bool hasMsgFromPhone;
extern char textbuff_phone [MAX_MSG_LEN_PHONE];
extern uint8_t txt_msg_len_phone;
// `extern bool bInitDisplay;` stand hier und band an NICHTS: den Namen gibt
// es nirgendwo sonst im Baum, weder als Definition noch als zweite
// Verwendung. Uebersetzt und linkt nur, weil ihn niemand liest -- ein
// Symbol, das aussieht, als gaebe es irgendwo einen Display-Init-Zustand.
// Gefunden 2026-09-16, als carve_extern_lint.py auf diese Datei erweitert
// wurde.
extern uint8_t dmac[6];
extern bool config_to_phone_prepare;
extern bool conffin_sent;

// FreeRTOS queue holding raw BLE payloads handed from the BLE stack's
// RX callback (adafruit_ble_task context) to the Main Loop task, which
// drains it in nrf52loop() (src/nrf52/nrf52_main.cpp). readPhoneCommand()/
// commandAction()/save_settings() must not run inline in the BLE callback
// concurrently with the Main Loop; this mirrors the ESP32 bleQueue design
// (CONC-14). Non-static: nrf52_main.cpp references it via extern.
// BleQueueItem, session generation and drop counters: src/ble_session.h
BleQueueCounters g_bleQ;

QueueHandle_t bleQueue = NULL;

// Create device name
char helper_string[256] = {0};

/** OTA DFU service */
BLEDfu ble_dfu;
/** BLE UART service */
BLEUart g_ble_uart;
/** Device information service */
BLEDis ble_dis;

// Connect callback
void connect_callback(uint16_t conn_handle);
// Disconnect callback
void disconnect_callback(uint16_t conn_handle, uint8_t reason);
// Uart RX callback
void bleuart_rx_callback(uint16_t conn_handle);
void bleuart_rx_overflow_callback(uint16_t conn_handle, uint16_t leftover);

/** Flag if BLE UART is connected */
bool g_ble_uart_is_connected = false;

/** BLC-02: connect/disconnect/advertising counters (src/ble_session.h) */
BleStats g_bleStats;

// BLC-02: disconnect_callback() runs in the Bluefruit callback task, where
// Serial.printf (malloc above 64 B) and logging are unsafe. It only records
// the HCI reason here; nrf52BleTick() prints it from the Main Loop task. Two
// disconnects before one tick: the later reason wins, the counters count both.
static volatile uint8_t s_discReason = 0;
static volatile uint32_t s_connMs = 0;	// connect time of the current central
static volatile bool s_discPending = false;

static BleRun s_bleRun;   // src/ble_policy.h: restart window and forced off

static bool bleAdvWanted(void)
{
	return bleWanted(s_bleRun, meshcom_settings.node_bleon, false, millis());
}

uint32_t bleBootLeftMs()
{
	return bleWindowLeftMs(s_bleRun, millis());
}

bool bleRadioRunning()
{
	return Bluefruit.Advertising.isRunning() || Bluefruit.connected() > 0;
}

// Brings advertising and the link in line with the setting. Loop task only.
static void nrf52BleApply(void)
{
	const bool adv = bleAdvWanted();
	Bluefruit.Advertising.restartOnDisconnect(adv);
	if(Bluefruit.connected() > 0)
	{
		if(!bleWanted(s_bleRun, meshcom_settings.node_bleon, true, millis()))
			Bluefruit.disconnect(Bluefruit.connHandle());
	}
	else if(!adv && Bluefruit.Advertising.isRunning())
	{
		Bluefruit.Advertising.stop();
		mlog('I', "ble.state to=off why=user");
	}
	else if(adv && !g_ble_uart_is_connected && !Bluefruit.Advertising.isRunning())
	{
		Bluefruit.Advertising.start(0);
		bleStatsOnAdvRestart(g_bleStats);
		if(DBG_BLE)
			mlog('D', "ble.adv");
	}
}

void nrf52BleSetEnabled(bool on)
{
	if(bleSwitch(s_bleRun, on, millis()))
		nrf52BleApply();
	else
		mlog('I', "ble.state enabled=0 why=boot");
}

/**
 * @brief Initialize BLE and start advertising
 *
 */
void init_ble(void)
{
	// Create the BLE RX queue before starting BLE so the RX callback can
	// enqueue into it as soon as connections are possible (CONC-14).
	bleQueue = xQueueCreate(5, sizeof(BleQueueItem));
	if(bleQueue == NULL)
		mlog('E', "ble.fail what=queue why=no_memory");

	// Config the peripheral connection with maximum bandwidth
	// more SRAM required by SoftDevice
	// Note: All config***() function must be called before begin()
	Bluefruit.configPrphBandwidth(BANDWIDTH_MAX);
#ifdef ISP4520
	Bluefruit.configPrphConn(250, BLE_GAP_EVENT_LENGTH_MIN, 16, 16);
#else
	Bluefruit.configPrphConn(250, BLE_GAP_EVENT_LENGTH_MIN, 16, 16);
#endif
	// Start BLE
	Bluefruit.begin(1, 0);
	enableDcdc();
	// BLE Pin 
	Bluefruit.Security.setPIN(PAIRING_PIN);

	// Set max power. Accepted values are: (min) -40, -20, -16, -12, -8, -4, 0, 2, 3, 4, 5, 6, 7, 8 (max)
	// RAK4631 - nRF52840 max 4dBm
	Bluefruit.setTxPower(0);

#if NO_BLE_LED > 0
	Bluefruit.autoConnLed(false);
	digitalWrite(LED_BLUE, !LED_STATE_ON);
#endif

#ifdef _VARIANT_ISP4520_
	/** Device name for ISP4520 */
	snprintf(helper_string, sizeof(helper_string), "%s-%02X%02X%02X%02X%02X%02X", g_ble_dev_name,
			(uint8_t)(meshcom_settings.node_device_eui[2]), (uint8_t)(meshcom_settings.node_device_eui[3]),
			(uint8_t)(meshcom_settings.node_device_eui[4]), (uint8_t)(meshcom_settings.node_device_eui[5]), (uint8_t)(meshcom_settings.node_device_eui[6]), (uint8_t)(meshcom_settings.node_device_eui[7]));
#else
	/** Device name for RAK4631 */
	snprintf(helper_string, sizeof(helper_string), "%s-%02x%02x-%s", g_ble_dev_name, dmac[1], dmac[0], meshcom_settings.node_call);	// Anzeige mit callsign

	mlog('I', "ble.state what=name name=%s", helper_string);

#endif

	Bluefruit.setName(helper_string);

	// Set connection/disconnect callbacks
	Bluefruit.Periph.setConnectCallback(connect_callback);
	Bluefruit.Periph.setDisconnectCallback(disconnect_callback);

	// Configure and Start Device Information Service
#ifdef _VARIANT_ISP4520_
	ble_dis.setManufacturer("Insight_SIP");

	ble_dis.setModel("ISP4520");
#elif defined(BOARD_FAKETEC_V4)
	ble_dis.setManufacturer("FakeTec");

	ble_dis.setModel("FakeTec v4");
#else
	ble_dis.setManufacturer("RAKwireless");

	ble_dis.setModel("RAK4631");
#endif

	snprintf(helper_string, sizeof(helper_string), "%d.%d.%d", g_sw_ver_1, g_sw_ver_2, g_sw_ver_3);
	ble_dis.setSoftwareRev(helper_string);

	ble_dis.setHardwareRev("52840");

	// Start the DFU service first - needed for the OTA update
	ble_dfu.begin();

	ble_dis.begin();

	// Permission / Pairing
	// KBC 28.04.2025 g_ble_uart.setPermission(SECMODE_ENC_WITH_MITM, SECMODE_ENC_WITH_MITM);
	// Start the UART service
	g_ble_uart.begin();
	g_ble_uart.setRxCallback(bleuart_rx_callback);
	g_ble_uart.setRxOverflowCallback(bleuart_rx_overflow_callback);   // F10: count truncated writes

	// Advertising packet
	Bluefruit.Advertising.addFlags(BLE_GAP_ADV_FLAGS_LE_ONLY_GENERAL_DISC_MODE); //
	// BLE-SET-01: the empty 0xF0A0 GATT service is gone, but its UUID stays in the
	// advertising packet so scanners that filter on it still find the node.
	Bluefruit.Advertising.addUuid(BLEUuid(0xF0A0));
	// BLE-IOS-RAK-01: the scan response names the node a second time as manufacturer data, see ble_adv_ident.h.
	{
		char bleName[BLE_ADV_MAX + 1] = {0};
		uint8_t ident[BLE_ADV_MAX - BLE_ADV_AD_HEAD];
		Bluefruit.getName(bleName, sizeof(bleName) - 1);
		const uint8_t identLen = bleAdvIdent(bleName, Bluefruit.Advertising.count(), ident);
		if(identLen > 0)
			Bluefruit.ScanResponse.addManufacturerData(ident, identLen);
		else
			Bluefruit.ScanResponse.addName();   // too long for the advertising packet: full name here, as before
	}
	Bluefruit.Advertising.addName();
	Bluefruit.Advertising.addTxPower();

	/* Start Advertising
	 * - Enable auto advertising if disconnected
	 * - Interval:  fast mode = 20 ms, slow mode = 152.5 ms
	 * - Timeout for fast mode is 30 seconds
	 * - Start(timeout) with timeout = 0 will advertise forever (until connected)
	 *
	 * For recommended advertising interval
	 * https://developer.apple.com/library/content/qa/qa1931/_index.html
	 */
	Bluefruit.Advertising.restartOnDisconnect(true);
	Bluefruit.Advertising.setInterval(32, 244); // in unit of 0.625 ms
	Bluefruit.Advertising.setFastTimeout(15);	// number of seconds in fast mode
	// Bluefruit.Advertising.start(60);			// 0 = Don't stop advertising
	{
		restart_advertising(0);
	}
}

/**
 * @brief Restart advertising for a certain time
 *
 * @param timeout timeout in seconds
 */
void restart_advertising(uint16_t timeout)
{
	Bluefruit.Advertising.start(timeout);
}

/**
 * @brief Stop advertising for a certain time
 *
 * @param timeout timeout in seconds
 */
void stop_advertising()
{
	Bluefruit.Advertising.stop();

	// disconnect
	g_ble_uart_is_connected = false;
	if(!phoneLinkOwnedBy(&g_phoneLink, PL_NET))   // AppLink keeps the phone session
	{
		isPhoneReady = 0;
		bAckInfo = false;
	}
	Bluefruit.setTxPower(0);
	DEBUG_MSG("BLE", "Disconnected");
}

/**
 * @brief  Callback when client connects
 * @param  conn_handle: Connection handle id
 */
void connect_callback(uint16_t conn_handle)
{
	// BLE-N2: the MTU right after connect is the default (23) -- the phone
	// negotiates it later. nrf52_ble_mtu() reads the live value on every send
	// and the drain keeps g_blePhoneStats.last_mtu current; this is the start
	// value of the connection.
	{
		BLEConnection *conn = Bluefruit.Connection(conn_handle);
		g_blePhoneStats.last_mtu = conn ? conn->getMtu() : 0;
	}
	bleStatsOnConnect(g_bleStats);
	bleQueueNewSession(g_bleQ);   // BLE-STALE-01: frames of the previous connection become stale
	Bluefruit.setTxPower(4);
	DEBUG_MSG("BLE", "Connected");

	// BLE link established — app auth not yet done.
	// isPhoneReady and config_to_phone_prepare are set only after
	// successful app-layer PIN authentication via the hello message.
	if(!phoneLinkOwnedBy(&g_phoneLink, PL_NET))   // AppLink keeps the phone session
	{
		isPhoneReady = 0;
		bAckInfo = false;
		config_to_phone_prepare = false;
		conffin_sent = false;
	}
	ble_disconnect_requested = false;	// BLC-01: a wrong-PIN request of the previous central
	s_connMs = millis();	// before the flag below: nrf52BleTick() measures the hello timeout from it
	g_ble_uart_is_connected = true;

}

/**
 * @brief  Callback invoked when a connection is dropped
 * @param  conn_handle: connection handle id
 * @param  reason: disconnect reason
 */
void disconnect_callback(uint16_t conn_handle, uint8_t reason)
{
	(void)conn_handle;
	bleStatsOnDisconnect(g_bleStats, (int)reason);
	bleQueueNewSession(g_bleQ);
	s_discReason = reason;
	s_discPending = true;	// printed by nrf52BleTick() in the Main Loop task
	g_ble_uart_is_connected = false;
	if(!phoneLinkOwnedBy(&g_phoneLink, PL_NET))   // AppLink keeps the phone session
	{
		isPhoneReady = 0;
		bAckInfo = false;
		config_to_phone_prepare = false;
		conffin_sent = false;
	}
	ble_disconnect_requested = false;
	Bluefruit.setTxPower(0);
	DEBUG_MSG("BLE", "Disconnected");
}

/**
 * @brief BLC-02: Main Loop housekeeping for the BLE link, called every pass
 * from nrf52loop() (src/nrf52/nrf52_main.cpp).
 *
 * 1. Prints the disconnect reason that disconnect_callback() recorded.
 * 2. Every 5 s: stop advertising once Bluetooth is off and the window after the
 *    restart is over. While it is wanted and the stack is not advertising
 *    (restartOnDisconnect() missed it, or a failed connect left it stopped),
 *    start it again and count it.
 * 3. With --bledebug on, a ble.stat line every 15 min.
 * Log lines go through mlog(): no Print::printf malloc next to the BLE stack.
 */
void nrf52BleTick(void)
{
	static uint32_t lastAdvCheck = 0;
	static uint32_t lastStat = 0;
	static bool started = false;
	const uint32_t now = millis();

	if(!started)
	{
		started = true;
		lastAdvCheck = now;
		lastStat = now;
	}

	// linked but not logged in; nrf52BleServiceDisconnect() acts on it, the restarted clock repeats the request
	// The flag first: connect_callback() stores the time before it, so a new link is never paired with an old time.
	if(g_ble_uart_is_connected && bleHelloOverdue(true, isPhoneReady == 1 && phoneLinkOwnedBy(&g_phoneLink, PL_BLE), millis(), s_connMs))
	{
		s_connMs = now;
		ble_disconnect_requested = true;
		mlog('W', "app.auth_fail why=timeout");
	}

	if(s_discPending)
	{
		const uint8_t reason = s_discReason;
		s_discPending = false;
		// A new central may have connected and finished its hello since this drop (the loop drains bleQueue
		// before this tick): its link is up now and its session stays (phone_link.h).
		if(phoneLinkBleDownEndsSession(&g_phoneLink, g_ble_uart_is_connected))
			phoneSessionEnded(PL_BLE);   // loop task: release the owner
		if(DBG_BLE)
		{
			mlog('I', "ble.state to=disconnected hci=%02x text=\"%s\"", (unsigned)reason, bleReasonText((int)reason));
		}
	}

	if((uint32_t)(now - lastAdvCheck) >= 5000UL)
	{
		lastAdvCheck = now;
		nrf52BleApply();
	}

	if(DBG_BLE && (uint32_t)(now - lastStat) >= 900000UL)
	{
		lastStat = now;
		char buf[128];
		bleStatsFormat(g_bleStats, buf, sizeof(buf));
		mlog('D', "ble.stat what=header text=\"%s\"", buf);
		bleQueueFormat(g_bleQ, buf, sizeof(buf));
		mlog('D', "ble.stat what=header text=\"%s\"", buf);
	}
}

/**
 * @brief BLE TX sink for the phone drain (src/ble_phone_drain.h): one notify.
 *
 * BLE-N1: what BLEUart::write() returns (Bluefruit52Lib BLEUart.cpp, with
 * bufferTXD() off -- this firmware never enables it -- write() is
 * `_txd.notify(conn, content, len) ? len : 0`):
 *   - 0 when notifications are not enabled (CCCD off)  -> checked first: DOWN
 *   - len when BLECharacteristic::notify() got every chunk to the SoftDevice
 *   - 0 when notify() failed: no free HVN packet (conn->getHvnPacket(), the
 *     SoftDevice TX queue is full) or sd_ble_gatts_hvx() refused -> BUSY
 * So 0 with notifications on means "queue full, try again" and the drain keeps
 * the frame.
 *
 * Known limit: notify() splits a payload longer than MTU-3 into several
 * notifies. If the FIRST chunk was queued and a later one is refused, the
 * frame is reported BUSY although part of it went out, and the retry sends
 * the head chunk again. Only frames longer than MTU-3 (the ones counted as
 * "truncated") can hit this.
 */
BlePhoneSend nrf52_write_ble(const uint8_t *buf, uint16_t len)
{
	if(!g_ble_uart_is_connected || !g_ble_uart.notifyEnabled())
		return BLE_SEND_DOWN;

	return (g_ble_uart.write(buf, (size_t)len) == (size_t)len) ? BLE_SEND_SENT : BLE_SEND_BUSY;
}

/**
 * @brief BLE-N2: the live ATT MTU of the current connection, 0 if none.
 */
uint16_t nrf52_ble_mtu()
{
	if(!g_ble_uart_is_connected)
		return 0;

	BLEConnection *conn = Bluefruit.Connection(Bluefruit.connHandle());
	return conn ? conn->getMtu() : 0;
}

// F10: the FIFO (256 B) cut a write; counter only, no Serial in this context (the loop logs it).
void bleuart_rx_overflow_callback(uint16_t conn_handle, uint16_t leftover)
{
	(void)conn_handle;
	(void)leftover;
	bleQueueOnOverflow(g_bleQ);
}

/**
 * Callback if data has been sent from the connected client
 * @param conn_handle
 * 		The connection handle
 */
void bleuart_rx_callback(uint16_t conn_handle)
{
	(void)conn_handle;

	g_task_event_type |= BLE_DATA;
	xSemaphoreGiveFromISR(g_task_sem, pdFALSE);

	// Forward data from Mobile to our peripheral: enqueue for processing
	// in the Main Loop task instead of calling readPhoneCommand() here,
	// inline in the BLE stack's callback context (CONC-14).
	BleQueueItem item = {};
	item.length = g_ble_uart.read(item.data, MAX_MSG_LEN_PHONE);
	if(item.length > 0)  // FIFO already drained by an earlier callback: nothing to hand over
	{
		bleItemStamp(item, g_bleQ);
		// non-blocking; the FIFO bytes are consumed, so a full queue loses the frame: count it,
		// the loop logs it (BLE-QDROP-01; no Serial in this callback)
		bleQueueOnSend(g_bleQ, bleQueue != NULL && xQueueSend(bleQueue, &item, 0) == pdTRUE);
	}

	// Disconnect if app-layer auth failed
	if(ble_disconnect_requested)
	{
		ble_disconnect_requested = false;
		Bluefruit.disconnect(conn_handle);
	}

}

/**
 * @brief Act on an app-layer auth failure (wrong or missing PIN hash).
 *
 * readPhoneCommand() sets ble_disconnect_requested, but since CONC-14 it runs
 * in the Main Loop from bleQueue -- after bleuart_rx_callback() has already
 * returned. The check there therefore only fired on the phone's NEXT write: a
 * phone that sent a wrong PIN hash and then waited stayed connected (no burst,
 * but an open link). The Main Loop calls this right after draining bleQueue.
 */
void nrf52BleServiceDisconnect(void)
{
	if(ble_disconnect_requested)
	{
		ble_disconnect_requested = false;
		Bluefruit.disconnect(Bluefruit.connHandle());
	}
}

#endif
