#ifndef _APRS_FUNCTIONS_H_
#define _APRS_FUNCTIONS_H_

#include <Arduino.h>
#include <configuration.h>
#include <aprs_structures.h>

void initAPRS(struct aprsMessage &aprsMessage, char msgType);
// bLog false: no log line, for a second decode of a frame the caller has decoded (and logged) before.
uint16_t decodeAPRS(uint8_t RcvBuffer[UDP_TX_BUF_SIZE], uint16_t size, struct aprsMessage &aprsMessage, bool bLog = true);
uint16_t encodeAPRS(uint8_t RcvBuffer[UDP_TX_BUF_SIZE], struct aprsMessage &aprsMessage);
// Path growth per relay hop: 9 character call plus ','
#define MC_HOP_PATH_RESERVE 10
// reserve: extra bytes the frame may still grow by (sender: hops * MC_HOP_PATH_RESERVE)
bool aprsFrameFits(struct aprsMessage &aprsmsg, uint16_t reserve = 0);
uint16_t encodeStartAPRS(uint8_t msg_buffer[MAX_MSG_LEN_PHONE], struct aprsMessage &aprsmsg);
uint16_t encodePayloadAPRS(uint8_t *msg_buffer, uint16_t room, struct aprsMessage &aprsmsg);   // room = bytes left behind msg_buffer
bool appendCallToPath(char *path, size_t cap, const char *call);
bool appendHeySignalReport(struct aprsMessage &aprsMessage, int16_t rssi, int8_t snr, int ncnt_air);
bool appendUploaderToPath(struct aprsMessage &aprsMessage, const char *own_call);
uint16_t encodeHeyUpload(uint8_t buf[UDP_TX_BUF_SIZE], struct aprsMessage &aprsMessage, const char *own_call);
void initAPRSPOS(struct aprsPosition &aprsPosition);
uint16_t decodeAPRSPOS(const char *Payload, struct aprsPosition &aprsPosition);   // no heap, payload capped at MC_PAYLOAD_LEN
uint16_t decodeAPRSPOS(String PayloadBuffer, struct aprsPosition &aprsPosition);

uint16_t encodeLoRaAPRS(uint8_t msg_buffer[UDP_TX_BUF_SIZE], char strSourceCall[10], double lat, char lat_c, double lon, char lon_c, int alt);
uint16_t encodeLoRaAPRScompressed(uint8_t msg_buffer[UDP_TX_BUF_SIZE], char cSourceCall[10], double lat, char lat_c, double lon, char lon_c, int alt);
uint16_t encodeLoRaAPRSText(uint8_t msg_buffer[UDP_TX_BUF_SIZE], char cSourceCall[10], char cText[100]);

double conv_coord_to_dec(double coord);

int CheckGroup(String callsign);
int CheckGroup(const char *callsign);   // same result, no String temporary (char arrays and literals pick this)
bool CheckOwnGroup(String callsign);

#endif