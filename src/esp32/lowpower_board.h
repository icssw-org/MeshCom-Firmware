// Light sleep: the radio pins of each board, by the names of variants/<env>/configuration.h. No include guard on
// purpose: the host test reads this file once per board.
//
// LP_RADIO_RX_IRQ_PIN  the radio's receive interrupt, the wake pin.
// LP_RADIO_HELD_PINS   radio outputs that must keep their level while the chip sleeps.
#undef LP_RADIO_RX_IRQ_PIN
#undef LP_RADIO_HELD_PINS

#if defined(BOARD_WIRELESS_PAPER)
#define LP_RADIO_RX_IRQ_PIN PIN_LORA_DIO_1
#define LP_RADIO_HELD_PINS  PIN_LORA_NSS, PIN_LORA_NRST
#elif defined(BOARD_E22_S3)
#define LP_RADIO_RX_IRQ_PIN E22_DIO1
#define LP_RADIO_HELD_PINS  E22_NSS, E22_NRST, E22_RXEN, E22_TXEN   // RXEN low in receive = a deaf node
#elif defined(SX127X)   // T-LoRa V2.1, T-Beam: receive done comes on DIO0
#define LP_RADIO_RX_IRQ_PIN LORA_DIO0
#define LP_RADIO_HELD_PINS  LORA_CS, LORA_RST
#elif defined(BOARD_SX1262) || defined(BOARD_SX1268)   // T-Beam with SX126x
#define LP_RADIO_RX_IRQ_PIN LORA_DIO1
#define LP_RADIO_HELD_PINS  LORA_NSS, LORA_RESET
#else   // Heltec V3, Wireless Stick V3
#define LP_RADIO_RX_IRQ_PIN LORA_DIO1
#define LP_RADIO_HELD_PINS  RF95_NSS, LORA_RESET
#endif
