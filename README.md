# MeshCom
MeshCom is indeed an exciting project of the Institute of Citizen Science for Space & Wireless communication (www.icssw.org)  aimed at creating a resilient, text-based communication tool for amateur radio operators. It utilizes LORA™ modulation technology and the APRS protocol to establish a mesh network in the 70cm band. The main objectives of MeshCom are to realize a connected off-grid messaging system with low energy consumption and cost-effective hardware. The technical implementation is based on LORA™  radio modules, which can transmit messages, positions, measurements, and more over long distances with low transmit power. MeshCom modules can be connected to form a mesh network or establish a messaging network via MeshCom gateways, ideally connected through HAMNET.

**User manual:** [English](docs/USER_MANUAL.md) · [Deutsch](docs/BENUTZERHANDBUCH.md)

## Basic functions:
-	Each Node is identified by a Amateur Radio Callsign (with optional SSID)
-	Short text messages can be sent to ALL (everybody), with ACK from Server/Gateway
-	Short text messages can be sent DIRECTLY to other Callsign, with End-toEnd Aknowledgement
-	Some Nodes can als be to configured to act as GATEWAY to HAMNET or INTERNET (wifi)
-	Each node relays the messages of other nodes; this can be switched off with `--mesh off`
-	Servers and Gateways might have some functionalities to avoid the transmission of redundant trafic
-	Nodes will automatically send STATUS and POSITION messages
-	NODES with optional Sensors will send WX-Data or TELEMETRY Data periodically
-	Messages will be diplayed on small OLED Display or via BT connected smartphone or tablet device or via USB connected serial console

The main goal is to have a selfbuilding and selfhealing Mesh-Network, that can be enhanced by other components of the Amateur Radio Service, like HAMNET (IP-Network), centralised or distributed Meshcom servers. This will increase coverage to all continents and enable interconnection to other modes and services (APRS, WINLINK, DMR, TETRA-SDS, SOTA-WATCH, POCSAG,VARA-AC, …) building an unified communication plattform.
Particulary useful is Meshcom for Emergency Communication (EMCOM) in case of disaster or Blackout.
In all usecases terms  and rules of Amateur Radio Service (strictly non commercial, experimental) should be respected.
This is an open Citizen Science project that should help to promote Amateur Radio Service within academic and society.<br/><br/>
For more information visit: https://icssw.org/en/meshcom/

## Frequency and LoRa parameters
They are set by the country code (`--setctry`), for example `EU8`: 433.175 MHz, 250 kHz, SF 11, CR 4/6. All codes: [Radio parameters by country](docs/USER_MANUAL.md#radio-parameters-by-country).

## APRS-Protokoll: 
Document: http://www.aprs.org/doc/APRS101.PDF
Address: Call-SSID, Source, Target, DIGI1-5
Telemetry: data, formula, units,…
Weather: Temp, pressure, rain,…
Aim is to be fully compatible to aprs.fi

## Hardware:
ESP32/LoRa-Modul, RAK-WISBLOCK, ESP32-DEV4/E22-LoRa, ...

# MeshCom 4.0 Firmware
MeshCom is a project to exchange text messages via LORA radio modules. The primary goal is to realize networked off-grid messaging with low power and low cost hardware.

The technical approach is based on the use of LORA radio modules which transmit messages, positions, measured values, telecontrol and much more with low transmission power over long distances. MeshCom modules can be combined to form a mesh network, but can also be connected to a message network via MeshCom gateways, which are ideally connected via HAMNET. This enables MeshCom radio networks, which are not connected to each other via radio, to communicate with each other.

## MeshCom Protocol
MeshCom 4.0 uses the APRS PROTOCOL REFERENCE for the source, destination, Digipeater and payload data as defined for APRS. (aprs101.pdf APRS PROTOCOL REFERENCE Version 1.0 2000, Page 12)
MeshCom 4.0 verwendet für die Payload-Daten das AX.25 Protokoll, wie es für APRS definiert ist. (aprs101.pdf APRS PROTOCOL REFERENCE Version 1.0 2000, Seite 12)

### Terms:
- Identifier — APRS data type identifier
- Message ID – 32-bit LSB->MSB unique value
- MAX-HOP – lower 4 bits (mask 0x0F), at most 7; default 4 for text messages (`--maxhop` 1 to 6) and 2 for positions
  - 0x80 – the message has passed through the server
  - 0x40 – position sent outside the regular 30-minute interval (track mode, `--sendpos`, a different `--postime`)
  - 0x20 – no app connected
  - 0x10 – the sending node relays messages (`--mesh on`)
- Source Address — This field contains the callsign and SSID of the transmitting station
- Destination Address — This field can contain an APRS destination call sign or
  - “*” for transmissions to ALL.
- Digipeater — There can be 0 to 8 digipeater callsigns in this field. Note: These digipeater addresses can be overwritten by a generic APRS digipeater path (specified by the SSID of the destination address).
- Payload – This field contains transport data. The first character of this field is the APRS data type identifier, which indicates what type of payload data follows.
- Hardware ID - see table below
- LoRa-Modulation INDEX - see table below
- Frame Check Sequence – The FCS is a sequence of 16 bits used to check the integrity of a received frame.

### Messages:
- Text messages:
   - :|!MMMMMMMM|!HH|OE0XXX-99|>*|:|Text message|!00|!HW|!MOD|FCS#|FW|LH|SUB|0x7E
- Text messages with Path from Mesh:
    - :|!MMMMMMMM|!HH|OE0XXX-99,OE3XXX-12,OE3YYY-12|>*|:|Text message|!00|!HW|!MOD|FCS#|FW|LH|SUB|0x7E
- Position reports:
    - !|!MMMMMMMM|!HH|OE0XXX-99|>*|!|4800.00|N|/|01600.00|E|#|/B=BBB/A=HHHHHH|!00|!HW|!MOD|FCS#|FW|LH|SUB|0x7E
- Legend:
   - | ... only serves to show the separations here in the text

#### Message elements
- Medlution ID: ! @ ... text, position, weather message
- MMMMMMMM Message ID 32-bit LSB->MSB
- HH MAX-HOP bit mask 0x0F
- Message via server bit mask 0x80
- Position outside the regular 30-minute interval (for example track mode) bit mask 0x40
- 4800.00 latitude degrees/decimal x 100
- 01600.00 Longidude degrees/decimal x 100
- N north / south char
- / APRS SYMBOL group (/ or \) char
- E E ast / West char
- \# APRS SYMBOL char
- /B=BBB battery status in %, three digits 000 - 100
- /A=HHHHHH altitude in feet, six digits; negative values as `-` and five digits; left out if unknown
- Message completion closes the APRS message range from 0x00
- HW ... Hardware Type ID
- MOD ... LoRa modulation ID
- FCS# checksum including identifier and 0x00 from message completion unsigned int 16-bit
- FW firmware version, LH hardware ID of the last relaying node, SUB firmware sub-version letter (`#` if none), 0x7E end mark; these four bytes are not part of the checksum
- Extra information to form MHEARD
  - GGGGGGGG Gateway ID (only for MeshCom 2.0 compatibility) 32-bit LSB->MSB
  - HW hardware ID 8-bit (see table)

### MeshCom hardware ID

- Hardware ID HW type MCU type LoRa type HW short name HW version
- 1 TTGO ESP32 Paxcounter ESP32 SX1278 TLORA V2
- 2 TTGO ESP32 Paxcounter ESP32 SX1278 TLORA V1
- 3 TTGO ESP32 Paxcounter ESP32 SX1278 TLORA V2 1.6
- 4 TTGO T-Beam ESP32 SX1278 T-BEAM 1.1
- 5 TTGO T-Beam ESP32 SX1268 T-BEAM-1268 1.1 1268
- 6 TTGO T-Beam ESP32 SX1262 T-BEAM-0.7 0.7
- 7 T-Echo LoRa SX1262 nRF SX1262 T-ECHO
- 8 T-Deck ESP32-S3 SX1262 T-DECK
- 9 Wisblock RAK4631 nRF52840
- 10 WiFi LoRa 32 v2 ESP32 SX127x HELTEC-V2-1 V2
- 11 WiFi LoRa 32 v1 ESP32 SX1276 HELTEC-V1 V1
- 12 TTGO T-Beam ESP32 SX1278 TBEAM-AXP2101
- 39 Ebyte Lora E22 ESP32 SX1268 EBYTE-E22
- 41 Heltec Tracker
- 42 Heltec Stick v3
- 43 WiFi LoRa 32 v3 ESP32-S3 SX1262 HELTEC-V3 V3
- 44 Heltec E290
- 45 TTGO T-Beam ESP32 SX1262 T-BEAM-1262 1.2
- 46 T-DECK-PLUS
- 47 TBEAM SUPREME L76K GPS
- 48 Ebyte Lora E22 ESP32-S3
- 49 T-Lora Pager
- 50 T-Deck Pro
- 51 LilyGo T-Beam 1W
- 52 Heltec Wifi Lora 32 v4 
- 53 Lilygo T-ETH-ELite
- 54 Heltec T114
- 55 Lilygo T3 S3 V1.3
- 56 Lilygo T-Connect Pro
- 57 Heltec Wireless Paper
- 58 Heltec Vision Master E213
- 59 ESP32 LoRa-APRS with E22
- 60 ESP32 LoRa-APRS with RA-01
- 62 FakeTec V4 nRF52840
- 63 Ebyte EoRa-S3-400TB ESP32-S3 SX1268


## Preparations for platform.io VSCode plugin
- Install the needed frameworks under Platforms: 
  + Espressif 32
  + Nordic nRF52

## Flashing Firmware
Usually it is done via the upload button in VSCode directly. 
### ESP32 Via Command Line:
- For this task the esptool is needed. You can either use the one from platform.io which is located at the `.platformio/packages/tool-esptoolpy/esptool.py` in addition with the python venv, which is at: `.platformio/penv/bin/python`. The hidden `.platformio` directory is located in your User-Directory.<br/>
Otherwise if not already installed, install a recent python version. Then you need to get the esptool via Pip: `pip install esptool` <br/>
- The firmware.bin, bootloader.bin and partitions.bin files are written after compiling to the hidden `.pio/build` directory of the MeshCom-Firmware repo directory. Files downloaded from the releases are named after the board, for example `heltec_wifi_lora_32_V3.bin`; use that file wherever `firmware.bin` appears below.<br/>

If you only update the firmware, you only want the corresponding file to flash.<br> Adresses where to flash each one of the files on an ESP32:<br/>

| Address | File |
| --- | ----------- |
| 0x1000 | bootloader.bin |
| 0x8000 | partitions.bin |
| 0xE000 | otadata.bin |
| 0x10000 | safeboot.bin |
| 0xC0000 | firmware.bin |

`esptool.py -p <SERIAL_PORT> write_flash 0x1000 <PATH-TO-BIN-FILE>/bootloader.bin 0xE000 otadata.bin 0x8000 <PATH-TO-BIN-FILE>/partitions.bin 0x10000 <PATH-TO-BIN-FILE>/safeboot.bin 0xC0000 <PATH-TO-BIN-FILE>/firmware.bin `<br/>

For an ESP-S3 like the Heltec V3, E290, etc:

| Address | File |
| --- | ----------- |
| 0x0000 | bootloader-s3.bin |
| 0x8000 | partitions.bin |
| 0xE000 | otadata.bin |
| 0x10000 | safeboot-s3.bin |
| 0xC0000 | firmware.bin |

Exceptions, for files from the releases: T-Deck, T-Deck Plus, T-Deck Pro, T-Connect Pro and T-ETH-Elite need `bootloader-s3-16.bin` and `partitions-16MB.bin`; T3 S3 V1.3 and EoRa-S3-400TB need `bootloader-s3-4.bin`. In a local build folder the files are always called `bootloader.bin` and `partitions.bin` and already fit the board.

`esptool.py -p <SERIAL_PORT> write_flash 0x0000 <PATH-TO-BIN-FILE>/bootloader-s3.bin 0xE000 otadata.bin 0x8000 <PATH-TO-BIN-FILE>/partitions.bin 0x10000 <PATH-TO-BIN-FILE>/safeboot-s3.bin 0xC0000 <PATH-TO-BIN-FILE>/firmware.bin `<br/>

Ready build firmware can also be flashed via the online tool (Chrome, Edge, Opera):<br/>
https://esptool.oevsv.at/<br/>

### OTA-Update:
The safeboot.bin or safeboot-s3.bin contains the factory image which holds the OTA-Update firmware. To update via OTA after you have initially flashed the board, you can either enter the command `--ota-update` on the serial console or hit the OTA-Update Button in the webserver or in the phone app. The node then boots into the ota-firmware. If you had already configured your wifi credentials and had a connection to your wifi router, the node will try to connect again to that. Open the website via `<YOUR-NodeCALLSIGN>.local` or via its IP address. If no WiFi is configured, if the node runs as its own access point, or if the WiFi cannot be reached within 25 seconds, the node opens an open WiFi access point named after the callsign (`MeshCom-OTA` if no callsign is set). The update page is then at `192.168.4.1`.<br>
Without an upload the node returns to the previous firmware after about 3 minutes. If an upload breaks off partway, it stays in the OTA firmware and you can try again.

#### Erasing the Firmware: 
If you want to wipe the whole node, use the command below. This erases everything, including the bootloader, callsign and WiFi settings; afterwards all files must be flashed again:<br/>
`python esptool.py --port <SERIAL-PORT> erase_flash`
#### Erasing the NVS: 
If you want to wipe the settings stored on the node:<br/>
`python esptool.py --port <SERIAL-PORT> erase_region 0x009000 0x005000`
### RAK4631 via CLI:
To do so, you need the Adafruit-Nrfutil.<br/>
First you need to have python 3 installed on your OS.<br/>
Install the Adafruit-Nrfutil:<br/>
`pip3 install adafruit-nrfutil`<br/>
Next you need the .zip firmware file and not the uf2:<br/>
https://github.com/icssw-org/MeshCom-Firmware/releases or download via the webflasher.<br/>
Check your correct serial device! COM on Win or tty on Linux and MAC zb /dev/ttyACM0.<br/>
Flashing via the command:<br/>
`adafruit-nrfutil --verbose dfu serial --package wiscore_rak4631.zip -p <YOUR_CORRECT_SERIAL_DEVICE> --singlebank --touch 1200`<br/>
More info on:<br/>
https://github.com/adafruit/Adafruit_nRF52_nrfutil<br/>

### RAK4631 via UF2 File:
When you double click the button on the module it mounts a USB Device where you can copy an .uf2 file onto the module. The uf2 file can be downloaded here:
https://github.com/icssw-org/MeshCom-Firmware/releases or via the webflasher<br/>
If you need to generate an uf2 from a hex file compiled you need the following Python script:<br/>
https://github.com/microsoft/uf2/blob/master/utils/uf2conv.py<br/>

`./uf2conv.py <PATH_TO-HEX-FILE> -c -o firmware.uf2 -f 0xADA52840`

### Updating the bootloader on RAK or erasing flash:
Please follow the instructions here: https://icssw.org/en/rak-wisblock-anleitung/<br/>


## Icon Licensing
MeshCom nutzt im UI ein GPS-Symbol sowie die Menü- (grün/rot) und Settings-Symbole von [WpZoom](https://www.wpzoom.com), die unter der [Creative Commons Attribution-Share Alike 3.0 Lizenz](https://creativecommons.org/licenses/by-sa/3.0/) bereitgestellt werden. Diese Symbole dürfen kopiert, angepasst und auch kommerziell verwendet werden, sofern auf jeder Seite, auf der die Symbole verwendet werden, ein Link zu [wpzoom.com](https://www.wpzoom.com) gesetzt wird.


