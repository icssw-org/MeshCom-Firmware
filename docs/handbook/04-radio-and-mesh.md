# Radio, mesh and neighbourhood

[← User Manual](../USER_MANUAL.md) · [All in-depth chapters](README.md) · As of: 31 Dec 2026 · Firmware 4.41a (`dev`)

More detail on [chapter 4, Operation](../USER_MANUAL.md#4-operation) and on the command list [Radio and mesh](../USER_MANUAL.md#radio-and-mesh).

## Relaying

- `--mesh on` relays messages from others. With `--mesh off` your own messages, the gateway and the mailbox keep working ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
- `--maxhop 1-6` sets how many relays a text of your own passes through. The default is 4. More hops cost airtime in the whole network.
- A relay with a very noisy receiver waits longer before it relays. This way better placed nodes get their turn first (`--relaynoise`, on by default, [#1386](https://github.com/icssw-org/MeshCom-Firmware/pull/1386)).
- A relay stays silent if all its neighbours already have the message. This decision is built in and fixed ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).

## Beacons and their timing

| Beacon | Content | Interval |
| --- | --- | --- |
| Position | location, battery, measured values | every 30 minutes; with GPS switched off adjustable with `--postime` |
| `HEY` | "I am here", number of neighbours | at start, then at a growing interval of 1 to 30 minutes; if the number of neighbours changes, the interval starts again from the beginning; skipped if the node hears enough other `HEY` |
| `HN` | whom the node hears directly, at most 8 entries | every 15 minutes, the first one 5 minutes after the start |

A gateway connected to the server sends a `HEY` at least about every 30 minutes. T-Deck, T-Deck Plus, E290 and the build `E22_XML-DevKitC` each wait 10 minutes longer.

Since [#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417) all nodes send `HN`, with SNR, and after version 4.41a.12.24 also with RSSI ([#1462](https://github.com/icssw-org/MeshCom-Firmware/pull/1462)). Exception: if a ping target is set, the node sends neither `HEY` nor `HN` (see [Ping](03-messages-and-store-node.md#ping)). Automatic positions are at least 60 seconds apart ([#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316)).

## Looking at your neighbours

| Command | Shows |
| --- | --- |
| `--mheard` | stations heard in the last 12 hours, newest first |
| `--path` | hop count and neighbours per sender |
| `--neighbours` | who hears whom, as a matrix |
| `--nbrreset` | clears the matrix and with it also MHeard and Path |

The MHeard and Path pages of the web interface also show the firmware version of each station ([#1214](https://github.com/icssw-org/MeshCom-Firmware/pull/1214)). An `HN` report with RSSI is discarded by version 4.41a.12.24 and older; their matrix then lacks these entries.

**Entries in the neighbour list** ("MHeard" and "Neighbours" pages of the web interface):

- **Hears me: yes, … dB:** The neighbour has reported that it hears you, with this SNR.
- **Hears me: not reported:** No such report has arrived yet. This does not mean that it does not hear you. An `HN` report names only the 8 strongest stations from -16 dB SNR upwards; older firmware and nodes with a ping target set send none.
- **Cov:** how many other direct neighbours also hear this station.
- **Role** or **Relay role:** `Super` is the super node (see below). `Needed` hears at least one station that no other neighbour hears. `Redundant` hears nothing that others do not also hear.
- **Super node in range:** the neighbour that is most valuable to you as a relay. There are at least 2 stations that only it hears, and at least twice as many as for the next best neighbour. Otherwise it shows `none`. This is for information only.

## Transmit power

`--txpower` sets the radio chip, not the power at the antenna. Boards with a following amplifier put out more.

| Boards | Default (dBm) | Allowed (dBm) |
| --- | --- | --- |
| most boards, such as Heltec V3 and V4 | 22 | 1 to 22 |
| RAK4631, Faketec, E213, Wireless Paper | 22 | 2 to 22 |
| T-Deck Pro | 21 | 1 to 22 |
| T-Beam with SX127x, LoRa32 V2.1 | 20 | 2 to 17 and 20 |
| ESP32 LoRa-APRS with RA-01 | 10 | 2 to 17 and 20 |
| ESP32 LoRa-APRS with E22 | 10 | 1 to 22 |
| Heltec V2 | 15 | 2 to 15 |
| T3-S3 V1.3, T-Connect Pro | 8 | 1 to 22 |
| T-Beam 1W | 8 | 1 to 22 adjustable, at most 19 effective; 18 or 16 depending on the power supply, see [Battery and power saving](../USER_MANUAL.md#battery-and-power-saving) |

20 dBm is a high-power mode on SX127x. The manufacturer allows at most 1 % airtime for it ([#1454](https://github.com/icssw-org/MeshCom-Firmware/pull/1454)). For relays with a lot of traffic, 17 dBm is the safe choice.

**External power amplifier:** A switching output for one is not documented in the firmware. Lower the power of the radio chip as far as the amplifier requires. More transmit power without better reception helps little: you are heard far away, but you do not hear the others and you interfere with them.

## Range and antenna

If you hear nobody or nobody hears you, the cause is usually the antenna or the location. Check in this order:

1. **Does the node receive?** See [Checking reception](#checking-reception), plus `--mheard`.
2. **Does it transmit?** Enter `--sendpos`. Or send a message to group 9 in the web interface: a ✓ means that another node has heard you.
3. **Is anyone in range?** Look at the [MeshCom map](https://meshmap.oevsv.at/).

The antenna belongs vertical, high up and outdoors if possible, for the right band, with a short low-loss cable. Height and a clear view do more than transmit power.

## Improving reception

- `--setboostedgain on` raises the sensitivity of the receiver and needs a little more power. The node then restarts; on the T-Deck and T-Deck Plus enter `--reboot` yourself. Only boards with SX126x know this command, and of those not Heltec V4, EoRa-S3-400TB, E22 with ESP32-S3 and T5 E-Paper.
- **Heltec V4.3:** `--rxamp off` bypasses the receive amplifier if a strong transmitter nearby interferes ([#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).
- **T-Beam, LoRa32 V2.1, Heltec V2, RA-01:** Before [#1438](https://github.com/icssw-org/MeshCom-Firmware/pull/1438) the receiver switched off after just over 8 seconds without traffic. Be sure to update these boards.
- **EoRa-S3-400TB:** The node detects the oscillator of the radio module at start. `--radioosc` shows the result ([#1462](https://github.com/icssw-org/MeshCom-Firmware/pull/1462)). The command exists only after version 4.41a.12.24.

## Band filter

A band filter is worthwhile only with a strong transmitter nearby, such as a mobile phone base station or a broadcast transmitter. First [measure the noise floor](#spectrum).

- Your own transmit signal also passes through the filter. Check the permitted power in the data sheet: many small SAW filters take at most 20 dBm, while most boards transmit with 22 dBm by default. Set the power a few dB below the limit of the filter, for example `--txpower 17` for a 20 dBm filter.
- Behind a power amplifier a small SAW filter is unsuitable. This also applies to boards with a built-in amplifier such as the T-Beam 1W: there the output power counts, not the value of `--txpower`.
- A preamplifier does not help against interference.

## Spectrum

"Scan now" in the web interface or `--spectrum` measures the range around your own channel, with `EU8` 432 to 434 MHz. The node does not receive during the measurement. A narrow signal appears about 234 kHz wide, because the measurement filter is that wide ([#1388](https://github.com/icssw-org/MeshCom-Firmware/pull/1388), [#1399](https://github.com/icssw-org/MeshCom-Firmware/pull/1399)). The measurement exists only on ESP32 boards with SX126x, but not on Heltec V4, EoRa-S3-400TB, E22 with ESP32-S3, T-Deck Pro and T5 E-Paper. Unsupported boards answer `--spectrum` with `SCAN ERR`. Caution: just opening the "Spectrum" page starts up to 10 measurements in a row. A click on "Stop" ends the series.

**What is a good value?** The lower the noise floor, the better. The values are based on experience, so they are an estimate:

| Noise floor in the scan | Rating |
| --- | --- |
| around -115 dBm | very quiet |
| -110 to -105 dBm | normal in a town |
| -100 dBm and higher | look for the cause: switching power supplies, LED lamps, computers, strong transmitters |

Boards with a receive amplifier, such as the T-Beam 1W, show higher values. Compare such boards only with themselves, for example at another antenna location.

## Checking reception

`--info` shows in the `RXSIL` line periods without any reception since the start ([#1247](https://github.com/icssw-org/MeshCom-Firmware/pull/1247)). Long periods despite active neighbours point to a problem on the node. `--loradebug on` shows details, but slows the node down and should be off again afterwards.

## Can a node only receive?

No, there is no such setting. Even with `--mesh off` the node goes on transmitting: its own positions, `HEY`, `HN`, acknowledgements and, as a gateway, the traffic from the server.

This is how it transmits as little as possible:

- `--mesh off`: relay nothing
- `--gateway nopos`: as a gateway, send no positions from the server
- `--gps off` and `--postime 86400`: own position only once a day
- `--track off`

Even the lowest transmit power (1 or 2 dBm) still transmits. So never connect the node to the antenna of another receiver through a T-piece or splitter, the receiver can be damaged.

---

← [Messages, delivery and store nodes](03-messages-and-store-node.md) · [User Manual](../USER_MANUAL.md) · [Network, gateway and remote management](05-network-and-gateway.md) →
