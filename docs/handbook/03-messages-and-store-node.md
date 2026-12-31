# Messages, delivery and store nodes

[← User Manual](../USER_MANUAL.md) · [All in-depth chapters](README.md) · as of 31 Dec 2026 · Firmware 4.41a (`dev`)

In-depth chapter to [Chapter 4, Operation](../USER_MANUAL.md#4-operation) and to the section [Store node](../USER_MANUAL.md#store-node).

## The path of a direct message

1. The node sends the message and waits for the acknowledgement of the recipient.
2. If none arrives, it repeats up to three times at intervals of 40 seconds. In total these are four transmissions in just over two minutes ([#1186](https://github.com/icssw-org/MeshCom-Firmware/pull/1186)).
3. The recipient shows the message only once, but acknowledges every repeat.
4. If no acknowledgement arrives, the message counts as failed (✗).

Since [#1168](https://github.com/icssw-org/MeshCom-Firmware/pull/1168), every repeat carries a new identifier. Relays therefore forward it again. Nodes with very old firmware may show the text several times as a result.

Messages to everyone and to groups have no acknowledgement from the recipient.

On a gateway, a line like `OE0XXX-1 :ack358` may appear in the app. This is not a new message but the receipt for your direct message. It came over the server.

## Text length

- Input in the app, web and T-Deck counts in bytes: 149 bytes, for direct and group messages minus the destination. An accented letter takes 2 bytes, an emoji usually 4 ([#1249](https://github.com/icssw-org/MeshCom-Firmware/pull/1249)).
- With a high `--maxhop` the node rejects very long texts, because every relay makes the frame longer. Previously they were cut off on the way ([#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349)).
- Characters that a display cannot show are transliterated, for example `ł` to `l` ([#1249](https://github.com/icssw-org/MeshCom-Firmware/pull/1249)). The transmitted text stays unchanged.

## Transmit queue

The node transmits only when the channel is free. Until then, messages wait in a queue. The web interface shows them as "TX queue".

| What is waiting | Expires after |
| --- | --- |
| your own texts and messages with a pending acknowledgement | not because of waiting time |
| relayed texts | 300 s |
| HEY beacons | 180 s |
| positions | 120 s |
| relayed acknowledgements | 90 s |

If you send too much too fast, your own node answers you with Q codes. They never go over the air ([#1115](https://github.com/icssw-org/MeshCom-Firmware/pull/1115), [#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)):

| Message | Meaning |
| --- | --- |
| `QRS` | send more slowly |
| `QRT` | stop sending, queue full |
| `QTA` | message was discarded |
| `QRV` | ready again |

## Store node in detail

A store node holds direct messages for stations that cannot be reached at the moment. It delivers them as soon as it hears the destination directly again. Available on ESP32-S3 boards, RAK4631, T114, T-Echo and Faketec ([#1186](https://github.com/icssw-org/MeshCom-Firmware/pull/1186)).

| Setting | Effect | Default |
| --- | --- | --- |
| `--store off` | off | yes |
| `--store own` | destinations with the same callsign as the node, any SSID | |
| `--store list` | callsigns from `--storecall`, at most 16 | |
| `--store heard` | destinations that were heard in the last 12 hours | |
| `--storetime 1-168` | holding time in hours | 24 |
| `--storeslots 1-50` | number of slots | 50 |
| `--storenotice on/off` | notice `:sto` to the sender | on |

This is how it delivers:

- nine attempts in just over seven minutes, then a pause of one hour
- at most 20 actions per hour and none at more than 25 % channel utilisation
- it stops as soon as the destination acknowledges or another node delivers the same message

> ℹ️ The mailbox is held in working memory only. A restart deletes all held messages. It is also not an archive to read back from: old messages cannot be retrieved from it.

A gateway with a mailbox also accepts direct messages from the server ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)). With firmware before [#1257](https://github.com/icssw-org/MeshCom-Firmware/pull/1257), a store node could repeat the same message for hours; please update such nodes.

For your own radio traffic, `--store own` is usually enough. `--store heard` is suited to well-sited permanent nodes.

## Ping

```
--pingcall OE0XXX-1
--ping start
--ping stop
--pingcall none
```

The destination is always a callsign, not a group ([#1247](https://github.com/icssw-org/MeshCom-Firmware/pull/1247)). Interval and number are fixed. The result stays on the display for 10 seconds ([#1280](https://github.com/icssw-org/MeshCom-Firmware/pull/1280)). In track mode the node sends no pings but answers those of others ([#1157](https://github.com/icssw-org/MeshCom-Firmware/pull/1157), [#1453](https://github.com/icssw-org/MeshCom-Firmware/pull/1453)).

As long as a ping target is set, the node sends neither `HEY` nor `HN`, even after a restart. `--ping stop` only ends the pings. So enter `--pingcall none` after the test.

## Hiding unwanted traffic

- `--blockcall OE0XXX` discards everything from this callsign or via this callsign, with any SSID; `--blockcall OE0XXX-5` blocks only this SSID. The input replaces the whole list: at most 16 entries, separated by commas. `none` clears the list, `--blockcall` alone shows it ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
- `--nomsgall on` hides messages to everyone: on the display, in the app and in the web interface. They are still relayed.
- `--nopmother on` does not pass other stations' direct messages on to external UDP and KISS ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)).

---

← [Console, time and settings](02-console-clock-settings.md) · [User Manual](../USER_MANUAL.md) · [Radio, mesh and neighbourhood](04-radio-and-mesh.md) →
