# Network, gateway and remote management

[← User Manual](../USER_MANUAL.md) · [All in-depth chapters](README.md) · As of: 31 Dec 2026 · Firmware 4.41a (`dev`)

More detail on [chapter 5, Network, gateway and HAMNET](../USER_MANUAL.md#5-network-gateway-and-hamnet).

## When does a gateway count as connected?

What is called an iGate elsewhere is the gateway in MeshCom. It counts as connected only if an answer from the server has arrived in the last 65 seconds. An IP address alone is not enough ([#1329](https://github.com/icssw-org/MeshCom-Firmware/pull/1329)). `--info` and the Info page show in the `Server:` line the path (Internet or HAMNET) and whether the server answers.

If the server fails, the following happens:

| After | Reaction |
| --- | --- |
| 65 s | The gateway signs off with its neighbours and goes on working as a normal node ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)). |
| 3 minutes | It reopens the connection with a different local port, then again after a further 6, 12 and 24 minutes, then every 30 minutes ([#1417](https://github.com/icssw-org/MeshCom-Firmware/pull/1417)). |
| up to 20 minutes | Text messages are held and sent once after the server is back ([#1328](https://github.com/icssw-org/MeshCom-Firmware/pull/1328)). |

The port change helps against routers that keep a dead NAT mapping after a fault. For this, outgoing UDP to server port 1990 must be allowed from any local port. Positions, measured values, delivery acknowledgements and remote management commands are not held. The buffer is small: about 10 messages on older ESP32 boards, about six times as many on ESP32-S3 and RAK4631. When it is full, the oldest are dropped.

## Server does not answer

**If the `Server:` line shows no answer (`no response`) for longer than 65 seconds, the connection to the server is interrupted.** Radio and mesh go on working.

1. If the line shows `no IP address`, check [WiFi](#wifi-does-not-connect) or Ethernet first.
2. Check your own Internet or HAMNET, for example with another device on the same network.
3. Look in the [MeshCom dashboard](https://meshcom.oevsv.at) to see whether other gateways on the same server still appear. If they are missing too, the fault is probably with the server.

The node keeps trying by itself, but never changes to another server of its own accord.

## Network mode

| Command | Path to the server |
| --- | --- |
| `--setnet auto` | HAMNET if its own address is 44.x.x.x, otherwise Internet |
| `--setnet hamnet` | always HAMNET |
| `--setnet inet` | always Internet |

After each of these commands the node restarts, except the T-Deck and T-Deck Plus. If a server has no address in the chosen network, the node takes another one: `IT` and `SP` always go over the Internet, `HC` becomes `DL` on the Internet, `DL` becomes `HC` in HAMNET.

`--sethamnet` and `--setinet` are the old names for `--setnet hamnet` and `--setnet inet` and work in the same way ([#1213](https://github.com/icssw-org/MeshCom-Firmware/pull/1213)). In the release `v4.41a.12.24` the server `PA` can be reached only with `--setnet hamnet`; newer firmware also knows its address for the Internet. With a fixed IP address on the RAK4631, `--setowndns` has had an effect since [#1316](https://github.com/icssw-org/MeshCom-Firmware/pull/1316).

## WiFi

- **Open WiFi:** `--setssid <Name>`, `--setpwd none`, then `--reboot`.
- **Monitoring:** The node checks every 30 seconds whether the router answers. If it does not, the node reconnects, later restarts the network and finally itself ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
- **Name in the router:** The node registers with its callsign ([#1157](https://github.com/icssw-org/MeshCom-Firmware/pull/1157)).
- **MTU:** Default 1280. Change `--mtu` only if pages hang in a tunnel or in HAMNET ([#1207](https://github.com/icssw-org/MeshCom-Firmware/pull/1207)).
- **WiFi transmit power:** `--wifitxpower 2-20`, default 15 dBm ([#1355](https://github.com/icssw-org/MeshCom-Firmware/pull/1355)).

### WiFi does not connect

**Usually the network name or password is wrong, or the router does not suit the node.**

- The ESP32 boards can use only 2.4 GHz, not 5 GHz.
- A router set to "WPA3 only" or with required PMF (protected management frames) does not let the node in. Set WPA2 or the mixed mode WPA2/WPA3.
- Set both `--setssid` and `--setpwd` again and wait for the [restart](02-console-clock-settings.md#how-the-console-behaves). Upper and lower case count.
- Without a callsign or after `--wifiap on` the node opens its own WiFi instead of joining the router. `--wifiap off` ends this, `--wifi on` switches a disabled WiFi back on.
- IP address, but no web page: set `--webserver on`; `--wifiset` shows the address.
- Opening by a DNS name reports "403": versions 4.40a.10.28 to 4.40a.12.02 reject some names. Update.

## Web interface

- **Login:** The password does not cross the network in plain text. Five failed attempts in one minute lock the login for 60 seconds; after 4 hours without access the session ends ([#1245](https://github.com/icssw-org/MeshCom-Firmware/pull/1245)).
- **Without `--webpwd`** anyone on the LAN can change settings. A third-party web page can also do this through the browser of a user on the LAN ([#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349)). So always set a password.
- **Pins page:** shows the assignment of all pins and assigns sensors ([#1281](https://github.com/icssw-org/MeshCom-Firmware/pull/1281)).
- **Appearance:** light and dark mode on all pages ([#1281](https://github.com/icssw-org/MeshCom-Firmware/pull/1281)).

## Net console

`--netconsole on` opens the console on TCP 2323 on ESP32 boards. Set `--passwd` first: without this password anyone on the network has full access without logging in. With a password the node requires a login in which the password itself is not transmitted; a simple telnet is then not enough. The program for this is in the repository:

```
python3 tools/hmac_connect.py <IP address> --ask
```

Only the login is protected, the rest of the traffic runs in plain text. A new login takes over a hanging old session ([#1235](https://github.com/icssw-org/MeshCom-Firmware/pull/1235)).

## AppLink: app over the LAN

```
--passwd <password>
--applink on
```

Without `--passwd` AppLink stays stopped; `--applink` then reports `no password` ([#1404](https://github.com/icssw-org/MeshCom-Firmware/pull/1404)). ESP32 nodes appear in the app's LAN search by themselves. In case of login problems, `--applinkdebug on` shows the reason on the USB console. On the RAK4631, AppLink and external UDP exclude each other: before you switch one on, switch the other off with `--extudp off` or `--applink off`.

## External UDP

Programs on the LAN exchange JSON messages with the node over port 1799. On ESP32 boards and on the RAK4631 with Ethernet this is set up in two steps:

```
--extudpip <IP address of the computer running the program>
--extudp on
```

- Enter the address of the computer on which, for example, MeshDash or WebDesk runs, not that of the node.
- There is exactly one destination.
- A sent message may be at most 150 bytes long, the destination (callsign or group) at most 9 characters.
- If two nodes of your own hear each other by radio, the destination on one of them is usually enough: it also passes on what it hears from the other.

Examples:

- Feeding in measured values: [ext_udp_telemetry_guide.md](../ext_udp_telemetry_guide.md). If the node has an enabled and detected BME280, BMP280, BMP390, AHT20 or SHT21, it rejects all external values. BME680, CCS811, DS18B20 and DHT do not block: own and fed-in values then overwrite each other. In that case do not feed in anything the sensor measures itself ([#1063](https://github.com/icssw-org/MeshCom-Firmware/pull/1063)).
- Sending messages. Since [#1244](https://github.com/icssw-org/MeshCom-Firmware/pull/1244) they also appear in the web chat of the node.
- Querying the delivery status: [ack-status-extudp.html](../ack-status-extudp.html).

On ESP32 the destination may be a name. Broadcast addresses are rejected ([#1207](https://github.com/icssw-org/MeshCom-Firmware/pull/1207), [#1349](https://github.com/icssw-org/MeshCom-Firmware/pull/1349)).

## KISS

KISS over TCP 8001 connects APRS and packet programs ([#1151](https://github.com/icssw-org/MeshCom-Firmware/pull/1151)).

- `--kiss tx on` allows the program to transmit. The node throttles it so that it does not occupy the network ([#1386](https://github.com/icssw-org/MeshCom-Firmware/pull/1386)).
- `--kiss auth on` needs `--passwd` to be set.
- Details: [kiss_tcp_protocol.md](../kiss_tcp_protocol.md).

## Remote management over radio

**First prepare the target node while you can still get at it, then control it from the web interface of your own node.** The target needs no WiFi for this and can also be an nRF52 board such as the T114.

1. On the target node, enter over USB or the app:

```
--passwd <password>
--remotemgmt on
```

2. On your own node (ESP32 or RAK4631 with Ethernet), open the "Remote" page.
3. Under "Choose a node", enter the callsign and the password of the target. "Remember" keeps both, for up to three nodes ([#1238](https://github.com/icssw-org/MeshCom-Firmware/pull/1238)).
4. First press "Refresh status". If an answer arrives, the password and the radio path are right. If the target reports that the counters do not match, "Re-sync counter" helps.
5. Choose a command and wait for the answer. Leave at least 10 seconds between two commands.

You cannot change the password over radio, nor do a firmware update on nRF52 boards. An ESP32 target can update itself only if it has its own Internet access.

| Group | Possible |
| --- | --- |
| Actions | restart, status, send position or track |
| Switching | GPS, track, display, LED, gateway, mesh, relay output and free pins |
| Setting | transmit power, name, APRS text, position, block list, update |
| Reading | radio, sensors, queue, mailbox, heard stations, network |

- Commands are signed and protected against replay, but their content can be read by everyone. This fits the rules of amateur radio.
- `--rmstrictsecurity on` is an optional extra protection and off by default. It locks out a sender for 5 minutes after three rejected commands.
- If you switch off the gateway of a remote node, you can then reach it only by radio.

---

← [Radio, mesh and neighbourhood](04-radio-and-mesh.md) · [User Manual](../USER_MANUAL.md) · [Position, GPS and track mode](06-position-gps-track.md) →
