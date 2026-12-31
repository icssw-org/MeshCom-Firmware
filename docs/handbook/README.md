# In-depth chapters of the User Manual

[← User Manual](../USER_MANUAL.md) · as of 31 Dec 2026 · Firmware 4.41a (`dev`)

The User Manual describes setup and everyday use. These documents add details from the merged pull requests. Numbers such as #1453 lead to the respective PR.

| Document | Content | Chapter in the manual |
| --- | --- | --- |
| [Keeping the firmware up to date](01-firmware-update.md) | Expiry after 365 days, Auto Update, error messages, steps needed after the update | [2](../USER_MANUAL.md#2-installation) |
| [Console, time and settings](02-console-clock-settings.md) | Restarts, time sources, privacy, reset | [3](../USER_MANUAL.md#3-first-setup) |
| [Messages, delivery and store nodes](03-messages-and-store-node.md) | Repeats, text length, queue, mailbox, ping | [4](../USER_MANUAL.md#4-operation) |
| [Radio, mesh and neighbourhood](04-radio-and-mesh.md) | Relaying, beacons, neighbours, transmit power, spectrum | [4](../USER_MANUAL.md#4-operation) |
| [Network, gateway and remote management](05-network-and-gateway.md) | Server outage, network mode, web interface, AppLink, UDP, KISS, remote management | [5](../USER_MANUAL.md#5-network-gateway-and-hamnet) |
| [Position, GPS and track mode](06-position-gps-track.md) | GPS, altitude, content of the beacon, track | [4](../USER_MANUAL.md#position-and-track-mode) |
| [Sensors, telemetry and weather](07-sensors-telemetry-weather.md) | Individual sensors, pins, telemetry, APRS-IS | [6](../USER_MANUAL.md#6-sensors-and-additional-functions) |
| [Devices, display and power saving](08-devices-and-power-saving.md) | Power consumption, battery, T114, T-Deck, maps, beeper, LEDs | [4 and 6](../USER_MANUAL.md#battery-and-power-saving) |

The closed PRs up to [#1464](https://github.com/icssw-org/MeshCom-Firmware/pull/1464) were evaluated. Many older PRs have no description and could contribute nothing. Where PRs contradict each other, the code in the `dev` branch, commit `c009a43`, applies. None of this was tried out on a device for these documents.
