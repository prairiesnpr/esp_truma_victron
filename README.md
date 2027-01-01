# Truma Combi to Victron GX Bridge

ESP32-S3 firmware that connects a Truma Combi heater, through its CP Plus panel, to a stock Victron GX device. The bridge acts as a Truma iNet Box on the CP Plus LIN bus and as a Shelly device on the GX. Plug it into a GX USB port to control and monitor the heater from the GX. Nothing is installed on the GX in the default Shelly mode.

Thanks to [mc0110/inetbox2mqtt](https://github.com/mc0110/inetbox2mqtt) (MIT) and [danielfett/inetbox.py](https://github.com/danielfett/inetbox.py) (GPL-3.0) for documenting the CP Plus LIN protocol, and to [8none1/idealLED](https://github.com/8none1/idealLED) (MIT) for documenting the iDeal LED Bluetooth protocol.

## Features

- GX Switch pane: room heat, room setpoint, water (Eco, Hot, Boost), fan, vent, and energy source (gas, mix, electric)
- Room and water temperature sensors (Venus OS v3.90 or newer)
- Notifications with translated Truma warning and fault codes
- CP Plus clock sync, 12-hour or 24-hour
- Web UI for all settings, diagnostics page and OTA updates
- Optional native Venus OS D-Bus driver (Heat, Water and Power dropdowns, native Room Setpoint, combined read-only Status)
- Storage sleep while the CP Plus is off
- Demo mode to simulate a live heater without LIN
- iDeal LED Bluetooth fairy lights (on/off, color, brightness, Christmas mode)

## Screenshots

These images show the controls in **Shelly mode**. For D-Bus mode, see [GX mode](#gx-mode).

<img src="docs/images/gx-truma-heat-power.png" width="720" alt="GX Switch pane showing the Truma Heat and Truma Power cards">

*GX Switch pane: fan, room setpoint, vent and energy source.*

<img src="docs/images/gx-truma-water.png" width="720" alt="GX Switch pane showing the Truma Water card with Boost, Eco and Hot">

*GX Switch pane: water heating modes Boost, Eco and Hot.*

<img src="docs/images/gx-truma-status.png" width="720" alt="GX Switch pane showing the Truma Status card">

*GX Switch pane: heater status and error indicators.*

<img src="docs/images/gx-truma-temperatures.png" width="720" alt="GX temperature levels showing the Truma Room and Truma Water sensors">

*GX temperature levels: **Truma Room** and **Truma Water**.*

## Parts

| Part | Notes |
|---|---|
| Waveshare ESP32-S3-Zero | Tested board. WS2812 LED on GPIO21. |
| [SK Pang / Copperhill LIN Bus Breakout Board](https://copperhilltech.com/lin-bus-breakout-board/), MCP2004A (SKU LINBUS) | LIN transceiver. **SLAVE mode: JP3 open.** |
| Short USB-A to USB-C data cable | ESP32-S3 to a GX USB port. Not charge-only. |
| RJ12 6P6C straight-through splitter, 1 male to 2 female | Taps the cable between the Combi and the CP Plus. |
| RJ12 6P6C male to 6-pin screw terminal adapter | Breaks out LIN and GND. |
| RJ12 6P6C male-to-male straight cable | Splitter to the screw terminal adapter, if needed. |
| Fused 12 V | Powers the breakout VBAT terminal. The RJ12 carries no 12 V. Example fuse: 1 A. |

> **Set the LIN breakout to SLAVE mode: leave jumper JP3 (labeled MASTER) open.** Copperhill says master mode is selected by closing JP3, which connects the 1k master pull-up. The CP Plus is the LIN master, so the bridge is a slave and JP3 must stay open.

## Pinout

### ESP32-S3 to LIN breakout

| ESP32-S3 | LIN breakout | Function |
|---|---|---|
| GPIO2 | TXD (JP2) | LIN transmit |
| GPIO1 | RXD (JP2) | LIN receive |
| GPIO5 | CS (JP2) | Transceiver enable |
| GPIO4 | FAULT (JP2) | Fault input |
| 3V3 | VCC (JP2) | 3.3 V logic |
| GND | GND (JP2) | Ground |
| | VBAT (JP1) | Fused 12 V |
| | LIN (JP1) | RJ12 pin 3 |
| | GND (JP1) | RJ12 pin 5 and 12 V ground |

### RJ12 6P6C (CP Plus line)

| RJ12 pin | Wire on the tested cable | Signal |
|---|---|---|
| 1 | | Not used |
| 2 | | Not used |
| 3 | Red | LIN |
| 4 | | Not used |
| 5 | Yellow | GND |
| 6 | | Not used |

Wire colors vary. Count the pins.

```
Cerbo GX --USB-A to USB-C--> ESP32-S3-Zero
                              GPIO2 ---- TXD
                              GPIO1 ---- RXD
                              GPIO5 ---- CS       LIN breakout (JP3 MASTER open)
                              GPIO4 ---- FAULT
                              3V3   ---- VCC
                              GND   ---- GND
                                         VBAT --- fused 12 V
                                         LIN  --- RJ12 pin 3
                                         GND  --- RJ12 pin 5

Combi == RJ12 == CP Plus
          ||
   RJ12 splitter (1 male to 2 female)
          ||
   RJ12 screw terminal adapter
```

## Install

For a board that is already flashed. To build it, use ESP-IDF v5.4, target `esp32s3`: [ESP-IDF Get Started](https://docs.espressif.com/projects/esp-idf/en/v5.4/esp32s3/get-started/index.html). Build with `./build-fresh.sh`.

1. Plug the bridge into a GX USB port. It appears as a USB network adapter at `172.26.26.1`.
2. Register it on the CP Plus, once: **Settings → RESET**, then **PR SET**.
3. On the GX, open **Settings → Integrations → Shelly Devices**. If the bridge is not listed, add it manually at `172.26.26.1`. Enable every channel.

**Multiple USB network devices:** the GX network settings list only the first USB network device, not the built-in Ethernet port. Everything still works; configuring the built-in Ethernet port from the GX UI in that state is untested.

The room and water temperature sensors need Venus OS v3.90 or newer.

**Truma Room Setpoint** is a slider. The number is the temperature in °C (5–30) or °F (41–86). A positive setpoint also turns room heat on, except during fan-only venting.

## GX mode

Choose **Shelly** (default) or **D-Bus** in the web UI under **Settings & Clock**:

- **Shelly (default):** nothing is installed on the GX. Controls appear as Shelly switches.
- **D-Bus (optional):** turns off the Shelly RPC endpoints and mDNS so there are no duplicate controls, and uses a small Python service in `/data/truma-victron-dbus/` on the GX. Gives you dropdowns for Heat (Off / Eco / High), Water (Off / Eco / Hot / Boost) and Power Source (Gas / Mix / Electric), a native Room Setpoint slider showing live room temperature, a single read-only Status indicator, and native Room/Water temperature sensors.

To install the D-Bus driver on the GX over SSH (persists in `/data` via `/data/rc.local`):

```sh
wget -qO- http://172.26.26.1/gx/install.sh | sh
```

To remove it:

```sh
wget -qO- http://172.26.26.1/gx/uninstall.sh | sh
```

The web UI shows both commands with copy buttons when D-Bus mode is selected. When switching back to Shelly mode, uninstall the D-Bus driver to avoid duplicate controls. Because the Venus OS v3.90 switch API is still evolving, a future Venus update may require a driver update.

Venus OS sorts groups and controls alphabetically, so Fairy Lights appears before Truma. The numbers before the Truma control names set their order. Heat, Water and Power Source are dropdowns. Status includes the active energy source while heating, for example **Heating: Gas**, **Heating: Electric** or **Heating: Gas + Electric**; other values include **Idle**, **Off** and **Link lost**. Demo mode prefixes the status with **DEMO:**. Heater errors appear in Notifications, with no separate GX error card.

| Group | Controls |
|---|---|
| **Fairy Lights** (separate device) | Fairy Lights (on/off, RGB color wheel, brightness), Preset: Christmas |
| **Truma** | 1 Heat (Off / Eco / High), 2 Room Setpoint, 3 Vent, 4 Water (Off / Eco / Hot / Boost), 5 Power Source, 6 Status |

<img src="docs/images/gx-dbus-fairy-lights.png" width="720" alt="D-Bus GX Switch pane showing Fairy Lights, GX device relays and part of the Truma group">

*D-Bus mode: **Fairy Lights**, then **GX device relays**, with **Truma** to the right. Scroll horizontally to see the whole Truma group.*

<img src="docs/images/gx-dbus-truma.png" width="720" alt="D-Bus GX Truma group showing Heat, Room Setpoint, Vent, Water, Power Source and Status">

*D-Bus mode: the single **Truma** group with its six controls, shown in Demo mode.*

Room heat turns off only when explicitly switched off; the last setpoint is remembered and restored when heat is turned back on. Run the install command again after a firmware update to update the driver already installed on the GX.

## Web UI

`http://172.26.26.1/`

The UI is only reachable over the USB link. From a laptop on the same network as the GX, enable SSH on the GX (set a root password and turn on SSH on LAN), then run:

```bash
ssh -L 8080:172.26.26.1:80 root@<gx-ip>
```

and open `http://localhost:8080/`.

All bridge settings are saved from the web UI; no manual HTTP requests are needed. This includes GX mode, storage sleep, Demo mode, temperature unit (°C or °F), clock format, timezone, clock sync, power settings, fairy lights pairing, and notification settings. The UI shows Fairy Lights first, followed by one Truma group in the same order.

Diagnostics: `http://172.26.26.1/diag`

## Notifications

Both modes show active notifications and a recent-events history in the bridge web UI. In D-Bus mode they also appear in the GX Notifications panel (linked to the existing Truma Room temperature service, because Venus does not track switch services for notifications); in Shelly mode only the bridge web UI shows these text notifications.

| Level | Notifications |
|---|---|
| Info | **Water hot** (water reaches its temperature after being turned on), **Heater link restored** (after a real LIN dropout; routine storage-sleep wakes are ignored) |
| Warning | Truma **W** warning codes, **Freeze risk** (room or water below 5 °C / 41 °F by default while its heat is off), **Heater link lost** (CP Plus stops answering and the bridge is not in storage sleep), **Room not reaching setpoint** (heat is on and the room stays more than 1 °C below the setpoint for 60 continuous minutes by default) |
| Alarm | Truma **E** fault codes, **Freezing** (room below 0 °C / 32 °F by default, whether heat is on or off) |

The **Room not reaching setpoint** timer starts when heat turns on or the setpoint is raised, and restarts if the room comes within tolerance. The warning clears when the room is within tolerance or heat turns off. Its timeout (1–1440 minutes) and tolerance are editable under **Notification settings** and saved in NVS. The tolerance is shown as a temperature difference in the selected unit (1 °C = 1.8 °F). JSON API settings are `room_timeout_min` and `room_tolerance_c`.

Both freeze thresholds are editable in the web UI in the selected unit, and each notification type can be enabled or disabled. Truma codes are translated using the [Truma CP plus operating instructions](https://www.truma.com/download/cp-plus-operating-instructions-3/?wpdmdl=51132) (34020-01385, 11/2022); choose Combi / Combi E or Combi D / Combi D E in the web UI. Unknown codes are shown with their W or E code. Info notifications clear after two minutes or when the corresponding heat is turned off.

## Demo mode

Enable **Demo mode** under **Settings & Clock** and save. The bridge simulates a live Truma without LIN, shows **DEMO**, and suppresses storage sleep. It is off by default. In Demo mode, **Simulate error** can test a Truma warning or fault, freeze risk, freezing, a lost heater link, or **Room not reaching setpoint**; the last option simulates a room below the setpoint and raises the warning after 10 seconds if heat is on; turn the toggle off to clear the simulated condition.

On USB, control requests are accepted only from `172.26.26.0/24`.

## Storage sleep

Enabled by default. After 10 minutes with the LIN bus silent, the bridge deep-sleeps. It wakes when LIN becomes active, or every 15 minutes for a 30-second check. While asleep it is offline on the GX.

Toggle it in the web UI under **Settings & Clock** and click **Save Settings**. Demo mode suppresses storage sleep while enabled. State is shown on `/diag`.

## Fairy lights

This branch controls [iDeal LED Bluetooth string lights](https://www.amazon.com/dp/B0C6J5LKMJ). The `master` branch does not include this. In D-Bus mode, the lights are a separate **Fairy Lights** device and group, with an RGB color wheel and a **Preset: Christmas** toggle.

The bridge finds the lights by Bluetooth name (ISP-, IDL- or ULK-). To pick one set, enter its MAC or name in the web UI. Leave that blank to use the first match.

## Limitations

- Tested only with a Truma Combi and an iNet-ready CP Plus.
- In Shelly mode, controls are separate Shelly switches, not one selector.
- In Shelly mode, the GX setpoint slider shows a percentage-style number that stands for the temperature.
- Temperature sensors need Venus OS v3.90 or newer.
- The CP Plus ignores a heater command sent before it has reported its status. The bridge waits for that status.
- On Venus OS 3.87, Shelly components that share an id collide. The setpoint uses `light:5`.
- Switching between `master` and `fairy-lights` changes the Shelly channel ids. Re-enable and regroup them under Shelly Devices.
- The web UI has no password.

## Disclaimer

This was a heavily vibecoded project, it's tested and works on my setup, your results may vary.

## License

MIT. See [LICENSE](LICENSE).
