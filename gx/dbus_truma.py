#!/usr/bin/env python3
"""Venus OS native D-Bus driver for esp_truma_victron."""

import colorsys
import json
import logging
import os
import signal
import sys
import urllib.error
import urllib.request

for p in (
    "/opt/victronenergy/dbus-switch/ext/velib_python",
    "/opt/victronenergy/dbus-systemcalc-py/ext/velib_python",
    "/opt/victronenergy/vrmlogger/ext/velib_python",
    "/data/truma-victron-dbus/ext/velib_python",
):
    if os.path.isfile(os.path.join(p, "vedbus.py")):
        sys.path.insert(0, p)
        break

import dbus
import dbus.mainloop.glib
from gi.repository import GLib
from vedbus import VeDbusService

logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s %(levelname)s %(message)s",
)
LOG = logging.getLogger("truma-dbus")

BRIDGE_URL = os.environ.get("TRUMA_BRIDGE_URL", "http://172.26.26.1").rstrip("/")
POLL_MS = int(os.environ.get("TRUMA_POLL_MS", "1500"))
HTTP_TIMEOUT = float(os.environ.get("TRUMA_HTTP_TIMEOUT", "1.5"))

POWER_LABELS = ["Gas", "Mix 900W", "Mix 1800W", "Elec 900W", "Elec 1800W"]
WATER_STEPS = {40: 1, 60: 2, 200: 3}
STEP_TO_WATER = {1: 40, 2: 60, 3: 200}

STATUS_LABELS = [
    "Idle",
    "Heating",
    "At Temp",
    "Venting",
    "Error",
    "Offline",
    "Demo: Idle",
    "Demo: Heating",
    "Demo: At Temp",
    "Demo: Venting",
]
BURNER_LABELS = ["Off", "Gas", "Electric", "Mix"]
ERROR_LABELS = ["OK", "Fault"]

STATUS_OFF = 0x00
STATUS_ON = 0x09
STATUS_DISABLED = 0x20


def energy_to_idx(mix, el_w):
    if mix == 3:
        return 2 if el_w >= 1350 else 1
    if mix == 2:
        return 4 if el_w >= 1350 else 3
    return 0


def rgb_to_light_controls(r, g, b, brightness_pct):
    h, s, v = colorsys.rgb_to_hsv(
        max(0, min(255, int(r))) / 255.0,
        max(0, min(255, int(g))) / 255.0,
        max(0, min(255, int(b))) / 255.0,
    )
    br = max(0, min(100, int(brightness_pct)))
    return [int(round(h * 360)) % 360, int(round(s * 100)), br, 0, 0]


def light_controls_to_rgb(vals):
    if not vals or len(vals) < 3:
        return 255, 255, 255, 100
    h = (float(vals[0]) % 360.0) / 360.0
    s = max(0.0, min(100.0, float(vals[1]))) / 100.0
    v_pct = max(0, min(100, int(round(float(vals[2])))))
    rf, gf, bf = colorsys.hsv_to_rgb(h, s, 1.0)
    return int(round(rf * 255)), int(round(gf * 255)), int(round(bf * 255)), v_pct


class TrumaDbusDriver:
    def __init__(self, bus):
        self.bus = bus
        self.online = None
        self.fairy_sw = None
        self.last_room_target = 20
        self.last_heat_step = 1
        self.last_water_step = 1
        self.last_status = {}

        self.sw = self._create_switch_service()
        self.temp_room = self._create_temp_service(
            "com.victronenergy.temperature.truma_room", 101, "Truma Room", 3
        )
        self.temp_water = self._create_temp_service(
            "com.victronenergy.temperature.truma_water", 102, "Truma Water", 5
        )

    def _create_temp_service(self, name, instance, label, temp_type):
        svc = VeDbusService(name, bus=dbus.SystemBus(private=True), register=False)
        svc.add_path("/Mgmt/ProcessName", "dbus_truma.py")
        svc.add_path("/Mgmt/ProcessVersion", "1.0")
        svc.add_path("/Mgmt/Connection", BRIDGE_URL)
        svc.add_path("/DeviceInstance", instance)
        svc.add_path("/ProductId", 0xFFFF)
        svc.add_path("/ProductName", label)
        svc.add_path("/CustomName", label, writeable=True)
        svc.add_path("/Connected", 0)
        svc.add_path("/TemperatureType", temp_type)
        svc.add_path("/Temperature", None)
        svc.add_path("/Status", 1)
        svc.register()
        return svc

    def _add_switch_common(self, svc, ch, name, typ, valid_types, group="Truma"):
        p = f"/SwitchableOutput/{ch}"
        svc.add_path(f"{p}/Name", name)
        svc.add_path(f"{p}/Status", STATUS_DISABLED)
        svc.add_path(f"{p}/Settings/CustomName", "", writeable=True)
        svc.add_path(f"{p}/Settings/Group", group, writeable=True)
        svc.add_path(f"{p}/Settings/ShowUIControl", 1, writeable=True)
        svc.add_path(f"{p}/Settings/Type", typ)
        svc.add_path(f"{p}/Settings/ValidTypes", valid_types)
        svc.add_path(f"{p}/Settings/Function", 2)
        svc.add_path(f"{p}/Settings/ValidFunctions", 4)
        return p

    def _add_generic_input(self, svc, ch, name, primary_label, labels, group="Truma"):
        p = f"/GenericInput/{ch}"
        svc.add_path(f"{p}/Name", name)
        svc.add_path(f"{p}/Value", 0)
        svc.add_path(f"{p}/Status", 0)
        svc.add_path(f"{p}/Settings/CustomName", "", writeable=True)
        svc.add_path(f"{p}/Settings/Group", group, writeable=True)
        svc.add_path(f"{p}/Settings/ShowUIInput", 1, writeable=True)
        svc.add_path(f"{p}/Settings/Type", 0)
        svc.add_path(f"{p}/Settings/ValidTypes", 1)
        svc.add_path(f"{p}/Settings/PrimaryLabel", primary_label)
        svc.add_path(f"{p}/Settings/Labels", labels)
        svc.add_path(f"{p}/Settings/Invert", 0)
        svc.add_path(f"{p}/Settings/DigitalInputMode", 0)
        return p

    def _create_switch_service(self):
        svc = VeDbusService("com.victronenergy.switch.truma", bus=dbus.SystemBus(private=True), register=False)
        svc.add_path("/Mgmt/ProcessName", "dbus_truma.py")
        svc.add_path("/Mgmt/ProcessVersion", "1.0")
        svc.add_path("/Mgmt/Connection", BRIDGE_URL)
        svc.add_path("/DeviceInstance", 100)
        svc.add_path("/ProductId", 0xC01A)
        svc.add_path("/ProductName", "Truma Combi")
        svc.add_path("/CustomName", "Truma Combi", writeable=True)
        svc.add_path("/FirmwareVersion", "")
        svc.add_path("/Connected", 0)
        svc.add_path("/State", 0x100)
        svc.add_path("/Alarms/HeaterError", 0)

        # 1. Heat stepped switch: Off | 1 Eco · 2 High
        p = self._add_switch_common(svc, "heat", "Heat (1 Eco · 2 High)", 4, 1 << 4)
        svc.add_path(f"{p}/State", 0, writeable=True, onchangecallback=self._on_heat_state)
        svc.add_path(f"{p}/Dimming", 1, writeable=True, onchangecallback=self._on_heat_step)
        svc.add_path(f"{p}/Settings/DimmingMax", 2)
        svc.add_path(f"{p}/Settings/Labels", ["Off", "Eco", "High"])

        # 2. Room temperature setpoint (5-30 C, shows live room temp)
        p = self._add_switch_common(svc, "room_setpoint", "Room Setpoint", 3, 1 << 3)
        svc.add_path(f"{p}/State", 0)
        svc.add_path(f"{p}/Dimming", 20.0, writeable=True, onchangecallback=self._on_room_setpoint)
        svc.add_path(f"{p}/Measurement", None)
        svc.add_path(f"{p}/Settings/DimmingMin", 5)
        svc.add_path(f"{p}/Settings/DimmingMax", 30)
        svc.add_path(f"{p}/Settings/StepSize", 1)
        svc.add_path(f"{p}/Settings/Decimals", 0)

        # 3. Water stepped switch: Off | 1 Eco · 2 Hot · 3 Boost
        p = self._add_switch_common(svc, "water", "Water (1 Eco · 2 Hot · 3 Boost)", 4, 1 << 4)
        svc.add_path(f"{p}/State", 0, writeable=True, onchangecallback=self._on_water_state)
        svc.add_path(f"{p}/Dimming", 1, writeable=True, onchangecallback=self._on_water_step)
        svc.add_path(f"{p}/Settings/DimmingMax", 3)
        svc.add_path(f"{p}/Settings/Labels", ["Off", "Eco", "Hot", "Boost"])

        # 4. Power source dropdown
        p = self._add_switch_common(svc, "power", "Power Source", 6, 1 << 6)
        svc.add_path(f"{p}/Dimming", 0, writeable=True, onchangecallback=self._on_power_source)
        svc.add_path(f"{p}/Settings/Labels", POWER_LABELS)

        # 5. Vent toggle
        p = self._add_switch_common(svc, "vent", "Vent", 1, 1 << 1)
        svc.add_path(f"{p}/State", 0, writeable=True, onchangecallback=self._on_vent_state)

        # Read-only status indicators (GenericInput)
        self._add_generic_input(svc, "status", "Heater Status", "State", STATUS_LABELS)
        self._add_generic_input(svc, "burner", "Active Burner", "Source", BURNER_LABELS)
        self._add_generic_input(svc, "error", "Heater Error", "Fault", ERROR_LABELS)

        svc.register()
        return svc

    def _create_fairy_service(self):
        LOG.info("Bridge reports fairy lights; adding separate Fairy Lights device")
        svc = VeDbusService("com.victronenergy.switch.fairy_lights", bus=dbus.SystemBus(private=True), register=False)
        svc.add_path("/Mgmt/ProcessName", "dbus_truma.py")
        svc.add_path("/Mgmt/ProcessVersion", "1.0")
        svc.add_path("/Mgmt/Connection", BRIDGE_URL)
        svc.add_path("/DeviceInstance", 103)
        svc.add_path("/ProductId", 0xFFFF)
        svc.add_path("/ProductName", "Fairy Lights")
        svc.add_path("/CustomName", "Fairy Lights", writeable=True)
        svc.add_path("/FirmwareVersion", "")
        svc.add_path("/Connected", 0)
        svc.add_path("/State", 0x100)

        p = self._add_switch_common(svc, "fairy_lights", "Fairy Lights", 11, 1 << 11, group="Fairy Lights")
        svc.add_path(f"{p}/State", 0, writeable=True, onchangecallback=self._on_fairy_state)
        svc.add_path(
            f"{p}/LightControls",
            [35, 60, 100, 0, 0],
            writeable=True,
            onchangecallback=self._on_fairy_color,
        )

        p = self._add_switch_common(svc, "fairy_christmas", "Christmas", 1, 1 << 1, group="Fairy Lights")
        svc.add_path(f"{p}/State", 0, writeable=True, onchangecallback=self._on_fairy_xmas)
        svc.register()
        return svc

    def _http_get(self, path):
        req = urllib.request.Request(f"{BRIDGE_URL}{path}", method="GET")
        with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT) as r:
            return json.loads(r.read().decode("utf-8"))

    def _http_post(self, path, payload):
        body = json.dumps(payload).encode("utf-8")
        req = urllib.request.Request(
            f"{BRIDGE_URL}{path}",
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        try:
            with urllib.request.urlopen(req, timeout=HTTP_TIMEOUT) as r:
                r.read()
            GLib.idle_add(self._poll_once)
            return True
        except Exception as e:
            LOG.warning("POST %s failed: %s", path, e)
            return False

    # ---- D-Bus write callbacks ----

    def _on_heat_state(self, path, value):
        on = bool(int(value))
        fan_high = self.last_heat_step == 2
        if on:
            return self._http_post(
                "/api/control",
                {"heat": True, "target_room_c": self.last_room_target, "fan_high": fan_high},
            )
        return self._http_post("/api/control", {"heat": False})

    def _on_heat_step(self, path, value):
        step = max(1, min(2, int(value)))
        self.last_heat_step = step
        fan_high = step == 2
        return self._http_post(
            "/api/control",
            {"heat": True, "target_room_c": self.last_room_target, "fan_high": fan_high},
        )

    def _on_room_setpoint(self, path, value):
        tc = max(5, min(30, int(round(float(value)))))
        self.last_room_target = tc
        # Positive setpoint turns heat on (preserving "no heat off from freezing")
        return self._http_post("/api/control", {"target_room_c": tc})

    def _on_water_state(self, path, value):
        on = bool(int(value))
        wm = STEP_TO_WATER.get(self.last_water_step, 40) if on else 0
        return self._http_post("/api/control", {"water_mode": wm})

    def _on_water_step(self, path, value):
        step = max(1, min(3, int(value)))
        self.last_water_step = step
        return self._http_post("/api/control", {"water_mode": STEP_TO_WATER[step]})

    def _on_power_source(self, path, value):
        idx = max(0, min(len(POWER_LABELS) - 1, int(value)))
        return self._http_post("/api/control", {"energy_source": idx})

    def _on_vent_state(self, path, value):
        return self._http_post("/api/control", {"vent": bool(int(value))})

    def _on_fairy_state(self, path, value):
        return self._http_post("/api/fairy", {"on": bool(int(value))})

    def _on_fairy_color(self, path, value):
        r, g, b, br = light_controls_to_rgb(value)
        return self._http_post("/api/fairy", {"r": r, "g": g, "b": b, "brightness": br})

    def _on_fairy_xmas(self, path, value):
        return self._http_post("/api/fairy", {"christmas": bool(int(value))})

    # ---- Polling & state sync ----

    def _mark_offline(self):
        if self.online is not False:
            LOG.info("Bridge at %s unreachable (asleep or disconnected)", BRIDGE_URL)
            self.online = False
        self.sw["/Connected"] = 0
        for ch in ("heat", "room_setpoint", "water", "power", "vent"):
            self.sw[f"/SwitchableOutput/{ch}/Status"] = STATUS_DISABLED
        if self.fairy_sw is not None:
            self.fairy_sw["/Connected"] = 0
            self.fairy_sw["/SwitchableOutput/fairy_lights/Status"] = STATUS_DISABLED
            self.fairy_sw["/SwitchableOutput/fairy_christmas/Status"] = STATUS_DISABLED
        self.sw["/GenericInput/status/Value"] = 5  # Offline
        self.sw["/GenericInput/burner/Value"] = 0
        self.sw["/GenericInput/error/Value"] = 0
        self.sw["/GenericInput/error/Status"] = 0
        self.sw["/Alarms/HeaterError"] = 0

        self.temp_room["/Connected"] = 0
        self.temp_room["/Temperature"] = None
        self.temp_room["/Status"] = 1
        self.temp_water["/Connected"] = 0
        self.temp_water["/Temperature"] = None
        self.temp_water["/Status"] = 1

    def _apply_status(self, st):
        if self.online is not True:
            LOG.info("Bridge at %s online (fw=%s, demo=%s)", BRIDGE_URL, st.get("fw", "?"), st.get("demo_mode", False))
            self.online = True

        if (st.get("has_fairy_lights") or "fairy" in st) and self.fairy_sw is None:
            self.fairy_sw = self._create_fairy_service()

        self.last_status = st
        demo = bool(st.get("demo_mode", False))
        lin_ok = bool(st.get("lin_alive", False)) and bool(st.get("has_status", False))
        ctrl_status = STATUS_ON if (lin_ok or demo) else STATUS_DISABLED

        self.sw["/Connected"] = 1
        self.sw["/FirmwareVersion"] = str(st.get("fw", ""))
        self.sw["/CustomName"] = "Truma Combi (DEMO)" if demo else "Truma Combi"

        tgt_room = int(st.get("target_room_c", 0))
        saved_room = int(st.get("last_room_target_c", self.last_room_target))
        if 5 <= tgt_room <= 30:
            self.last_room_target = tgt_room
        elif 5 <= saved_room <= 30:
            self.last_room_target = saved_room

        heating_mode = int(st.get("heating_mode", 0))
        heat_on = tgt_room >= 5
        if heat_on:
            self.last_heat_step = 2 if heating_mode == 10 else 1

        self.sw["/SwitchableOutput/heat/State"] = 1 if heat_on else 0
        self.sw["/SwitchableOutput/heat/Dimming"] = self.last_heat_step
        self.sw["/SwitchableOutput/heat/Status"] = ctrl_status

        self.sw["/SwitchableOutput/room_setpoint/State"] = 1 if heat_on else 0
        self.sw["/SwitchableOutput/room_setpoint/Dimming"] = float(self.last_room_target)
        room_valid = bool(st.get("room_temp_valid", False))
        room_c = round(float(st.get("room_temp_c", 0.0)), 1) if room_valid else None
        self.sw["/SwitchableOutput/room_setpoint/Measurement"] = room_c
        self.sw["/SwitchableOutput/room_setpoint/Status"] = ctrl_status

        tgt_water = int(st.get("target_water_c", 0))
        water_on = tgt_water in WATER_STEPS
        if water_on:
            self.last_water_step = WATER_STEPS[tgt_water]
        self.sw["/SwitchableOutput/water/State"] = 1 if water_on else 0
        self.sw["/SwitchableOutput/water/Dimming"] = self.last_water_step
        self.sw["/SwitchableOutput/water/Status"] = ctrl_status

        mix = int(st.get("energy_mix", 1))
        el_w = int(st.get("el_power_w", 0))
        self.sw["/SwitchableOutput/power/Dimming"] = energy_to_idx(mix, el_w)
        self.sw["/SwitchableOutput/power/Status"] = ctrl_status

        bits = st.get("status") or {}
        vent_on = bool(bits.get("vent", tgt_room < 5 and heating_mode != 0))
        self.sw["/SwitchableOutput/vent/State"] = 1 if vent_on else 0
        self.sw["/SwitchableOutput/vent/Status"] = ctrl_status

        err = bool(bits.get("error", int(st.get("error_code", 0)) != 0 or int(st.get("operating_status", 0)) == 1))
        is_heating = bool(bits.get("heating", False))
        at_temp = bool(bits.get("at_temp", False))
        on_gas = bool(bits.get("on_gas", False))
        on_elec = bool(bits.get("on_electric", False))

        if not (lin_ok or demo):
            st_idx = 5  # Offline
        elif err:
            st_idx = 4  # Error
        elif demo:
            if is_heating:
                st_idx = 7  # Demo: Heating
            elif at_temp:
                st_idx = 8  # Demo: At Temp
            elif vent_on:
                st_idx = 9  # Demo: Venting
            else:
                st_idx = 6  # Demo: Idle
        else:
            if is_heating:
                st_idx = 1  # Heating
            elif at_temp:
                st_idx = 2  # At Temp
            elif vent_on:
                st_idx = 3  # Venting
            else:
                st_idx = 0  # Idle

        if on_gas and on_elec:
            burner_idx = 3  # Mix
        elif on_gas:
            burner_idx = 1  # Gas
        elif on_elec:
            burner_idx = 2  # Electric
        else:
            burner_idx = 0  # Off

        self.sw["/GenericInput/status/Value"] = st_idx
        self.sw["/GenericInput/status/Status"] = 1 if err else 0
        self.sw["/GenericInput/burner/Value"] = burner_idx
        self.sw["/GenericInput/error/Value"] = 1 if err else 0
        self.sw["/GenericInput/error/Status"] = 1 if err else 0
        self.sw["/State"] = 0x103 if err else 0x100
        self.sw["/Alarms/HeaterError"] = 2 if err else 0

        if self.fairy_sw is not None:
            self.fairy_sw["/Connected"] = 1
            self.fairy_sw["/FirmwareVersion"] = str(st.get("fw", ""))
            fairy = st.get("fairy") or {}
            self.fairy_sw["/SwitchableOutput/fairy_lights/State"] = 1 if fairy.get("on") else 0
            self.fairy_sw["/SwitchableOutput/fairy_lights/LightControls"] = rgb_to_light_controls(
                fairy.get("r", 255),
                fairy.get("g", 180),
                fairy.get("b", 100),
                fairy.get("brightness", 100),
            )
            self.fairy_sw["/SwitchableOutput/fairy_lights/Status"] = STATUS_ON
            self.fairy_sw["/SwitchableOutput/fairy_christmas/State"] = 1 if fairy.get("christmas") else 0
            self.fairy_sw["/SwitchableOutput/fairy_christmas/Status"] = STATUS_ON

        # Temperature services
        self.temp_room["/Connected"] = 1
        self.temp_room["/CustomName"] = "Truma Room (DEMO)" if demo else "Truma Room"
        self.temp_room["/Temperature"] = room_c
        self.temp_room["/Status"] = 0 if room_valid else 1

        water_valid = bool(st.get("water_temp_valid", False))
        water_c = round(float(st.get("water_temp_c", 0.0)), 1) if water_valid else None
        self.temp_water["/Connected"] = 1
        self.temp_water["/CustomName"] = "Truma Water (DEMO)" if demo else "Truma Water"
        self.temp_water["/Temperature"] = water_c
        self.temp_water["/Status"] = 0 if water_valid else 1

    def _poll_once(self):
        try:
            st = self._http_get("/api/status")
            self._apply_status(st)
        except Exception:
            self._mark_offline()
        return False

    def poll(self):
        self._poll_once()
        return True


def main():
    dbus.mainloop.glib.DBusGMainLoop(set_as_default=True)
    bus = dbus.SystemBus()
    driver = TrumaDbusDriver(bus)
    driver.poll()
    GLib.timeout_add(POLL_MS, driver.poll)

    loop = GLib.MainLoop()

    def _stop(*_args):
        loop.quit()

    signal.signal(signal.SIGTERM, _stop)
    signal.signal(signal.SIGINT, _stop)
    LOG.info("truma-victron-dbus started (bridge=%s, poll=%dms)", BRIDGE_URL, POLL_MS)
    loop.run()


if __name__ == "__main__":
    main()
