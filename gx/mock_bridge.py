#!/usr/bin/env python3
"""Mock HTTP bridge implementing the esp_truma_victron JSON API for testing."""

import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

PORT = int(os.environ.get("MOCK_PORT", "18080"))
HOST = os.environ.get("MOCK_HOST", "127.0.0.1")
WITH_FAIRY = os.environ.get("MOCK_FAIRY", "1") == "1"

LOCK = threading.Lock()
STATE = {
    "lin_alive": True,
    "cp_plus_registered": True,
    "has_status": True,
    "has_clock": True,
    "room_temp_valid": True,
    "room_temp_c": 18.5,
    "water_temp_valid": True,
    "water_temp_c": 28.0,
    "target_room_c": 20,
    "last_room_target_c": 20,
    "target_water_c": 40,
    "heating_mode": 1,
    "energy_mix": 1,
    "el_power_w": 0,
    "operating_status": 5,
    "error_code": 0,
    "clock_h": 19,
    "clock_m": 30,
    "rx_frames": 100,
    "tx_frames": 10,
    "temp_unit": "C",
    "gx_mode": "dbus",
    "demo_mode": True,
    "fw": "mock-1.0",
    "has_fairy_lights": WITH_FAIRY,
    "fairy": {"on": False, "r": 255, "g": 180, "b": 80, "brightness": 100, "christmas": False},
}


def compute_status():
    st = dict(STATE)
    tgt = st["target_room_c"]
    op = st["operating_status"]
    heating = tgt >= 5 and op >= 4 and not (st["room_temp_valid"] and st["room_temp_c"] >= tgt)
    at_temp = tgt >= 5 and st["room_temp_valid"] and st["room_temp_c"] >= tgt
    vent = tgt < 5 and st["heating_mode"] != 0
    idle = tgt < 5 and st["heating_mode"] == 0
    err = st["error_code"] != 0 or op == 1
    on_gas = op >= 4 and st["energy_mix"] in (1, 3)
    on_elec = op >= 4 and st["energy_mix"] in (2, 3)
    st["status"] = {
        "error": err,
        "heating": heating,
        "at_temp": at_temp,
        "idle": idle,
        "vent": vent,
        "on_gas": on_gas,
        "on_electric": on_elec,
    }
    if not WITH_FAIRY:
        st.pop("fairy", None)
    return st


def sim_loop():
    while True:
        time.sleep(1.0)
        with LOCK:
            tgt = STATE["target_room_c"]
            if tgt >= 5 and STATE["room_temp_c"] < tgt:
                STATE["room_temp_c"] = round(min(tgt, STATE["room_temp_c"] + (0.25 if STATE["heating_mode"] == 10 else 0.15)), 1)
            elif STATE["room_temp_c"] > 16.0:
                STATE["room_temp_c"] = round(max(16.0, STATE["room_temp_c"] - 0.02), 1)
            wtgt = {40: 40.0, 60: 60.0, 200: 60.0}.get(STATE["target_water_c"], 0.0)
            if wtgt > 0 and STATE["water_temp_c"] < wtgt:
                STATE["water_temp_c"] = round(min(wtgt, STATE["water_temp_c"] + 0.5), 1)
            elif STATE["water_temp_c"] > 22.0:
                STATE["water_temp_c"] = round(max(22.0, STATE["water_temp_c"] - 0.02), 1)
            if (tgt >= 5 and STATE["room_temp_c"] < tgt) or (wtgt > 0 and STATE["water_temp_c"] < wtgt):
                STATE["operating_status"] = 5
            elif tgt >= 5 or wtgt > 0 or STATE["heating_mode"] != 0:
                STATE["operating_status"] = 2
            else:
                STATE["operating_status"] = 0


class Handler(BaseHTTPRequestHandler):
    def log_message(self, fmt, *args):
        pass

    def _send(self, code, obj):
        body = json.dumps(obj).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        if self.path == "/api/status":
            with LOCK:
                self._send(200, compute_status())
        else:
            self._send(404, {"error": "not found"})

    def do_POST(self):
        ln = int(self.headers.get("Content-Length", "0"))
        body = json.loads(self.rfile.read(ln).decode("utf-8")) if ln else {}
        with LOCK:
            if self.path == "/api/control":
                if "heat" in body or "target_room_c" in body:
                    tc = int(body.get("target_room_c", STATE["last_room_target_c"]))
                    if 5 <= tc <= 30:
                        STATE["last_room_target_c"] = tc
                    on = bool(body["heat"]) if "heat" in body else (tc >= 5)
                    if on:
                        STATE["target_room_c"] = max(5, min(30, tc))
                        if "fan_high" in body:
                            STATE["heating_mode"] = 10 if body["fan_high"] else 1
                        elif STATE["heating_mode"] == 0:
                            STATE["heating_mode"] = 1
                    else:
                        STATE["target_room_c"] = 0
                        STATE["heating_mode"] = 0
                if "water_mode" in body:
                    STATE["target_water_c"] = int(body["water_mode"])
                if "fan_high" in body and "heat" not in body and "target_room_c" not in body:
                    STATE["heating_mode"] = 10 if body["fan_high"] else 1
                if "vent" in body:
                    STATE["target_room_c"] = 0
                    STATE["heating_mode"] = 1 if body["vent"] else 0
                if "energy_source" in body:
                    idx = int(body["energy_source"])
                    tbl = [(1, 0), (3, 900), (3, 1800), (2, 900), (2, 1800)]
                    STATE["energy_mix"], STATE["el_power_w"] = tbl[max(0, min(4, idx))]
                self._send(200, {"ok": True})
            elif self.path == "/api/fairy":
                f = STATE["fairy"]
                if "christmas" in body:
                    f["christmas"] = bool(body["christmas"])
                    if f["christmas"]:
                        f["on"] = True
                elif "r" in body and "g" in body and "b" in body:
                    f["r"] = int(body["r"])
                    f["g"] = int(body["g"])
                    f["b"] = int(body["b"])
                    if "brightness" in body:
                        f["brightness"] = int(body["brightness"])
                    f["christmas"] = False
                    f["on"] = True
                elif "on" in body:
                    f["on"] = bool(body["on"])
                self._send(200, {"ok": True})
            else:
                self._send(404, {"error": "not found"})


if __name__ == "__main__":
    threading.Thread(target=sim_loop, daemon=True).start()
    print(f"Mock bridge listening on http://{HOST}:{PORT}", flush=True)
    ThreadingHTTPServer((HOST, PORT), Handler).serve_forever()
