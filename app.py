import csv
import io
import json
import math
import os
import random
import re
import threading
import time
from collections import deque
from datetime import datetime

from flask import Flask, Response, jsonify, request, send_from_directory
import serial
from serial.tools import list_ports

BASE_DIR = os.path.dirname(os.path.abspath(__file__))
THRESHOLDS_FILE = os.path.join(BASE_DIR, "thresholds.json")

DEFAULT_THRESHOLDS = {
    "gas_warn": 0.5,        # Unused in DIGITAL mode
    "gas_crit": 1.0,        # 1 = Smoke/Gas detected on MQ-2 DO
    "dist_warn": 50.0,      # HC-SR04 warning distance in cm (<= value)
    "dist_crit": 20.0,      # HC-SR04 critical intrusion distance in cm (<= value)
    "gas_unit": "DIGITAL",  # "DIGITAL", "ADC", or "ppm"
}

VALID_GAS_UNITS = ("DIGITAL", "ADC", "ppm")

app = Flask(__name__)

# ---- Shared Thread-Safe State ----
state_lock = threading.Lock()


def load_thresholds():
    if os.path.exists(THRESHOLDS_FILE):
        try:
            with open(THRESHOLDS_FILE, "r", encoding="utf-8") as f:
                saved = json.load(f)
            merged = DEFAULT_THRESHOLDS.copy()
            for key in DEFAULT_THRESHOLDS:
                if key in saved:
                    if key == "gas_unit":
                        unit = str(saved[key]).strip()
                        merged[key] = unit if unit in VALID_GAS_UNITS else "DIGITAL"
                    else:
                        merged[key] = float(saved[key])
            return merged
        except Exception:
            pass
    return DEFAULT_THRESHOLDS.copy()


def save_thresholds(data):
    try:
        with open(THRESHOLDS_FILE, "w", encoding="utf-8") as f:
            json.dump(data, f, indent=2)
    except Exception as exc:
        print(f"[WARN] Could not save thresholds.json: {exc}")


thresholds = load_thresholds()

serial_cfg = {
    "port": "AUTO",
    "baud": 115200,
    "enabled": True,
    "reconnect": False,
}

latest = {
    "gas": None,
    "dist": None,
    "raw": "",
    "ts": None,
    "seq": 0,
    "connected": False,
    "port": None,
    "baud": 115200,
    "error": "Waiting for STM32 board...",
}

sim_state = {
    "enabled": False,
    "scenario": "auto",     # auto, normal, gas_warn, gas_crit, dist_crit, both_crit
    "tick": 0,
}

history = deque(maxlen=120)
events = deque(maxlen=150)
last_status_pair = ("OFFLINE", "OFFLINE")


# ---- Parsing & Alert Evaluation ----
GAS_KV_RE = re.compile(
    r"\b(?:gas(?:\s*(?:value|level|adc))?|mq[\s_-]?2|smoke|adc|ppm|g)\s*[:=]\s*(\d+(?:\.\d+)?)"
    r"|\b(?:gas(?:\s*(?:value|level|adc))?|mq[\s_-]?2|smoke)\s+(\d+(?:\.\d+)?)",
    re.IGNORECASE,
)
DIST_KV_RE = re.compile(
    r"\b(?:dist(?:ance)?(?:\s*cm)?|hc[\s_-]?sr04|ultrasonic|d)\s*[:=]\s*(\d+(?:\.\d+)?)"
    r"|\b(?:dist(?:ance)?|hc[\s_-]?sr04|ultrasonic)\s+(\d+(?:\.\d+)?)",
    re.IGNORECASE,
)
CSV_PAIR_RE = re.compile(r"^\s*(\d+(?:\.\d+)?)\s*[,;\s]\s*(\d+(?:\.\d+)?)\s*$")


def parse_sensor_line(line: str):
    """Accepts JSON, key:value pairs (GAS:1,DIST:45.2), or plain CSV (1,45.2)."""
    text = line.strip()
    if not text:
        return None, None

    # 1) JSON format: {"gas": 1, "dist": 32.5}
    if text.startswith("{") and text.endswith("}"):
        try:
            obj = json.loads(text)
            low = {str(k).lower(): v for k, v in obj.items()}
            gas = None
            dist = None
            for k in ("gas", "mq2", "mq_2", "gas_value", "gas_adc", "smoke", "ppm", "adc"):
                if k in low:
                    gas = float(low[k])
                    break
            for k in ("dist", "distance", "distance_cm", "dist_cm", "ultrasonic", "hcsr04"):
                if k in low:
                    dist = float(low[k])
                    break
            if gas is not None or dist is not None:
                return gas, dist
        except Exception:
            pass

    # 2) Key-value format: GAS:1,DIST:32.5  or  MQ2=1 Distance=32.5 cm
    gas = None
    dist = None
    mg = GAS_KV_RE.search(text)
    if mg:
        val = mg.group(1) or mg.group(2)
        if val is not None:
            gas = float(val)
    md = DIST_KV_RE.search(text)
    if md:
        val = md.group(1) or md.group(2)
        if val is not None:
            dist = float(val)
    if gas is not None or dist is not None:
        return gas, dist

    # 3) Plain two-number CSV/space format: 1,32.5
    mc = CSV_PAIR_RE.match(text)
    if mc:
        return float(mc.group(1)), float(mc.group(2))

    return None, None


def evaluate_status(gas, dist, thr):
    if gas is None:
        gas_level = "OFFLINE"
    elif thr.get("gas_unit") == "DIGITAL":
        gas_level = "CRITICAL" if gas >= 1 else "NORMAL"
    elif gas >= thr["gas_crit"]:
        gas_level = "CRITICAL"
    elif gas >= thr["gas_warn"]:
        gas_level = "WARNING"
    else:
        gas_level = "NORMAL"

    # HC-SR04 often emits 0 on timeout/no-echo, so only trigger alerts when dist > 0.
    if dist is None:
        dist_level = "OFFLINE"
    elif 0 < dist <= thr["dist_crit"]:
        dist_level = "CRITICAL"
    elif 0 < dist <= thr["dist_warn"]:
        dist_level = "WARNING"
    else:
        dist_level = "NORMAL"

    if "CRITICAL" in (gas_level, dist_level):
        overall = "CRITICAL"
    elif "WARNING" in (gas_level, dist_level):
        overall = "WARNING"
    elif gas_level == "OFFLINE" and dist_level == "OFFLINE":
        overall = "OFFLINE"
    else:
        overall = "NORMAL"

    return gas_level, dist_level, overall


def add_event(source: str, severity: str, gas, dist, message: str):
    events.appendleft({
        "ts": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
        "source": source,
        "severity": severity,
        "gas": round(gas, 1) if gas is not None else None,
        "dist": round(dist, 1) if dist is not None else None,
        "message": message,
    })


def record_sample(gas, dist, raw_line: str):
    global last_status_pair
    now_str = datetime.now().strftime("%H:%M:%S")
    unit = thresholds["gas_unit"]

    if gas is not None:
        latest["gas"] = round(gas, 1)
    if dist is not None:
        latest["dist"] = round(dist, 1)

    latest["raw"] = raw_line
    latest["ts"] = now_str
    latest["seq"] += 1

    history.append({
        "ts": now_str,
        "gas": latest["gas"],
        "dist": latest["dist"],
    })

    gas_lvl, dist_lvl, _ = evaluate_status(latest["gas"], latest["dist"], thresholds)
    prev_gas, prev_dist = last_status_pair

    if gas_lvl != prev_gas and gas_lvl != "OFFLINE":
        if gas_lvl == "CRITICAL":
            msg = (
                "DANGER: Smoke / gas detected (MQ-2 DO triggered)!"
                if unit == "DIGITAL"
                else f"Gas leak detected ({latest['gas']} {unit} >= {thresholds['gas_crit']} {unit})"
            )
            add_event("MQ-2 Gas", "CRITICAL", latest["gas"], latest["dist"], msg)
        elif gas_lvl == "WARNING":
            add_event(
                "MQ-2 Gas",
                "WARNING",
                latest["gas"],
                latest["dist"],
                f"Elevated gas level ({latest['gas']} {unit} >= {thresholds['gas_warn']} {unit})",
            )
        elif prev_gas in ("WARNING", "CRITICAL"):
            msg = (
                "Air clear again (MQ-2 DO reset)"
                if unit == "DIGITAL"
                else "Gas reading returned to normal"
            )
            add_event("MQ-2 Gas", "NORMAL", latest["gas"], latest["dist"], msg)

    if dist_lvl != prev_dist and dist_lvl != "OFFLINE":
        if dist_lvl == "CRITICAL":
            add_event(
                "HC-SR04",
                "CRITICAL",
                latest["gas"],
                latest["dist"],
                f"Proximity intrusion ({latest['dist']} cm <= {thresholds['dist_crit']} cm)",
            )
        elif dist_lvl == "WARNING":
            add_event(
                "HC-SR04",
                "WARNING",
                latest["gas"],
                latest["dist"],
                f"Object approaching pipeline ({latest['dist']} cm <= {thresholds['dist_warn']} cm)",
            )
        elif prev_dist in ("WARNING", "CRITICAL"):
            add_event("HC-SR04", "NORMAL", latest["gas"], latest["dist"], "Perimeter clear again")

    last_status_pair = (gas_lvl, dist_lvl)


# ---- Serial Auto-Detection & Background Threads ----
active_ser = None
serial_write_lock = threading.Lock()


def pick_stm32_port():
    ports = list(list_ports.comports())
    if not ports:
        return None
    preferred_keys = ("stm", "stlink", "st-link", "stmicroelectronics", "ch340", "cp210", "usb serial")
    for p in ports:
        text = f"{p.description} {p.manufacturer or ''} {p.hwid}".lower()
        if any(k in text for k in preferred_keys):
            return p.device
    for p in ports:
        if "bluetooth" not in f"{p.description} {p.hwid}".lower():
            return p.device
    return ports[0].device


def close_serial():
    global active_ser
    with serial_write_lock:
        if active_ser is not None:
            try:
                active_ser.close()
            except Exception:
                pass
            active_ser = None


def send_thresholds_to_board(thr):
    """Optional downstream notify for STM32 firmware that parses THR: lines."""
    cmd = f"THR:{thr['gas_warn']:.0f},{thr['gas_crit']:.0f},{thr['dist_warn']:.1f},{thr['dist_crit']:.1f}\r\n"
    with serial_write_lock:
        if active_ser is not None and active_ser.is_open:
            try:
                active_ser.write(cmd.encode("ascii"))
            except Exception:
                pass


def serial_worker():
    global active_ser
    while True:
        with state_lock:
            enabled = serial_cfg["enabled"]
            req_port = serial_cfg["port"]
            req_baud = serial_cfg["baud"]
            need_reconnect = serial_cfg["reconnect"]
            sim_on = sim_state["enabled"]
            if need_reconnect:
                serial_cfg["reconnect"] = False

        if need_reconnect or not enabled:
            close_serial()
            if not enabled:
                with state_lock:
                    latest["connected"] = False
                    latest["port"] = None
                    if not sim_on:
                        latest["error"] = "Disconnected by user"
                time.sleep(0.25)
                continue

        if active_ser is None or not active_ser.is_open:
            target = pick_stm32_port() if req_port == "AUTO" else req_port
            if not target:
                with state_lock:
                    latest["connected"] = False
                    latest["port"] = None
                    if not sim_on:
                        latest["error"] = "No COM port found. Plug in NUCLEO-F103RB or enable Simulation."
                time.sleep(1.0)
                continue

            try:
                ser = serial.Serial(target, req_baud, timeout=0.5, write_timeout=0.5)
                with serial_write_lock:
                    active_ser = ser
                with state_lock:
                    latest["connected"] = True
                    latest["port"] = target
                    latest["baud"] = req_baud
                    latest["error"] = ""
                    add_event(
                        "System",
                        "NORMAL",
                        latest["gas"],
                        latest["dist"],
                        f"Connected to {target} @ {req_baud} baud",
                    )
            except Exception as exc:
                with state_lock:
                    latest["connected"] = False
                    latest["port"] = None
                    if not sim_on:
                        latest["error"] = f"Cannot open {target}: {exc}"
                time.sleep(1.5)
                continue

        try:
            raw_bytes = active_ser.readline()
            if not raw_bytes:
                continue
            line = raw_bytes.decode("utf-8", errors="ignore").strip()
            if not line:
                continue

            with state_lock:
                if sim_state["enabled"]:
                    continue
                gas, dist = parse_sensor_line(line)
                if gas is not None or dist is not None:
                    record_sample(gas, dist, line)
                else:
                    latest["raw"] = line
        except Exception as exc:
            close_serial()
            with state_lock:
                latest["connected"] = False
                latest["port"] = None
                if not sim_state["enabled"]:
                    latest["error"] = f"Serial connection lost: {exc}"
            time.sleep(1.0)


def simulation_worker():
    while True:
        time.sleep(0.5)
        with state_lock:
            if not sim_state["enabled"]:
                continue
            sim_state["tick"] += 1
            t = sim_state["tick"]
            sc = sim_state["scenario"]
            thr = thresholds

            if sc == "normal":
                gas = thr["gas_warn"] * 0.45 + random.uniform(-45, 45)
                dist = max(thr["dist_warn"] * 1.9 + random.uniform(-12, 12), 10)
            elif sc == "gas_warn":
                gas = (thr["gas_warn"] + thr["gas_crit"]) * 0.5 + random.uniform(-60, 60)
                dist = thr["dist_warn"] * 1.8 + random.uniform(-10, 10)
            elif sc == "gas_crit":
                gas = thr["gas_crit"] * 1.2 + random.uniform(-80, 120)
                dist = thr["dist_warn"] * 1.8 + random.uniform(-8, 8)
            elif sc == "dist_crit":
                gas = thr["gas_warn"] * 0.45 + random.uniform(-40, 40)
                dist = max(thr["dist_crit"] * 0.65 + random.uniform(-2.5, 2.5), 3.0)
            elif sc == "both_crit":
                gas = thr["gas_crit"] * 1.28 + random.uniform(-90, 90)
                dist = max(thr["dist_crit"] * 0.55 + random.uniform(-2.0, 2.0), 3.0)
            else:
                # Auto cycle: normal -> proximity warn -> intrusion -> smoke/gas -> normal
                phase = t % 48
                if phase < 14:
                    gas = thr["gas_warn"] * 0.45 + 60 * math.sin(t * 0.4) + random.uniform(-25, 25)
                    dist = thr["dist_warn"] * 2.0 + random.uniform(-10, 10)
                elif phase < 24:
                    gas = thr["gas_warn"] * 0.5 + random.uniform(-30, 30)
                    dist = max(thr["dist_warn"] * 0.72 + random.uniform(-4, 4), 22)
                elif phase < 32:
                    gas = thr["gas_warn"] * 0.55 + random.uniform(-30, 30)
                    dist = max(thr["dist_crit"] * 0.6 + random.uniform(-2, 2), 4)
                elif phase < 42:
                    gas = thr["gas_crit"] * 1.2 + random.uniform(-70, 90)
                    dist = thr["dist_warn"] * 1.6 + random.uniform(-8, 8)
                else:
                    gas = thr["gas_warn"] * 0.42 + random.uniform(-30, 30)
                    dist = thr["dist_warn"] * 1.9 + random.uniform(-8, 8)

            if thr.get("gas_unit") == "DIGITAL":
                gas = 1.0 if (
                    sc in ("gas_warn", "gas_crit", "both_crit")
                    or (sc == "auto" and 32 <= (t % 48) < 42)
                ) else 0.0

            gas = max(0.0, gas)
            dist = max(1.0, min(400.0, dist))
            raw = f"SIM GAS:{gas:.0f},DIST:{dist:.1f}"
            record_sample(gas, dist, raw)


# ---- HTTP Routes ----
@app.route("/")
def index():
    return send_from_directory(BASE_DIR, "index.html")


@app.route("/api/data")
def api_data():
    with state_lock:
        thr = thresholds.copy()
        gas_lvl, dist_lvl, overall = evaluate_status(latest["gas"], latest["dist"], thr)
        payload = {
            **latest,
            "gas_level": gas_lvl,
            "dist_level": dist_lvl,
            "overall_level": overall,
            "sim_mode": sim_state["enabled"],
            "sim_scenario": sim_state["scenario"],
            "thresholds": thr,
            "history": list(history),
            "events": list(events)[:40],
        }
    return jsonify(payload)


@app.route("/api/ports")
def api_ports():
    items = [
        {"device": p.device, "description": p.description}
        for p in list_ports.comports()
    ]
    return jsonify({"ports": items})


@app.route("/api/connect", methods=["POST"])
def api_connect():
    body = request.get_json(silent=True) or {}
    port = str(body.get("port", "AUTO")).strip() or "AUTO"
    try:
        baud = int(body.get("baud", 115200))
    except ValueError:
        return jsonify({"ok": False, "error": "Invalid baud rate"}), 400

    with state_lock:
        sim_state["enabled"] = False
        serial_cfg["port"] = port
        serial_cfg["baud"] = baud
        serial_cfg["enabled"] = True
        serial_cfg["reconnect"] = True
        latest["error"] = f"Connecting to {port}..."
    return jsonify({"ok": True})


@app.route("/api/disconnect", methods=["POST"])
def api_disconnect():
    with state_lock:
        serial_cfg["enabled"] = False
        serial_cfg["reconnect"] = True
        latest["connected"] = False
        latest["port"] = None
        latest["error"] = "Disconnected by user"
    return jsonify({"ok": True})


@app.route("/api/thresholds", methods=["GET", "POST"])
def api_thresholds():
    if request.method == "GET":
        with state_lock:
            return jsonify(thresholds.copy())

    body = request.get_json(silent=True) or {}
    try:
        gas_unit = str(body.get("gas_unit", "DIGITAL")).strip()
        if gas_unit not in VALID_GAS_UNITS:
            gas_unit = "DIGITAL"
        if gas_unit == "DIGITAL":
            gas_warn = 0.5
            gas_crit = 1.0
        else:
            gas_warn = float(body["gas_warn"])
            gas_crit = float(body["gas_crit"])
        dist_warn = float(body["dist_warn"])
        dist_crit = float(body["dist_crit"])
    except (KeyError, ValueError, TypeError):
        return jsonify({"ok": False, "error": "All threshold fields must be valid numbers."}), 400

    if gas_unit != "DIGITAL" and (gas_warn < 0 or gas_crit <= gas_warn):
        return jsonify({"ok": False, "error": "Gas Warning must be lower than Gas Critical."}), 400
    if dist_crit <= 0 or dist_warn <= dist_crit:
        return jsonify({"ok": False, "error": "Critical Distance must be greater than 0 and lower than Warning Distance."}), 400

    updated = {
        "gas_warn": gas_warn,
        "gas_crit": gas_crit,
        "dist_warn": dist_warn,
        "dist_crit": dist_crit,
        "gas_unit": gas_unit,
    }

    with state_lock:
        thresholds.update(updated)
        save_thresholds(thresholds)
        msg = (
            f"Thresholds updated: MQ-2 DIGITAL (Dist {dist_crit:.0f}/{dist_warn:.0f} cm)"
            if gas_unit == "DIGITAL"
            else f"Thresholds updated (Gas {gas_warn:.0f}/{gas_crit:.0f} {gas_unit}, Dist {dist_crit:.0f}/{dist_warn:.0f} cm)"
        )
        add_event("Settings", "NORMAL", latest["gas"], latest["dist"], msg)

    send_thresholds_to_board(updated)
    return jsonify({"ok": True, "thresholds": updated})


@app.route("/api/simulate", methods=["POST"])
def api_simulate():
    body = request.get_json(silent=True) or {}
    with state_lock:
        if "enabled" in body:
            enabled = bool(body["enabled"])
            sim_state["enabled"] = enabled
            if enabled:
                sim_state["tick"] = 0
                latest["error"] = ""
                add_event("System", "NORMAL", latest["gas"], latest["dist"], "Simulation mode enabled")
            else:
                add_event("System", "NORMAL", latest["gas"], latest["dist"], "Simulation mode disabled")
                if not latest["connected"]:
                    latest["error"] = "Waiting for STM32 board..."
        if "scenario" in body and body["scenario"] in (
            "auto", "normal", "gas_warn", "gas_crit", "dist_crit", "both_crit"
        ):
            sim_state["scenario"] = body["scenario"]
        return jsonify({"ok": True, "sim_mode": sim_state["enabled"], "scenario": sim_state["scenario"]})


@app.route("/api/acknowledge", methods=["POST"])
def api_acknowledge():
    with state_lock:
        gas_lvl, dist_lvl, overall = evaluate_status(latest["gas"], latest["dist"], thresholds)
        add_event(
            "Operator",
            overall if overall in ("WARNING", "CRITICAL") else "NORMAL",
            latest["gas"],
            latest["dist"],
            f"Alert acknowledged & silenced (Gas: {gas_lvl}, Proximity: {dist_lvl})",
        )
    return jsonify({"ok": True})


@app.route("/api/events/clear", methods=["POST"])
def api_events_clear():
    with state_lock:
        events.clear()
    return jsonify({"ok": True})


@app.route("/api/export_csv")
def api_export_csv():
    buf = io.StringIO()
    writer = csv.writer(buf)
    writer.writerow(["Timestamp", "Source", "Severity", "Gas_Reading", "Distance_cm", "Message"])
    with state_lock:
        for ev in reversed(events):
            writer.writerow([
                ev["ts"],
                ev["source"],
                ev["severity"],
                "" if ev["gas"] is None else ev["gas"],
                "" if ev["dist"] is None else ev["dist"],
                ev["message"],
            ])
    return Response(
        buf.getvalue(),
        mimetype="text/csv",
        headers={"Content-Disposition": "attachment; filename=pipeline_surveillance_log.csv"},
    )


if __name__ == "__main__":
    threading.Thread(target=serial_worker, daemon=True).start()
    threading.Thread(target=simulation_worker, daemon=True).start()
    print("=" * 60)
    print("Remote Pipeline Safety Surveillance Station (MQ-2 DIGITAL)")
    print("Open http://127.0.0.1:5000 in your browser")
    print("=" * 60)
    app.run(host="127.0.0.1", port=5000, debug=False, use_reloader=False, threaded=True)