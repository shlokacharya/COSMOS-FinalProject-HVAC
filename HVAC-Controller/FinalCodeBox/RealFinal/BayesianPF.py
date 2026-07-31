"""
Two-room Bayesian HVAC controller -- runs entirely on your PC.
Faithfully ported from the ESP32 v2 sketch's logic:
  - Real Beta-prior Bayesian model (not naive 50/50 defaults)
  - Forgetting factor that decays toward the PRIOR, not toward zero
  - Real-check-in-gated ultrasonic authorization (motion alone can't start a room)
  - Two-hour motion hold, 30-minute pre-start window
  - Main servo (80/35/60) + Room B split servo (80/35/60) logic
  - Local dashboard at http://localhost:8080

Install once:
    pip install paho-mqtt certifi flask

Fill in your real HiveMQ credentials below before running.
"""

import os
import json
import time
import threading
import certifi
import paho.mqtt.client as mqtt
from flask import Flask, jsonify, Response, request, redirect

# --- YOUR REAL HiveMQ Cloud credentials ---
MQTT_HOST = "f13d1564bf5e4815830680c86f6f5ffe.s1.eu.hivemq.cloud"
MQTT_PORT = 8883
MQTT_USER = "Derek"
MQTT_PASS = "DerekLovesForest"

CHECKIN_TOPIC = "hvac/checkin"
ZONE1_TOPIC = "hvac/ultrasonic/zone1"   # Room B left
ZONE2_TOPIC = "hvac/ultrasonic/zone2"   # Room B right
ZONE3_TOPIC = "hvac/ultrasonic/zone3"   # Room A
MAIN_SERVO_TOPIC = "hvac/servo/main"
ROOMB_SERVO_TOPIC = "hvac/servo/roomB"
AC_TOPIC = "hvac/ac"
FEEDFORWARD_TOPIC = "hvac/peltier/feedforward"
TARGET_TEMP_TOPIC = "hvac/peltier/target_temp"
PELTIER_DUTY_TOPIC = "hvac/peltier/duty"
KP_TOPIC = "hvac/peltier/kp"
KI_TOPIC = "hvac/peltier/ki"
KD_TOPIC = "hvac/peltier/kd"
ROOM1_TEMP_TOPIC = "hvac/temp/room1"
ROOM2_TEMP_TOPIC = "hvac/temp/room2"

# ---------------------------------------------------------------------------
# Configuration -- matches the ESP32 sketch's constants exactly
# ---------------------------------------------------------------------------
ROOM_A, ROOM_B = "A", "B"
ROOMS = [ROOM_A, ROOM_B]
ROOM_NAMES = {ROOM_A: "Room A", ROOM_B: "Room B"}

SLOTS_PER_DAY = 48
SECONDS_PER_SLOT = 5          # matches REAL_MILLISECONDS_PER_SLOT = 5000
MINUTES_PER_SLOT = 30
INITIAL_TRAINING_DAYS = 5

MOTION_ROOM_HOLD_MINUTES = 120    # 20 real seconds at current clock speed
PRESTART_HOLD_MINUTES = 30
NO_MOVEMENT_TIMEOUT_MINUTES = 120 # movement resets this timer

PRIOR_PROBABILITY = 0.05
PRIOR_STRENGTH = 4.0
PRIOR_ALPHA = PRIOR_PROBABILITY * PRIOR_STRENGTH        # 0.2
PRIOR_BETA = (1.0 - PRIOR_PROBABILITY) * PRIOR_STRENGTH  # 3.8

FORGETTING_FACTOR = 0.90
START_THRESHOLD = 0.20
PRESTART_LEAD_MINUTES = 30

# Updated Servo Angles: 80, 35, 60
SERVO_ROOM_A_ANGLE = 80
SERVO_ROOM_B_ANGLE = 35
SERVO_BOTH_ANGLE = 60

ROOMB_LEFT_ANGLE = 80
ROOMB_RIGHT_ANGLE = 35
ROOMB_BOTH_ANGLE = 60

# ---------------------------------------------------------------------------
# Model state
# ---------------------------------------------------------------------------
model_lock = threading.Lock()
alpha = {room: [PRIOR_ALPHA] * SLOTS_PER_DAY for room in ROOMS}
beta = {room: [PRIOR_BETA] * SLOTS_PER_DAY for room in ROOMS}
completed_days = 0

active_slot_observed = {ROOM_A: False, ROOM_B: False}

# ---------------------------------------------------------------------------
# Simulated clock
# ---------------------------------------------------------------------------
sim_start_time = time.time()
active_absolute_slot = 0

def absolute_slot_now():
    elapsed = time.time() - sim_start_time
    return int(elapsed // SECONDS_PER_SLOT)

def slot_within_day(absolute_slot):
    return absolute_slot % SLOTS_PER_DAY

def simulated_minutes_now():
    return absolute_slot_now() * MINUTES_PER_SLOT

# ---------------------------------------------------------------------------
# Room runtime state
# ---------------------------------------------------------------------------
room_runtime = {
    room: {
        "motion_until_minute": 0,
        "prestart_until_minute": 0,
        "last_prestart_forecast_slot": -1,
        "rfid_confirmed": False,
    }
    for room in ROOMS
}

room_b_left_authorized_occupied = False
room_b_right_authorized_occupied = False

current_main_servo_angle = None
current_roomb_servo_angle = None

checkin_history = []
MAX_HISTORY = 50

MAX_CHART_POINTS = 200
live_peltier_duty = None   
room1_temp_history = []   
room2_temp_history = []

ultrasonic_history = []   
ZONE_LABELS = {"zone1": "Room B left", "zone2": "Room B right", "zone3": "Room A"}
zone_current_state = {"zone1": False, "zone2": False, "zone3": False}

# Baseline PID state variables stored centrally in Python (Default: Kp=100, Ki=0.02, Kd=0)
last_kp = 100.0
last_ki = 0.02
last_kd = 0.0
last_target_temp = 24.5
last_manual_duty = 0
last_delta_temp = None

# ---------------------------------------------------------------------------
# Bayesian model math
# ---------------------------------------------------------------------------
def raw_probability(room, slot):
    total = alpha[room][slot] + beta[room][slot]
    return alpha[room][slot] / total if total > 0 else PRIOR_PROBABILITY

def smoothed_probability(room, slot):
    result = 0.60 * raw_probability(room, slot)
    prev_slot = slot - 1 if slot > 0 else slot
    next_slot = slot + 1 if slot + 1 < SLOTS_PER_DAY else slot
    result += 0.20 * raw_probability(room, prev_slot)
    result += 0.20 * raw_probability(room, next_slot)
    return result

def record_observation(room, slot, arrival_occurred):
    global completed_days
    if completed_days < INITIAL_TRAINING_DAYS:
        if arrival_occurred:
            alpha[room][slot] += 1.0
        else:
            beta[room][slot] += 1.0
        return

    alpha[room][slot] = PRIOR_ALPHA + FORGETTING_FACTOR * (alpha[room][slot] - PRIOR_ALPHA)
    beta[room][slot] = PRIOR_BETA + FORGETTING_FACTOR * (beta[room][slot] - PRIOR_BETA)
    if arrival_occurred:
        alpha[room][slot] += 1.0
    else:
        beta[room][slot] += 1.0

# ---------------------------------------------------------------------------
# Room activity state machine
# ---------------------------------------------------------------------------
def room_motion_active(room, now_minute):
    rt = room_runtime[room]
    return rt["rfid_confirmed"] and rt["motion_until_minute"] > now_minute

def room_prestart_active(room, now_minute):
    return room_runtime[room]["prestart_until_minute"] > now_minute

def room_is_active(room, now_minute):
    return room_motion_active(room, now_minute) or room_prestart_active(room, now_minute)

# ---------------------------------------------------------------------------
# MQTT setup
# ---------------------------------------------------------------------------
client = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION1,
                      client_id="bayesian-model-pc-v2")
client.username_pw_set(MQTT_USER, MQTT_PASS)
client.tls_set(ca_certs=certifi.where())

def publish_main_servo(angle):
    global current_main_servo_angle
    if angle == current_main_servo_angle:
        return
    current_main_servo_angle = angle
    client.publish(MAIN_SERVO_TOPIC, json.dumps({"angle": angle}))
    print(f"[SERVO] main -> {angle} degrees")

def publish_roomb_servo(angle):
    global current_roomb_servo_angle
    if angle == current_roomb_servo_angle:
        return
    current_roomb_servo_angle = angle
    client.publish(ROOMB_SERVO_TOPIC, json.dumps({"angle": angle}))
    print(f"[SERVO] Room B split -> {angle} degrees")

def sync_pids_to_esp32():
    """Publishes current Python PID values to ESP32 to restore closed-loop gains when Feedback Mode is requested."""
    client.publish(KP_TOPIC, json.dumps({"kp": last_kp}))
    client.publish(KI_TOPIC, json.dumps({"ki": last_ki}))
    client.publish(KD_TOPIC, json.dumps({"kd": last_kd}))
    print(f"[PID SYNC] Sent gains to ESP32 -> Kp={last_kp}, Ki={last_ki}, Kd={last_kd}")

# ---------------------------------------------------------------------------
# Room B flow-direction logic
# ---------------------------------------------------------------------------
def room_b_flow_to_left(now_minute):
    if not room_is_active(ROOM_B, now_minute):
        return False
    no_authorized_side = not room_b_left_authorized_occupied and not room_b_right_authorized_occupied
    return (not room_motion_active(ROOM_B, now_minute)) or room_b_left_authorized_occupied or no_authorized_side

def room_b_flow_to_right(now_minute):
    if not room_is_active(ROOM_B, now_minute):
        return False
    no_authorized_side = not room_b_left_authorized_occupied and not room_b_right_authorized_occupied
    return (not room_motion_active(ROOM_B, now_minute)) or room_b_right_authorized_occupied or no_authorized_side

def update_room_b_split_servo(now_minute):
    left = room_b_flow_to_left(now_minute)
    right = room_b_flow_to_right(now_minute)
    target = ROOMB_BOTH_ANGLE
    if left and not right:
        target = ROOMB_LEFT_ANGLE
    elif right and not left:
        target = ROOMB_RIGHT_ANGLE
    publish_roomb_servo(target)

# ---------------------------------------------------------------------------
# Main update
# ---------------------------------------------------------------------------
def update_ac():
    now_minute = simulated_minutes_now()
    room_a_active = room_is_active(ROOM_A, now_minute)
    room_b_active = room_is_active(ROOM_B, now_minute)

    target = SERVO_BOTH_ANGLE
    if room_a_active and not room_b_active:
        target = SERVO_ROOM_A_ANGLE
    elif room_b_active and not room_a_active:
        target = SERVO_ROOM_B_ANGLE
    publish_main_servo(target)

    update_room_b_split_servo(now_minute)

# ---------------------------------------------------------------------------
# Check-in handling
# ---------------------------------------------------------------------------
def confirm_room_by_checkin(room):
    now_minute = simulated_minutes_now()
    already_motion_active = room_motion_active(room, now_minute)

    room_runtime[room]["rfid_confirmed"] = True
    if not already_motion_active:
        room_runtime[room]["motion_until_minute"] = now_minute + MOTION_ROOM_HOLD_MINUTES
    room_runtime[room]["prestart_until_minute"] = 0

    print(f"[CHECKIN] {ROOM_NAMES[room]} confirmed "
          f"({'motion window not extended, already active' if already_motion_active else 'starting 2hr window'})")
    update_ac()

def handle_checkin(room):
    global active_slot_observed

    absolute_slot = absolute_slot_now()
    slot = slot_within_day(absolute_slot)

    with model_lock:
        if not active_slot_observed[room]:
            record_observation(room, slot, True)
            active_slot_observed[room] = True
        prob = smoothed_probability(room, slot)

    confirm_room_by_checkin(room)

    print(f"[MODEL] {ROOM_NAMES[room]} slot={slot} -> "
          f"raw={raw_probability(room, slot)*100:.1f}% smoothed={prob*100:.1f}%")

    checkin_history.insert(0, {
        "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        "room": room,
        "slot": slot,
        "probability": round(prob, 4)
    })
    del checkin_history[MAX_HISTORY:]

# ---------------------------------------------------------------------------
# Ultrasonic zone handling
# ---------------------------------------------------------------------------
def handle_zone_update(zone_room, zone_side, occupied):
    global room_b_left_authorized_occupied, room_b_right_authorized_occupied

    now_minute = simulated_minutes_now()

    if occupied and room_motion_active(zone_room, now_minute):
        room_runtime[zone_room]["motion_until_minute"] = now_minute + NO_MOVEMENT_TIMEOUT_MINUTES

    if zone_room == ROOM_B:
        authorized = room_motion_active(ROOM_B, now_minute)
        if zone_side == "left":
            room_b_left_authorized_occupied = authorized and occupied
        elif zone_side == "right":
            room_b_right_authorized_occupied = authorized and occupied

    update_ac()

# ---------------------------------------------------------------------------
# MQTT callbacks
# ---------------------------------------------------------------------------
def on_connect(client, userdata, flags, rc):
    print(f"Connected to HiveMQ (rc={rc})")
    client.subscribe(CHECKIN_TOPIC)
    client.subscribe(ZONE1_TOPIC)
    client.subscribe(ZONE2_TOPIC)
    client.subscribe(ZONE3_TOPIC)
    client.subscribe(ROOM1_TEMP_TOPIC)  # Subscribed to Room 1 Temp
    client.subscribe(ROOM2_TEMP_TOPIC)  # Subscribed to Room 2 Temp
    client.subscribe(PELTIER_DUTY_TOPIC)
    print("Subscribed to check-in, ultrasonic zone, temperature, and PWM duty topics")

def record_ultrasonic_event(zone_key, occupied):
    zone_current_state[zone_key] = occupied
    ultrasonic_history.insert(0, {
        "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        "zone": ZONE_LABELS[zone_key],
        "occupied": occupied
    })
    del ultrasonic_history[MAX_HISTORY:]

def record_temp_event(room_history, temp_c, humidity):
    room_history.insert(0, {
        "time": time.strftime("%H:%M:%S"),
        "temp_c": temp_c,
        "humidity": humidity
    })
    del room_history[MAX_CHART_POINTS:]

def on_message(client, userdata, msg):
    try:
        payload = json.loads(msg.payload.decode())
        topic = msg.topic

        if topic == CHECKIN_TOPIC:
            handle_checkin(payload["room"])
        elif topic == ZONE1_TOPIC:
            record_ultrasonic_event("zone1", payload["occupied"])
            handle_zone_update(ROOM_B, "left", payload["occupied"])
        elif topic == ZONE2_TOPIC:
            record_ultrasonic_event("zone2", payload["occupied"])
            handle_zone_update(ROOM_B, "right", payload["occupied"])
        elif topic == ZONE3_TOPIC:
            record_ultrasonic_event("zone3", payload["occupied"])
            handle_zone_update(ROOM_A, None, payload["occupied"])
        elif topic == ROOM1_TEMP_TOPIC:
            record_temp_event(room1_temp_history, payload["temp_c"], payload["humidity"])
        elif topic == ROOM2_TEMP_TOPIC:
            record_temp_event(room2_temp_history, payload["temp_c"], payload["humidity"])
        elif topic == PELTIER_DUTY_TOPIC:
            global live_peltier_duty
            live_peltier_duty = payload["duty"]
    except Exception as e:
        print(f"[ERROR] Could not process message on {msg.topic}: {e}")

client.on_connect = on_connect
client.on_message = on_message

# ---------------------------------------------------------------------------
# Simulation clock loop
# ---------------------------------------------------------------------------
def simulation_clock_loop():
    global active_absolute_slot, completed_days, active_slot_observed
    global room_b_left_authorized_occupied, room_b_right_authorized_occupied

    while True:
        time.sleep(0.5)
        now_slot = absolute_slot_now()

        while active_absolute_slot < now_slot:
            slot = slot_within_day(active_absolute_slot)

            with model_lock:
                for room in ROOMS:
                    if not active_slot_observed[room]:
                        record_observation(room, slot, False)

            if slot == SLOTS_PER_DAY - 1:
                completed_days += 1
                print(f"Completed repeated-day training pass {completed_days}.")
                if completed_days == INITIAL_TRAINING_DAYS:
                    print("Five repeated-day learning passes complete. Pre-start is enabled.")

            active_absolute_slot += 1
            active_slot_observed = {ROOM_A: False, ROOM_B: False}

        now_minute = simulated_minutes_now()
        changed = False

        for room in ROOMS:
            rt = room_runtime[room]
            if rt["rfid_confirmed"] and rt["motion_until_minute"] <= now_minute:
                rt["rfid_confirmed"] = False
                rt["motion_until_minute"] = 0
                print(f"[TIMEOUT] {ROOM_NAMES[room]} OFF: no confirmed presence for 2 simulated hours")
                changed = True
                if room == ROOM_B:
                    room_b_left_authorized_occupied = False
                    room_b_right_authorized_occupied = False

        if completed_days >= INITIAL_TRAINING_DAYS:
            forecast_slot = (now_minute + PRESTART_LEAD_MINUTES) // MINUTES_PER_SLOT
            slot = int(forecast_slot % SLOTS_PER_DAY)

            for room in ROOMS:
                rt = room_runtime[room]
                already_active = room_is_active(room, now_minute)
                already_tried = rt["last_prestart_forecast_slot"] == forecast_slot

                if not already_active and not already_tried:
                    with model_lock:
                        probability = smoothed_probability(room, slot)
                    if probability >= START_THRESHOLD:
                        rt["prestart_until_minute"] = now_minute + PRESTART_HOLD_MINUTES
                        rt["last_prestart_forecast_slot"] = forecast_slot
                        print(f"[PRE-START] {ROOM_NAMES[room]}: slot {slot} probability {probability*100:.1f}%")
                        changed = True

        if changed:
            update_ac()

# ---------------------------------------------------------------------------
# Local dashboard (Flask)
# ---------------------------------------------------------------------------
app = Flask(__name__)

import logging
werkzeug_log = logging.getLogger("werkzeug")
werkzeug_log.setLevel(logging.ERROR)

@app.route("/api/set_duty", methods=["POST"])
def api_set_duty():
    global last_manual_duty
    try:
        duty = int(request.json.get("duty"))
    except (TypeError, ValueError, AttributeError):
        return jsonify({"error": "duty must be an integer"}), 400

    duty = max(0, min(255, duty))
    client.publish(AC_TOPIC, json.dumps({"duty": duty}))
    last_manual_duty = duty

    print(f"[MANUAL] Dashboard set Peltier duty -> {duty}/255")
    return jsonify({"status": "ok", "duty": duty})

@app.route("/api/set_feedforward", methods=["POST"])
def api_set_feedforward():
    global last_delta_temp
    try:
        delta_t = float(request.json.get("delta_t"))
    except (TypeError, ValueError, AttributeError):
        return jsonify({"error": "delta_t must be a number"}), 400

    if delta_t < 0.0 or delta_t > 1.8:
        return jsonify({"error": "ΔT must be between 0 and 1.8"}), 400

    client.publish(FEEDFORWARD_TOPIC, json.dumps({"delta_t": delta_t}))
    last_delta_temp = delta_t

    print(f"[FEEDFORWARD] Sent ΔT={delta_t}°C to ESP32 for local calculation")
    return jsonify({"status": "ok", "delta_t": delta_t})

@app.route("/api/set_target_temp", methods=["POST"])
def api_set_target_temp():
    global last_target_temp
    try:
        target = float(request.json.get("target"))
    except (TypeError, ValueError, AttributeError):
        return jsonify({"error": "target must be a number"}), 400

    client.publish(TARGET_TEMP_TOPIC, json.dumps({"target": target}))
    last_target_temp = target
    sync_pids_to_esp32()
    print(f"[TARGET] Dashboard set Room 2 target temperature -> {target}C")
    return jsonify({"status": "ok", "target": target})

@app.route("/api/set_kp", methods=["POST"])
def api_set_kp():
    global last_kp
    try:
        kp = float(request.json.get("kp"))
    except (TypeError, ValueError, AttributeError):
        return jsonify({"error": "kp must be a number"}), 400
    client.publish(KP_TOPIC, json.dumps({"kp": kp}))
    last_kp = kp
    print(f"[PID GAIN] Dashboard set Kp -> {kp}")
    return jsonify({"status": "ok", "kp": kp})

@app.route("/api/set_ki", methods=["POST"])
def api_set_ki():
    global last_ki
    try:
        ki = float(request.json.get("ki"))
    except (TypeError, ValueError, AttributeError):
        return jsonify({"error": "ki must be a number"}), 400
    client.publish(KI_TOPIC, json.dumps({"ki": ki}))
    last_ki = ki
    print(f"[PID GAIN] Dashboard set Ki -> {ki}")
    return jsonify({"status": "ok", "ki": ki})

@app.route("/api/set_kd", methods=["POST"])
def api_set_kd():
    global last_kd
    try:
        kd = float(request.json.get("kd"))
    except (TypeError, ValueError, AttributeError):
        return jsonify({"error": "kd must be a number"}), 400
    client.publish(KD_TOPIC, json.dumps({"kd": kd}))
    last_kd = kd
    print(f"[PID GAIN] Dashboard set Kd -> {kd}")
    return jsonify({"status": "ok", "kd": kd})

@app.route("/api/state")
def api_state():
    now_minute = simulated_minutes_now()
    slot = slot_within_day(absolute_slot_now())

    with model_lock:
        rooms_data = {}
        for room in ROOMS:
            rooms_data[room] = {
                "motion_active": room_motion_active(room, now_minute),
                "prestart_active": room_prestart_active(room, now_minute),
                "active": room_is_active(room, now_minute),
                "current_smoothed_probability": round(smoothed_probability(room, slot), 4),
                "probabilities_today": [round(smoothed_probability(room, s), 4) for s in range(SLOTS_PER_DAY)]
            }

    return jsonify({
        "training_mode": completed_days < INITIAL_TRAINING_DAYS,
        "last_manual_duty": last_manual_duty,
        "last_delta_temp": last_delta_temp,
        "last_target_temp": last_target_temp,
        "live_peltier_duty": live_peltier_duty,
        "last_kp": last_kp,
        "last_ki": last_ki,
        "last_kd": last_kd,
        "days_completed": completed_days,
        "training_days_required": INITIAL_TRAINING_DAYS,
        "current_slot": slot,
        "main_servo_angle": current_main_servo_angle,
        "roomb_servo_angle": current_roomb_servo_angle,
        "room_b_left_authorized": room_b_left_authorized_occupied,
        "room_b_right_authorized": room_b_right_authorized_occupied,
        "rooms": rooms_data,
        "recent_checkins": checkin_history,
        "ultrasonic_current": zone_current_state,
        "ultrasonic_history": ultrasonic_history,
        "room1_temp_history": list(reversed(room1_temp_history)),
        "room2_temp_history": list(reversed(room2_temp_history))
    })

SHARED_STYLE = """
  body { font-family: -apple-system, sans-serif; background: #0f172a; color: #e2e8f0; margin: 0; padding: 24px; }
  h1 { font-size: 1.4rem; margin-bottom: 4px; }
  .subtitle { color: #94a3b8; margin-bottom: 16px; font-size: 0.9rem; }
  .nav { display: flex; gap: 8px; margin-bottom: 16px; }
  .nav a { color: #94a3b8; text-decoration: none; background: #1e293b; padding: 8px 16px; border-radius: 8px; font-size: 0.85rem; }
  .nav a.active { background: #0ea5e9; color: white; }
  .subnav { display: flex; gap: 8px; margin-bottom: 20px; border-bottom: 1px solid #334155; padding-bottom: 12px; }
  .subnav a { color: #94a3b8; text-decoration: none; background: #1a2436; padding: 6px 12px; border-radius: 6px; font-size: 0.8rem; }
  .subnav a.active { background: #38bdf8; color: #0f172a; font-weight: 600; }
  .temp-bar { display: flex; gap: 16px; background: #1e293b; border-radius: 10px; padding: 12px 16px; margin-bottom: 20px; }
  .temp-bar .item { font-size: 0.9rem; }
  .temp-bar .item b { color: #38bdf8; }
  .statusbar { display: flex; gap: 16px; align-items: center; margin-bottom: 20px; flex-wrap: wrap; }
  .pill { background: #1e293b; border-radius: 10px; padding: 8px 16px; font-size: 0.9rem; }
  .mode-training { background: #78350f; color: #fcd34d; }
  .mode-adaptive { background: #064e3b; color: #6ee7b7; }
  .cards { display: flex; gap: 16px; margin-bottom: 24px; flex-wrap: wrap; }
  .card { background: #1e293b; border-radius: 10px; padding: 16px 24px; min-width: 220px; }
  .card .label { font-size: 0.8rem; color: #94a3b8; }
  .card .value { font-size: 1.4rem; font-weight: 600; margin-top: 4px; }
  .card .sub { font-size: 0.8rem; margin-top: 6px; padding: 3px 8px; border-radius: 6px; display: inline-block; }
  .status-motion { background: #064e3b; color: #6ee7b7; }
  .status-prestart { background: #78350f; color: #fcd34d; }
  .status-off { background: #334155; color: #94a3b8; }
  .chart-container { background: #1e293b; border-radius: 10px; padding: 16px; margin-bottom: 24px; }
  table { width: 100%; border-collapse: collapse; background: #1e293b; border-radius: 10px; overflow: hidden; }
  th, td { text-align: left; padding: 10px 14px; font-size: 0.85rem; }
  th { background: #263449; color: #94a3b8; }
  tr:nth-child(even) { background: #1a2436; }
  .control-box { background: #1e293b; border-radius: 10px; padding: 20px; margin-bottom: 20px; }
"""

def nav_html(active_main, active_sub=None):
    main_cls = lambda p: "active" if p == active_main else ""
    sub_cls = lambda p: "active" if p == active_sub else ""

    subnav_block = ""
    if active_main == "control":
        subnav_block = f"""
  <div class="subnav">
    <a class="{sub_cls('manual')}" href="/control/manual">Manual Mode</a>
    <a class="{sub_cls('feedforward')}" href="/control/feedforward">Feedforward Mode</a>
    <a class="{sub_cls('feedback')}" href="/control/feedback">Feedback Mode</a>
  </div>
"""

    return f"""
  <div class="nav">
    <a class="{main_cls('bayesian')}" href="/">Bayesian</a>
    <a class="{main_cls('control')}" href="/control">Control</a>
  </div>
  {subnav_block}
"""

TEMP_BAR_HTML = """
  <div class="temp-bar">
    <div class="item">Room 1: <b id="tempBarRoom1">--</b> °C</div>
    <div class="item">Room 2: <b id="tempBarRoom2">--</b> °C</div>
    <div class="item">PWM: <b id="tempBarPwm">--</b> /255</div>
  </div>
"""

# Enhanced JS loop forcing DOM updates every 1 second directly from state data
TEMP_BAR_JS = """
async function refreshTempBar() {
  try {
    const res = await fetch('/api/state');
    const data = await res.json();
    
    const r1 = data.room1_temp_history && data.room1_temp_history.length > 0 ? data.room1_temp_history[data.room1_temp_history.length - 1] : null;
    const r2 = data.room2_temp_history && data.room2_temp_history.length > 0 ? data.room2_temp_history[data.room2_temp_history.length - 1] : null;

    document.getElementById('tempBarRoom1').textContent = r1 ? r1.temp_c.toFixed(1) : 'Waiting...';
    document.getElementById('tempBarRoom2').textContent = r2 ? r2.temp_c.toFixed(1) : 'Waiting...';
    document.getElementById('tempBarPwm').textContent = data.live_peltier_duty !== null ? data.live_peltier_duty : '0';
  } catch (err) {
    console.error('Failed to refresh temp bar:', err);
  }
}
setInterval(refreshTempBar, 1000);
refreshTempBar();
"""

BAYESIAN_HTML = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>HVAC Dashboard -- Bayesian</title>
<script src="https://cdnjs.cloudflare.com/ajax/libs/Chart.js/4.4.0/chart.umd.min.js"></script>
<style>""" + SHARED_STYLE + """</style>
</head>
<body>

  <h1>HVAC Dashboard</h1>
  <div class="subtitle">Bayesian occupancy model -- monitoring only, no control on this page</div>
""" + nav_html("bayesian") + TEMP_BAR_HTML + """

  <div class="statusbar">
    <div class="pill" id="modeBadge">--</div>
    <div class="pill" id="mainServo">Main servo: --</div>
    <div class="pill" id="roomBServo">Room B servo: --</div>
  </div>

  <div class="cards" id="roomCards"></div>

  <div class="chart-container">
    <canvas id="probChart" height="90"></canvas>
  </div>

  <h2 style="font-size:1.1rem;">Ultrasonic zone activity</h2>
  <div class="cards" id="zoneCards"></div>
  <div class="chart-container">
    <canvas id="ultrasonicChart" height="70"></canvas>
  </div>
  <table id="ultrasonicTable" style="margin-bottom:24px;">
    <thead><tr><th>Time</th><th>Zone</th><th>State</th></tr></thead>
    <tbody></tbody>
  </table>

  <h2 style="font-size:1.1rem;">Recent Check-ins</h2>
  <table id="historyTable">
    <thead><tr><th>Time</th><th>Room</th><th>Slot</th><th>Probability</th></tr></thead>
    <tbody></tbody>
  </table>

<script>
""" + TEMP_BAR_JS + """

let chart;
const roomColors = { A: '#f97316', B: '#38bdf8' };

let ultrasonicChart;
const zoneColors = { zone1: '#f97316', zone2: '#38bdf8', zone3: '#a78bfa' };
const zoneNames = { zone1: 'Room B left', zone2: 'Room B right', zone3: 'Room A' };
let ultrasonicHistoryPoints = { zone1: [], zone2: [], zone3: [] };

function initUltrasonicChart() {
  const ctx = document.getElementById('ultrasonicChart').getContext('2d');
  ultrasonicChart = new Chart(ctx, {
    type: 'line',
    data: { datasets: [] },
    options: {
      responsive: true, animation: false,
      plugins: { legend: { labels: { color: '#e2e8f0' } } },
      scales: {
        y: { min: -0.1, max: 1.1, ticks: { color: '#94a3b8', stepSize: 1, callback: v => v === 1 ? 'occupied' : (v === 0 ? 'clear' : '') }, grid: { color: '#334155' } },
        x: { type: 'category', ticks: { color: '#94a3b8', maxRotation: 0, autoSkip: true, maxTicksLimit: 8 }, grid: { color: '#334155' } }
      }
    }
  });
}

function initChart() {
  const ctx = document.getElementById('probChart').getContext('2d');
  chart = new Chart(ctx, {
    type: 'line',
    data: { labels: Array.from({length:48}, (_,i)=>i), datasets: [] },
    options: {
      responsive: true, animation: false,
      plugins: { legend: { labels: { color: '#e2e8f0' } } },
      scales: {
        y: { min: 0, max: 1, ticks: { color: '#94a3b8', callback: v => (v*100).toFixed(0)+'%' }, grid: { color: '#334155' } },
        x: { ticks: { color: '#94a3b8' }, grid: { color: '#334155' } }
      }
    }
  });
}

function statusInfo(room) {
  if (room.motion_active) return { text: 'CHECK-IN + MOTION TIMER', cls: 'status-motion' };
  if (room.prestart_active) return { text: 'PRE-START', cls: 'status-prestart' };
  return { text: 'OFF', cls: 'status-off' };
}

async function refresh() {
  try {
    const res = await fetch('/api/state');
    const data = await res.json();

    const modeBadge = document.getElementById('modeBadge');
    modeBadge.textContent = data.training_mode
      ? `TRAINING (day ${data.days_completed + 1} of ${data.training_days_required})`
      : 'ADAPTIVE';
    modeBadge.className = 'pill ' + (data.training_mode ? 'mode-training' : 'mode-adaptive');

    document.getElementById('mainServo').textContent = 'Main servo: ' + data.main_servo_angle + '°';
    document.getElementById('roomBServo').textContent = 'Room B servo: ' + data.roomb_servo_angle + '°';

    const cardsDiv = document.getElementById('roomCards');
    cardsDiv.innerHTML = '';
    chart.data.datasets = [];

    for (const room in data.rooms) {
      const r = data.rooms[room];
      const status = statusInfo(r);
      cardsDiv.innerHTML += `
        <div class="card">
          <div class="label">Room ${room}</div>
          <div class="value">${(r.current_smoothed_probability*100).toFixed(1)}%</div>
          <div class="sub ${status.cls}">${status.text}</div>
        </div>`;
      chart.data.datasets.push({
        label: 'Room ' + room, data: r.probabilities_today,
        borderColor: roomColors[room], backgroundColor: roomColors[room]+'22',
        tension: 0.3, pointRadius: 0
      });
    }
    chart.update();

    const zoneCardsDiv = document.getElementById('zoneCards');
    zoneCardsDiv.innerHTML = '';
    for (const zoneKey in data.ultrasonic_current) {
      const occupied = data.ultrasonic_current[zoneKey];
      zoneCardsDiv.innerHTML += `
        <div class="card">
          <div class="label">${zoneNames[zoneKey]}</div>
          <div class="sub ${occupied ? 'status-motion' : 'status-off'}">${occupied ? 'OCCUPIED' : 'CLEAR'}</div>
        </div>`;
    }

    const reversedUltra = [...data.ultrasonic_history].reverse();
    reversedUltra.forEach(evt => {
      const zoneKey = Object.keys(zoneNames).find(k => zoneNames[k] === evt.zone);
      if (zoneKey) ultrasonicHistoryPoints[zoneKey].push({ x: evt.time, y: evt.occupied ? 1 : 0 });
    });
    for (const zoneKey in ultrasonicHistoryPoints) {
      if (ultrasonicHistoryPoints[zoneKey].length > 50) {
        ultrasonicHistoryPoints[zoneKey] = ultrasonicHistoryPoints[zoneKey].slice(-50);
      }
    }
    ultrasonicChart.data.datasets = Object.keys(zoneNames).map(zoneKey => ({
      label: zoneNames[zoneKey],
      data: ultrasonicHistoryPoints[zoneKey],
      borderColor: zoneColors[zoneKey],
      backgroundColor: zoneColors[zoneKey] + '22',
      stepped: true,
      pointRadius: 3
    }));
    ultrasonicChart.update();

    const ultraTbody = document.querySelector('#ultrasonicTable tbody');
    ultraTbody.innerHTML = '';
    data.ultrasonic_history.forEach(row => {
      ultraTbody.innerHTML += `<tr><td>${row.time}</td><td>${row.zone}</td><td>${row.occupied ? 'Occupied' : 'Clear'}</td></tr>`;
    });

    const tbody = document.querySelector('#historyTable tbody');
    tbody.innerHTML = '';
    data.recent_checkins.forEach(row => {
      tbody.innerHTML += `<tr><td>${row.time}</td><td>${row.room}</td><td>${row.slot}</td><td>${(row.probability*100).toFixed(1)}%</td></tr>`;
    });
  } catch (err) {
    console.error('Failed to refresh dashboard:', err);
  }
}

fetch('/api/set_duty', {
  method: 'POST',
  headers: { 'Content-Type': 'application/json' },
  body: JSON.stringify({ duty: 0 })
});

initChart();
initUltrasonicChart();
refresh();
setInterval(refresh, 1000);
</script>

</body>
</html>
"""

MANUAL_HTML = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>HVAC Dashboard -- Control (Manual)</title>
<style>""" + SHARED_STYLE + """</style>
</head>
<body>

  <h1>HVAC Dashboard</h1>
  <div class="subtitle">Control Panel -- Manual PWM Control (Open Loop)</div>
""" + nav_html("control", "manual") + TEMP_BAR_HTML + """

  <div class="control-box">
    <label for="manualDutyInput" style="color:#e2e8f0; font-size:0.9rem;">Manual Peltier PWM (0-255):</label><br><br>
    <input type="number" id="manualDutyInput" min="0" max="255" step="1"
           style="width:100px; padding:8px; border-radius:6px; border:1px solid #334155; background:#0f172a; color:#e2e8f0;">
    <button id="setDutyBtn"
            style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer; font-size:0.85rem;">
      Set Duty
    </button>
    <div id="manualDutyStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:10px;"></div>
  </div>

<script>
""" + TEMP_BAR_JS + """

document.getElementById('setDutyBtn').addEventListener('click', async () => {
  const input = document.getElementById('manualDutyInput');
  const statusEl = document.getElementById('manualDutyStatus');
  const duty = parseInt(input.value, 10);

  if (isNaN(duty) || duty < 0 || duty > 255) {
    statusEl.textContent = 'Enter a number 0-255';
    statusEl.style.color = '#f87171';
    return;
  }

  try {
    const res = await fetch('/api/set_duty', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ duty: duty })
    });
    const data = await res.json();
    if (data.status === 'ok') {
      statusEl.textContent = `Set to ${data.duty}/255`;
      statusEl.style.color = '#6ee7b7';
    } else {
      statusEl.textContent = data.error || 'Failed to set duty';
      statusEl.style.color = '#f87171';
    }
  } catch (err) {
    statusEl.textContent = 'Request failed';
    statusEl.style.color = '#f87171';
  }
});
</script>

</body>
</html>
"""

FEEDFORWARD_HTML = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>HVAC Dashboard -- Control (Feedforward)</title>
<style>""" + SHARED_STYLE + """</style>
</head>
<body>

  <h1>HVAC Dashboard</h1>
  <div class="subtitle">Control Panel -- Feedforward Control (ESP32 Local Calculation)</div>
""" + nav_html("control", "feedforward") + TEMP_BAR_HTML + """

  <div class="control-box">
    <label for="deltaTempInput" style="color:#e2e8f0; font-size:0.9rem;">Enter a &Delta;T from 0 to 1.8 (&deg;C):</label><br><br>
    <input type="number" id="deltaTempInput" min="0" max="1.8" step="0.01" placeholder="e.g. 0.75"
           style="width:120px; padding:8px; border-radius:6px; border:1px solid #334155; background:#0f172a; color:#e2e8f0;">
    <button id="setFeedforwardBtn"
            style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer; font-size:0.85rem;">
      Apply Feedforward
    </button>
    <div style="color:#64748b; font-size:0.8rem; margin-top:8px;">ESP32 Local Equation: <i>y = 156.24138x - 4.67931</i> (where <i>x</i> = &Delta;T, <i>y</i> = PWM)</div>
    <div id="ffStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:12px;"></div>
  </div>

<script>
""" + TEMP_BAR_JS + """

document.getElementById('setFeedforwardBtn').addEventListener('click', async () => {
  const input = document.getElementById('deltaTempInput');
  const statusEl = document.getElementById('ffStatus');
  const deltaT = parseFloat(input.value);

  if (isNaN(deltaT) || deltaT < 0 || deltaT > 1.8) {
    statusEl.textContent = 'Enter a value between 0 and 1.8';
    statusEl.style.color = '#f87171';
    return;
  }

  try {
    const res = await fetch('/api/set_feedforward', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ delta_t: deltaT })
    });
    const data = await res.json();
    if (data.status === 'ok') {
      statusEl.textContent = `Sent \u0394T=${data.delta_t}\u00B0C to ESP32 (Local linear calc running on board)`;
      statusEl.style.color = '#6ee7b7';
    } else {
      statusEl.textContent = data.error || 'Failed to send feedforward value';
      statusEl.style.color = '#f87171';
    }
  } catch (err) {
    statusEl.textContent = 'Request failed';
    statusEl.style.color = '#f87171';
  }
});
</script>

</body>
</html>
"""

FEEDBACK_HTML = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>HVAC Dashboard -- Control (Feedback)</title>
<style>""" + SHARED_STYLE + """</style>
</head>
<body>

  <h1>HVAC Dashboard</h1>
  <div class="subtitle">Control Panel -- Closed-loop PID Temperature Control</div>
""" + nav_html("control", "feedback") + TEMP_BAR_HTML + """

  <div class="control-box">
    <label for="targetTempInput" style="color:#e2e8f0; font-size:0.9rem;">Room 2 Target Temp (°C):</label><br><br>
    <input type="number" id="targetTempInput" step="0.1"
           style="width:100px; padding:8px; border-radius:6px; border:1px solid #334155; background:#0f172a; color:#e2e8f0;">
    <button id="setTargetBtn"
            style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer; font-size:0.85rem;">
      Set Target
    </button>
    <div id="targetTempStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:10px;"></div>
  </div>

  <div class="control-box">
    <label for="kpInput" style="color:#e2e8f0; font-size:0.9rem;">Kp:</label><br><br>
    <input type="number" id="kpInput" step="0.01"
           style="width:100px; padding:8px; border-radius:6px; border:1px solid #334155; background:#0f172a; color:#e2e8f0;">
    <button id="setKpBtn"
            style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer; font-size:0.85rem;">
      Set Kp
    </button>
    <div id="kpStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:10px;"></div>
  </div>

  <div class="control-box">
    <label for="kiInput" style="color:#e2e8f0; font-size:0.9rem;">Ki:</label><br><br>
    <input type="number" id="kiInput" step="0.001"
           style="width:100px; padding:8px; border-radius:6px; border:1px solid #334155; background:#0f172a; color:#e2e8f0;">
    <button id="setKiBtn"
            style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer; font-size:0.85rem;">
      Set Ki
    </button>
    <div id="kiStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:10px;"></div>
  </div>

  <div class="control-box">
    <label for="kdInput" style="color:#e2e8f0; font-size:0.9rem;">Kd:</label><br><br>
    <input type="number" id="kdInput" step="0.01"
           style="width:100px; padding:8px; border-radius:6px; border:1px solid #334155; background:#0f172a; color:#e2e8f0;">
    <button id="setKdBtn"
            style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer; font-size:0.85rem;">
      Set Kd
    </button>
    <div id="kdStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:10px;"></div>
  </div>

<script>
""" + TEMP_BAR_JS + """

async function loadCurrentGains() {
  try {
    const res = await fetch('/api/state');
    const data = await res.json();
    if (data.last_kp !== null) document.getElementById('kpInput').value = data.last_kp;
    if (data.last_ki !== null) document.getElementById('kiInput').value = data.last_ki;
    if (data.last_kd !== null) document.getElementById('kdInput').value = data.last_kd;
    if (data.last_target_temp !== null) document.getElementById('targetTempInput').value = data.last_target_temp;
  } catch (err) {
    console.error('Failed to load current PID values:', err);
  }
}
loadCurrentGains();

document.getElementById('setTargetBtn').addEventListener('click', async () => {
  const input = document.getElementById('targetTempInput');
  const statusEl = document.getElementById('targetTempStatus');
  const target = parseFloat(input.value);

  if (isNaN(target)) {
    statusEl.textContent = 'Enter a valid number';
    statusEl.style.color = '#f87171';
    return;
  }

  try {
    const res = await fetch('/api/set_target_temp', {
      method: 'POST',
      headers: { 'Content-Type': 'application/json' },
      body: JSON.stringify({ target: target })
    });
    const data = await res.json();
    if (data.status === 'ok') {
      statusEl.textContent = `Target set to ${data.target}°C (Switched to Feedback mode on ESP32)`;
      statusEl.style.color = '#6ee7b7';
    } else {
      statusEl.textContent = data.error || 'Failed to set target';
      statusEl.style.color = '#f87171';
    }
  } catch (err) {
    statusEl.textContent = 'Request failed';
    statusEl.style.color = '#f87171';
  }
});

function wireGainControl(buttonId, inputId, statusId, endpoint, fieldName) {
  document.getElementById(buttonId).addEventListener('click', async () => {
    const input = document.getElementById(inputId);
    const statusEl = document.getElementById(statusId);
    const value = parseFloat(input.value);

    if (isNaN(value)) {
      statusEl.textContent = 'Enter a valid number';
      statusEl.style.color = '#f87171';
      return;
    }

    try {
      const body = {};
      body[fieldName] = value;
      const res = await fetch(endpoint, {
        method: 'POST',
        headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body)
      });
      const data = await res.json();
      if (data.status === 'ok') {
        statusEl.textContent = `${fieldName} set to ${data[fieldName]}`;
        statusEl.style.color = '#6ee7b7';
      } else {
        statusEl.textContent = data.error || 'Failed to set value';
        statusEl.style.color = '#f87171';
      }
    } catch (err) {
      statusEl.textContent = 'Request failed';
      statusEl.style.color = '#f87171';
    }
  });
}

wireGainControl('setKpBtn', 'kpInput', 'kpStatus', '/api/set_kp', 'kp');
wireGainControl('setKiBtn', 'kiInput', 'kiStatus', '/api/set_ki', 'ki');
wireGainControl('setKdBtn', 'kdInput', 'kdStatus', '/api/set_kd', 'kd');
</script>

</body>
</html>
"""

@app.route("/")
def bayesian_page():
    return Response(BAYESIAN_HTML, mimetype="text/html")

@app.route("/control")
def control_redirect():
    return redirect("/control/manual")

@app.route("/control/manual")
def manual_page():
    return Response(MANUAL_HTML, mimetype="text/html")

@app.route("/control/feedforward")
def feedforward_page():
    return Response(FEEDFORWARD_HTML, mimetype="text/html")

@app.route("/control/feedback")
def feedback_page():
    return Response(FEEDBACK_HTML, mimetype="text/html")

def run_dashboard_server():
    app.run(host="0.0.0.0", port=8080, debug=False, use_reloader=False, threaded=True)

if __name__ == "__main__":
    client.connect(MQTT_HOST, MQTT_PORT, keepalive=60)

    clock_thread = threading.Thread(target=simulation_clock_loop, daemon=True)
    clock_thread.start()

    dashboard_thread = threading.Thread(target=run_dashboard_server, daemon=True)
    dashboard_thread.start()
    print("Dashboard running at http://127.0.0.1:8080 (Bayesian / Control pages)\n")

    print("Two-room Bayesian model running. Listening for check-ins, temperatures, and ultrasonic events...")
    client.loop_forever()
