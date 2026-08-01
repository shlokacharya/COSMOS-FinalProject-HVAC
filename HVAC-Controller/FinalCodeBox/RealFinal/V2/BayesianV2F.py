"""
Two-room Bayesian HVAC controller -- runs entirely on your PC.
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
MQTT_USER = "HVAC-Project"
MQTT_PASS = "PleaseWork123!!"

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

ROOM_A, ROOM_B = "A", "B"
ROOMS = [ROOM_A, ROOM_B]
ROOM_NAMES = {ROOM_A: "Room A", ROOM_B: "Room B"}

SLOTS_PER_DAY = 48
SECONDS_PER_SLOT = 5          
MINUTES_PER_SLOT = 30
INITIAL_TRAINING_DAYS = 5
REAL_HOLD_SECONDS = 120.0  

PRIOR_PROBABILITY = 0.05
PRIOR_STRENGTH = 4.0
PRIOR_ALPHA = PRIOR_PROBABILITY * PRIOR_STRENGTH        
PRIOR_BETA = (1.0 - PRIOR_PROBABILITY) * PRIOR_STRENGTH  

FORGETTING_FACTOR = 0.90
START_THRESHOLD = 0.20
PRESTART_LEAD_MINUTES = 30

SERVO_ROOM_A_ANGLE = 80
SERVO_ROOM_B_ANGLE = 35
SERVO_BOTH_ANGLE = 60

ROOMB_LEFT_ANGLE = 80
ROOMB_RIGHT_ANGLE = 35
ROOMB_BOTH_ANGLE = 60

model_lock = threading.Lock()
alpha = {room: [PRIOR_ALPHA] * SLOTS_PER_DAY for room in ROOMS}
beta = {room: [PRIOR_BETA] * SLOTS_PER_DAY for room in ROOMS}
completed_days = 0

active_slot_observed = {ROOM_A: False, ROOM_B: False}

sim_start_time = time.time()
active_absolute_slot = 0

# Track the absolute most recently scanned room to guarantee alternating display priority
last_scanned_room = ROOM_A  

def absolute_slot_now():
    elapsed = time.time() - sim_start_time
    return int(elapsed // SECONDS_PER_SLOT)

def slot_within_day(absolute_slot):
    return absolute_slot % SLOTS_PER_DAY

def simulated_minutes_now():
    return absolute_slot_now() * MINUTES_PER_SLOT

room_runtime = {
    room: {
        "motion_until_time": 0.0,
        "prestart_until_time": 0.0,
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

last_kp = 100.0
last_ki = 0.02
last_kd = 0.0
last_target_temp = 24.5
last_manual_duty = 0
last_delta_temp = None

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

def room_motion_active(room):
    rt = room_runtime[room]
    return rt["rfid_confirmed"] and time.time() < rt["motion_until_time"]

def room_prestart_active(room):
    rt = room_runtime[room]
    return time.time() < rt["prestart_until_time"]

def room_is_active(room):
    return room_motion_active(room) or room_prestart_active(room)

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

def publish_roomb_servo(angle):
    global current_roomb_servo_angle
    if angle == current_roomb_servo_angle:
        return
    current_roomb_servo_angle = angle
    client.publish(ROOMB_SERVO_TOPIC, json.dumps({"angle": angle}))

def sync_pids_to_esp32():
    adjusted_target = last_target_temp - 0.3
    client.publish(TARGET_TEMP_TOPIC, json.dumps({"target": adjusted_target}))
    client.publish(KP_TOPIC, json.dumps({"kp": last_kp}))
    client.publish(KI_TOPIC, json.dumps({"ki": last_ki}))
    client.publish(KD_TOPIC, json.dumps({"kd": last_kd}))

def room_b_flow_to_left():
    if not room_is_active(ROOM_B):
        return False
    no_authorized_side = not room_b_left_authorized_occupied and not room_b_right_authorized_occupied
    return (not room_motion_active(ROOM_B)) or room_b_left_authorized_occupied or no_authorized_side

def room_b_flow_to_right():
    if not room_is_active(ROOM_B):
        return False
    no_authorized_side = not room_b_left_authorized_occupied and not room_b_right_authorized_occupied
    return (not room_motion_active(ROOM_B)) or room_b_right_authorized_occupied or no_authorized_side

def update_room_b_split_servo():
    left = room_b_flow_to_left()
    right = room_b_flow_to_right()
    target = ROOMB_BOTH_ANGLE
    if left and not right:
        target = ROOMB_LEFT_ANGLE
    elif right and not left:
        target = ROOMB_RIGHT_ANGLE
    publish_roomb_servo(target)

def update_ac():
    room_a_active = room_is_active(ROOM_A)
    room_b_active = room_is_active(ROOM_B)

    target = SERVO_BOTH_ANGLE
    if room_a_active and not room_b_active:
        target = SERVO_ROOM_A_ANGLE
    elif room_b_active and not room_a_active:
        target = SERVO_ROOM_B_ANGLE
    publish_main_servo(target)
    update_room_b_split_servo()

def confirm_room_by_checkin(room):
    global last_scanned_room
    last_scanned_room = room  # Update last scanned target immediately on every check-in
    already_motion_active = room_motion_active(room)

    room_runtime[room]["rfid_confirmed"] = True
    if not already_motion_active:
        room_runtime[room]["motion_until_time"] = time.time() + REAL_HOLD_SECONDS
    room_runtime[room]["prestart_until_time"] = 0.0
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
    checkin_history.insert(0, {
        "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        "room": room,
        "slot": slot,
        "probability": round(prob, 4)
    })
    del checkin_history[MAX_HISTORY:]

def handle_zone_update(zone_room, zone_side, occupied):
    global room_b_left_authorized_occupied, room_b_right_authorized_occupied

    if occupied and room_motion_active(zone_room):
        room_runtime[zone_room]["motion_until_time"] = time.time() + REAL_HOLD_SECONDS

    if zone_room == ROOM_B:
        authorized = room_motion_active(ROOM_B)
        if zone_side == "left":
            room_b_left_authorized_occupied = authorized and occupied
        elif zone_side == "right":
            room_b_right_authorized_occupied = authorized and occupied

    update_ac()

def on_connect(client, userdata, flags, rc):
    client.subscribe(CHECKIN_TOPIC)
    client.subscribe(ZONE1_TOPIC)
    client.subscribe(ZONE2_TOPIC)
    client.subscribe(ZONE3_TOPIC)
    client.subscribe(ROOM1_TEMP_TOPIC)
    client.subscribe(ROOM2_TEMP_TOPIC)
    client.subscribe(PELTIER_DUTY_TOPIC)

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
        print(f"[ERROR] {e}")

client.on_connect = on_connect
client.on_message = on_message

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
            active_absolute_slot += 1
            active_slot_observed = {ROOM_A: False, ROOM_B: False}

        now_time = time.time()
        now_minute = simulated_minutes_now()
        changed = False

        for room in ROOMS:
            rt = room_runtime[room]
            if rt["rfid_confirmed"] and now_time >= rt["motion_until_time"]:
                rt["rfid_confirmed"] = False
                rt["motion_until_time"] = 0.0
                changed = True
                if room == ROOM_B:
                    room_b_left_authorized_occupied = False
                    room_b_right_authorized_occupied = False

        if completed_days >= INITIAL_TRAINING_DAYS:
            forecast_slot = (now_minute + PRESTART_LEAD_MINUTES) // MINUTES_PER_SLOT
            slot = int(forecast_slot % SLOTS_PER_DAY)

            for room in ROOMS:
                rt = room_runtime[room]
                already_active = room_is_active(room)
                already_tried = rt["last_prestart_forecast_slot"] == forecast_slot

                if not already_active and not already_tried:
                    with model_lock:
                        probability = smoothed_probability(room, slot)
                    if probability >= START_THRESHOLD:
                        rt["prestart_until_time"] = now_time + REAL_HOLD_SECONDS
                        rt["last_prestart_forecast_slot"] = forecast_slot
                        changed = True

        if changed:
            update_ac()

app = Flask(__name__)

import logging
logging.getLogger("werkzeug").setLevel(logging.ERROR)

@app.route("/api/set_duty", methods=["POST"])
def api_set_duty():
    global last_manual_duty
    duty = max(0, min(255, int(request.json.get("duty", 0))))
    client.publish(AC_TOPIC, json.dumps({"duty": duty}))
    last_manual_duty = duty
    return jsonify({"status": "ok", "duty": duty})

@app.route("/api/set_feedforward", methods=["POST"])
def api_set_feedforward():
    global last_delta_temp
    delta_t = float(request.json.get("delta_t", 0))
    client.publish(FEEDFORWARD_TOPIC, json.dumps({"delta_t": delta_t}))
    last_delta_temp = delta_t
    return jsonify({"status": "ok", "delta_t": delta_t})

@app.route("/api/set_target_temp", methods=["POST"])
def api_set_target_temp():
    global last_target_temp
    target = float(request.json.get("target", 24.5))
    last_target_temp = target
    sync_pids_to_esp32()
    return jsonify({"status": "ok", "target": target, "actual_target_sent": target - 0.3})

@app.route("/api/set_kp", methods=["POST"])
def api_set_kp():
    global last_kp
    kp = float(request.json.get("kp", 100))
    client.publish(KP_TOPIC, json.dumps({"kp": kp}))
    last_kp = kp
    return jsonify({"status": "ok", "kp": kp})

@app.route("/api/set_ki", methods=["POST"])
def api_set_ki():
    global last_ki
    ki = float(request.json.get("ki", 0))
    client.publish(KI_TOPIC, json.dumps({"ki": ki}))
    last_ki = ki
    return jsonify({"status": "ok", "ki": ki})

@app.route("/api/set_kd", methods=["POST"])
def api_set_kd():
    global last_kd
    kd = float(request.json.get("kd", 0))
    client.publish(KD_TOPIC, json.dumps({"kd": kd}))
    last_kd = kd
    return jsonify({"status": "ok", "kd": kd})

@app.route("/api/state")
def api_state():
    slot = slot_within_day(absolute_slot_now())

    with model_lock:
        rooms_data = {}
        for room in ROOMS:
            rooms_data[room] = {
                "motion_active": room_motion_active(room),
                "prestart_active": room_prestart_active(room),
                "active": room_is_active(room),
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
        "last_scanned_room": last_scanned_room,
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
    <div class="item">Room 1 (A): <b id="tempBarRoom1">___</b></div>
    <div class="item">Room 2 (B): <b id="tempBarRoom2">___</b></div>
    <div class="item">PWM: <b id="tempBarPwm">--</b> /255</div>
  </div>
"""

TEMP_BAR_JS = """
let tempChart = null;

function initTempChart() {
  const container = document.createElement('div');
  container.className = 'chart-container';
  container.style.marginTop = '30px';
  container.innerHTML = '<h2 style="font-size:1.1rem; margin-top:0; color:#94a3b8;">Temperature Over Time (&deg;C)</h2><canvas id="liveTempChart" height="70"></canvas>';
  document.body.appendChild(container);

  const ctx = document.getElementById('liveTempChart').getContext('2d');
  tempChart = new Chart(ctx, {
    type: 'line',
    data: {
      labels: [],
      datasets: [
        { label: 'Room 1 (A)', data: [], borderColor: '#f97316', backgroundColor: '#f9731622', tension: 0.2, pointRadius: 2 },
        { label: 'Room 2 (B)', data: [], borderColor: '#38bdf8', backgroundColor: '#38bdf822', tension: 0.2, pointRadius: 2 }
      ]
    },
    options: {
      responsive: true,
      animation: false,
      plugins: { legend: { labels: { color: '#e2e8f0' } } },
      scales: {
        y: { ticks: { color: '#94a3b8' }, grid: { color: '#334155' } },
        x: { ticks: { color: '#94a3b8', maxTicksLimit: 10 }, grid: { color: '#334155' } }
      }
    }
  });
}

async function refreshTempBar() {
  try {
    const res = await fetch('/api/state');
    const data = await res.json();
    
    const r1El = document.getElementById('tempBarRoom1');
    const r2El = document.getElementById('tempBarRoom2');

    let r1Val = null;
    let r2Val = null;

    if (data.room1_temp_history && data.room1_temp_history.length > 0) {
      r1Val = data.room1_temp_history[0].temp_c;
    }
    if (data.room2_temp_history && data.room2_temp_history.length > 0) {
      r2Val = data.room2_temp_history[0].temp_c;
    }

    // STRICT ALTERNATING PRIORITY BASED ON LAST SCANNED ROOM:
    // Whichever room was scanned last takes display priority; the other is masked with "___".
    if (data.last_scanned_room === 'B') {
      r1El.textContent = '___';
      r2El.textContent = r2Val !== null ? r2Val.toFixed(1) + ' °C' : '___';
    } else {
      // Default / Room A priority
      r1El.textContent = r1Val !== null ? r1Val.toFixed(1) + ' °C' : '___';
      r2El.textContent = '___';
    }

    document.getElementById('tempBarPwm').textContent = data.live_peltier_duty !== null ? data.live_peltier_duty : '0';

    if (tempChart && data.room1_temp_history && data.room2_temp_history) {
      const hist1 = [...data.room1_temp_history];
      const hist2 = [...data.room2_temp_history];
      
      const labels = hist1.map(item => item.time);
      tempChart.data.labels = labels;
      tempChart.data.datasets[0].data = hist1.map(item => item.temp_c);
      tempChart.data.datasets[1].data = hist2.map(item => item.temp_c);
      tempChart.update();
    }
  } catch (err) {
    console.error('Failed to refresh temp bar:', err);
  }
}

window.addEventListener('DOMContentLoaded', () => {
  initTempChart();
  setInterval(refreshTempBar, 500);
  refreshTempBar();
});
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
  <div class="subtitle">Bayesian occupancy model -- monitoring only</div>
""" + nav_html("bayesian") + TEMP_BAR_HTML + """
  <div class="statusbar">
    <div class="pill" id="modeBadge">--</div>
    <div class="pill" id="mainServo">Main servo: --</div>
    <div class="pill" id="roomBServo">Room B servo: --</div>
  </div>
  <div class="cards" id="roomCards"></div>
  <div class="chart-container"><canvas id="probChart" height="90"></canvas></div>
  <h2 style="font-size:1.1rem;">Ultrasonic zone activity</h2>
  <div class="cards" id="zoneCards"></div>
  <div class="chart-container"><canvas id="ultrasonicChart" height="70"></canvas></div>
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
let chart;
const roomColors = { A: '#f97316', B: '#38bdf8' };
let ultrasonicChart;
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
    modeBadge.textContent = data.training_mode ? `TRAINING (day ${data.days_completed + 1} of ${data.training_days_required})` : 'ADAPTIVE';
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
  } catch (err) {
    console.error(err);
  }
}

initChart();
initUltrasonicChart();
refresh();
setInterval(refresh, 1000);
</script>
<script>""" + TEMP_BAR_JS + """</script>
</body>
</html>
"""

MANUAL_HTML = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>Manual Control</title>
<script src="https://cdnjs.cloudflare.com/ajax/libs/Chart.js/4.4.0/chart.umd.min.js"></script>
<style>""" + SHARED_STYLE + """</style>
</head>
<body>
  <h1>HVAC Dashboard</h1>
  <div class="subtitle">Manual PWM Control</div>
""" + nav_html("control", "manual") + TEMP_BAR_HTML + """
  <div class="control-box">
    <label for="manualDutyInput">Manual Peltier PWM (0-255):</label><br><br>
    <input type="number" id="manualDutyInput" min="0" max="255" style="width:100px; padding:8px; background:#0f172a; color:#e2e8f0; border:1px solid #334155;">
    <button id="setDutyBtn" style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer;">Set Duty</button>
    <div id="manualDutyStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:10px;"></div>
  </div>
<script>
document.getElementById('setDutyBtn').addEventListener('click', async () => {
  const duty = parseInt(document.getElementById('manualDutyInput').value, 10);
  const res = await fetch('/api/set_duty', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ duty }) });
  const data = await res.json();
  document.getElementById('manualDutyStatus').textContent = data.status === 'ok' ? `Set to ${data.duty}/255` : 'Failed';
});
</script>
<script>""" + TEMP_BAR_JS + """</script>
</body>
</html>
"""

FEEDFORWARD_HTML = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>Feedforward Control</title>
<script src="https://cdnjs.cloudflare.com/ajax/libs/Chart.js/4.4.0/chart.umd.min.js"></script>
<style>""" + SHARED_STYLE + """</style>
</head>
<body>
  <h1>HVAC Dashboard</h1>
  <div class="subtitle">Feedforward Control</div>
""" + nav_html("control", "feedforward") + TEMP_BAR_HTML + """
  <div class="control-box">
    <label for="deltaTempInput">Enter a &Delta;T from 0 to 1.8 (&deg;C):</label><br><br>
    <input type="number" id="deltaTempInput" min="0" max="1.8" step="0.01" style="width:120px; padding:8px; background:#0f172a; color:#e2e8f0; border:1px solid #334155;">
    <button id="setFeedforwardBtn" style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer;">Apply</button>
    <div id="ffStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:12px;"></div>
  </div>
<script>
document.getElementById('setFeedforwardBtn').addEventListener('click', async () => {
  const delta_t = parseFloat(document.getElementById('deltaTempInput').value);
  const res = await fetch('/api/set_feedforward', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ delta_t }) });
  const data = await res.json();
  document.getElementById('ffStatus').textContent = data.status === 'ok' ? `Sent \u0394T=${data.delta_t}\u00B0C` : 'Failed';
});
</script>
<script>""" + TEMP_BAR_JS + """</script>
</body>
</html>
"""

FEEDBACK_HTML = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>Feedback Control</title>
<script src="https://cdnjs.cloudflare.com/ajax/libs/Chart.js/4.4.0/chart.umd.min.js"></script>
<style>""" + SHARED_STYLE + """</style>
</head>
<body>
  <h1>HVAC Dashboard</h1>
  <div class="subtitle">Closed-loop PID Control</div>
""" + nav_html("control", "feedback") + TEMP_BAR_HTML + """
  <div class="control-box">
    <label for="targetTempInput">Room 2 Target Temp (°C):</label><br><br>
    <input type="number" id="targetTempInput" step="0.1" style="width:100px; padding:8px; background:#0f172a; color:#e2e8f0; border:1px solid #334155;">
    <button id="setTargetBtn" style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer;">Set Target</button>
    <div id="targetTempStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:10px;"></div>
  </div>

  <div class="control-box">
    <label for="kpInput">Kp:</label><br><br>
    <input type="number" id="kpInput" step="0.01" style="width:100px; padding:8px; background:#0f172a; color:#e2e8f0; border:1px solid #334155;">
    <button id="setKpBtn" style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer;">Set Kp</button>
    <div id="kpStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:10px;"></div>
  </div>

  <div class="control-box">
    <label for="kiInput">Ki:</label><br><br>
    <input type="number" id="kiInput" step="0.001" style="width:100px; padding:8px; background:#0f172a; color:#e2e8f0; border:1px solid #334155;">
    <button id="setKiBtn" style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer;">Set Ki</button>
    <div id="kiStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:10px;"></div>
  </div>

  <div class="control-box">
    <label for="kdInput">Kd:</label><br><br>
    <input type="number" id="kdInput" step="0.01" style="width:100px; padding:8px; background:#0f172a; color:#e2e8f0; border:1px solid #334155;">
    <button id="setKdBtn" style="background:#0ea5e9; color:white; border:none; padding:8px 16px; border-radius:8px; cursor:pointer;">Set Kd</button>
    <div id="kdStatus" style="color:#94a3b8; font-size:0.85rem; margin-top:10px;"></div>
  </div>

<script>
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
  const target = parseFloat(document.getElementById('targetTempInput').value);
  const res = await fetch('/api/set_target_temp', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ target }) });
  const data = await res.json();
  document.getElementById('targetTempStatus').textContent = data.status === 'ok' ? `Target set to ${data.target}°C (Aiming: ${data.actual_target_sent}°C)` : 'Failed';
});

function wireGainControl(buttonId, inputId, statusId, endpoint, fieldName) {
  document.getElementById(buttonId).addEventListener('click', async () => {
    const value = parseFloat(document.getElementById(inputId).value);
    const body = {};
    body[fieldName] = value;
    const res = await fetch(endpoint, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(body) });
    const data = await res.json();
    document.getElementById(statusId).textContent = data.status === 'ok' ? `${fieldName} set to ${data[fieldName]}` : 'Failed';
  });
}

wireGainControl('setKpBtn', 'kpInput', 'kpStatus', '/api/set_kp', 'kp');
wireGainControl('setKiBtn', 'kiInput', 'kiStatus', '/api/set_ki', 'ki');
wireGainControl('setKdBtn', 'kdInput', 'kdStatus', '/api/set_kd', 'kd');
</script>
<script>""" + TEMP_BAR_JS + """</script>
</body>
</html>
"""

@app.route("/")
def bayesian_page(): return Response(BAYESIAN_HTML, mimetype="text/html")
@app.route("/control")
def control_redirect(): return redirect("/control/manual")
@app.route("/control/manual")
def manual_page(): return Response(MANUAL_HTML, mimetype="text/html")
@app.route("/control/feedforward")
def feedforward_page(): return Response(FEEDFORWARD_HTML, mimetype="text/html")
@app.route("/control/feedback")
def feedback_page(): return Response(FEEDBACK_HTML, mimetype="text/html")

def run_dashboard_server():
    app.run(host="0.0.0.0", port=8080, debug=False, use_reloader=False, threaded=True)

if __name__ == "__main__":
    client.connect(MQTT_HOST, MQTT_PORT, keepalive=60)
    threading.Thread(target=simulation_clock_loop, daemon=True).start()
    threading.Thread(target=run_dashboard_server, daemon=True).start()
    print("Dashboard running at http://127.0.0.1:8080\n")
    client.loop_forever()
