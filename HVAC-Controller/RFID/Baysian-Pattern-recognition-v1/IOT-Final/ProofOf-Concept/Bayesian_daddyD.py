"""
Bayesian occupancy prediction model -- runs locally on your PC, free.
Communicates with your ESP32 via your existing HiveMQ Cloud broker.

Uses a SIMULATED clock (not real wall-clock time) so you can watch the
whole learning process happen quickly instead of waiting real days:
  - Each 30-minute slot = ~0.21 real seconds
  - One full simulated day = 48 slots = ~10 real seconds
  - First 5 simulated days = TRAINING mode (just recording patterns)
  - After that = ADAPTIVE mode (predictive pre-start based on learned patterns)

ALSO serves a live local dashboard at http://localhost:8080 while running.

Install once:
    pip install paho-mqtt certifi flask

Fill in your real HiveMQ credentials below before running.
"""

import json
import time
import threading
import certifi
import paho.mqtt.client as mqtt
from flask import Flask, jsonify, Response

# --- YOUR REAL HiveMQ Cloud credentials ---
MQTT_HOST = "f13d1564bf5e4815830680c86f6f5ffe.s1.eu.hivemq.cloud"
MQTT_PORT = 8883
MQTT_USER = "Derek"
MQTT_PASS = "DerekLovesForest"

CHECKIN_TOPIC = "hvac/checkin"
ACTIVATE_TOPIC_TEMPLATE = "hvac/room/{room}/activate"

# --- Model parameters ---
NUM_DAYS = 7
NUM_SLOTS = 48
ROOMS = ["A", "B"]
THRESHOLD = 0.50
FORGETTING_FACTOR = 0.90
LEAD_SLOTS = 1              # predict 1 slot (30 simulated minutes) ahead
TRAINING_DAYS = 5           # simulated days of pure observation before predicting
SECONDS_PER_SLOT = 10/48   # real seconds per simulated 30-minute slot (~10s per full day)
CONFIRMED_HOLD_SLOTS = 4    # how many slots a CONFIRMED (real check-in) activation
                            # stays on before expiring if no new check-in extends it

# alpha/beta counters: model[room][day][slot] = [alpha, beta]
model = {
    room: [[[1.0, 1.0] for _ in range(NUM_SLOTS)] for _ in range(NUM_DAYS)]
    for room in ROOMS
}

# Recent check-in history, for the dashboard (most recent first)
checkin_history = []
MAX_HISTORY = 50

# --- Simulated clock state ---
sim_lock = threading.Lock()
sim_day = 0
sim_slot = 0
total_slots_elapsed = 0

# --- Per-room activation state ---
# active: is the AC currently considered ON for this room
# pre_started: True if activation came from a PREDICTION, not a real check-in yet
# confirmed_this_slot: reset every slot, set True when a real check-in happens this slot
room_state = {
    room: {"active": False, "pre_started": False, "confirmed_this_slot": False,
           "hold_remaining": 0}
    for room in ROOMS
}

def is_training_mode():
    return (total_slots_elapsed // NUM_SLOTS) < TRAINING_DAYS

def raw_probability(room, day, slot):
    alpha, beta = model[room][day][slot]
    return alpha / (alpha + beta)

def smoothed_probability(room, day, slot):
    prev_slot = (slot - 1) % NUM_SLOTS
    next_slot = (slot + 1) % NUM_SLOTS
    return (0.6 * raw_probability(room, day, slot) +
            0.2 * raw_probability(room, day, prev_slot) +
            0.2 * raw_probability(room, day, next_slot))

def should_activate(room, day, slot):
    lookahead_slot = (slot + LEAD_SLOTS) % NUM_SLOTS
    prob = smoothed_probability(room, day, lookahead_slot)
    return prob > THRESHOLD

def apply_forgetting_factor():
    for room in ROOMS:
        for day in range(NUM_DAYS):
            for slot in range(NUM_SLOTS):
                model[room][day][slot][0] *= FORGETTING_FACTOR
                model[room][day][slot][1] *= FORGETTING_FACTOR

def record_checkin(room):
    """Called whenever a REAL RFID check-in message arrives via MQTT."""
    with sim_lock:
        day, slot = sim_day, sim_slot

        model[room][day][slot][0] += 1.0   # increment alpha (arrival observed)
        prob = smoothed_probability(room, day, slot)
        room_state[room]["confirmed_this_slot"] = True

        # Recompute active PURELY based on probability crossing the
        # threshold -- a real check-in doesn't force it on unconditionally,
        # it just updates the data that this check reads.
        new_active = (prob > THRESHOLD)
        if new_active != room_state[room]["active"]:
            room_state[room]["active"] = new_active
            topic = ACTIVATE_TOPIC_TEMPLATE.format(room=room)
            client.publish(topic, json.dumps({"activate": new_active}))
            print(f"[MQTT] Published Room {room} activate={new_active} "
                  f"(immediate, from real check-in)")

    mode = "TRAINING" if is_training_mode() else "ADAPTIVE"
    print(f"[MODEL:{mode}] Check-in: room={room} day={day} slot={slot} "
          f"-> smoothed probability now {prob:.3f}")

    checkin_history.insert(0, {
        "time": time.strftime("%Y-%m-%d %H:%M:%S"),
        "room": room,
        "day": day,
        "slot": slot,
        "probability": round(prob, 4)
    })
    del checkin_history[MAX_HISTORY:]

def slot_to_clock(slot):
    """Convert a slot number (0-47) into a HH:MM 24-hour clock string."""
    hour = slot // 2
    minute = 0 if slot % 2 == 0 else 30
    return f"{hour:02d}:{minute:02d}"

def advance_simulated_clock():
    """Runs once per SECONDS_PER_SLOT, advancing the simulated clock and
    handling the confirm-or-shutoff logic for predictive pre-starts."""
    global sim_day, sim_slot, total_slots_elapsed

    with sim_lock:
        # --- Resolve the slot that just ended ---
        for room in ROOMS:
            state = room_state[room]

            # Record a "no arrival" observation for learning purposes only --
            # this still feeds future predictions, but no longer gates the
            # LED/active state directly.
            if not state["confirmed_this_slot"]:
                model[room][sim_day][sim_slot][1] += 1.0   # increment beta

            state["confirmed_this_slot"] = False  # reset for the new slot

        # --- Advance the clock ---
        sim_slot += 1
        total_slots_elapsed += 1
        if sim_slot >= NUM_SLOTS:
            sim_slot = 0
            sim_day = (sim_day + 1) % NUM_DAYS
            apply_forgetting_factor()
            print(f"[MODEL] Simulated day complete -> forgetting factor applied. "
                  f"Days completed: {total_slots_elapsed // NUM_SLOTS}")

        # --- Direct probability-driven activation, ALWAYS live --
        # (both training and adaptive mode) -- purely: is THIS slot's
        # learned probability above the threshold, right now?
        for room in ROOMS:
            prob_now = smoothed_probability(room, sim_day, sim_slot)
            new_active = (prob_now > THRESHOLD)
            if new_active != room_state[room]["active"]:
                room_state[room]["active"] = new_active
                topic = ACTIVATE_TOPIC_TEMPLATE.format(room=room)
                client.publish(topic, json.dumps({"activate": new_active}))
                print(f"[MQTT] Published Room {room} activate={new_active} "
                      f"(immediate, on state change)")

def simulated_clock_loop():
    while True:
        time.sleep(SECONDS_PER_SLOT)
        advance_simulated_clock()

# --- MQTT setup ---
client = mqtt.Client(callback_api_version=mqtt.CallbackAPIVersion.VERSION1,
                      client_id="bayesian-model-pc")
client.username_pw_set(MQTT_USER, MQTT_PASS)
client.tls_set(ca_certs=certifi.where())

def on_connect(client, userdata, flags, rc):
    print(f"Connected to HiveMQ (rc={rc})")
    client.subscribe(CHECKIN_TOPIC)
    print(f"Subscribed to {CHECKIN_TOPIC}")

def on_message(client, userdata, msg):
    try:
        payload = json.loads(msg.payload.decode())
        room = payload["room"]
        record_checkin(room)
    except Exception as e:
        print(f"[ERROR] Could not process message: {e}")

client.on_connect = on_connect
client.on_message = on_message

# ---------------------------------------------------------------------------
# Local dashboard (Flask)
# ---------------------------------------------------------------------------
app = Flask(__name__)

@app.route("/api/reset", methods=["POST"])
def api_reset():
    global model, checkin_history, sim_day, sim_slot, total_slots_elapsed, room_state

    with sim_lock:
        model = {
            room: [[[1.0, 1.0] for _ in range(NUM_SLOTS)] for _ in range(NUM_DAYS)]
            for room in ROOMS
        }
        checkin_history = []
        sim_day = 0
        sim_slot = 0
        total_slots_elapsed = 0
        room_state = {
            room: {"active": False, "pre_started": False, "confirmed_this_slot": False,
                   "hold_remaining": 0}
            for room in ROOMS
        }

    print("[MODEL] Full reset triggered from dashboard -- back to day 0, slot 0.")
    return jsonify({"status": "reset complete"})

@app.route("/api/state")
def api_state():
    with sim_lock:
        day, slot, elapsed = sim_day, sim_slot, total_slots_elapsed

    rooms_data = {}
    for room in ROOMS:
        probabilities = [round(smoothed_probability(room, day, s), 4)
                          for s in range(NUM_SLOTS)]
        rooms_data[room] = {
            "current_smoothed_probability": probabilities[slot],
            "active": room_state[room]["active"],
            "pre_started": room_state[room]["pre_started"],
            "probabilities_today": probabilities
        }

    return jsonify({
        "training_mode": is_training_mode(),
        "days_completed": elapsed // NUM_SLOTS,
        "training_days_required": TRAINING_DAYS,
        "current_day": day,
        "current_slot": slot,
        "current_clock": slot_to_clock(slot),
        "rooms": rooms_data,
        "recent_checkins": checkin_history
    })

DASHBOARD_HTML = """
<!DOCTYPE html>
<html lang="en">
<head>
<meta charset="UTF-8">
<title>Bayesian Occupancy Dashboard</title>
<script src="https://cdnjs.cloudflare.com/ajax/libs/Chart.js/4.4.0/chart.umd.min.js"></script>
<style>
  body { font-family: -apple-system, sans-serif; background: #0f172a; color: #e2e8f0; margin: 0; padding: 24px; }
  h1 { font-size: 1.4rem; margin-bottom: 4px; }
  .subtitle { color: #94a3b8; margin-bottom: 20px; font-size: 0.9rem; }
  .clockbar { display: flex; gap: 16px; align-items: center; margin-bottom: 20px; flex-wrap: wrap; }
  .clock { background: #1e293b; border-radius: 10px; padding: 10px 20px; font-size: 1.3rem; font-weight: 600; }
  .mode-badge { padding: 6px 14px; border-radius: 999px; font-size: 0.8rem; font-weight: 600; }
  .mode-training { background: #78350f; color: #fcd34d; }
  .mode-adaptive { background: #064e3b; color: #6ee7b7; }
  .progress-text { font-size: 0.85rem; color: #94a3b8; }
  .cards { display: flex; gap: 16px; margin-bottom: 24px; flex-wrap: wrap; }
  .card { background: #1e293b; border-radius: 10px; padding: 16px 24px; min-width: 220px; }
  .card .label { font-size: 0.8rem; color: #94a3b8; }
  .card .value { font-size: 1.6rem; font-weight: 600; margin-top: 4px; }
  .card .sub { font-size: 0.8rem; margin-top: 6px; padding: 3px 8px; border-radius: 6px; display: inline-block; }
  .status-active { background: #064e3b; color: #6ee7b7; }
  .status-prestart { background: #78350f; color: #fcd34d; }
  .status-off { background: #334155; color: #94a3b8; }
  .chart-container { background: #1e293b; border-radius: 10px; padding: 16px; margin-bottom: 24px; }
  table { width: 100%; border-collapse: collapse; background: #1e293b; border-radius: 10px; overflow: hidden; }
  th, td { text-align: left; padding: 10px 14px; font-size: 0.85rem; }
  th { background: #263449; color: #94a3b8; }
  tr:nth-child(even) { background: #1a2436; }
</style>
</head>
<body>

  <h1>Bayesian Occupancy Dashboard</h1>
  <div class="subtitle">Simulated clock: 5 real seconds = 1 half-hour slot</div>

  <div class="clockbar">
    <div class="clock" id="clockDisplay">--:--</div>
    <div class="mode-badge" id="modeBadge">--</div>
    <div class="progress-text" id="progressText"></div>
    <button id="resetBtn" style="margin-left: auto; background: #7f1d1d; color: #fecaca; border: none; padding: 8px 16px; border-radius: 8px; cursor: pointer; font-size: 0.85rem;">Reset to 0</button>
  </div>

  <div class="cards" id="roomCards"></div>

  <div class="chart-container">
    <canvas id="probChart" height="90"></canvas>
    <div style="font-size: 0.8rem; color: #94a3b8; margin-top: 10px;">
      Thicker, brighter line segments = probability above the 50% activation threshold (red dashed line).
      Dimmer, thinner segments = below threshold. White-bordered dot = current time.
    </div>
  </div>

  <h2 style="font-size:1.1rem;">Recent Check-ins</h2>
  <table id="historyTable">
    <thead><tr><th>Time</th><th>Room</th><th>Day</th><th>Slot</th><th>Probability</th></tr></thead>
    <tbody></tbody>
  </table>

<script>
let chart;
const roomColors = { A: '#f97316', B: '#38bdf8' };
const dayNames = ['Sunday','Monday','Tuesday','Wednesday','Thursday','Friday','Saturday'];

// Build 48 clock-time labels ("12:00 AM", "12:30 AM", ... "11:30 PM")
function buildTimeLabels() {
  const labels = [];
  for (let slot = 0; slot < 48; slot++) {
    const hour24 = Math.floor(slot / 2);
    const minute = (slot % 2 === 0) ? '00' : '30';
    const period = hour24 < 12 ? 'AM' : 'PM';
    let hour12 = hour24 % 12;
    if (hour12 === 0) hour12 = 12;
    labels.push(`${hour12}:${minute} ${period}`);
  }
  return labels;
}
const timeLabels = buildTimeLabels();

function initChart() {
  const ctx = document.getElementById('probChart').getContext('2d');
  chart = new Chart(ctx, {
    type: 'line',
    data: { labels: timeLabels, datasets: [] },
    options: {
      responsive: true,
      animation: false,
      interaction: { mode: 'index', intersect: false },
      plugins: {
        legend: { labels: { color: '#e2e8f0' } },
        title: {
          display: true,
          text: 'Occupancy Probability Throughout the Day',
          color: '#e2e8f0',
          font: { size: 15 }
        },
        tooltip: {
          callbacks: {
            title: (items) => timeLabels[items[0].dataIndex]
          }
        }
      },
      scales: {
        y: {
          min: 0, max: 1,
          title: { display: true, text: 'Probability of occupancy', color: '#e2e8f0' },
          ticks: { color: '#94a3b8', callback: (v) => (v*100).toFixed(0) + '%' },
          grid: { color: '#334155' }
        },
        x: {
          title: { display: true, text: 'Time of day', color: '#e2e8f0' },
          ticks: {
            color: '#94a3b8',
            maxRotation: 0,
            autoSkip: true,
            maxTicksLimit: 12   // roughly every 2 hours, avoids label clutter
          },
          grid: { color: '#334155' }
        }
      }
    }
  });
}

function statusInfo(room) {
  if (room.active) return { text: 'ACTIVE (probability above threshold)', cls: 'status-active' };
  return { text: 'OFF', cls: 'status-off' };
}

async function refresh() {
  try {
    const res = await fetch('/api/state');
    const data = await res.json();

    document.getElementById('clockDisplay').textContent =
      dayNames[data.current_day] + ' ' + data.current_clock;

    const modeBadge = document.getElementById('modeBadge');
    if (data.training_mode) {
      modeBadge.textContent = 'TRAINING MODE';
      modeBadge.className = 'mode-badge mode-training';
      document.getElementById('progressText').textContent =
        `Day ${data.days_completed + 1} of ${data.training_days_required}`;
    } else {
      modeBadge.textContent = 'ADAPTIVE MODE';
      modeBadge.className = 'mode-badge mode-adaptive';
      document.getElementById('progressText').textContent =
        `Learning complete after ${data.training_days_required} days -- now predicting`;
    }

    const cardsDiv = document.getElementById('roomCards');
    cardsDiv.innerHTML = '';
    chart.data.datasets = [];

    // Keep the chart title in sync with whichever day is currently showing
    chart.options.plugins.title.text =
      `Occupancy Probability Throughout ${dayNames[data.current_day]}`;

    // Threshold reference line (matches THRESHOLD=0.50 in the model)
    chart.data.datasets.push({
      label: 'Activation threshold (50%)',
      data: new Array(48).fill(0.50),
      borderColor: '#ef4444',
      borderDash: [6, 4],
      borderWidth: 1.5,
      pointRadius: 0,
      fill: false
    });

    for (const room in data.rooms) {
      const r = data.rooms[room];
      const status = statusInfo(r);

      cardsDiv.innerHTML += `
        <div class="card">
          <div class="label">Room ${room}</div>
          <div class="value">${(r.current_smoothed_probability*100).toFixed(1)}%</div>
          <div class="sub ${status.cls}">${status.text}</div>
        </div>`;

      // Main probability curve for this room, filled underneath, with
      // segments above the 20% threshold drawn brighter/thicker so rises
      // past the activation point are immediately obvious
      chart.data.datasets.push({
        label: 'Room ' + room,
        data: r.probabilities_today,
        borderColor: roomColors[room],
        backgroundColor: roomColors[room] + '33',
        fill: true,
        tension: 0.3,
        pointRadius: 0,
        borderWidth: 2,
        segment: {
          borderColor: (ctx) => {
            const above = ctx.p0.parsed.y >= 0.50 || ctx.p1.parsed.y >= 0.50;
            return above ? roomColors[room] : roomColors[room] + '55';
          },
          borderWidth: (ctx) => {
            const above = ctx.p0.parsed.y >= 0.50 || ctx.p1.parsed.y >= 0.50;
            return above ? 4 : 1.5;
          }
        }
      });

      // A single highlighted point marking "right now" on the curve
      const nowMarker = new Array(48).fill(null);
      nowMarker[data.current_slot] = r.current_smoothed_probability;
      chart.data.datasets.push({
        label: 'Room ' + room + ' (now)',
        data: nowMarker,
        borderColor: roomColors[room],
        backgroundColor: '#ffffff',
        pointRadius: 6,
        pointBorderWidth: 2,
        showLine: false
      });
    }
    chart.update();

    const tbody = document.querySelector('#historyTable tbody');
    tbody.innerHTML = '';
    data.recent_checkins.forEach(row => {
      tbody.innerHTML += `<tr><td>${row.time}</td><td>${row.room}</td><td>${row.day}</td><td>${row.slot}</td><td>${(row.probability*100).toFixed(1)}%</td></tr>`;
    });

  } catch (err) {
    console.error('Failed to refresh dashboard:', err);
  }
}

initChart();
refresh();
setInterval(refresh, 1000);

document.getElementById('resetBtn').addEventListener('click', async () => {
  if (!confirm('Reset the dashboard back to day 0, slot 0? This clears all learned data.')) return;
  await fetch('/api/reset', { method: 'POST' });
  refresh();
});
</script>

</body>
</html>
"""

@app.route("/")
def dashboard():
    return Response(DASHBOARD_HTML, mimetype="text/html")

def run_dashboard_server():
    app.run(host="0.0.0.0", port=8080, debug=False, use_reloader=False)

if __name__ == "__main__":
    client.connect(MQTT_HOST, MQTT_PORT, keepalive=60)

    clock_thread = threading.Thread(target=simulated_clock_loop, daemon=True)
    clock_thread.start()

    dashboard_thread = threading.Thread(target=run_dashboard_server, daemon=True)
    dashboard_thread.start()
    print("Dashboard running at http://localhost:8080\n")

    print(f"Bayesian model running. Simulated clock: {SECONDS_PER_SLOT}s per slot, "
          f"{TRAINING_DAYS} training days before adaptive mode.")
    print("Listening for check-ins...")
    client.loop_forever()
