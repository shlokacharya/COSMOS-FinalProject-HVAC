  /*
  Two-room Bayesian HVAC controller for an ESP32

  For now, RFID check-ins are simulated through Serial Monitor:
    CHECKIN A -> Room A
    CHECKIN B -> Room B

  Both rooms use the same repeated-day timeline. The learning phase lasts five
  simulated repetitions, with 48 half-hour slots in each repetition. A card
  scan updates only that room's model and initially activates that room. After
  learning, a room can also become active for a
  30-minute pre-start when its probability exceeds the common threshold.

  Three ultrasonic sensors maintain the room demand:
    Room A sensor       -> refreshes Room A's two-hour motion timer
    Room B left sensor  -> refreshes Room B's two-hour motion timer
    Room B right sensor -> refreshes Room B's two-hour motion timer

  A valid CHECKIN command starts an initial two-hour safety window. Confirmed
  ultrasonic motion then refreshes that room's deadline. If Room A or Room B
  receives no confirmed presence for two simulated hours, only that room is
  removed from the main airflow demand. The AC switches off when both rooms
  have expired.

  Main airflow servo positions:
    Room A only -> 135 degrees
    Room B only -> 45 degrees
    Both rooms  -> 90 degrees
    AC off      -> 90-degree parked position

  The two ultrasonic sensors inside Room B also direct its downstream servo:
    Room B left  -> directs Room B airflow left
    Room B right -> directs Room B airflow right

  Ultrasonic detections cannot start an empty room by themselves. They refresh
  a room only after a CHECKIN command; detections during pre-start are ignored.

  GPIO 18 drives the Peltier power module whenever AC is ON. The same state is
  reported in Serial Monitor and on the browser dashboard. The MFRC522 wiring
  is reserved for later, but the reader is not used in this temporary version.
*/

#include <ESP32Servo.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>
#include <math.h>

// ---------------------------------------------------------------------------
// Simulation and room configuration
// ---------------------------------------------------------------------------

constexpr uint8_t ROOM_COUNT = 2;
constexpr uint8_t ROOM_1 = 0;
constexpr uint8_t ROOM_2 = 1;

const char *ROOM_NAMES[ROOM_COUNT] = {"Room A", "Room B"};

// One repeated simulated day is 48 x 5 seconds = 240 seconds.
// Each 5 real seconds represents one simulated 30-minute slot.
// Five training repetitions therefore take 20 real minutes.
constexpr uint32_t REAL_MILLISECONDS_PER_SLOT = 5000;
constexpr uint16_t MINUTES_PER_SLOT = 30;
constexpr uint8_t SLOTS_PER_DAY = 48;
constexpr uint8_t WEEKDAY_COUNT = 1;
constexpr uint16_t INITIAL_TRAINING_DAYS = 5;

constexpr uint16_t MOTION_ROOM_HOLD_MINUTES = 120;
constexpr uint16_t PRESTART_HOLD_MINUTES = 30;

const char *WEEKDAY_NAMES[WEEKDAY_COUNT] = {"Repeated Day"};

// ---------------------------------------------------------------------------
// Hardware layout and temporarily reserved pins
// ---------------------------------------------------------------------------

// The MFRC522 is not initialized while CHECKIN commands replace real scans.
// These constants reserve its future wiring so no other device uses the pins.
constexpr uint8_t RFID_SS_PIN = 21;
constexpr uint8_t RFID_RST_PIN = 22;
constexpr uint8_t RFID_SCK_PIN = 5;
constexpr uint8_t RFID_MISO_PIN = 19;
constexpr uint8_t RFID_MOSI_PIN = 23;

constexpr uint8_t PELTIER_POWER_SIGNAL_PIN = 18;
constexpr uint8_t PELTIER_ACTIVE_LEVEL = HIGH;
constexpr uint8_t PELTIER_INACTIVE_LEVEL = LOW;

// Reserved for the later temperature-control stage. This sketch does not read
// the DHT11 sensors yet, so it does not require the DHT library.
constexpr uint8_t ROOM_1_DHT_DATA_PIN = 4;
constexpr uint8_t ROOM_2_DHT_DATA_PIN = 32;

// ---------------------------------------------------------------------------
// Airflow servos
// ---------------------------------------------------------------------------

// The main servo routes air between Room A and Room B.
const int ROOM_SELECTOR_SERVO_PIN = 25;
constexpr uint8_t SERVO_ROOM_2_ANGLE = 45;
constexpr uint8_t SERVO_BOTH_ROOMS_ANGLE = 90;
constexpr uint8_t SERVO_ROOM_1_ANGLE = 135;

Servo roomSelectorServo;
int currentServoAngle = -1;

// The second servo is inside Room B and splits its air left/right.
const int ROOM1_SERVO_PIN = 26;
constexpr uint8_t ROOM_B_SERVO_RIGHT_ANGLE = 45;
constexpr uint8_t ROOM_B_SERVO_BOTH_ANGLE = 90;
constexpr uint8_t ROOM_B_SERVO_LEFT_ANGLE = 135;

Servo room1Servo;
int currentRoomBServoAngle = -1;

// ---------------------------------------------------------------------------
// Three interior ultrasonic sensors
// ---------------------------------------------------------------------------

// Variable names below are retained from the supplied three-sensor sketch.
// Mapping: zone1 = Room B left, zone2 = Room B right, zone3 = Room A.
// IMPORTANT: HC-SR04 Echo is normally 5 V. Use a voltage divider or level
// shifter on every Echo line because ESP32 GPIO pins are 3.3 V only.
#define TRIG1 27
#define ECHO1 33

#define TRIG2 12
#define ECHO2 35

#define TRIG3 14
#define ECHO3 34

const float HYSTERESIS = 2.0F;
const float FILTER_ALPHA = 0.50F;
const unsigned long OCCUPANCY_WINDOW = 2500;
const int REQUIRED_OCCUPIED_VOTES = 6;
const unsigned long SAMPLE_RATE = 250;
const int TRIGGER_PULSE_TIME = 10;
const unsigned long ECHO_TIMEOUT = 10000;
const float SOUND_SPEED = 0.0343F;
const int SENSOR_DELAY = 500;
const bool SERIAL_PLOTTER = false;
const float INITIAL_FILTERED_DISTANCE = 30.0F;
const float MOVEMENT_THRESHOLD = 0.3F;

// This is measured in simulated minutes. With the current accelerated clock,
// 120 simulated minutes equals 20 real seconds.
const unsigned long NO_MOVEMENT_TIMEOUT = 120;

const float ROOM1_MAX_DISTANCE = 15.0F;
const float ROOM2_MAX_DISTANCE = 30.0F;

bool acOn = false;
uint64_t lastMovementTime[ROOM_COUNT] = {0, 0};

struct Zone {
  float filtered = INITIAL_FILTERED_DISTANCE;
  bool occupied = false;
  unsigned long occupiedVoteTimes[REQUIRED_OCCUPIED_VOTES * 2];
  unsigned long emptyVoteTimes[REQUIRED_OCCUPIED_VOTES * 2];
  int occupiedIndex = 0;
  int emptyIndex = 0;
};

Zone zone1;
Zone zone2;
Zone zone3;

unsigned long lastUltrasonicSampleMs = 0;

// ---------------------------------------------------------------------------
// Bayesian model
// ---------------------------------------------------------------------------

constexpr float PRIOR_PROBABILITY = 0.05F;
constexpr float PRIOR_STRENGTH = 4.0F;
constexpr float PRIOR_ALPHA = PRIOR_PROBABILITY * PRIOR_STRENGTH;
constexpr float PRIOR_BETA = (1.0F - PRIOR_PROBABILITY) * PRIOR_STRENGTH;

constexpr float DEFAULT_FORGETTING_FACTOR = 0.90F;
constexpr float DEFAULT_START_THRESHOLD = 0.20F;
constexpr uint16_t DEFAULT_PRESTART_LEAD_MINUTES = 30;

struct SavedModel {
  uint32_t magic;
  uint16_t version;
  uint16_t completedDays;
  float alpha[ROOM_COUNT][WEEKDAY_COUNT][SLOTS_PER_DAY];
  float beta[ROOM_COUNT][WEEKDAY_COUNT][SLOTS_PER_DAY];
  float forgettingFactor;
  float startThreshold;
  uint16_t prestartLeadMinutes;
};

constexpr uint32_t MODEL_MAGIC = 0x48564143;
constexpr uint16_t MODEL_VERSION = 3;

SavedModel model;
Preferences preferences;

// ---------------------------------------------------------------------------
// Runtime demand and dashboard state
// ---------------------------------------------------------------------------

struct RoomRuntime {
  uint64_t motionUntilMinute;
  uint64_t prestartUntilMinute;
  int64_t lastPrestartForecastSlot;
  bool rfidConfirmed;
};

RoomRuntime roomRuntime[ROOM_COUNT];

// These flags are deliberately separate from the raw sensor state. If a Room B
// interior sensor sees something before anybody checks in, that detection is
// ignored and cannot start controlling the split servo later.
bool roomBLeftAuthorizedOccupied = false;
bool roomBRightAuthorizedOccupied = false;

WebServer server(80);
String serialInput;

uint32_t simulationStartedAtMs = 0;
uint64_t activeAbsoluteSlot = 0;

// A half-hour slot must receive one yes/no result for each room.
bool activeSlotObserved[ROOM_COUNT] = {false, false};

int8_t lastCheckinDay[ROOM_COUNT] = {-1, -1};
int8_t lastCheckinSlot[ROOM_COUNT] = {-1, -1};

// ---------------------------------------------------------------------------
// Dashboard
// ---------------------------------------------------------------------------

const char DASHBOARD_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>Two-room Bayesian HVAC</title>
  <style>
    :root {
      color-scheme: dark;
      --bg:#10141c; --surface:#19212d; --surface2:#222d3c;
      --text:#ecf2f8; --muted:#aab7c6; --grid:#394657;
      --room1:#62d6a2; --room2:#5ca9ff; --now:#ff7b72;
      --air:#8ee9ff; --duct:#334155; --metal:#d8e2ee;
    }
    * { box-sizing:border-box; }
    body {
      margin:0; padding:20px; background:var(--bg); color:var(--text);
      font-family:system-ui,-apple-system,BlinkMacSystemFont,"Segoe UI",sans-serif;
    }
    main { width:min(1100px,100%); margin:0 auto; }
    h1 { margin:0 0 4px; font-size:clamp(1.4rem,4vw,2rem); }
    .subtitle { margin:0 0 18px; color:var(--muted); }
    .status-grid {
      display:grid; grid-template-columns:repeat(auto-fit,minmax(150px,1fr));
      gap:10px; margin-bottom:14px;
    }
    .card {
      background:var(--surface); border:1px solid var(--grid);
      border-radius:12px; padding:12px 14px;
    }
    .label { color:var(--muted); font-size:.8rem; margin-bottom:4px; }
    .value { font-size:1.02rem; font-weight:600; }
    .toolbar {
      display:flex; flex-wrap:wrap; align-items:center;
      justify-content:space-between; gap:10px; margin-bottom:8px;
    }
    select {
      color:var(--text); background:var(--surface2); border:1px solid var(--grid);
      border-radius:8px; padding:7px 10px;
    }
    canvas { display:block; width:100%; height:360px; }
    .legend { display:flex; flex-wrap:wrap; gap:16px; color:var(--muted); font-size:.84rem; }
    .key { display:inline-flex; align-items:center; gap:6px; }
    .line { width:18px; height:3px; border-radius:2px; background:var(--room1); }
    .line.room2 { background:var(--room2); }
    .line.now { background:var(--now); }
    .vent-card { margin-bottom:14px; overflow:hidden; }
    .vent-heading {
      display:flex; flex-wrap:wrap; justify-content:space-between;
      align-items:baseline; gap:8px; margin-bottom:4px;
    }
    .vent-heading h2 { margin:0; font-size:1.05rem; }
    .vent-heading span { color:var(--muted); font-size:.85rem; }
    .vent-diagram { display:block; width:100%; height:auto; max-height:390px; }
    .room-box { fill:var(--surface2); stroke:var(--grid); stroke-width:2; }
    .room-box.active-room1 { stroke:var(--room1); }
    .room-box.active-room2 { stroke:var(--room2); }
    .room-label { fill:var(--text); font:600 20px system-ui,sans-serif; }
    .room-status { fill:var(--muted); font:14px system-ui,sans-serif; }
    .duct-body { fill:var(--duct); stroke:var(--grid); stroke-width:2; }
    .flow-path {
      fill:none; stroke:var(--grid); stroke-width:12; stroke-linecap:round;
      stroke-dasharray:10 14; opacity:.45;
    }
    .flow-path.room-a-flow.flowing { stroke:var(--room1); opacity:1; animation:airMove .65s linear infinite; }
    .flow-path.room-b-flow.flowing,
    .flow-path.room-b-left-flow.flowing,
    .flow-path.room-b-right-flow.flowing {
      stroke:var(--room2); opacity:1; animation:airMove .65s linear infinite;
    }
    .servo-hub { fill:var(--metal); stroke:var(--bg); stroke-width:3; }
    .servo-vane {
      stroke:var(--metal); stroke-width:14; stroke-linecap:round;
      filter:url(#ventGlow); transition:transform .35s ease;
    }
    .fan-ring { fill:var(--surface2); stroke:var(--air); stroke-width:3; }
    .fan-blade { fill:var(--air); opacity:.85; }
    .fan-rotor { transform-origin:430px 180px; }
    .fan-rotor.running { animation:fanSpin .8s linear infinite; }
    .ac-label { fill:var(--text); font:600 14px system-ui,sans-serif; }
    .angle-readout { fill:var(--air); font:600 15px system-ui,sans-serif; }
    @keyframes airMove { to { stroke-dashoffset:-48; } }
    @keyframes fanSpin { to { transform:rotate(360deg); } }
    @media (prefers-reduced-motion:reduce) {
      .flow-path.room-a-flow.flowing,
      .flow-path.room-b-flow.flowing,
      .flow-path.room-b-left-flow.flowing,
      .flow-path.room-b-right-flow.flowing,
      .fan-rotor.running { animation:none; }
      .servo-vane { transition:none; }
    }
    #connection { color:var(--muted); font-size:.85rem; }
    @media (max-width:560px) { body{padding:12px} canvas{height:300px} }
  </style>
</head>
<body>
<main>
  <h1>Two-room Bayesian HVAC</h1>
  <p class="subtitle">Repeated-day learning with per-room motion timeouts and two-stage airflow control</p>

  <section class="status-grid" aria-label="System status">
    <div class="card"><div class="label">Simulated time</div><div class="value" id="time">Connecting...</div></div>
    <div class="card"><div class="label">AC</div><div class="value" id="ac">-</div></div>
    <div class="card"><div class="label">Main servo</div><div class="value" id="servo">-</div></div>
    <div class="card"><div class="label">Room B split servo</div><div class="value" id="room-b-servo">-</div></div>
    <div class="card"><div class="label">Room A</div><div class="value" id="room1">-</div></div>
    <div class="card"><div class="label">Room B</div><div class="value" id="room2">-</div></div>
    <div class="card"><div class="label">Learning phase</div><div class="value" id="phase">-</div></div>
  </section>

  <section class="card vent-card" aria-labelledby="vent-title">
    <div class="vent-heading">
      <h2 id="vent-title">Live airflow position</h2>
      <span id="vent-detail">Waiting for controller...</span>
    </div>
    <svg class="vent-diagram" id="vent-diagram" viewBox="0 0 1000 360"
         role="img" aria-label="Live airflow vent diagram">
      <defs>
        <filter id="ventGlow" x="-60%" y="-60%" width="220%" height="220%">
          <feGaussianBlur stdDeviation="4" result="blur"/>
          <feMerge><feMergeNode in="blur"/><feMergeNode in="SourceGraphic"/></feMerge>
        </filter>
      </defs>

      <rect id="room1-box" class="room-box" x="20" y="112" width="220" height="136" rx="18"/>
      <text class="room-label" x="130" y="154" text-anchor="middle">ROOM A</text>
      <text class="room-status" id="room1-diagram-status" x="130" y="184" text-anchor="middle">Off</text>
      <text class="room-status" id="room-a-sensor-state" x="130" y="210" text-anchor="middle">Sensor: clear</text>
      <rect class="duct-body" x="28" y="166" width="34" height="28" rx="5"/>

      <rect id="room2-box" class="room-box" x="640" y="20" width="340" height="320" rx="22"/>
      <text class="room-label" x="700" y="54">ROOM B</text>
      <text class="room-status" id="room2-diagram-status" x="700" y="79">Off</text>
      <text class="room-status" id="room-b-sensor-state" x="700" y="102">Interior sensors: clear</text>
      <text class="room-status" x="912" y="63" text-anchor="middle">LEFT ZONE</text>
      <text class="room-status" x="912" y="304" text-anchor="middle">RIGHT ZONE</text>
      <rect class="duct-body" x="940" y="70" width="28" height="48" rx="5"/>
      <rect class="duct-body" x="940" y="242" width="28" height="48" rx="5"/>

      <path class="duct-body" d="M56 158 H398 V132 H462 V158 H748 V124 H782 V236 H748 V202 H462 V228 H398 V202 H56 Z"/>
      <path class="duct-body" d="M765 180 Q840 170 945 94 L963 115 Q855 204 775 207 Z"/>
      <path class="duct-body" d="M765 180 Q840 190 945 266 L963 245 Q855 156 775 153 Z"/>

      <path id="room1-flow" class="flow-path room-a-flow" d="M414 180 H54"/>
      <path id="room2-flow" class="flow-path room-b-flow" d="M446 180 H765"/>
      <path id="room-b-left-flow" class="flow-path room-b-left-flow" d="M765 180 Q850 166 955 94"/>
      <path id="room-b-right-flow" class="flow-path room-b-right-flow" d="M765 180 Q850 194 955 266"/>

      <line id="servo-vane" class="servo-vane" x1="535" y1="180" x2="535" y2="126"/>
      <circle class="servo-hub" cx="535" cy="180" r="14"/>
      <text id="angle-readout" class="angle-readout" x="535" y="114" text-anchor="middle">Main 90 degrees</text>

      <line id="room-b-servo-vane" class="servo-vane" x1="765" y1="180" x2="820" y2="180"/>
      <circle class="servo-hub" cx="765" cy="180" r="14"/>
      <text id="room-b-angle-readout" class="angle-readout" x="765" y="224" text-anchor="middle">Split 90 degrees</text>

      <circle class="fan-ring" cx="430" cy="180" r="38"/>
      <g id="fan-rotor" class="fan-rotor">
        <path class="fan-blade" d="M430 177 C423 148 444 141 449 150 C453 158 442 170 430 177Z"/>
        <path class="fan-blade" d="M433 180 C462 173 469 194 460 199 C452 203 440 192 433 180Z"/>
        <path class="fan-blade" d="M427 183 C398 190 391 169 400 164 C408 160 420 171 427 183Z"/>
        <circle class="servo-hub" cx="430" cy="180" r="8"/>
      </g>
      <text id="ac-diagram-label" class="ac-label" x="430" y="244" text-anchor="middle">AC OFF</text>
    </svg>
  </section>

  <section class="card">
    <div class="toolbar">
      <label for="day">Chart pattern:
        <select id="day">
          <option value="0">Repeated Day</option>
        </select>
      </label>
      <span id="connection">Waiting for ESP32...</span>
    </div>
    <canvas id="chart" role="img" aria-label="Room A and Room B arrival probability by half-hour"></canvas>
    <div class="legend">
      <span class="key"><span class="line"></span>Room A probability</span>
      <span class="key"><span class="line room2"></span>Room B probability</span>
      <span class="key"><span class="line now"></span>Current time</span>
    </div>
  </section>
</main>
<script>
  const daySelect = document.getElementById('day');
  const canvas = document.getElementById('chart');
  const ctx = canvas.getContext('2d');
  let lastData = null;
  let userSelectedDay = false;

  daySelect.addEventListener('change', () => {
    userSelectedDay = true;
    refresh();
  });
  window.addEventListener('resize', () => lastData && drawChart(lastData));

  function color(name) {
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  }

  function drawSeries(values, strokeColor, width, height, left, top, plotWidth, plotHeight) {
    const step = plotWidth / 47;
    ctx.strokeStyle = strokeColor;
    ctx.lineWidth = 2.5;
    ctx.beginPath();
    values.forEach((probability, slot) => {
      const x = left + slot * step;
      const y = top + plotHeight * (1 - probability);
      if (slot === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
    });
    ctx.stroke();

    values.forEach((probability, slot) => {
      const x = left + slot * step;
      const y = top + plotHeight * (1 - probability);
      ctx.fillStyle = strokeColor;
      ctx.beginPath();
      ctx.arc(x, y, 2.2, 0, Math.PI * 2);
      ctx.fill();
    });
  }

  function drawChart(data) {
    const rect = canvas.getBoundingClientRect();
    const ratio = window.devicePixelRatio || 1;
    canvas.width = Math.max(1, Math.round(rect.width * ratio));
    canvas.height = Math.max(1, Math.round(rect.height * ratio));
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);

    const width = rect.width;
    const height = rect.height;
    const left = 44, right = 12, top = 18, bottom = 42;
    const plotWidth = width - left - right;
    const plotHeight = height - top - bottom;

    ctx.clearRect(0, 0, width, height);
    ctx.font = '12px system-ui, sans-serif';
    ctx.textBaseline = 'middle';

    for (let step = 0; step <= 4; step++) {
      const probability = step / 4;
      const y = top + plotHeight * (1 - probability);
      ctx.strokeStyle = color('--grid');
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(left, y);
      ctx.lineTo(left + plotWidth, y);
      ctx.stroke();
      ctx.fillStyle = color('--muted');
      ctx.textAlign = 'right';
      ctx.fillText(`${Math.round(probability * 100)}%`, left - 7, y);
    }

    drawSeries(data.roomProbabilities[0], color('--room1'), width, height,
               left, top, plotWidth, plotHeight);
    drawSeries(data.roomProbabilities[1], color('--room2'), width, height,
               left, top, plotWidth, plotHeight);

    ctx.fillStyle = color('--muted');
    ctx.textAlign = 'center';
    for (let slot = 0; slot < 48; slot += 4) {
      const x = left + slot * (plotWidth / 47);
      ctx.fillText(`${String(slot / 2).padStart(2,'0')}:00`, x, height - 20);
    }

    if (data.day === data.currentDay) {
      const x = left + data.currentSlot * (plotWidth / 47);
      ctx.strokeStyle = color('--now');
      ctx.lineWidth = 2;
      ctx.beginPath();
      ctx.moveTo(x, top);
      ctx.lineTo(x, top + plotHeight);
      ctx.stroke();
    }
  }

  async function refresh() {
    try {
      const requestedDay = Number(daySelect.value);
      const response = await fetch(`/api/data?day=${requestedDay}`, {cache:'no-store'});
      if (!response.ok) throw new Error('HTTP error');
      const data = await response.json();

      if (!lastData && !userSelectedDay && requestedDay !== data.currentDay) {
        daySelect.value = String(data.currentDay);
        return refresh();
      }

      lastData = data;
      document.getElementById('time').textContent = `${data.currentDayName} ${data.simTime}`;
      document.getElementById('ac').textContent = data.acOn ? 'ON' : 'OFF';
      document.getElementById('servo').textContent =
        `${data.servoAngle} degrees - ${data.airflow}`;
      document.getElementById('room-b-servo').textContent =
        `${data.roomBServoAngle} degrees - ${data.roomBDistribution}`;
      document.getElementById('room1').textContent =
        `${data.roomState[0]} - forecast ${Math.round(data.forecastProbability[0] * 100)}%`;
      document.getElementById('room2').textContent =
        `${data.roomState[1]} - forecast ${Math.round(data.forecastProbability[1] * 100)}%`;
      document.getElementById('phase').textContent = data.phase;
      document.getElementById('connection').textContent =
        `Live - threshold ${Math.round(data.threshold * 100)}%`;

      // Update the physical vent representation. The controller reports the
      // true servo command, so the graphic always matches GPIO 25.
      const room1Active = data.roomState[0] !== 'Off';
      const room2Active = data.roomState[1] !== 'Off';
      const displayRotation = 90 - data.servoAngle;
      document.getElementById('servo-vane').style.transform =
        `rotate(${displayRotation}deg)`;
      document.getElementById('servo-vane').style.transformOrigin = '535px 180px';
      document.getElementById('angle-readout').textContent =
        `Main ${data.servoAngle} degrees`;
      const roomBDisplayRotation = 90 - data.roomBServoAngle;
      document.getElementById('room-b-servo-vane').style.transform =
        `rotate(${roomBDisplayRotation}deg)`;
      document.getElementById('room-b-servo-vane').style.transformOrigin = '765px 180px';
      document.getElementById('room-b-angle-readout').textContent =
        `Split ${data.roomBServoAngle} degrees`;
      document.getElementById('room1-flow').classList.toggle('flowing', room1Active && data.acOn);
      document.getElementById('room2-flow').classList.toggle('flowing', room2Active && data.acOn);
      document.getElementById('room-b-left-flow').classList.toggle(
        'flowing', data.roomBFlowLeft && data.acOn);
      document.getElementById('room-b-right-flow').classList.toggle(
        'flowing', data.roomBFlowRight && data.acOn);
      document.getElementById('room1-box').classList.toggle('active-room1', room1Active);
      document.getElementById('room2-box').classList.toggle('active-room2', room2Active);
      document.getElementById('room1-diagram-status').textContent = data.roomState[0];
      document.getElementById('room2-diagram-status').textContent = data.roomState[1];
      document.getElementById('room-a-sensor-state').textContent =
        `Sensor: ${data.roomASensorState}`;
      document.getElementById('room-b-sensor-state').textContent =
        `Interior sensors: ${data.roomBSensorState}`;
      document.getElementById('fan-rotor').classList.toggle('running', data.acOn);
      document.getElementById('ac-diagram-label').textContent =
        data.acOn ? 'AC ON' : 'AC OFF';
      document.getElementById('vent-detail').textContent =
        `Main: ${data.airflow} | Room B: ${data.roomBDistribution}`;
      document.getElementById('vent-diagram').setAttribute(
        'aria-label',
        `AC ${data.acOn ? 'on' : 'off'}, main airflow ${data.airflow}, Room B ${data.roomBDistribution}`
      );
      drawChart(data);
    } catch (error) {
      document.getElementById('connection').textContent = 'ESP32 connection lost';
    }
  }

  refresh();
  setInterval(refresh, 750);
</script>
</body>
</html>
)HTML";

// ---------------------------------------------------------------------------
// Time helpers
// ---------------------------------------------------------------------------

uint64_t simulatedMinutesNow() {
  uint32_t elapsedMs = millis() - simulationStartedAtMs;
  return static_cast<uint64_t>(elapsedMs) * MINUTES_PER_SLOT /
         REAL_MILLISECONDS_PER_SLOT;
}

uint64_t absoluteSlotNow() {
  return simulatedMinutesNow() / MINUTES_PER_SLOT;
}

uint8_t weekdayForAbsoluteSlot(uint64_t absoluteSlot) {
  (void)absoluteSlot;
  return 0;
}

uint8_t slotWithinDay(uint64_t absoluteSlot) {
  return static_cast<uint8_t>(absoluteSlot % SLOTS_PER_DAY);
}

String formatTime(uint16_t minuteOfDay) {
  char result[6];
  snprintf(result, sizeof(result), "%02u:%02u",
           static_cast<unsigned>(minuteOfDay / 60),
           static_cast<unsigned>(minuteOfDay % 60));
  return String(result);
}

// ---------------------------------------------------------------------------
// Independent Bayesian model for each room
// ---------------------------------------------------------------------------

float rawProbability(uint8_t room, uint8_t day, uint8_t slot) {
  float total = model.alpha[room][day][slot] +
                model.beta[room][day][slot];
  return total > 0.0F
    ? model.alpha[room][day][slot] / total
    : PRIOR_PROBABILITY;
}

float smoothedProbability(uint8_t room, uint8_t day, uint8_t slot) {
  float result = 0.60F * rawProbability(room, day, slot);

  result += 0.20F * rawProbability(
    room, day, slot > 0 ? slot - 1 : slot);
  result += 0.20F * rawProbability(
    room, day, slot + 1 < SLOTS_PER_DAY ? slot + 1 : slot);

  return result;
}

void recordObservation(uint8_t room, uint8_t day, uint8_t slot,
                       bool arrivalOccurred) {
  if (model.completedDays < INITIAL_TRAINING_DAYS) {
    if (arrivalOccurred) {
      model.alpha[room][day][slot] += 1.0F;
    } else {
      model.beta[room][day][slot] += 1.0F;
    }
    return;
  }

  model.alpha[room][day][slot] =
    PRIOR_ALPHA + model.forgettingFactor *
    (model.alpha[room][day][slot] - PRIOR_ALPHA);
  model.beta[room][day][slot] =
    PRIOR_BETA + model.forgettingFactor *
    (model.beta[room][day][slot] - PRIOR_BETA);

  if (arrivalOccurred) {
    model.alpha[room][day][slot] += 1.0F;
  } else {
    model.beta[room][day][slot] += 1.0F;
  }
}

// ---------------------------------------------------------------------------
// Model persistence
// ---------------------------------------------------------------------------

void initializeNewModel() {
  memset(&model, 0, sizeof(model));
  model.magic = MODEL_MAGIC;
  model.version = MODEL_VERSION;
  model.completedDays = 0;
  model.forgettingFactor = DEFAULT_FORGETTING_FACTOR;
  model.startThreshold = DEFAULT_START_THRESHOLD;
  model.prestartLeadMinutes = DEFAULT_PRESTART_LEAD_MINUTES;

  for (uint8_t room = 0; room < ROOM_COUNT; ++room) {
    for (uint8_t day = 0; day < WEEKDAY_COUNT; ++day) {
      for (uint8_t slot = 0; slot < SLOTS_PER_DAY; ++slot) {
        model.alpha[room][day][slot] = PRIOR_ALPHA;
        model.beta[room][day][slot] = PRIOR_BETA;
      }
    }
  }
}

void saveModel() {
  model.magic = MODEL_MAGIC;
  model.version = MODEL_VERSION;
  size_t written = preferences.putBytes("state", &model, sizeof(model));
  Serial.printf("Two-room model saved (%u bytes).\n",
                static_cast<unsigned>(written));
}

void loadModel() {
  size_t storedSize = preferences.getBytesLength("state");
  if (storedSize == sizeof(model)) {
    preferences.getBytes("state", &model, sizeof(model));
  }

  if (storedSize != sizeof(model) || model.magic != MODEL_MAGIC ||
      model.version != MODEL_VERSION) {
    initializeNewModel();
    saveModel();
    Serial.println("Started a new two-room Bayesian model.");
    Serial.println("The previous one-room model cannot be reused.");
  } else {
    Serial.printf("Loaded repeated-day model with %u completed repetitions.\n",
                  model.completedDays);
  }
}

// ---------------------------------------------------------------------------
// Room demand, simulated AC, and physical airflow servo
// ---------------------------------------------------------------------------

bool roomMotionActive(uint8_t room, uint64_t nowMinute) {
  return roomRuntime[room].rfidConfirmed &&
         roomRuntime[room].motionUntilMinute > nowMinute;
}

bool roomPrestartActive(uint8_t room, uint64_t nowMinute) {
  return roomRuntime[room].prestartUntilMinute > nowMinute;
}

bool roomIsActive(uint8_t room, uint64_t nowMinute) {
  return roomMotionActive(room, nowMinute) ||
         roomPrestartActive(room, nowMinute);
}

const char *roomStateText(uint8_t room, uint64_t nowMinute) {
  if (roomMotionActive(room, nowMinute)) return "Check-in + motion timer";
  if (roomPrestartActive(room, nowMinute)) return "Pre-start";
  return "Off";
}

uint64_t roomMinutesRemaining(uint8_t room, uint64_t nowMinute) {
  uint64_t deadline = roomMotionActive(room, nowMinute)
    ? roomRuntime[room].motionUntilMinute
    : roomRuntime[room].prestartUntilMinute;
  return deadline > nowMinute ? deadline - nowMinute : 0;
}

const char *airflowText(bool room1Active, bool room2Active) {
  if (room1Active && room2Active) return "both rooms";
  if (room1Active) return "Room A";
  if (room2Active) return "Room B";
  return "parked";
}

void setServoAngle(int angle) {
  if (currentServoAngle == angle) return;
  currentServoAngle = angle;
  roomSelectorServo.write(angle);
  Serial.printf("SERVO: %d degrees.\n", angle);
}

void setRoomBServoAngle(int angle) {
  if (currentRoomBServoAngle == angle) return;
  currentRoomBServoAngle = angle;
  room1Servo.write(angle);
  Serial.printf("ROOM B SPLIT SERVO: %d degrees.\n", angle);
}

bool roomBFlowToLeft(uint64_t nowMinute) {
  if (!roomIsActive(ROOM_2, nowMinute)) return false;
  bool noAuthorizedSide =
    !roomBLeftAuthorizedOccupied && !roomBRightAuthorizedOccupied;
  return !roomMotionActive(ROOM_2, nowMinute) ||
         roomBLeftAuthorizedOccupied || noAuthorizedSide;
}

bool roomBFlowToRight(uint64_t nowMinute) {
  if (!roomIsActive(ROOM_2, nowMinute)) return false;
  bool noAuthorizedSide =
    !roomBLeftAuthorizedOccupied && !roomBRightAuthorizedOccupied;
  return !roomMotionActive(ROOM_2, nowMinute) ||
         roomBRightAuthorizedOccupied || noAuthorizedSide;
}

const char *roomBDistributionText(uint64_t nowMinute) {
  if (!roomIsActive(ROOM_2, nowMinute)) return "parked";
  bool left = roomBFlowToLeft(nowMinute);
  bool right = roomBFlowToRight(nowMinute);
  if (left && right) return "both sides";
  if (left) return "left side";
  if (right) return "right side";
  return "parked";
}

const char *roomBSensorStateText() {
  if (roomBLeftAuthorizedOccupied &&
      roomBRightAuthorizedOccupied) return "left + right";
  if (roomBLeftAuthorizedOccupied) return "left";
  if (roomBRightAuthorizedOccupied) return "right";
  return "clear";
}

const char *roomASensorStateText() {
  return zone3.occupied ? "detected" : "clear";
}

void updateRoomBSplitServo(uint64_t nowMinute) {
  bool left = roomBFlowToLeft(nowMinute);
  bool right = roomBFlowToRight(nowMinute);
  int targetAngle = ROOM_B_SERVO_BOTH_ANGLE;

  if (left && !right) {
    targetAngle = ROOM_B_SERVO_LEFT_ANGLE;
  } else if (right && !left) {
    targetAngle = ROOM_B_SERVO_RIGHT_ANGLE;
  }

  setRoomBServoAngle(targetAngle);
}

void updateAC() {
  uint64_t nowMinute = simulatedMinutesNow();
  bool room1Active = roomIsActive(ROOM_1, nowMinute);
  bool room2Active = roomIsActive(ROOM_2, nowMinute);
  bool shouldAcBeOn = room1Active || room2Active;

  if (shouldAcBeOn != acOn) {
    acOn = shouldAcBeOn;
    digitalWrite(
      PELTIER_POWER_SIGNAL_PIN,
      acOn ? PELTIER_ACTIVE_LEVEL : PELTIER_INACTIVE_LEVEL);
    Serial.printf("AC / PELTIER %s\n", acOn ? "ON" : "OFF");
  }

  int targetAngle = SERVO_BOTH_ROOMS_ANGLE;
  if (room1Active && !room2Active) {
    targetAngle = SERVO_ROOM_1_ANGLE;
  } else if (room2Active && !room1Active) {
    targetAngle = SERVO_ROOM_2_ANGLE;
  }

  setServoAngle(targetAngle);
  updateRoomBSplitServo(nowMinute);
}

void confirmRoomByCheckin(uint8_t room) {
  uint64_t nowMinute = simulatedMinutesNow();
  bool alreadyMotionActive = roomMotionActive(room, nowMinute);

  // The check-in turns the room on and starts one initial safety window. After
  // this point, only confirmed readings from that room's ultrasonic sensor(s)
  // refresh the two-hour deadline. Another scan while the room is already
  // active does not extend the deadline.
  roomRuntime[room].rfidConfirmed = true;
  if (!alreadyMotionActive) {
    roomRuntime[room].motionUntilMinute =
      nowMinute + MOTION_ROOM_HOLD_MINUTES;
  }
  roomRuntime[room].prestartUntilMinute = 0;

  if (alreadyMotionActive) {
    Serial.printf(
      "%s check-in recorded; the motion-based deadline was not extended.\n",
      ROOM_NAMES[room]);
  } else {
    Serial.printf(
      "%s checked in. Waiting for motion; initial timeout is two simulated hours.\n",
      ROOM_NAMES[room]);
  }
  updateAC();
}

void serviceRoomController() {
  uint64_t nowMinute = simulatedMinutesNow();

  // Each room expires independently two simulated hours after its last
  // confirmed ultrasonic presence. This immediately updates the main servo.
  for (uint8_t room = 0; room < ROOM_COUNT; ++room) {
    if (roomRuntime[room].rfidConfirmed &&
        roomRuntime[room].motionUntilMinute <= nowMinute) {
      roomRuntime[room].rfidConfirmed = false;
      roomRuntime[room].motionUntilMinute = 0;
      Serial.printf(
        "%s OFF: no confirmed ultrasonic presence for two simulated hours.\n",
        ROOM_NAMES[room]);

      if (room == ROOM_2) {
        roomBLeftAuthorizedOccupied = false;
        roomBRightAuthorizedOccupied = false;
      }
    }
  }

  if (model.completedDays >= INITIAL_TRAINING_DAYS) {
    uint64_t forecastSlot =
      (nowMinute + model.prestartLeadMinutes) / MINUTES_PER_SLOT;
    uint8_t day = weekdayForAbsoluteSlot(forecastSlot);
    uint8_t slot = slotWithinDay(forecastSlot);

    for (uint8_t room = 0; room < ROOM_COUNT; ++room) {
      bool alreadyActive = roomIsActive(room, nowMinute);
      bool alreadyTried =
        roomRuntime[room].lastPrestartForecastSlot ==
        static_cast<int64_t>(forecastSlot);

      if (!alreadyActive && !alreadyTried) {
        float probability = smoothedProbability(room, day, slot);
        if (probability >= model.startThreshold) {
          roomRuntime[room].prestartUntilMinute =
            nowMinute + PRESTART_HOLD_MINUTES;
          roomRuntime[room].lastPrestartForecastSlot =
            static_cast<int64_t>(forecastSlot);
          Serial.printf(
            "%s PRE-START: %s %s probability %.1f%%.\n",
            ROOM_NAMES[room], WEEKDAY_NAMES[day],
            formatTime(slot * MINUTES_PER_SLOT).c_str(),
            probability * 100.0F);
        }
      }
    }
  }

  updateAC();
}

// ---------------------------------------------------------------------------
// Simulation clock
// ---------------------------------------------------------------------------

void printCurrentTimeLine() {
  uint64_t nowMinute = simulatedMinutesNow();
  uint8_t day = weekdayForAbsoluteSlot(absoluteSlotNow());
  bool room1Active = roomIsActive(ROOM_1, nowMinute);
  bool room2Active = roomIsActive(ROOM_2, nowMinute);

  Serial.printf(
    "TIME %s %s | %s | AC %s | Servo %d | Airflow %s\n",
    WEEKDAY_NAMES[day],
    formatTime(static_cast<uint16_t>(nowMinute % 1440)).c_str(),
    model.completedDays < INITIAL_TRAINING_DAYS ? "learning" : "adaptive",
    acOn ? "ON" : "OFF", currentServoAngle,
    airflowText(room1Active, room2Active));
}

void serviceSimulationClock() {
  uint64_t nowSlot = absoluteSlotNow();

  while (activeAbsoluteSlot < nowSlot) {
    uint8_t day = weekdayForAbsoluteSlot(activeAbsoluteSlot);
    uint8_t slot = slotWithinDay(activeAbsoluteSlot);

    for (uint8_t room = 0; room < ROOM_COUNT; ++room) {
      if (!activeSlotObserved[room]) {
        recordObservation(room, day, slot, false);
      }
    }

    if (slot == SLOTS_PER_DAY - 1) {
      model.completedDays++;
      if (model.completedDays <= INITIAL_TRAINING_DAYS) {
        saveModel();
      }
      Serial.printf("Completed repeated-day training pass %u.\n",
                    model.completedDays);
      if (model.completedDays == INITIAL_TRAINING_DAYS) {
        Serial.println(
          "Five repeated-day learning passes complete. Pre-start is enabled.");
      }
    }

    activeAbsoluteSlot++;
    for (uint8_t room = 0; room < ROOM_COUNT; ++room) {
      activeSlotObserved[room] = false;
    }
    printCurrentTimeLine();
  }
}

// ---------------------------------------------------------------------------
// Temporary Serial Monitor check-in input
// ---------------------------------------------------------------------------

void handleSerialCheckin(uint8_t room) {
  serviceSimulationClock();

  uint8_t day = weekdayForAbsoluteSlot(activeAbsoluteSlot);
  uint8_t slot = slotWithinDay(activeAbsoluteSlot);

  // A command is a success only for the requested room. The other room
  // receives its own result independently at the end of the time slot.
  if (!activeSlotObserved[room]) {
    recordObservation(room, day, slot, true);
    activeSlotObserved[room] = true;
  }

  lastCheckinDay[room] = day;
  lastCheckinSlot[room] = slot;
  confirmRoomByCheckin(room);

  Serial.printf("[CHECKIN] Serial command -> %s\n", ROOM_NAMES[room]);
  Serial.printf(
    "[MODEL] %s %s %s | raw %.1f%% | smoothed %.1f%%\n",
    ROOM_NAMES[room], WEEKDAY_NAMES[day],
    formatTime(slot * MINUTES_PER_SLOT).c_str(),
    rawProbability(room, day, slot) * 100.0F,
    smoothedProbability(room, day, slot) * 100.0F);
}

// ---------------------------------------------------------------------------
// Ultrasonic input
// ---------------------------------------------------------------------------

float getDistance(int trigPin, int echoPin) {
  digitalWrite(trigPin, LOW);
  delayMicroseconds(2);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(TRIGGER_PULSE_TIME);
  digitalWrite(trigPin, LOW);

  long duration = pulseIn(echoPin, HIGH, ECHO_TIMEOUT);
  if (duration == 0) return -1.0F;
  return duration * SOUND_SPEED / 2.0F;
}

void updateOccupancy(Zone &zone, float maxDistance) {
  // zone3 is the single Room A sensor. Per request, Room A uses no
  // hysteresis. The two Room B zones keep the supplied 2 cm hysteresis.
  bool useHysteresis = (&zone != &zone3);
  bool occupiedVote;

  if (zone.occupied && useHysteresis) {
    occupiedVote = zone.filtered < maxDistance + HYSTERESIS;
  } else {
    occupiedVote = zone.filtered < maxDistance;
  }

  unsigned long currentTime = millis();

  if (occupiedVote) {
    zone.occupiedVoteTimes[zone.occupiedIndex] = currentTime;
    zone.occupiedIndex++;
    if (zone.occupiedIndex >= REQUIRED_OCCUPIED_VOTES * 2) {
      zone.occupiedIndex = 0;
    }
  } else {
    zone.emptyVoteTimes[zone.emptyIndex] = currentTime;
    zone.emptyIndex++;
    if (zone.emptyIndex >= REQUIRED_OCCUPIED_VOTES * 2) {
      zone.emptyIndex = 0;
    }
  }

  int occupiedVotes = 0;
  int emptyVotes = 0;
  for (int i = 0; i < REQUIRED_OCCUPIED_VOTES * 2; i++) {
    if (currentTime - zone.occupiedVoteTimes[i] <= OCCUPANCY_WINDOW) {
      occupiedVotes++;
    }
    if (currentTime - zone.emptyVoteTimes[i] <= OCCUPANCY_WINDOW) {
      emptyVotes++;
    }
  }

  if (occupiedVotes >= REQUIRED_OCCUPIED_VOTES) {
    zone.occupied = true;
  }
  if (emptyVotes >= REQUIRED_OCCUPIED_VOTES) {
    zone.occupied = false;
  }
}

void applyRoomBZoneState(Zone &zone) {
  uint64_t nowMinute = simulatedMinutesNow();
  bool authorized = roomMotionActive(ROOM_2, nowMinute);
  bool changed = false;

  if (&zone == &zone1) {
    bool newState = authorized && zone1.occupied;
    changed = newState != roomBLeftAuthorizedOccupied;
    roomBLeftAuthorizedOccupied = newState;
  } else if (&zone == &zone2) {
    bool newState = authorized && zone2.occupied;
    changed = newState != roomBRightAuthorizedOccupied;
    roomBRightAuthorizedOccupied = newState;
  }

  if (changed) updateAC();
}

void processReading(Zone &zone, float rawDistance, float maxDistance) {
  if (rawDistance < 0.0F) return;

  float oldFiltered = zone.filtered;
  bool wasOccupied = zone.occupied;
  zone.filtered =
    FILTER_ALPHA * rawDistance +
    (1.0F - FILTER_ALPHA) * zone.filtered;

  uint8_t room = (&zone == &zone3) ? ROOM_1 : ROOM_2;
  bool movementDetected =
    zone.filtered <= maxDistance &&
    fabsf(zone.filtered - oldFiltered) >= MOVEMENT_THRESHOLD;

  // A sensor can refresh a room only after CHECKIN A or CHECKIN B has armed
  // that room. Motion during a prediction-only pre-start remains ignored.
  uint64_t nowMinute = simulatedMinutesNow();
  if (movementDetected && roomMotionActive(room, nowMinute)) {
    lastMovementTime[room] = nowMinute;
    roomRuntime[room].motionUntilMinute =
      lastMovementTime[room] + NO_MOVEMENT_TIMEOUT;
  }

  updateOccupancy(zone, maxDistance);

  if (zone.occupied != wasOccupied) {
    const char *zoneName =
      (&zone == &zone1) ? "Room B left" :
      (&zone == &zone2) ? "Room B right" : "Room A";
    Serial.printf("[ULTRASONIC] %s %s.\n", zoneName,
                  zone.occupied ? "occupied" : "clear");
  }

  if (&zone == &zone1 || &zone == &zone2) {
    applyRoomBZoneState(zone);
  }
}

void serviceUltrasonicSensors() {
  unsigned long nowMs = millis();
  if (nowMs - lastUltrasonicSampleMs < SAMPLE_RATE) return;
  lastUltrasonicSampleMs = nowMs;

  float rawDistance1 = getDistance(TRIG1, ECHO1);
  delayMicroseconds(SENSOR_DELAY);
  float rawDistance2 = getDistance(TRIG2, ECHO2);
  delayMicroseconds(SENSOR_DELAY);
  float rawDistance3 = getDistance(TRIG3, ECHO3);

  // zone1 and zone2 are Room B. zone3 is Room A.
  processReading(zone1, rawDistance1, ROOM2_MAX_DISTANCE);
  processReading(zone2, rawDistance2, ROOM2_MAX_DISTANCE);
  processReading(zone3, rawDistance3, ROOM1_MAX_DISTANCE);

  if (SERIAL_PLOTTER) {
    Serial.print(rawDistance1);
    Serial.print(',');
    Serial.print(zone1.filtered);
    Serial.print(',');
    Serial.print(rawDistance2);
    Serial.print(',');
    Serial.print(zone2.filtered);
    Serial.print(',');
    Serial.print(rawDistance3);
    Serial.print(',');
    Serial.print(zone3.filtered);
    Serial.print(',');
    Serial.println(ROOM1_MAX_DISTANCE);
  }
}

// ---------------------------------------------------------------------------
// Serial commands
// ---------------------------------------------------------------------------

int8_t parseRoom(String text) {
  text.trim();
  text.toUpperCase();
  if (text == "ROOM1" || text == "ROOMA" ||
      text == "R1" || text == "A" || text == "1") return ROOM_1;
  if (text == "ROOM2" || text == "ROOMB" ||
      text == "R2" || text == "B" || text == "2") return ROOM_2;
  return -1;
}

int8_t parseWeekday(String text) {
  text.trim();
  text.toUpperCase();
  if (text == "DAY" || text == "REPEATED" ||
      text == "MON" || text == "MONDAY") return 0;
  return -1;
}

int8_t parseTimeSlot(const String &text) {
  int colon = text.indexOf(':');
  if (colon < 1) return -1;
  int hour = text.substring(0, colon).toInt();
  int minute = text.substring(colon + 1).toInt();
  if (hour < 0 || hour > 23 || minute < 0 || minute > 59) return -1;
  return static_cast<int8_t>((hour * 60 + minute) / MINUTES_PER_SLOT);
}

void printHelp() {
  Serial.println();
  Serial.println("Commands:");
  Serial.println("  CHECKIN A");
  Serial.println("  CHECKIN B");
  Serial.println("  STATUS");
  Serial.println("  MODEL ROOMA DAY 08:30");
  Serial.println("  THRESHOLD 0.20");
  Serial.println("  FORGET 0.90");
  Serial.println("  LEAD 30");
  Serial.println("  FINISHLEARNING");
  Serial.println("  SAVE");
  Serial.println("  RESETMODEL");
  Serial.println("  HELP");
  Serial.println();
}

void printStatus() {
  uint64_t nowMinute = simulatedMinutesNow();
  uint64_t forecastSlot =
    (nowMinute + model.prestartLeadMinutes) / MINUTES_PER_SLOT;
  uint8_t day = weekdayForAbsoluteSlot(forecastSlot);
  uint8_t slot = slotWithinDay(forecastSlot);

  Serial.println();
  printCurrentTimeLine();
  Serial.printf("Training repetitions: %u/%u\n",
                model.completedDays, INITIAL_TRAINING_DAYS);

  for (uint8_t room = 0; room < ROOM_COUNT; ++room) {
    Serial.printf(
      "%s: %s, %llu minutes left, forecast %.1f%%\n",
      ROOM_NAMES[room], roomStateText(room, nowMinute),
      static_cast<unsigned long long>(
        roomMinutesRemaining(room, nowMinute)),
      smoothedProbability(room, day, slot) * 100.0F);
  }

  Serial.printf("Threshold %.1f%% | Servo %d degrees\n",
                model.startThreshold * 100.0F, currentServoAngle);
  Serial.printf(
    "Room B split servo %d degrees (%s)\n",
    currentRoomBServoAngle, roomBDistributionText(nowMinute));
  Serial.printf("Room A: %.1f cm, %s\n", zone3.filtered,
                zone3.occupied ? "detected" : "clear");
  Serial.printf("Room B left: %.1f cm, %s\n", zone1.filtered,
                zone1.occupied ? "detected" : "clear");
  Serial.printf("Room B right: %.1f cm, %s\n", zone2.filtered,
                zone2.occupied ? "detected" : "clear");
  Serial.println();
}

void inspectModelCommand(const String &arguments) {
  int firstSpace = arguments.indexOf(' ');
  int secondSpace = firstSpace >= 0
    ? arguments.indexOf(' ', firstSpace + 1) : -1;

  if (firstSpace < 0 || secondSpace < 0) {
    Serial.println("Use: MODEL ROOMA DAY 08:30");
    return;
  }

  int8_t room = parseRoom(arguments.substring(0, firstSpace));
  int8_t day = parseWeekday(
    arguments.substring(firstSpace + 1, secondSpace));
  int8_t slot = parseTimeSlot(arguments.substring(secondSpace + 1));

  if (room < 0 || day < 0 || slot < 0) {
    Serial.println("Invalid model request. Example: MODEL ROOMA DAY 08:30");
    return;
  }

  Serial.printf(
    "%s %s %s | alpha %.3f | beta %.3f | raw %.1f%% | smoothed %.1f%%\n",
    ROOM_NAMES[room], WEEKDAY_NAMES[day],
    formatTime(slot * MINUTES_PER_SLOT).c_str(),
    model.alpha[room][day][slot], model.beta[room][day][slot],
    rawProbability(room, day, slot) * 100.0F,
    smoothedProbability(room, day, slot) * 100.0F);
}

void resetRuntimeState() {
  for (uint8_t room = 0; room < ROOM_COUNT; ++room) {
    activeSlotObserved[room] = false;
    lastCheckinDay[room] = -1;
    lastCheckinSlot[room] = -1;
    roomRuntime[room].motionUntilMinute = 0;
    roomRuntime[room].prestartUntilMinute = 0;
    roomRuntime[room].lastPrestartForecastSlot = -1;
    roomRuntime[room].rfidConfirmed = false;
    lastMovementTime[room] = 0;
  }
  roomBLeftAuthorizedOccupied = false;
  roomBRightAuthorizedOccupied = false;
  updateAC();
}

void processSerialCommand(String command) {
  command.trim();
  if (command.length() == 0) return;

  String upper = command;
  upper.toUpperCase();

  if (upper == "STATUS") {
    printStatus();
  } else if (upper.startsWith("CHECKIN ")) {
    int8_t room = parseRoom(command.substring(8));
    if (room < 0) {
      Serial.println("Use CHECKIN A or CHECKIN B.");
    } else {
      handleSerialCheckin(static_cast<uint8_t>(room));
    }
  } else if (upper == "HELP") {
    printHelp();
  } else if (upper == "SAVE") {
    saveModel();
  } else if (upper == "FINISHLEARNING") {
    if (model.completedDays < INITIAL_TRAINING_DAYS) {
      model.completedDays = INITIAL_TRAINING_DAYS;
      saveModel();
    }
    Serial.println("Two-room adaptive pre-start enabled.");
  } else if (upper == "RESETMODEL") {
    initializeNewModel();
    resetRuntimeState();
    saveModel();
    Serial.println("Two-room model reset.");
  } else if (upper.startsWith("THRESHOLD ")) {
    float value = command.substring(10).toFloat();
    if (value >= 0.01F && value <= 0.99F) {
      model.startThreshold = value;
      saveModel();
      Serial.printf("Threshold set to %.1f%%.\n", value * 100.0F);
    } else {
      Serial.println("Threshold must be from 0.01 to 0.99.");
    }
  } else if (upper.startsWith("FORGET ")) {
    float value = command.substring(7).toFloat();
    if (value >= 0.50F && value <= 0.999F) {
      model.forgettingFactor = value;
      saveModel();
      Serial.printf("Forgetting factor set to %.3f.\n", value);
    } else {
      Serial.println("Forgetting factor must be from 0.50 to 0.999.");
    }
  } else if (upper.startsWith("LEAD ")) {
    int value = command.substring(5).toInt();
    if (value >= 0 && value <= 360) {
      model.prestartLeadMinutes = static_cast<uint16_t>(value);
      saveModel();
      Serial.printf("Lead time set to %d simulated minutes.\n", value);
    } else {
      Serial.println("Lead time must be from 0 to 360 minutes.");
    }
  } else if (upper.startsWith("MODEL ")) {
    inspectModelCommand(command.substring(6));
  } else {
    Serial.printf("Unknown command: %s\n", command.c_str());
    Serial.println("Type HELP.");
  }
}

void serviceSerial() {
  while (Serial.available()) {
    char incoming = static_cast<char>(Serial.read());
    if (incoming == '\n' || incoming == '\r') {
      if (serialInput.length() > 0) {
        processSerialCommand(serialInput);
        serialInput = "";
      }
    } else if (serialInput.length() < 100) {
      serialInput += incoming;
    }
  }
}

// ---------------------------------------------------------------------------
// Dashboard data API
// ---------------------------------------------------------------------------

void appendRoomProbabilityArray(String &json, uint8_t room,
                                uint8_t day) {
  json += '[';
  for (uint8_t slot = 0; slot < SLOTS_PER_DAY; ++slot) {
    if (slot > 0) json += ',';
    json += String(smoothedProbability(room, day, slot), 4);
  }
  json += ']';
}

void handleDataApi() {
  int requestedDay = server.hasArg("day") ? server.arg("day").toInt() : 0;
  if (requestedDay < 0 || requestedDay >= WEEKDAY_COUNT) requestedDay = 0;

  uint64_t nowMinute = simulatedMinutesNow();
  uint64_t forecastSlot =
    (nowMinute + model.prestartLeadMinutes) / MINUTES_PER_SLOT;
  uint8_t forecastDay = weekdayForAbsoluteSlot(forecastSlot);
  uint8_t forecastSlotInDay = slotWithinDay(forecastSlot);
  uint8_t currentDay = weekdayForAbsoluteSlot(absoluteSlotNow());
  uint8_t currentSlot = slotWithinDay(absoluteSlotNow());
  bool room1Active = roomIsActive(ROOM_1, nowMinute);
  bool room2Active = roomIsActive(ROOM_2, nowMinute);

  String json;
  json.reserve(3400);
  json += "{\"day\":";
  json += String(requestedDay);
  json += ",\"currentDay\":";
  json += String(static_cast<unsigned>(currentDay));
  json += ",\"currentDayName\":\"";
  json += WEEKDAY_NAMES[currentDay];
  json += "\",\"currentSlot\":";
  json += String(static_cast<unsigned>(currentSlot));
  json += ",\"simTime\":\"";
  json += formatTime(static_cast<uint16_t>(nowMinute % 1440));
  json += "\",\"phase\":\"";
  if (model.completedDays < INITIAL_TRAINING_DAYS) {
    json += "Training pass ";
    json += String(model.completedDays + 1);
    json += " of ";
    json += String(INITIAL_TRAINING_DAYS);
  } else {
    json += "Adaptive learning";
  }
  json += "\",\"threshold\":";
  json += String(model.startThreshold, 4);
  json += ",\"acOn\":";
  json += acOn ? "true" : "false";
  json += ",\"servoAngle\":";
  json += String(currentServoAngle);
  json += ",\"roomBServoAngle\":";
  json += String(currentRoomBServoAngle);
  json += ",\"airflow\":\"";
  json += airflowText(room1Active, room2Active);
  json += "\",\"roomBDistribution\":\"";
  json += roomBDistributionText(nowMinute);
  json += "\",\"roomBFlowLeft\":";
  json += roomBFlowToLeft(nowMinute) ? "true" : "false";
  json += ",\"roomBFlowRight\":";
  json += roomBFlowToRight(nowMinute) ? "true" : "false";
  json += ",\"roomASensorState\":\"";
  json += roomASensorStateText();
  json += "\",\"roomBSensorState\":\"";
  json += roomBSensorStateText();
  json += "\",\"ultrasonicDistanceCm\":[";
  json += String(zone3.filtered, 1);
  json += ',';
  json += String(zone1.filtered, 1);
  json += ',';
  json += String(zone2.filtered, 1);
  json += ']';
  json += ",\"roomState\":[\"";
  json += roomStateText(ROOM_1, nowMinute);
  json += "\",\"";
  json += roomStateText(ROOM_2, nowMinute);
  json += "\"],\"forecastProbability\":[";
  json += String(
    smoothedProbability(ROOM_1, forecastDay, forecastSlotInDay), 4);
  json += ',';
  json += String(
    smoothedProbability(ROOM_2, forecastDay, forecastSlotInDay), 4);
  json += "],\"lastCheckinDay\":[";
  json += String(static_cast<int>(lastCheckinDay[ROOM_1]));
  json += ',';
  json += String(static_cast<int>(lastCheckinDay[ROOM_2]));
  json += "],\"lastCheckinSlot\":[";
  json += String(static_cast<int>(lastCheckinSlot[ROOM_1]));
  json += ',';
  json += String(static_cast<int>(lastCheckinSlot[ROOM_2]));
  json += "],\"roomProbabilities\":[";
  appendRoomProbabilityArray(json, ROOM_1, requestedDay);
  json += ',';
  appendRoomProbabilityArray(json, ROOM_2, requestedDay);
  json += "]}";

  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void startDashboard() {
  WiFi.mode(WIFI_AP);
  if (!WiFi.softAP("HVAC-Bayesian-Demo", "hvacdemo")) {
    Serial.println("WARNING: Wi-Fi access point failed.");
    return;
  }

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", DASHBOARD_HTML);
  });
  server.on("/api/data", HTTP_GET, handleDataApi);
  server.onNotFound([]() {
    server.send(404, "text/plain", "Not found");
  });
  server.begin();

  Serial.println("Dashboard ready:");
  Serial.println("  Wi-Fi: HVAC-Bayesian-Demo");
  Serial.println("  Password: hvacdemo");
  Serial.printf("  Browser: http://%s/\n",
                WiFi.softAPIP().toString().c_str());
}

// ---------------------------------------------------------------------------
// Arduino setup and loop
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  pinMode(PELTIER_POWER_SIGNAL_PIN, OUTPUT);
  digitalWrite(PELTIER_POWER_SIGNAL_PIN, PELTIER_INACTIVE_LEVEL);
  delay(400);

  Serial.println("Physical RFID disabled; use CHECKIN A or CHECKIN B.");

  // ESP32Servo uses a 50 Hz control signal. The 500-2400 microsecond limits
  // work with common 180-degree hobby servos.
  roomSelectorServo.setPeriodHertz(50);
  roomSelectorServo.attach(ROOM_SELECTOR_SERVO_PIN, 500, 2400);
  setServoAngle(SERVO_BOTH_ROOMS_ANGLE);

  room1Servo.setPeriodHertz(50);
  room1Servo.attach(ROOM1_SERVO_PIN, 500, 2400);
  setRoomBServoAngle(ROOM_B_SERVO_BOTH_ANGLE);

  pinMode(TRIG1, OUTPUT);
  pinMode(ECHO1, INPUT);
  pinMode(TRIG2, OUTPUT);
  pinMode(ECHO2, INPUT);
  pinMode(TRIG3, OUTPUT);
  pinMode(ECHO3, INPUT);
  digitalWrite(TRIG1, LOW);
  digitalWrite(TRIG2, LOW);
  digitalWrite(TRIG3, LOW);

  for (int i = 0; i < REQUIRED_OCCUPIED_VOTES * 2; i++) {
    zone1.occupiedVoteTimes[i] = 0;
    zone1.emptyVoteTimes[i] = 0;
    zone2.occupiedVoteTimes[i] = 0;
    zone2.emptyVoteTimes[i] = 0;
    zone3.occupiedVoteTimes[i] = 0;
    zone3.emptyVoteTimes[i] = 0;
  }
  Serial.println("Room A and two Room B ultrasonic sensors initialized.");

  preferences.begin("hvac-model", false);
  loadModel();

  for (uint8_t room = 0; room < ROOM_COUNT; ++room) {
    roomRuntime[room].motionUntilMinute = 0;
    roomRuntime[room].prestartUntilMinute = 0;
    roomRuntime[room].lastPrestartForecastSlot = -1;
    roomRuntime[room].rfidConfirmed = false;
    lastMovementTime[room] = 0;
  }

  simulationStartedAtMs = millis();
  activeAbsoluteSlot = absoluteSlotNow();
  serialInput.reserve(100);

  startDashboard();
  printHelp();
  printCurrentTimeLine();
}

void loop() {
  serviceSimulationClock();
  serviceSerial();
  serviceUltrasonicSensors();
  serviceRoomController();
  server.handleClient();
  delay(2);
}
