/*
  Two-room Bayesian HVAC controller for an ESP32

  One MFRC522 reader accepts two authorized cards:
    Person A card -> Room A
    Person B card -> Room B

  Both rooms use the same repeated-day timeline. The learning phase lasts five
  simulated repetitions, with 48 half-hour slots in each repetition. A card
  scan updates only that room's model and holds that room active for up to three
  simulated hours. After learning, a room can also become active for a
  30-minute pre-start when its probability exceeds the common threshold.

  Main airflow servo positions:
    Room A only -> 135 degrees
    Room B only -> 45 degrees
    Both rooms  -> 90 degrees
    AC off      -> 90-degree parked position

  Two ultrasonic sensors inside Room B direct its downstream airflow servo:
    Room B left  -> directs Room B airflow left
    Room B right -> directs Room B airflow right

  These sensors never turn on the AC. Their readings control airflow only while
  Room B has an active RFID check-in; detections during pre-start are ignored.

  The AC itself remains simulated and is reported in Serial Monitor and on the
  browser dashboard. The MFRC522, two ultrasonic sensors, and two servos are
  physical devices.
*/

#include <SPI.h>
#include <MFRC522.h>
#include <ESP32Servo.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

// ---------------------------------------------------------------------------
// Simulation and room configuration
// ---------------------------------------------------------------------------

constexpr uint8_t ROOM_COUNT = 2;
constexpr uint8_t ROOM_1 = 0;
constexpr uint8_t ROOM_2 = 1;

int roomCheckIns[ROOM_COUNT] = {0, 0};
int roomCheckOuts[ROOM_COUNT] = {0, 0};
int roomPeopleCount[ROOM_COUNT] = {0, 0};
int roomUltrasonicCount[ROOM_COUNT] = {0, 0};
unsigned long lastPeoplePrint = 0;
unsigned long ultrasonicReadingCount = 0;
unsigned long lastExitPrint = 0;
const unsigned long EXIT_PRINT_INTERVAL = 500; // milliseconds
const char *ROOM_NAMES[ROOM_COUNT] = {"Room A", "Room B"};

// One repeated simulated day is 48 x 5 seconds = 240 seconds.
// Each 5 real seconds represents one simulated 30-minute slot.
// Five training repetitions therefore take 20 real minutes.
constexpr uint32_t REAL_MILLISECONDS_PER_SLOT = 1000;
constexpr uint16_t MINUTES_PER_SLOT = 30;
constexpr uint8_t SLOTS_PER_DAY = 48;
constexpr uint8_t WEEKDAY_COUNT = 1;
constexpr uint16_t INITIAL_TRAINING_DAYS = 5;

constexpr uint16_t RFID_ROOM_HOLD_MINUTES = 180;
constexpr uint16_t PRESTART_HOLD_MINUTES = 30;

const char *WEEKDAY_NAMES[WEEKDAY_COUNT] = {"Repeated Day"};

// ---------------------------------------------------------------------------
// One MFRC522 reader
// ---------------------------------------------------------------------------

// MFRC522 -> ESP32:
//   SDA/SS  -> GPIO 21
//   SCK     -> GPIO 18
//   MOSI    -> GPIO 23
//   MISO    -> GPIO 19
//   IRQ     -> not connected
//   GND     -> GND
//   RST     -> GPIO 22
//   3.3V    -> 3.3V
constexpr uint8_t RFID_SS_PIN = 21;
constexpr uint8_t RFID_RST_PIN = 22;
constexpr uint8_t RFID_SCK_PIN = 18;
constexpr uint8_t RFID_MISO_PIN = 19;
constexpr uint8_t RFID_MOSI_PIN = 23;

MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);

struct AuthorizedCard {
  const char *name;
  const char *uid;
  uint8_t room;
};

// Person A is assigned to Room A and Person B is assigned to Room B.
const AuthorizedCard AUTHORIZED_CARDS[] = {
  {"Person A", "69 28 EE 1F", ROOM_1},
  {"Person B", "E5 5C 71 9E", ROOM_2}
};

constexpr size_t AUTHORIZED_CARD_COUNT =
  sizeof(AUTHORIZED_CARDS) / sizeof(AUTHORIZED_CARDS[0]);

String lastRfidUid;
bool rfidCardRemoved = true;
uint32_t lastRfidScanMs = 0;
constexpr uint32_t SAME_CARD_COOLDOWN_MS = 2000;

// ---------------------------------------------------------------------------
// Airflow servos
// ---------------------------------------------------------------------------

// The main servo routes air between Room A and Room B.
constexpr uint8_t MAIN_SERVO_SIGNAL_PIN = 25;
constexpr uint8_t SERVO_ROOM_2_ANGLE = 45;
constexpr uint8_t SERVO_BOTH_ROOMS_ANGLE = 90;
constexpr uint8_t SERVO_ROOM_1_ANGLE = 135;

Servo airflowServo;
int currentServoAngle = -1;

// The second servo is inside Room B and splits its air left/right.
constexpr uint8_t ROOM_B_SERVO_SIGNAL_PIN = 26;
constexpr uint8_t ROOM_B_SERVO_RIGHT_ANGLE = 45;
constexpr uint8_t ROOM_B_SERVO_BOTH_ANGLE = 90;
constexpr uint8_t ROOM_B_SERVO_LEFT_ANGLE = 135;

Servo roomBSplitServo;
int currentRoomBServoAngle = -1;

// ---------------------------------------------------------------------------
// Two Room B interior ultrasonic sensors
// ---------------------------------------------------------------------------

// These pins do not overlap the RFID SPI bus or either servo.
// IMPORTANT: HC-SR04 Echo is normally 5 V. Use a voltage divider or level
// shifter on every Echo line because ESP32 GPIO pins are 3.3 V only.
constexpr uint8_t ULTRASONIC_COUNT = 2;
constexpr uint8_t SENSOR_ROOM_B_LEFT = 0;
constexpr uint8_t SENSOR_ROOM_B_RIGHT = 1;

struct UltrasonicSensor {
  const char *name;
  uint8_t triggerPin;
  uint8_t echoPin;
  float detectionDistanceCm;
  float filteredDistanceCm;
  bool occupied;
  uint8_t nearVotes;
  uint8_t clearVotes;
};

UltrasonicSensor ultrasonic[ULTRASONIC_COUNT] = {
  {"Room B left", 35, 34, 15.0F, -1.0F, false, 0, 0},
  {"Room B right", 27, 33, 15.0F, -1.0F, false, 0, 0}
};

constexpr float ULTRASONIC_FILTER_ALPHA = 0.50F;
constexpr float ULTRASONIC_HYSTERESIS_CM = 2.0F;
constexpr uint8_t ULTRASONIC_REQUIRED_VOTES = 6;
constexpr uint32_t ULTRASONIC_SAMPLE_INTERVAL_MS = 50;
constexpr uint32_t ULTRASONIC_ECHO_TIMEOUT_US = 25000;
constexpr float SOUND_SPEED_CM_PER_US = 0.0343F;

uint8_t nextUltrasonicSensor = 0;
uint32_t lastUltrasonicSampleMs = 0;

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
  uint64_t rfidUntilMinute;
  uint64_t prestartUntilMinute;
  int64_t lastPrestartForecastSlot;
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

bool acIsOn = false;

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
  <p class="subtitle">Repeated-day arrival learning with two-stage airflow control</p>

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
      <text class="room-status" x="130" y="210" text-anchor="middle">Main servo: 135 degrees</text>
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

bool roomRfidActive(uint8_t room, uint64_t nowMinute) {
  return roomRuntime[room].rfidUntilMinute > nowMinute;
}

bool roomPrestartActive(uint8_t room, uint64_t nowMinute) {
  return roomRuntime[room].prestartUntilMinute > nowMinute;
}

bool roomIsActive(uint8_t room, uint64_t nowMinute) {
  return roomRfidActive(room, nowMinute) ||
         roomPrestartActive(room, nowMinute);
}

const char *roomStateText(uint8_t room, uint64_t nowMinute) {
  if (roomRfidActive(room, nowMinute)) return "RFID active";
  if (roomPrestartActive(room, nowMinute)) return "Pre-start";
  return "Off";
}

uint64_t roomMinutesRemaining(uint8_t room, uint64_t nowMinute) {
  uint64_t deadline = roomRfidActive(room, nowMinute)
    ? roomRuntime[room].rfidUntilMinute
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
  airflowServo.write(angle);
  Serial.printf("SERVO: %d degrees.\n", angle);
}

void setRoomBServoAngle(int angle) {
  if (currentRoomBServoAngle == angle) return;
  currentRoomBServoAngle = angle;
  roomBSplitServo.write(angle);
  Serial.printf("ROOM B SPLIT SERVO: %d degrees.\n", angle);
}

bool roomBFlowToLeft(uint64_t nowMinute) {
  if (!roomIsActive(ROOM_2, nowMinute)) return false;
  bool noAuthorizedSide =
    !roomBLeftAuthorizedOccupied && !roomBRightAuthorizedOccupied;
  return !roomRfidActive(ROOM_2, nowMinute) ||
         roomBLeftAuthorizedOccupied || noAuthorizedSide;
}

bool roomBFlowToRight(uint64_t nowMinute) {
  if (!roomIsActive(ROOM_2, nowMinute)) return false;
  bool noAuthorizedSide =
    !roomBLeftAuthorizedOccupied && !roomBRightAuthorizedOccupied;
  return !roomRfidActive(ROOM_2, nowMinute) ||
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

void updateAcAndAirflow() {
  uint64_t nowMinute = simulatedMinutesNow();
  bool room1Active = roomIsActive(ROOM_1, nowMinute);
  bool room2Active = roomIsActive(ROOM_2, nowMinute);
  bool shouldAcBeOn = room1Active || room2Active;

  if (shouldAcBeOn != acIsOn) {
    acIsOn = shouldAcBeOn;
    Serial.printf("AC %s\n", acIsOn ? "ON" : "OFF");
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

void confirmRoomByRfid(uint8_t room) {
  uint64_t nowMinute = simulatedMinutesNow();

  // Every valid scan restarts the three-hour failsafe from that scan.
  roomRuntime[room].rfidUntilMinute =
    nowMinute + RFID_ROOM_HOLD_MINUTES;
  roomRuntime[room].prestartUntilMinute = 0;

  Serial.printf("%s confirmed by RFID for three simulated hours.\n",
                ROOM_NAMES[room]);
  updateAcAndAirflow();
}

void serviceRoomController() {
  uint64_t nowMinute = simulatedMinutesNow();

  // Interior detections cannot survive after the Room B RFID timer expires.
  if (!roomRfidActive(ROOM_2, nowMinute) &&
      (roomBLeftAuthorizedOccupied ||
       roomBRightAuthorizedOccupied)) {
    roomBLeftAuthorizedOccupied = false;
    roomBRightAuthorizedOccupied = false;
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

  updateAcAndAirflow();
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
    acIsOn ? "ON" : "OFF", currentServoAngle,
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
// RFID input
// ---------------------------------------------------------------------------

String readRfidUid() {
  String uid;
  uid.reserve(rfid.uid.size * 3);

  for (byte index = 0; index < rfid.uid.size; ++index) {
    if (rfid.uid.uidByte[index] < 0x10) uid += '0';
    uid += String(rfid.uid.uidByte[index], HEX);
    if (index + 1 < rfid.uid.size) uid += ' ';
  }

  uid.toUpperCase();
  return uid;
}

const AuthorizedCard *findAuthorizedCard(const String &uid) {
  for (size_t index = 0; index < AUTHORIZED_CARD_COUNT; ++index) {
    if (uid.equalsIgnoreCase(AUTHORIZED_CARDS[index].uid)) {
      return &AUTHORIZED_CARDS[index];
    }
  }
  return nullptr;
}

void finishRfidRead() {
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
}



constexpr float EXIT_DETECTION_MIN_CM = 2.0;
constexpr float EXIT_DETECTION_MAX_CM = 15.0;

constexpr unsigned long EXIT_CLEAR_TIME = 700;

void updateExitCounter()
{

  
  UltrasonicSensor &sensor = ultrasonic[1];

  float distance = sensor.filteredDistanceCm;
if (millis() - lastExitPrint >= EXIT_PRINT_INTERVAL)
{
  lastExitPrint = millis();

  //Serial.print("Exit sensor distance: ");
  //Serial.println(distance);
}

  bool detected =
    distance > 0 &&
    distance >= EXIT_DETECTION_MIN_CM &&
    distance <= EXIT_DETECTION_MAX_CM;


  if(detected && !sensor.occupied)
  {
    sensor.occupied = true;

    roomUltrasonicCount[ROOM_2]++;

    roomCheckOuts[ROOM_2] =
      max(0,
      roomUltrasonicCount[ROOM_2] -
      roomCheckIns[ROOM_2]);

    roomPeopleCount[ROOM_2] =
      max(0,
      roomCheckIns[ROOM_2] -
      roomCheckOuts[ROOM_2]);


    Serial.println("Ultrasonic person detected");

    Serial.printf(
      "Check-ins: %d | Ultrasonic: %d | Check-outs: %d | People: %d\n",
      roomCheckIns[ROOM_2],
      roomUltrasonicCount[ROOM_2],
      roomCheckOuts[ROOM_2],
      roomPeopleCount[ROOM_2]
    );
  }


  if(!detected)
  {
    sensor.occupied = false;
  }
}

void handleAuthorizedRfidCheckin(const AuthorizedCard &card,
                                 const String &uid) {
  serviceSimulationClock();

  uint8_t day = weekdayForAbsoluteSlot(activeAbsoluteSlot);
  uint8_t slot = slotWithinDay(activeAbsoluteSlot);
  uint8_t room = card.room;
  roomCheckIns[room]++;

  roomPeopleCount[room] =
  max(0,
  roomCheckIns[room] -
  roomCheckOuts[room]);

  // A scan is a success only for the card's assigned room. The other room
  // receives its own result independently at the end of the time slot.
  if (!activeSlotObserved[room]) {
    recordObservation(room, day, slot, true);
    activeSlotObserved[room] = true;
  }

  lastCheckinDay[room] = day;
  lastCheckinSlot[room] = slot;
  confirmRoomByRfid(room);

  Serial.printf("[RFID] %s -> %s | UID %s\n",
                card.name, ROOM_NAMES[room], uid.c_str());
  Serial.printf(
    "[MODEL] %s %s %s | raw %.1f%% | smoothed %.1f%%\n",
    ROOM_NAMES[room], WEEKDAY_NAMES[day],
    formatTime(slot * MINUTES_PER_SLOT).c_str(),
    rawProbability(room, day, slot) * 100.0F,
    smoothedProbability(room, day, slot) * 100.0F);
}

void serviceRfidReader() {
  if (!rfid.PICC_IsNewCardPresent()) {
    rfidCardRemoved = true;
    return;
  }

  if (!rfid.PICC_ReadCardSerial()) return;

  String scannedUid = readRfidUid();
  uint32_t nowMs = millis();

  bool sameCardTooSoon =
    scannedUid == lastRfidUid &&
    ((!rfidCardRemoved) ||
     (lastRfidScanMs != 0 &&
      nowMs - lastRfidScanMs < SAME_CARD_COOLDOWN_MS));

  if (sameCardTooSoon) {
    Serial.println("[RFID] Duplicate card scan ignored.");
    finishRfidRead();
    return;
  }

  rfidCardRemoved = false;
  lastRfidUid = scannedUid;
  lastRfidScanMs = nowMs;

  const AuthorizedCard *card = findAuthorizedCard(scannedUid);
  if (card == nullptr) {
    Serial.printf("[RFID] Unknown card rejected: %s\n",
                  scannedUid.c_str());
  } else {
    handleAuthorizedRfidCheckin(*card, scannedUid);
  }

  finishRfidRead();
}

// ---------------------------------------------------------------------------
// Ultrasonic input
// ---------------------------------------------------------------------------

float readUltrasonicDistanceCm(UltrasonicSensor &sensor) {
  digitalWrite(sensor.triggerPin, LOW);
  delayMicroseconds(2);
  digitalWrite(sensor.triggerPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(sensor.triggerPin, LOW);

  uint32_t duration =
    pulseIn(sensor.echoPin, HIGH, ULTRASONIC_ECHO_TIMEOUT_US);
  if (duration == 0) return -1.0F;
  return duration * SOUND_SPEED_CM_PER_US / 2.0F;
}

void handleUltrasonicTransition(uint8_t sensorIndex, bool nowOccupied) {
  // Room B's two interior sensors control only the Room B split servo. They
  // never turn on the AC or create a Room B demand by themselves.
  bool *authorizedOccupied =
    sensorIndex == SENSOR_ROOM_B_LEFT
      ? &roomBLeftAuthorizedOccupied
      : &roomBRightAuthorizedOccupied;

  if (!nowOccupied) {
    if (*authorizedOccupied) {
      *authorizedOccupied = false;
      Serial.printf("[ULTRASONIC] %s cleared.\n",
                    ultrasonic[sensorIndex].name);
      updateAcAndAirflow();
    }
    return;
  }

  uint64_t nowMinute = simulatedMinutesNow();
  if (!roomRfidActive(ROOM_2, nowMinute)) {
    *authorizedOccupied = false;
    Serial.printf(
      "[ULTRASONIC] %s detection ignored: nobody checked into Room B.\n",
      ultrasonic[sensorIndex].name);
    return;
  }

  *authorizedOccupied = true;
  Serial.printf("[ULTRASONIC] %s occupied.\n",
                ultrasonic[sensorIndex].name);
  updateAcAndAirflow();
}

void processUltrasonicReading(uint8_t sensorIndex, float rawDistanceCm) {
  UltrasonicSensor &sensor = ultrasonic[sensorIndex];
  bool nearObject = false;

  if (rawDistanceCm > 0.0F) {
    if (sensor.filteredDistanceCm < 0.0F) {
      sensor.filteredDistanceCm = rawDistanceCm;
    } else {
      sensor.filteredDistanceCm =
        ULTRASONIC_FILTER_ALPHA * rawDistanceCm +
        (1.0F - ULTRASONIC_FILTER_ALPHA) *
        sensor.filteredDistanceCm;
    }

    float threshold = sensor.detectionDistanceCm;
    if (sensor.occupied) threshold += ULTRASONIC_HYSTERESIS_CM;
    nearObject = sensor.filteredDistanceCm < threshold;
  }

  if (nearObject) {
    if (sensor.nearVotes < ULTRASONIC_REQUIRED_VOTES) {
      sensor.nearVotes++;
    }
    sensor.clearVotes = 0;
  } else {
    if (sensor.clearVotes < ULTRASONIC_REQUIRED_VOTES) {
      sensor.clearVotes++;
    }
    sensor.nearVotes = 0;
  }

  if (!sensor.occupied &&
      sensor.nearVotes >= ULTRASONIC_REQUIRED_VOTES) {
    sensor.occupied = true;
    handleUltrasonicTransition(sensorIndex, true);
  } else if (sensor.occupied &&
             sensor.clearVotes >= ULTRASONIC_REQUIRED_VOTES) {
    sensor.occupied = false;
    handleUltrasonicTransition(sensorIndex, false);
  }
}

void serviceUltrasonicSensors() {
  uint32_t nowMs = millis();
  if (nowMs - lastUltrasonicSampleMs <
      ULTRASONIC_SAMPLE_INTERVAL_MS) {
    return;
  }
  lastUltrasonicSampleMs = nowMs;

  // Read only one sensor per pass. This avoids four pulseIn() waits in a row
  // and keeps the dashboard and RFID reader responsive.
  uint8_t sensorIndex = nextUltrasonicSensor;
  nextUltrasonicSensor =
    static_cast<uint8_t>((nextUltrasonicSensor + 1) %
                         ULTRASONIC_COUNT);
  float rawDistanceCm =
    readUltrasonicDistanceCm(ultrasonic[sensorIndex]);
  processUltrasonicReading(sensorIndex, rawDistanceCm);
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
  for (uint8_t sensor = 0; sensor < ULTRASONIC_COUNT; ++sensor) {
    Serial.printf(
      "%s: %.1f cm, %s\n", ultrasonic[sensor].name,
      ultrasonic[sensor].filteredDistanceCm,
      ultrasonic[sensor].occupied ? "detected" : "clear");
  }

  Serial.println("---- ROOM PEOPLE COUNTS ----");

for(uint8_t room = 0; room < ROOM_COUNT; room++)
{

  Serial.printf(
    "%s | Check-ins: %d | Check-outs: %d | People: %d\n",
    ROOM_NAMES[room],
    roomCheckIns[room],
    roomCheckOuts[room],
    roomPeopleCount[room]
  );

}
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
    roomRuntime[room].rfidUntilMinute = 0;
    roomRuntime[room].prestartUntilMinute = 0;
    roomRuntime[room].lastPrestartForecastSlot = -1;
  }
  roomBLeftAuthorizedOccupied = false;
  roomBRightAuthorizedOccupied = false;
  updateAcAndAirflow();
}

void processSerialCommand(String command) {
  command.trim();
  if (command.length() == 0) return;

  String upper = command;
  upper.toUpperCase();

  if (upper == "STATUS") {
    printStatus();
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
  json += acIsOn ? "true" : "false";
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
  json += ",\"roomBSensorState\":\"";
  json += roomBSensorStateText();
  json += "\",\"ultrasonicDistanceCm\":[";
  for (uint8_t sensor = 0; sensor < ULTRASONIC_COUNT; ++sensor) {
    if (sensor > 0) json += ',';
    json += String(ultrasonic[sensor].filteredDistanceCm, 1);
  }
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
  delay(400);

  SPI.begin(RFID_SCK_PIN, RFID_MISO_PIN, RFID_MOSI_PIN, RFID_SS_PIN);
  rfid.PCD_Init();
  delay(4);
  Serial.println("One MFRC522 reader initialized.");

  // ESP32Servo uses a 50 Hz control signal. The 500-2400 microsecond limits
  // work with common 180-degree hobby servos.
  airflowServo.setPeriodHertz(50);
  airflowServo.attach(MAIN_SERVO_SIGNAL_PIN, 500, 2400);
  setServoAngle(SERVO_BOTH_ROOMS_ANGLE);

  roomBSplitServo.setPeriodHertz(50);
  roomBSplitServo.attach(ROOM_B_SERVO_SIGNAL_PIN, 500, 2400);
  setRoomBServoAngle(ROOM_B_SERVO_BOTH_ANGLE);

  for (uint8_t sensor = 0; sensor < ULTRASONIC_COUNT; ++sensor) {
    pinMode(ultrasonic[sensor].triggerPin, OUTPUT);
    digitalWrite(ultrasonic[sensor].triggerPin, LOW);
    pinMode(ultrasonic[sensor].echoPin, INPUT);
  }
  Serial.println("Two Room B ultrasonic sensors initialized.");

  preferences.begin("hvac-model", false);
  loadModel();

  for (uint8_t room = 0; room < ROOM_COUNT; ++room) {
    roomRuntime[room].lastPrestartForecastSlot = -1;
  }

  simulationStartedAtMs = millis();
  activeAbsoluteSlot = absoluteSlotNow();
  serialInput.reserve(100);

  startDashboard();
  printHelp();
  printCurrentTimeLine();
}

void printPeopleCounts()
{
  Serial.println("---- PEOPLE COUNT ----");

  for(int i = 0; i < ROOM_COUNT; i++)
  {
    Serial.printf(
      "%s | People: %d | RFID Entries: %d | Ultrasonic Events: %d | Exits: %d\n",
      ROOM_NAMES[i],
      roomPeopleCount[i],
      roomCheckIns[i],
      roomUltrasonicCount[i],
      roomCheckOuts[i]
    );
  }
}

void loop() {
  serviceSimulationClock();
  serviceRfidReader();
  serviceUltrasonicSensors();
  updateExitCounter();
  serviceSerial();
  serviceRoomController();
  server.handleClient();
  if(millis() - lastPeoplePrint > 2000)
{
  lastPeoplePrint = millis();
  printPeopleCounts();
}
  delay(2);
}