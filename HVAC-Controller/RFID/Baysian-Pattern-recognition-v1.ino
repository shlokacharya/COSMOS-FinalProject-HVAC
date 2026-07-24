/*
  Bayesian HVAC arrival predictor for an ESP32

  What this prototype does
  ------------------------
  1. Compresses one 24-hour weekday into 48 seconds.
  2. Divides each day into 48 half-hour time slots.
  3. Learns the probability of at least one arrival in every slot using a
     Beta-Bernoulli Bayesian model.
  4. Uses the first 10 simulated weekdays (two Monday-Friday weeks) as the
     initial learning phase.
  5. Continues learning afterward with a forgetting factor, so recent behavior
     slowly becomes more important than old behavior.
  6. Simulates starting the AC when a future arrival probability exceeds a
     threshold.
  7. Simulates turning the AC off three hours after the latest check-in.
  8. Simulates turning the AC off 30 minutes after an unconfirmed pre-start.
  9. Hosts a live probability chart over an ESP32 Wi-Fi access point.

  An authorized MFRC522 card scan supplies each real check-in.

  Required libraries
  ------------------
  WiFi, WebServer, Preferences, and SPI are included with the Espressif ESP32
  Arduino board package. Install the MFRC522 library from Arduino Library
  Manager.
*/

#include <SPI.h>
#include <MFRC522.h>
#include <WiFi.h>
#include <WebServer.h>
#include <Preferences.h>

// ---------------------------------------------------------------------------
// Simulation configuration
// ---------------------------------------------------------------------------

// One simulated day lasts 48 real seconds. Therefore:
//   1 real second       = 30 simulated minutes
//   1 real hour         = 2 simulated seconds
//   3 real hours        = 6 simulated seconds
constexpr uint32_t REAL_MILLISECONDS_PER_SLOT = 1000;
constexpr uint16_t MINUTES_PER_SLOT = 30;
constexpr uint8_t SLOTS_PER_DAY = 48;
constexpr uint8_t WEEKDAY_COUNT = 5;
constexpr uint16_t INITIAL_TRAINING_DAYS = 10;

// AC control times are stated in simulated minutes.
constexpr uint16_t RFID_AC_HOLD_MINUTES = 180;       // Three hours
constexpr uint16_t PRESTART_HOLD_MINUTES = 30;       // Thirty minutes

// Direct Wi-Fi network hosted by the ESP32 for the live chart.
const char *ACCESS_POINT_NAME = "HVAC-Bayesian-Demo";
const char *ACCESS_POINT_PASSWORD = "hvacdemo";

// ---------------------------------------------------------------------------
// One MFRC522 RFID reader
// ---------------------------------------------------------------------------

// MFRC522 pin labels and ESP32 connections:
//   SDA/SS -> GPIO 21
//   SCK    -> GPIO 18
//   MOSI   -> GPIO 23
//   MISO   -> GPIO 19
//   IRQ    -> not connected
//   GND    -> GND
//   RST    -> GPIO 22
//   3.3V   -> 3.3V (do not power the MFRC522 from 5V)
constexpr uint8_t RFID_SS_PIN = 21;
constexpr uint8_t RFID_RST_PIN = 22;
constexpr uint8_t RFID_SCK_PIN = 18;
constexpr uint8_t RFID_MISO_PIN = 19;
constexpr uint8_t RFID_MOSI_PIN = 23;

MFRC522 rfid(RFID_SS_PIN, RFID_RST_PIN);

// These are the two cards from the supplied RFID program. Add or replace rows
// here when another card should be authorized. UID text must use uppercase
// hexadecimal byte pairs separated by spaces.
struct AuthorizedCard {
  const char *name;
  const char *uid;
};

const AuthorizedCard AUTHORIZED_CARDS[] = {
  {"Person A", "69 28 EE 1F"},
  {"Person B", "E5 5C 71 9E"}
};

constexpr size_t AUTHORIZED_CARD_COUNT =
  sizeof(AUTHORIZED_CARDS) / sizeof(AUTHORIZED_CARDS[0]);

String lastRfidUid;
bool rfidCardRemoved = true;
uint32_t lastRfidScanMs = 0;
constexpr uint32_t RFID_SCAN_COOLDOWN_MS = 2000;

// ---------------------------------------------------------------------------
// Bayesian model configuration
// ---------------------------------------------------------------------------

// The prior says that, before seeing data, an arbitrary half-hour slot has a
// 5% chance of containing at least one arrival. The strength of 4 means this
// prior has about as much influence as four observations.
constexpr float PRIOR_PROBABILITY = 0.05F;
constexpr float PRIOR_STRENGTH = 4.0F;
constexpr float PRIOR_ALPHA = PRIOR_PROBABILITY * PRIOR_STRENGTH;
constexpr float PRIOR_BETA = (1.0F - PRIOR_PROBABILITY) * PRIOR_STRENGTH;

constexpr float DEFAULT_FORGETTING_FACTOR = 0.90F;
constexpr float DEFAULT_START_THRESHOLD = 0.20F;
constexpr uint16_t DEFAULT_PRESTART_LEAD_MINUTES = 30;

const char *WEEKDAY_NAMES[WEEKDAY_COUNT] = {
  "Monday", "Tuesday", "Wednesday", "Thursday", "Friday"
};

// ---------------------------------------------------------------------------
// Persistent model data
// ---------------------------------------------------------------------------

// Alpha stores arrival evidence and beta stores no-arrival evidence. There is
// one pair for every weekday and every half-hour time slot.
struct SavedModel {
  uint32_t magic;
  uint16_t version;
  uint16_t completedDays;
  float alpha[WEEKDAY_COUNT][SLOTS_PER_DAY];
  float beta[WEEKDAY_COUNT][SLOTS_PER_DAY];
  float forgettingFactor;
  float startThreshold;
  uint16_t prestartLeadMinutes;
};

constexpr uint32_t MODEL_MAGIC = 0x48564143;  // ASCII-like marker: HVAC
constexpr uint16_t MODEL_VERSION = 1;

SavedModel model;
Preferences preferences;

// ---------------------------------------------------------------------------
// Runtime state
// ---------------------------------------------------------------------------

WebServer server(80);
String serialInput;

uint32_t simulationStartedAtMs = 0;
uint64_t activeAbsoluteSlot = 0;

// A successful slot is updated as soon as an authorized RFID card is scanned,
// so the live chart moves immediately. This flag prevents a second update at
// slot end.
bool activeSlotAlreadyObserved = false;

enum class AcReason : uint8_t {
  NONE,
  PRESTART,
  RFID
};

bool acIsOn = false;
AcReason acReason = AcReason::NONE;
uint64_t acOffAtSimulatedMinute = 0;

// Prevents the same forecast slot from repeatedly pre-starting the AC after a
// no-show timeout.
int64_t lastPrestartForecastSlot = -1;

int8_t lastCheckinDay = -1;
int8_t lastCheckinSlot = -1;

// ---------------------------------------------------------------------------
// Dashboard page
// ---------------------------------------------------------------------------

// The chart uses the browser's built-in Canvas API, so it does not need an
// internet connection or an external JavaScript chart library.
const char DASHBOARD_HTML[] PROGMEM = R"HTML(
<!doctype html>
<html lang="en">
<head>
  <meta charset="utf-8">
  <meta name="viewport" content="width=device-width,initial-scale=1">
  <title>Bayesian HVAC predictor</title>
  <style>
    :root {
      color-scheme: dark;
      --bg: #10141c;
      --surface: #19212d;
      --surface-2: #222d3c;
      --text: #ecf2f8;
      --muted: #aab7c6;
      --grid: #394657;
      --series: #5ca9ff;
      --neighbor: #f0b44d;
      --event: #62d6a2;
      --danger: #ff7b72;
    }
    * { box-sizing: border-box; }
    body {
      margin: 0;
      padding: 20px;
      background: var(--bg);
      color: var(--text);
      font-family: system-ui, -apple-system, BlinkMacSystemFont, "Segoe UI", sans-serif;
    }
    main { width: min(1100px, 100%); margin: 0 auto; }
    h1 { margin: 0 0 4px; font-size: clamp(1.4rem, 4vw, 2rem); font-weight: 600; }
    .subtitle { margin: 0 0 18px; color: var(--muted); }
    .status-grid {
      display: grid;
      grid-template-columns: repeat(auto-fit, minmax(160px, 1fr));
      gap: 10px;
      margin-bottom: 14px;
    }
    .card {
      background: var(--surface);
      border: 1px solid var(--grid);
      border-radius: 12px;
      padding: 12px 14px;
    }
    .label { color: var(--muted); font-size: .8rem; margin-bottom: 4px; }
    .value { font-size: 1.05rem; font-weight: 600; }
    .toolbar {
      display: flex;
      flex-wrap: wrap;
      align-items: center;
      justify-content: space-between;
      gap: 10px;
      margin-bottom: 8px;
    }
    select {
      color: var(--text);
      background: var(--surface-2);
      border: 1px solid var(--grid);
      border-radius: 8px;
      padding: 7px 10px;
    }
    .chart-wrap { position: relative; width: 100%; }
    canvas { display: block; width: 100%; height: 360px; }
    .legend { display: flex; flex-wrap: wrap; gap: 14px; color: var(--muted); font-size: .82rem; }
    .key { display: inline-flex; align-items: center; gap: 6px; }
    .swatch { width: 11px; height: 11px; border-radius: 3px; background: var(--series); }
    .swatch.neighbor { background: var(--neighbor); }
    .swatch.event { background: var(--event); }
    #connection { color: var(--muted); font-size: .85rem; }
    @media (max-width: 560px) {
      body { padding: 12px; }
      canvas { height: 300px; }
    }
  </style>
</head>
<body>
<main>
  <h1>Bayesian HVAC arrival predictor</h1>
  <p class="subtitle">Live probability of at least one arrival in each half-hour slot</p>

  <section class="status-grid" aria-label="System status">
    <div class="card"><div class="label">Simulated time</div><div class="value" id="time">Connecting…</div></div>
    <div class="card"><div class="label">Model phase</div><div class="value" id="phase">—</div></div>
    <div class="card"><div class="label">AC state</div><div class="value" id="ac">—</div></div>
    <div class="card"><div class="label">Start threshold</div><div class="value" id="threshold">—</div></div>
  </section>

  <section class="card">
    <div class="toolbar">
      <label for="day">Chart weekday: <select id="day">
        <option value="0">Monday</option>
        <option value="1">Tuesday</option>
        <option value="2">Wednesday</option>
        <option value="3">Thursday</option>
        <option value="4">Friday</option>
      </select></label>
      <span id="connection">Waiting for ESP32…</span>
    </div>
    <div class="chart-wrap">
      <canvas id="chart" role="img" aria-label="Arrival probability by half-hour time slot"></canvas>
    </div>
    <div class="legend" aria-label="Chart legend">
      <span class="key"><span class="swatch"></span>Probability</span>
      <span class="key"><span class="swatch neighbor"></span>Neighbor of latest check-in</span>
      <span class="key"><span class="swatch event"></span>Latest check-in slot</span>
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

  function css(name) {
    return getComputedStyle(document.documentElement).getPropertyValue(name).trim();
  }

  function drawChart(data) {
    const rect = canvas.getBoundingClientRect();
    const ratio = window.devicePixelRatio || 1;
    canvas.width = Math.max(1, Math.round(rect.width * ratio));
    canvas.height = Math.max(1, Math.round(rect.height * ratio));
    ctx.setTransform(ratio, 0, 0, ratio, 0, 0);

    const width = rect.width;
    const height = rect.height;
    const left = 42;
    const right = 10;
    const top = 18;
    const bottom = 42;
    const plotWidth = width - left - right;
    const plotHeight = height - top - bottom;
    const slotWidth = plotWidth / 48;

    ctx.clearRect(0, 0, width, height);
    ctx.font = '12px system-ui, sans-serif';
    ctx.textBaseline = 'middle';

    // Probability grid and vertical axis labels.
    for (let step = 0; step <= 4; step++) {
      const probability = step / 4;
      const y = top + plotHeight * (1 - probability);
      ctx.strokeStyle = css('--grid');
      ctx.lineWidth = 1;
      ctx.beginPath();
      ctx.moveTo(left, y);
      ctx.lineTo(left + plotWidth, y);
      ctx.stroke();
      ctx.fillStyle = css('--muted');
      ctx.textAlign = 'right';
      ctx.fillText(`${Math.round(probability * 100)}%`, left - 7, y);
    }

    // One bar for each half-hour. The probability supplied by the ESP32 is
    // already smoothed using the neighboring time slots.
    data.probabilities.forEach((probability, slot) => {
      const x = left + slot * slotWidth + 1;
      const barHeight = Math.max(1, probability * plotHeight);
      const y = top + plotHeight - barHeight;
      const latest = data.lastCheckinDay === data.day && slot === data.lastCheckinSlot;
      const neighbor = data.lastCheckinDay === data.day && Math.abs(slot - data.lastCheckinSlot) === 1;
      ctx.fillStyle = latest ? css('--event') : neighbor ? css('--neighbor') : css('--series');
      ctx.fillRect(x, y, Math.max(1, slotWidth - 2), barHeight);
    });

    // Show a time label every two hours to avoid overcrowding the axis.
    ctx.textAlign = 'center';
    ctx.fillStyle = css('--muted');
    for (let slot = 0; slot < 48; slot += 4) {
      const hour = String(slot / 2).padStart(2, '0');
      const x = left + (slot + 0.5) * slotWidth;
      ctx.fillText(`${hour}:00`, x, height - 20);
    }

    // Mark the current half-hour when viewing the current weekday.
    if (data.day === data.currentDay) {
      const x = left + (data.currentSlot + 0.5) * slotWidth;
      ctx.strokeStyle = css('--danger');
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
      const response = await fetch(`/api/data?day=${requestedDay}`, { cache: 'no-store' });
      if (!response.ok) throw new Error('HTTP error');
      const data = await response.json();

      // On first connection, automatically display the current weekday.
      if (!lastData && !userSelectedDay && requestedDay !== data.currentDay) {
        daySelect.value = String(data.currentDay);
        return refresh();
      }

      lastData = data;
      document.getElementById('time').textContent = `${data.currentDayName} ${data.simTime}`;
      document.getElementById('phase').textContent = data.phase;
      document.getElementById('threshold').textContent = `${Math.round(data.threshold * 100)}%`;
      document.getElementById('ac').textContent = data.acOn
        ? `${data.acReason} · ${data.acMinutesRemaining} min left`
        : 'Off';
      document.getElementById('connection').textContent = 'Live · updates every 0.75 s';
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
  // Unsigned subtraction handles the normal millis() wraparound correctly for
  // this short demonstration.
  uint32_t elapsedMs = millis() - simulationStartedAtMs;
  return static_cast<uint64_t>(elapsedMs) * MINUTES_PER_SLOT /
         REAL_MILLISECONDS_PER_SLOT;
}

uint64_t absoluteSlotNow() {
  return simulatedMinutesNow() / MINUTES_PER_SLOT;
}

uint8_t weekdayForAbsoluteSlot(uint64_t absoluteSlot) {
  return static_cast<uint8_t>((absoluteSlot / SLOTS_PER_DAY) % WEEKDAY_COUNT);
}

uint8_t slotWithinDay(uint64_t absoluteSlot) {
  return static_cast<uint8_t>(absoluteSlot % SLOTS_PER_DAY);
}

String formatTime(uint16_t minuteOfDay) {
  char result[6];
  uint8_t hour = minuteOfDay / 60;
  uint8_t minute = minuteOfDay % 60;
  snprintf(result, sizeof(result), "%02u:%02u", hour, minute);
  return String(result);
}

// ---------------------------------------------------------------------------
// Bayesian calculations
// ---------------------------------------------------------------------------

float rawProbability(uint8_t day, uint8_t slot) {
  float total = model.alpha[day][slot] + model.beta[day][slot];
  return total > 0.0F ? model.alpha[day][slot] / total : PRIOR_PROBABILITY;
}

float smoothedProbability(uint8_t day, uint8_t slot) {
  // The center slot receives 60% of the weight and each neighbor receives 20%.
  // At midnight, the missing neighbor's weight is returned to the center slot.
  float centerWeight = 0.60F;
  float result = centerWeight * rawProbability(day, slot);

  if (slot > 0) {
    result += 0.20F * rawProbability(day, slot - 1);
  } else {
    result += 0.20F * rawProbability(day, slot);
  }

  if (slot + 1 < SLOTS_PER_DAY) {
    result += 0.20F * rawProbability(day, slot + 1);
  } else {
    result += 0.20F * rawProbability(day, slot);
  }

  return result;
}

void recordObservation(uint8_t day, uint8_t slot, bool arrivalOccurred) {
  if (model.completedDays < INITIAL_TRAINING_DAYS) {
    // Initial learning: keep every observation at full strength.
    if (arrivalOccurred) {
      model.alpha[day][slot] += 1.0F;
    } else {
      model.beta[day][slot] += 1.0F;
    }
  } else {
    // Online learning: shrink old evidence toward the prior, then add the new
    // observation. Repeated no-shows lower the probability, while repeated
    // arrivals raise it.
    model.alpha[day][slot] =
      PRIOR_ALPHA + model.forgettingFactor *
      (model.alpha[day][slot] - PRIOR_ALPHA);
    model.beta[day][slot] =
      PRIOR_BETA + model.forgettingFactor *
      (model.beta[day][slot] - PRIOR_BETA);

    if (arrivalOccurred) {
      model.alpha[day][slot] += 1.0F;
    } else {
      model.beta[day][slot] += 1.0F;
    }
  }
}

// ---------------------------------------------------------------------------
// Saving and loading
// ---------------------------------------------------------------------------

void initializeNewModel() {
  memset(&model, 0, sizeof(model));
  model.magic = MODEL_MAGIC;
  model.version = MODEL_VERSION;
  model.completedDays = 0;
  model.forgettingFactor = DEFAULT_FORGETTING_FACTOR;
  model.startThreshold = DEFAULT_START_THRESHOLD;
  model.prestartLeadMinutes = DEFAULT_PRESTART_LEAD_MINUTES;

  for (uint8_t day = 0; day < WEEKDAY_COUNT; ++day) {
    for (uint8_t slot = 0; slot < SLOTS_PER_DAY; ++slot) {
      model.alpha[day][slot] = PRIOR_ALPHA;
      model.beta[day][slot] = PRIOR_BETA;
    }
  }
}

void saveModel() {
  model.magic = MODEL_MAGIC;
  model.version = MODEL_VERSION;
  size_t written = preferences.putBytes("state", &model, sizeof(model));
  Serial.printf("Model saved (%u bytes).\n", static_cast<unsigned>(written));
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
    Serial.println("Started a new Bayesian model.");
  } else {
    Serial.printf("Loaded model with %u completed simulated weekdays.\n",
                  model.completedDays);
  }
}

// ---------------------------------------------------------------------------
// Simulated AC control
// ---------------------------------------------------------------------------

const char *acReasonText() {
  switch (acReason) {
    case AcReason::PRESTART: return "Pre-start";
    case AcReason::RFID: return "RFID check-in";
    default: return "Off";
  }
}

void turnAcOff(const char *explanation) {
  if (!acIsOn) return;
  acIsOn = false;
  acReason = AcReason::NONE;
  acOffAtSimulatedMinute = 0;
  Serial.print("AC OFF: ");
  Serial.println(explanation);
}

void turnAcOnForPrestart(uint64_t forecastAbsoluteSlot) {
  acIsOn = true;
  acReason = AcReason::PRESTART;
  acOffAtSimulatedMinute = simulatedMinutesNow() + PRESTART_HOLD_MINUTES;
  lastPrestartForecastSlot = static_cast<int64_t>(forecastAbsoluteSlot);
  Serial.println("AC ON: Bayesian pre-start. Waiting up to 30 simulated minutes for a check-in.");
}

void turnAcOnForCheckin() {
  // A new check-in always changes the reason to confirmed occupancy and extends
  // the shutdown deadline to three hours after the most recent check-in.
  acIsOn = true;
  acReason = AcReason::RFID;
  acOffAtSimulatedMinute = simulatedMinutesNow() + RFID_AC_HOLD_MINUTES;
  Serial.println("AC ON: check-in confirmed. Three-hour shutdown timer restarted.");
}

void serviceAcController() {
  uint64_t nowMinutes = simulatedMinutesNow();

  if (acIsOn && nowMinutes >= acOffAtSimulatedMinute) {
    if (acReason == AcReason::PRESTART) {
      turnAcOff("no check-in arrived during the 30-minute pre-start window.");
    } else {
      turnAcOff("three hours passed since the latest check-in.");
    }
  }

  // Predictions are not allowed to control the AC until the two-week learning
  // phase is complete. An actual authorized RFID scan still turns it on during
  // learning.
  if (acIsOn || model.completedDays < INITIAL_TRAINING_DAYS) return;

  uint64_t targetMinute = nowMinutes + model.prestartLeadMinutes;
  uint64_t forecastSlot = targetMinute / MINUTES_PER_SLOT;

  // Do not repeatedly attempt the same forecast after its no-show timeout.
  if (static_cast<int64_t>(forecastSlot) == lastPrestartForecastSlot) return;

  uint8_t day = weekdayForAbsoluteSlot(forecastSlot);
  uint8_t slot = slotWithinDay(forecastSlot);
  float probability = smoothedProbability(day, slot);

  if (probability >= model.startThreshold) {
    turnAcOnForPrestart(forecastSlot);
    Serial.printf("Forecast: %s slot %u has %.1f%% probability.\n",
                  WEEKDAY_NAMES[day], slot, probability * 100.0F);
  }
}

// ---------------------------------------------------------------------------
// Simulation clock and slot completion
// ---------------------------------------------------------------------------

void printCurrentTimeLine() {
  uint64_t minutes = simulatedMinutesNow();
  uint8_t day = weekdayForAbsoluteSlot(absoluteSlotNow());
  uint16_t minuteOfDay = static_cast<uint16_t>(minutes % 1440);
  Serial.printf("TIME %s %s | %s | AC %s\n",
                WEEKDAY_NAMES[day], formatTime(minuteOfDay).c_str(),
                model.completedDays < INITIAL_TRAINING_DAYS ? "learning" : "adaptive",
                acIsOn ? acReasonText() : "off");
}

void serviceSimulationClock() {
  uint64_t nowSlot = absoluteSlotNow();

  // Normally this loop runs once at every one-second boundary. A loop is used
  // so missed slots are still recorded correctly if the processor was briefly
  // busy serving a browser request.
  while (activeAbsoluteSlot < nowSlot) {
    uint8_t day = weekdayForAbsoluteSlot(activeAbsoluteSlot);
    uint8_t slot = slotWithinDay(activeAbsoluteSlot);

    if (!activeSlotAlreadyObserved) {
      recordObservation(day, slot, false);
    }

    if (slot == SLOTS_PER_DAY - 1) {
      model.completedDays++;
      // During the short initial learning phase, save once per completed day.
      // Afterward, do not write flash every 48 seconds: that would cause
      // unnecessary flash wear in this accelerated simulation. Use SAVE when
      // you want to preserve later adaptive updates.
      if (model.completedDays <= INITIAL_TRAINING_DAYS) {
        saveModel();
      }
      Serial.printf("Completed simulated weekday %u.\n", model.completedDays);
      if (model.completedDays == INITIAL_TRAINING_DAYS) {
        Serial.println("Initial two-week learning phase complete. Predictive pre-start is now enabled.");
      }
    }

    activeAbsoluteSlot++;
    activeSlotAlreadyObserved = false;
    printCurrentTimeLine();
  }
}

// ---------------------------------------------------------------------------
// Serial commands
// ---------------------------------------------------------------------------

void printHelp() {
  Serial.println();
  Serial.println("Commands (set Serial Monitor line ending to Newline):");
  Serial.println("  STATUS              Print time, model phase, probability, and AC state");
  Serial.println("  MODEL MON 08:30     Inspect one weekday/time probability");
  Serial.println("  THRESHOLD 0.20      Change the AC start threshold (0.01 to 0.99)");
  Serial.println("  FORGET 0.90         Change the adaptive forgetting factor (0.50 to 0.999)");
  Serial.println("  LEAD 30             Change pre-start lead time in simulated minutes");
  Serial.println("  FINISHLEARNING      Enable adaptive/pre-start mode immediately for testing");
  Serial.println("  SAVE                Save the current model to ESP32 flash");
  Serial.println("  RESETMODEL          Erase learned evidence and start a new learning phase");
  Serial.println("  HELP                Show this command list");
  Serial.println();
}

int8_t parseWeekday(String text) {
  text.trim();
  text.toUpperCase();
  if (text == "MON" || text == "MONDAY") return 0;
  if (text == "TUE" || text == "TUESDAY") return 1;
  if (text == "WED" || text == "WEDNESDAY") return 2;
  if (text == "THU" || text == "THURSDAY") return 3;
  if (text == "FRI" || text == "FRIDAY") return 4;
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

void handleAuthorizedRfidCheckin(const char *cardName, const String &uid) {
  // Make sure any just-completed slot is closed before assigning the event.
  serviceSimulationClock();

  uint8_t day = weekdayForAbsoluteSlot(activeAbsoluteSlot);
  uint8_t slot = slotWithinDay(activeAbsoluteSlot);

  // Only the first arrival in a half-hour slot changes its yes/no model result.
  if (!activeSlotAlreadyObserved) {
    recordObservation(day, slot, true);
    activeSlotAlreadyObserved = true;
  }

  lastCheckinDay = day;
  lastCheckinSlot = slot;
  turnAcOnForCheckin();

  Serial.printf("[RFID] Authorized employee: %s\n", cardName);
  Serial.printf("[RFID] UID: %s\n", uid.c_str());
  Serial.printf("CHECK-IN recorded at %s %s. Raw %.1f%%, smoothed %.1f%%.\n",
                WEEKDAY_NAMES[day],
                formatTime(slot * MINUTES_PER_SLOT).c_str(),
                rawProbability(day, slot) * 100.0F,
                smoothedProbability(day, slot) * 100.0F);
}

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

const char *authorizedCardName(const String &uid) {
  for (size_t index = 0; index < AUTHORIZED_CARD_COUNT; ++index) {
    if (uid.equalsIgnoreCase(AUTHORIZED_CARDS[index].uid)) {
      return AUTHORIZED_CARDS[index].name;
    }
  }
  return nullptr;
}

void finishRfidRead() {
  // Release the card cleanly after every successful serial read.
  rfid.PICC_HaltA();
  rfid.PCD_StopCrypto1();
}

void serviceRfidReader() {
  // This function never blocks. Returning from it only returns control to the
  // main loop, allowing the clock, dashboard, and AC timers to keep running.
  if (!rfid.PICC_IsNewCardPresent()) {
    rfidCardRemoved = true;
    lastRfidUid = "";
    return;
  }

  if (!rfid.PICC_ReadCardSerial()) return;

  String scannedUid = readRfidUid();
  uint32_t nowMs = millis();

  // Ignore a card that is being held against the reader and also reject scans
  // that occur inside the two-second electrical/debounce cooldown.
  if ((!rfidCardRemoved && scannedUid == lastRfidUid) ||
      (lastRfidScanMs != 0 &&
       nowMs - lastRfidScanMs < RFID_SCAN_COOLDOWN_MS)) {
    Serial.println("[RFID] Duplicate or cooldown scan ignored.");
    finishRfidRead();
    return;
  }

  rfidCardRemoved = false;
  lastRfidUid = scannedUid;
  lastRfidScanMs = nowMs;

  const char *cardName = authorizedCardName(scannedUid);
  if (cardName == nullptr) {
    Serial.printf("[RFID] Unknown card rejected. UID: %s\n", scannedUid.c_str());
  } else {
    // Every authorized scan represents an entry. There is no exit toggle,
    // because this project has an entry reader but no exit reader.
    handleAuthorizedRfidCheckin(cardName, scannedUid);
  }

  finishRfidRead();
}

void printStatus() {
  uint64_t nowMinutes = simulatedMinutesNow();
  uint64_t forecastSlot =
    (nowMinutes + model.prestartLeadMinutes) / MINUTES_PER_SLOT;
  uint8_t forecastDay = weekdayForAbsoluteSlot(forecastSlot);
  uint8_t forecastSlotInDay = slotWithinDay(forecastSlot);
  float probability = smoothedProbability(forecastDay, forecastSlotInDay);

  Serial.println();
  printCurrentTimeLine();
  Serial.printf("Completed days: %u/%u initial learning days\n",
                model.completedDays, INITIAL_TRAINING_DAYS);
  Serial.printf("Forecast %u minutes ahead: %s %s = %.1f%% (threshold %.1f%%)\n",
                model.prestartLeadMinutes, WEEKDAY_NAMES[forecastDay],
                formatTime(forecastSlotInDay * MINUTES_PER_SLOT).c_str(),
                probability * 100.0F, model.startThreshold * 100.0F);
  Serial.printf("Forgetting factor: %.3f\n", model.forgettingFactor);
  if (acIsOn) {
    uint64_t remaining = acOffAtSimulatedMinute > nowMinutes
      ? acOffAtSimulatedMinute - nowMinutes : 0;
    Serial.printf("AC: ON (%s), %llu simulated minutes remaining\n",
                  acReasonText(), static_cast<unsigned long long>(remaining));
  } else {
    Serial.println("AC: OFF");
  }
  Serial.println();
}

void inspectModelCommand(const String &arguments) {
  int separator = arguments.indexOf(' ');
  if (separator < 0) {
    Serial.println("Use: MODEL MON 08:30");
    return;
  }

  int8_t day = parseWeekday(arguments.substring(0, separator));
  int8_t slot = parseTimeSlot(arguments.substring(separator + 1));
  if (day < 0 || slot < 0) {
    Serial.println("Invalid weekday or time. Example: MODEL MON 08:30");
    return;
  }

  Serial.printf("%s %s | alpha %.3f | beta %.3f | raw %.1f%% | smoothed %.1f%%\n",
                WEEKDAY_NAMES[day],
                formatTime(slot * MINUTES_PER_SLOT).c_str(),
                model.alpha[day][slot], model.beta[day][slot],
                rawProbability(day, slot) * 100.0F,
                smoothedProbability(day, slot) * 100.0F);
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
    Serial.println("Adaptive learning and predictive pre-start are enabled.");
  } else if (upper == "RESETMODEL") {
    initializeNewModel();
    activeSlotAlreadyObserved = false;
    lastPrestartForecastSlot = -1;
    lastCheckinDay = -1;
    lastCheckinSlot = -1;
    turnAcOff("model reset.");
    saveModel();
    Serial.println("Model reset. A new two-week learning phase has started.");
  } else if (upper.startsWith("THRESHOLD ")) {
    float value = command.substring(10).toFloat();
    if (value >= 0.01F && value <= 0.99F) {
      model.startThreshold = value;
      saveModel();
      Serial.printf("Start threshold set to %.1f%%.\n", value * 100.0F);
    } else {
      Serial.println("Threshold must be between 0.01 and 0.99.");
    }
  } else if (upper.startsWith("FORGET ")) {
    float value = command.substring(7).toFloat();
    if (value >= 0.50F && value <= 0.999F) {
      model.forgettingFactor = value;
      saveModel();
      Serial.printf("Forgetting factor set to %.3f.\n", value);
    } else {
      Serial.println("Forgetting factor must be between 0.50 and 0.999.");
    }
  } else if (upper.startsWith("LEAD ")) {
    int value = command.substring(5).toInt();
    if (value >= 0 && value <= 360) {
      model.prestartLeadMinutes = static_cast<uint16_t>(value);
      saveModel();
      Serial.printf("Pre-start lead time set to %d simulated minutes.\n", value);
    } else {
      Serial.println("Lead time must be between 0 and 360 simulated minutes.");
    }
  } else if (upper.startsWith("MODEL ")) {
    inspectModelCommand(command.substring(6));
  } else {
    Serial.print("Unknown command: ");
    Serial.println(command);
    Serial.println("Type HELP for the command list.");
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
// Web API used by the live chart
// ---------------------------------------------------------------------------

void handleDataApi() {
  int requestedDay = server.hasArg("day") ? server.arg("day").toInt() : 0;
  if (requestedDay < 0 || requestedDay >= WEEKDAY_COUNT) requestedDay = 0;

  uint64_t nowMinutes = simulatedMinutesNow();
  uint8_t currentDay = weekdayForAbsoluteSlot(absoluteSlotNow());
  uint8_t currentSlot = slotWithinDay(absoluteSlotNow());
  uint16_t minuteOfDay = static_cast<uint16_t>(nowMinutes % 1440);
  uint64_t remaining = acIsOn && acOffAtSimulatedMinute > nowMinutes
    ? acOffAtSimulatedMinute - nowMinutes : 0;

  String json;
  json.reserve(1400);
  json += "{\"day\":";
  json += String(requestedDay);
  json += ",\"currentDay\":";
  json += String(static_cast<unsigned>(currentDay));
  json += ",\"currentDayName\":\"";
  json += WEEKDAY_NAMES[currentDay];
  json += "\",\"currentSlot\":";
  json += String(static_cast<unsigned>(currentSlot));
  json += ",\"simTime\":\"";
  json += formatTime(minuteOfDay);
  json += "\",\"phase\":\"";
  if (model.completedDays < INITIAL_TRAINING_DAYS) {
    json += "Learning day ";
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
  json += ",\"acReason\":\"";
  json += acReasonText();
  json += "\",\"acMinutesRemaining\":";
  json += String(static_cast<uint32_t>(remaining));
  json += ",\"lastCheckinDay\":";
  json += String(static_cast<int>(lastCheckinDay));
  json += ",\"lastCheckinSlot\":";
  json += String(static_cast<int>(lastCheckinSlot));
  json += ",\"probabilities\":[";

  for (uint8_t slot = 0; slot < SLOTS_PER_DAY; ++slot) {
    if (slot > 0) json += ',';
    json += String(smoothedProbability(requestedDay, slot), 4);
  }

  json += "]}";
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json", json);
}

void startDashboard() {
  WiFi.mode(WIFI_AP);
  bool started = WiFi.softAP(ACCESS_POINT_NAME, ACCESS_POINT_PASSWORD);

  if (!started) {
    Serial.println("WARNING: Wi-Fi access point failed to start.");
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

  Serial.println("Live chart is ready:");
  Serial.printf("  Wi-Fi: %s\n", ACCESS_POINT_NAME);
  Serial.printf("  Password: %s\n", ACCESS_POINT_PASSWORD);
  Serial.printf("  Browser: http://%s/\n", WiFi.softAPIP().toString().c_str());
}

// ---------------------------------------------------------------------------
// Arduino entry points
// ---------------------------------------------------------------------------

void setup() {
  Serial.begin(115200);
  delay(400);

  // Start the single MFRC522 reader on the ESP32's VSPI pins. The SS/SDA pin
  // is explicitly GPIO 21, matching the supplied RFID code.
  SPI.begin(RFID_SCK_PIN, RFID_MISO_PIN, RFID_MOSI_PIN, RFID_SS_PIN);
  rfid.PCD_Init();
  delay(4);
  Serial.println("MFRC522 reader initialized. Waiting for an authorized card.");

  preferences.begin("hvac-model", false);
  loadModel();

  simulationStartedAtMs = millis();
  activeAbsoluteSlot = absoluteSlotNow();
  serialInput.reserve(100);

  startDashboard();
  printHelp();
  printCurrentTimeLine();
}

void loop() {
  serviceSimulationClock();
  serviceRfidReader();
  serviceSerial();
  serviceAcController();
  server.handleClient();
  delay(2);
}
