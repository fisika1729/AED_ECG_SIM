
/*
  ESP32 Synthetic ECG Simulator
  Board: ESP32-WROOM-32 DevKit V1
  DAC: MCP4822 12-bit SPI DAC (DAC A, gain 1x, internal 2.048 V reference)
  Pins: CS = GPIO5, SCK = GPIO18, MOSI = GPIO23
  Output: MCP4822 VOUTA --[1 MOhm]--> ECG_OUT --[1.5 kOhm]--> GND
  Output range: 0 to 3 mV at ECG_OUT (2-resistor attenuator, no capacitor)
  Update rate: 20000 samples/second

  The MCP4822 uses its internal 2.048 V reference. With gain 1x the
  full-scale output is 2.048 V and one LSB is:
    2.048 V / 4096 = 0.5 mV
  The external 1 MOhm / 1.5 kOhm divider attenuates VOUTA to ECG_OUT by
    1500 / (1,000,000 + 1500) = 1 / 667.67
  The firmware therefore drives VOUTA over 0..2.003 V (codes 0..4006) so
  ECG_OUT swings 0..3.0 mV with:
    0.5 mV / 667.67 = 0.749 uV per DAC code
  That restores the full smooth 12-bit resolution without any RC filter.

  Hardware notes:
    - Power the MCP4822 from 3.3 V; with VDD = 3.3 V use gain 1x (2.048 V FS).
    - Tie LDAC to GND so each write updates VOUTA immediately.
    - GPIO5 is a boot strapping pin; fit a pull-up on CS so it is high at boot.
    - Probe ECG_OUT (the 1 MOhm / 1.5 kOhm junction), not VOUTA directly.
    - Output impedance at ECG_OUT is about 1.5 kOhm; a 1 MOhm DSO or a
      high-impedance AED input loads it by less than 0.2%.

  Arduino-ESP32 core: 2.0.17
  Libraries:
    - WiFi (built-in)
    - WebServer (built-in)
    - SPI (built-in)

  Rhythms:
    - Normal Sinus Rhythm (NSR)
    - Simplified monomorphic Ventricular Tachycardia (VT)

  IMPORTANT:
  ECG_OUT is a low-voltage bench-test signal only.
  Do not connect this circuit to a person or patient-connected equipment.
*/

#include <Arduino.h>
#include <WiFi.h>
#include <WebServer.h>
#include <SPI.h>
#include <math.h>

// --------------------------------------------------
// Wi-Fi configuration
// --------------------------------------------------

const char* WIFI_SSID = "Protectol Health";
const char* WIFI_PASSWORD = "445566nniI@@";

const char* AP_SSID = "ESP32-ECG";
const char* AP_PASSWORD = "ecgtest123";

// --------------------------------------------------
// DAC and signal configuration
// --------------------------------------------------

#define MCP4822_CS_PIN    5
#define MCP4822_SCK_PIN   18
#define MCP4822_MOSI_PIN  23
#define MCP4822_SPI_HZ    10000000UL

// MCP4822 command word: DAC A, gain 1x, output active.
//   bit 15: A/B select (0 = DAC A)
//   bit 14: don't care
//   bit 13: gain (0 = 1x, 1 = 2x)
//   bit 12: shutdown (1 = active)
//   bits 11..0: 12-bit data
#define MCP4822_CMD_A_GAIN1_ACTIVE   0x1000

// Internal reference is 2.048 V. With gain 1x, full scale is 2.048 V and
// one LSB is 2.048 V / 4096 = 0.5 mV.
const float MCP4822_VREF_MV = 2048.0f;
const float MCP4822_LSB_MV = MCP4822_VREF_MV / 4096.0f;

// External two-resistor attenuator (no capacitor):
//   VOUTA --[1 MOhm]-- ECG_OUT --[1.5 kOhm]-- GND
// Attenuation = 1500 / (1,000,000 + 1500) = 0.00149775 (1 : 667.67)
const float ATTENUATION_TOP_OHM = 1000000.0f;
const float ATTENUATION_BOTTOM_OHM = 1500.0f;
const float OUTPUT_ATTENUATION =
  ATTENUATION_BOTTOM_OHM /
  (ATTENUATION_TOP_OHM + ATTENUATION_BOTTOM_OHM);

// Effective resolution at ECG_OUT: 0.5 mV * 0.00149775 = 0.749 uV per code.
const float OUTPUT_LSB_UV =
  MCP4822_LSB_MV * 1000.0f * OUTPUT_ATTENUATION;

// 20 kHz direct update rate; each tick advances the waveform phase and
// writes one quantized 12-bit word to the MCP4822.
#define SAMPLE_RATE       20000

// Output waveform span (peak-to-peak) at ECG_OUT, in millivolts.
const float MIN_AMPLITUDE_MV = 0.0f;
const float MAX_AMPLITUDE_MV = 3.0f;

// DAC code for the maximum 3.0 mV output: 2003 mV / 0.5 mV = 4006.
const int MAX_OUTPUT_DAC_CODE = (int)lroundf(
  MAX_AMPLITUDE_MV / OUTPUT_ATTENUATION / MCP4822_LSB_MV
);

// Approximate min/max of the raw waveform functions. Each waveform is
// normalized by these bounds so the whole complex (including the negative
// Q/S deflections) fits the unipolar 0..amplitude mV output without clipping.
const float NSR_WAVE_MIN = -0.23886f;
const float NSR_WAVE_MAX =  0.98892f;
const float VT_WAVE_MIN  = -0.44831f;
const float VT_WAVE_MAX  =  0.92676f;

// --------------------------------------------------
// Runtime settings
// --------------------------------------------------

enum RhythmType {
  RHYTHM_NSR,
  RHYTHM_VT
};

volatile int heartRate = 75;
volatile float amplitudeMv = 3.0f;
volatile bool outputEnabled = true;
volatile RhythmType selectedRhythm = RHYTHM_NSR;

portMUX_TYPE settingsMux = portMUX_INITIALIZER_UNLOCKED;

WebServer server(80);

// --------------------------------------------------
// Waveform helper
// --------------------------------------------------

float gaussian(float x, float center, float sigma) {
  float d = (x - center) / sigma;
  return expf(-0.5f * d * d);
}

// --------------------------------------------------
// Normal Sinus Rhythm waveform
// --------------------------------------------------

float generateNSR(float phase) {

  float p =  0.12f * gaussian(phase, 0.160f, 0.030f);
  float q = -0.15f * gaussian(phase, 0.355f, 0.010f);
  float r =  1.00f * gaussian(phase, 0.390f, 0.012f);
  float s = -0.25f * gaussian(phase, 0.425f, 0.014f);
  float t =  0.30f * gaussian(phase, 0.680f, 0.055f);

  return p + q + r + s + t;
}

// --------------------------------------------------
// Simplified monomorphic VT waveform
// --------------------------------------------------

float generateVT(float phase) {

  // Broad, repeated ventricular complexes.
  // This is a synthetic teaching waveform, not a
  // clinically validated ECG morphology.

  float qrsPositive =
    0.95f * gaussian(phase, 0.400f, 0.105f);

  float qrsNegative =
    -0.55f * gaussian(phase, 0.610f, 0.085f);

  float terminalComponent =
    0.12f * gaussian(phase, 0.820f, 0.060f);

  return qrsPositive + qrsNegative + terminalComponent;
}

// --------------------------------------------------
// Waveform selection
// --------------------------------------------------

float generateECG(float phase, RhythmType rhythm) {

  if (rhythm == RHYTHM_VT) {
    return generateVT(phase);
  }

  return generateNSR(phase);
}

// --------------------------------------------------
// MCP4822 write
// --------------------------------------------------

void mcp4822Write(uint16_t value) {

  uint16_t word =
    MCP4822_CMD_A_GAIN1_ACTIVE | (value & 0x0FFF);

  digitalWrite(MCP4822_CS_PIN, LOW);
  SPI.transfer16(word);
  digitalWrite(MCP4822_CS_PIN, HIGH);
}

// --------------------------------------------------
// DAC output task
// --------------------------------------------------

void dacOutputTask(void* parameter) {

  float phase = 0.0f;

  const uint32_t periodUs = 1000000UL / SAMPLE_RATE;
  uint32_t nextTickUs = micros();

  while (true) {

    // Volatile 32-bit reads are atomic on the ESP32. They are intentionally
    // not wrapped in settingsMux at 20 kHz to keep this loop lock-free;
    // a setting change can take effect one tick (50 us) later.
    int bpm = heartRate;
    float amplitude = amplitudeMv;
    bool enabled = outputEnabled;
    RhythmType rhythm = selectedRhythm;

    float waveMin =
      (rhythm == RHYTHM_VT) ? VT_WAVE_MIN : NSR_WAVE_MIN;

    float waveMax =
      (rhythm == RHYTHM_VT) ? VT_WAVE_MAX : NSR_WAVE_MAX;

    uint16_t dacCode = 0;

    if (enabled) {

      float waveform = generateECG(phase, rhythm);

      // Map the full waveform (including negative deflections) onto 0..1.
      float normalized =
        (waveform - waveMin) / (waveMax - waveMin);

      normalized = constrain(normalized, 0.0f, 1.0f);

      // Requested voltage at ECG_OUT (0..3 mV), then scale up by the
      // inverted attenuator to get the required VOUTA voltage (0..2.003 V).
      float outputMv = normalized * amplitude;
      float dacMv = outputMv / OUTPUT_ATTENUATION;

      // Quantize VOUTA to the MCP4822's 0.5 mV steps (codes 0..4006 at 3 mV).
      dacCode = (uint16_t)constrain(
        (int)lroundf(dacMv / MCP4822_LSB_MV),
        0,
        4095
      );

      // Advance phase according to heart rate.
      phase += (float)bpm / (60.0f * SAMPLE_RATE);

      if (phase >= 1.0f) {
        phase -= 1.0f;
      }
    }

    mcp4822Write(dacCode);

    // Pace at a fixed 50 us period (20 kHz). Busy-wait because the FreeRTOS
    // tick is only 1 ms; this task owns core 0, Wi-Fi preempts it as needed.
    nextTickUs += periodUs;

    if ((int32_t)(micros() - nextTickUs) > 1000) {
      // Resynchronise after a long stall (for example heavy Wi-Fi work).
      nextTickUs = micros();
    } else {
      while ((int32_t)(micros() - nextTickUs) < 0) {
      }
    }
  }
}

// --------------------------------------------------
// MCP4822 initialization
// --------------------------------------------------

void initializeDAC() {

  pinMode(MCP4822_CS_PIN, OUTPUT);
  digitalWrite(MCP4822_CS_PIN, HIGH);

  // SCK = 18, MISO unused, MOSI = 23, SS unused.
  SPI.begin(
    MCP4822_SCK_PIN,
    -1,
    MCP4822_MOSI_PIN,
    -1
  );

  SPI.setFrequency(MCP4822_SPI_HZ);

  // Start at 0 V.
  mcp4822Write(0);

  Serial.println("MCP4822 DAC initialized");
  Serial.printf("Pins: CS=%d SCK=%d MOSI=%d\n",
                MCP4822_CS_PIN,
                MCP4822_SCK_PIN,
                MCP4822_MOSI_PIN);
  Serial.printf("Update rate: %d Hz, ECG_OUT range: 0-%.1f mV\n",
                SAMPLE_RATE,
                MAX_AMPLITUDE_MV);
  Serial.printf("Attenuator: 1 MOhm / 1.5 kOhm (1 : %.1f), no capacitor\n",
                1.0f / OUTPUT_ATTENUATION);
  Serial.printf("Resolution: %.3f uV per DAC code at ECG_OUT\n",
                OUTPUT_LSB_UV);
  Serial.printf("Peak DAC code: %d (VOUTA %.3f V)\n",
                MAX_OUTPUT_DAC_CODE,
                (float)MAX_OUTPUT_DAC_CODE * MCP4822_LSB_MV / 1000.0f);
}

// --------------------------------------------------
// Dashboard HTML
// --------------------------------------------------

const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width, initial-scale=1">

<title>ESP32 ECG Simulator</title>

<style>
body {
  font-family: Arial, sans-serif;
  background: #101820;
  color: #eeeeee;
  margin: 0;
  padding: 18px;
}

.container {
  max-width: 850px;
  margin: auto;
}

h2 {
  color: #ffffff;
}

.panel {
  background: #1c2935;
  padding: 16px;
  border-radius: 10px;
  margin-bottom: 15px;
}

canvas {
  width: 100%;
  height: 260px;
  background: #101820;
  border: 1px solid #52606d;
  border-radius: 5px;
}

label {
  display: block;
  margin-top: 14px;
  margin-bottom: 6px;
}

input, select, button {
  padding: 10px;
  font-size: 16px;
  border-radius: 5px;
  border: none;
}

input, select {
  width: 100%;
  box-sizing: border-box;
}

button {
  margin-top: 15px;
  margin-right: 8px;
  cursor: pointer;
  background: #1677c8;
  color: white;
}

.stop {
  background: #c0392b;
}

.status {
  margin-top: 12px;
  color: #8ee7a1;
}

.value {
  color: #55d6be;
  font-weight: bold;
}
</style>
</head>

<body>
<div class="container">

<h2>ESP32 Synthetic ECG Simulator</h2>

<div class="panel">
  <h3>ECG waveform</h3>
  <canvas id="ecgCanvas"></canvas>
  <div class="status" id="status">Connecting...</div>
</div>

<div class="panel">

  <label>Rhythm</label>
  <select id="rhythm">
    <option value="nsr">Normal Sinus Rhythm</option>
    <option value="vt">Monomorphic VT (synthetic)</option>
  </select>

  <label>
    Heart rate:
    <span class="value" id="bpmValue">75</span> BPM
  </label>

  <input
    type="range"
    id="bpm"
    min="40"
    max="250"
    value="75"
    oninput="document.getElementById('bpmValue').innerText=this.value"
  >

  <label>
    Output span (peak-to-peak):
    <span class="value" id="ampValue">3.0</span> mV
  </label>

  <input
    type="range"
    id="amplitude"
    min="0"
    max="3"
    step="0.1"
    value="3"
    oninput="document.getElementById('ampValue').innerText=Number(this.value).toFixed(1)"
  >

  <button onclick="applySettings()">Apply settings</button>
  <button onclick="startOutput()">Start output</button>
  <button class="stop" onclick="stopOutput()">Stop output</button>

</div>

<div class="panel">
  <h3>Output configuration</h3>
  <p>DAC: MCP4822 (12-bit SPI), DAC A, gain 1x, internal 2.048 V reference, VDD 3.3 V</p>
  <p>Pins: CS GPIO5, SCK GPIO18, MOSI GPIO23, LDAC to GND</p>
  <p>Attenuator: 1 MΩ VOUTA → ECG_OUT, 1.5 kΩ ECG_OUT → GND (no capacitor)</p>
  <p>Update rate: 20000 samples/second</p>
  <p>Output: 0–3 mV at ECG_OUT, ~0.75 µV per code (codes 0–4006, VOUTA 0–2.003 V)</p>
  <p>Span: 0–3 mV peak-to-peak</p>
  <p>Amplitude is a nominal setting, not a calibrated measurement.</p>
</div>

</div>

<script>

const canvas = document.getElementById("ecgCanvas");
const ctx = canvas.getContext("2d");

let bpm = 75;
let amplitude = 3;
let rhythm = "nsr";
let running = true;
const MAX_AMPLITUDE_MV = 3;

function gaussian(x, center, sigma) {
  let d = (x - center) / sigma;
  return Math.exp(-0.5 * d * d);
}

function waveform(x) {

  if (rhythm === "vt") {
    return (
      0.95 * gaussian(x, 0.400, 0.105) -
      0.55 * gaussian(x, 0.610, 0.085) +
      0.12 * gaussian(x, 0.820, 0.060)
    );
  }

  return (
    0.12 * gaussian(x, 0.160, 0.030) -
    0.15 * gaussian(x, 0.355, 0.010) +
    1.00 * gaussian(x, 0.390, 0.012) -
    0.25 * gaussian(x, 0.425, 0.014) +
    0.30 * gaussian(x, 0.680, 0.055)
  );
}

function drawECG() {

  const w = canvas.width = canvas.clientWidth * devicePixelRatio;
  const h = canvas.height = canvas.clientHeight * devicePixelRatio;

  ctx.clearRect(0, 0, w, h);

  // ECG grid
  ctx.strokeStyle = "#29404b";
  ctx.lineWidth = 1;

  for (let x = 0; x < w; x += w / 40) {
    ctx.beginPath();
    ctx.moveTo(x, 0);
    ctx.lineTo(x, h);
    ctx.stroke();
  }

  for (let y = 0; y < h; y += h / 20) {
    ctx.beginPath();
    ctx.moveTo(0, y);
    ctx.lineTo(w, y);
    ctx.stroke();
  }

  // Illustrative scrolling waveform.
  const seconds = 4;
  const totalSamples = 1000;
  const phaseOffset = (Date.now() / 1000) * bpm / 60;

  ctx.beginPath();
  ctx.strokeStyle = "#55e68a";
  ctx.lineWidth = 2 * devicePixelRatio;

  for (let i = 0; i < totalSamples; i++) {

    let x = i / (totalSamples - 1);
    let phase = (x * seconds * bpm / 60 + phaseOffset) % 1;

    // Match the device mapping: normalize the full waveform (including
    // negative deflections) onto 0..1, then scale to the output span.
    let wMin = rhythm === "vt" ? -0.44831 : -0.23886;
    let wMax = rhythm === "vt" ? 0.92676 : 0.98892;

    let normalized = (waveform(phase) - wMin) / (wMax - wMin);

    let level = running
      ? normalized * (amplitude / MAX_AMPLITUDE_MV)
      : 0;

    let y = h - (h * 0.1 + level * h * 0.8);

    if (i === 0) {
      ctx.moveTo(x * w, y);
    } else {
      ctx.lineTo(x * w, y);
    }
  }

  ctx.stroke();

  requestAnimationFrame(drawECG);
}

async function applySettings() {

  bpm = Number(document.getElementById("bpm").value);
  amplitude = Number(document.getElementById("amplitude").value);
  rhythm = document.getElementById("rhythm").value;

  await fetch("/api/hr?bpm=" + bpm);
  await fetch("/api/amplitude?mv=" + amplitude);
  await fetch("/api/rhythm?type=" + rhythm);

  document.getElementById("status").innerText =
    "Settings applied";
}

async function startOutput() {
  await fetch("/api/start");
  running = true;
  document.getElementById("status").innerText =
    "ECG output running";
}

async function stopOutput() {
  await fetch("/api/stop");
  running = false;
  document.getElementById("status").innerText =
    "ECG output stopped";
}

async function updateStatus() {

  try {

    const response = await fetch("/api/status");
    const data = await response.json();

    bpm = data.bpm;
    amplitude = data.amplitude;
    rhythm = data.rhythm;
    running = data.running;

    document.getElementById("status").innerText =
      "Output: " + (running ? "RUNNING" : "STOPPED") +
      " | " + bpm + " BPM" +
      " | RR " + Math.round(60000 / bpm) + " ms" +
      " | Span " + amplitude.toFixed(1) + " mV";

  } catch(e) {
    document.getElementById("status").innerText =
      "Dashboard connection error";
  }
}

drawECG();
setInterval(updateStatus, 1000);

</script>
</body>
</html>
)rawliteral";

// --------------------------------------------------
// API: status
// --------------------------------------------------

void handleStatus() {

  int bpm;
  float amplitude;
  bool enabled;
  RhythmType rhythm;

  portENTER_CRITICAL(&settingsMux);

  bpm = heartRate;
  amplitude = amplitudeMv;
  enabled = outputEnabled;
  rhythm = selectedRhythm;

  portEXIT_CRITICAL(&settingsMux);

  char json[180];

  snprintf(
    json,
    sizeof(json),
    "{\"bpm\":%d,\"amplitude\":%.2f,\"running\":%s,\"rhythm\":\"%s\"}",
    bpm,
    amplitude,
    enabled ? "true" : "false",
    rhythm == RHYTHM_NSR ? "nsr" : "vt"
  );

  server.send(200, "application/json", json);
}

// --------------------------------------------------
// API: heart rate
// --------------------------------------------------

void handleHeartRate() {

  if (!server.hasArg("bpm")) {
    server.send(400, "text/plain", "Missing bpm parameter");
    return;
  }

  int bpm = server.arg("bpm").toInt();

  bpm = constrain(bpm, 40, 250);

  portENTER_CRITICAL(&settingsMux);
  heartRate = bpm;
  portEXIT_CRITICAL(&settingsMux);

  Serial.printf("Heart rate: %d BPM (RR = %.1f ms)\n",
                bpm, 60000.0f / (float)bpm);

  server.send(200, "text/plain", "Heart rate updated");
}

// --------------------------------------------------
// API: amplitude
// --------------------------------------------------

void handleAmplitude() {

  if (!server.hasArg("mv")) {
    server.send(400, "text/plain", "Missing mv parameter");
    return;
  }

  float mv = server.arg("mv").toFloat();

  mv = constrain(
    mv,
    MIN_AMPLITUDE_MV,
    MAX_AMPLITUDE_MV
  );

  portENTER_CRITICAL(&settingsMux);
  amplitudeMv = mv;
  portEXIT_CRITICAL(&settingsMux);

  server.send(200, "text/plain", "Amplitude updated");
}

// --------------------------------------------------
// API: rhythm selection
// --------------------------------------------------

void handleRhythm() {

  if (!server.hasArg("type")) {
    server.send(400, "text/plain", "Missing type parameter");
    return;
  }

  String type = server.arg("type");

  portENTER_CRITICAL(&settingsMux);

  if (type == "vt") {
    selectedRhythm = RHYTHM_VT;
  } else {
    selectedRhythm = RHYTHM_NSR;
  }

  portEXIT_CRITICAL(&settingsMux);

  server.send(200, "text/plain", "Rhythm updated");
}

// --------------------------------------------------
// API: start
// --------------------------------------------------

void handleStart() {

  portENTER_CRITICAL(&settingsMux);
  outputEnabled = true;
  portEXIT_CRITICAL(&settingsMux);

  server.send(200, "text/plain", "ECG output started");
}

// --------------------------------------------------
// API: stop
// --------------------------------------------------

void handleStop() {

  portENTER_CRITICAL(&settingsMux);
  outputEnabled = false;
  portEXIT_CRITICAL(&settingsMux);

  server.send(200, "text/plain", "ECG output stopped");
}

// --------------------------------------------------
// Wi-Fi setup
// --------------------------------------------------

void initializeWiFi() {

  WiFi.mode(WIFI_STA);
  WiFi.begin(WIFI_SSID, WIFI_PASSWORD);

  Serial.print("Connecting to Wi-Fi");

  unsigned long startTime = millis();

  while (
    WiFi.status() != WL_CONNECTED &&
    millis() - startTime < 15000
  ) {
    delay(500);
    Serial.print(".");
  }

  if (WiFi.status() == WL_CONNECTED) {

    Serial.println();
    Serial.println("Wi-Fi connected");

    Serial.print("Dashboard address: http://");
    Serial.println(WiFi.localIP());

  } else {

    Serial.println();
    Serial.println("Wi-Fi connection failed");
    Serial.println("Starting ESP32 access point");

    WiFi.mode(WIFI_AP);
    WiFi.softAP(AP_SSID, AP_PASSWORD);

    Serial.print("Connect to Wi-Fi: ");
    Serial.println(AP_SSID);

    Serial.print("Dashboard address: http://");
    Serial.println(WiFi.softAPIP());
  }
}

// --------------------------------------------------
// Web server setup
// --------------------------------------------------

void initializeWebServer() {

  server.on("/", HTTP_GET, []() {
    server.send_P(200, "text/html", INDEX_HTML);
  });

  server.on("/api/status", HTTP_GET, handleStatus);
  server.on("/api/hr", HTTP_GET, handleHeartRate);
  server.on("/api/amplitude", HTTP_GET, handleAmplitude);
  server.on("/api/rhythm", HTTP_GET, handleRhythm);
  server.on("/api/start", HTTP_GET, handleStart);
  server.on("/api/stop", HTTP_GET, handleStop);

  server.begin();

  Serial.println("HTTP server started");
}

// --------------------------------------------------
// Arduino setup
// --------------------------------------------------

void setup() {

  Serial.begin(115200);
  delay(1000);

  Serial.println();
  Serial.println("ESP32 ECG Simulator");
  Serial.println("-------------------");

  initializeDAC();

  // The 20 kHz DAC task busy-waits on core 0 so the idle task there never
  // runs; disable the core 0 task watchdog for this bench simulator.
  disableCore0WDT();

  // Start continuous DAC generation on core 0 so the web server (loopTask
  // on core 1) keeps running.
  xTaskCreatePinnedToCore(
    dacOutputTask,
    "ECG_DAC_Task",
    4096,
    NULL,
    3,
    NULL,
    0
  );

  initializeWiFi();

  initializeWebServer();

  Serial.println("System ready");
}

// --------------------------------------------------
// Arduino main loop
// --------------------------------------------------

void loop() {

  server.handleClient();

  delay(1);
}
