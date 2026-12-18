
/*
  ESP32 Synthetic ECG Simulator
  Board: ESP32-WROOM-32 DevKit V1
  DAC: Internal 8-bit DAC2 / GPIO26 (I2S built-in DAC, I2S left channel)
  Output: GPIO26 -> 220k -> ECG_OUT (divider midpoint) -> 270R -> GND
  Sample rate: 20000 samples/second

  ECG_OUT is measured between the 220k / 270R junction and GND.
  The 220k and 270R form an approximately 816:1 divider:
    V(ECG_OUT) = V(GPIO26) * 270 / (220000 + 270)

  Arduino-ESP32 core: 2.0.17
  Libraries:
    - WiFi (built-in)
    - WebServer (built-in)
    - driver/i2s.h (built-in)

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
#include "driver/i2s.h"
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

#define DAC_GPIO          26
// 20000 Hz instead of a low rate like 4000 Hz: the ESP32 I2S clock divider
// (clkm_div_num) is only 8 bits wide. With the 160 MHz PLL_D2 clock and
// 16-bit stereo slots, any rate below ~19.6 kHz overflows the divider.
// 4000 Hz needs 1250, which truncates to 226 and runs at ~22.1 kHz instead,
// making the R-R interval about 5.5x too short. 20000 Hz uses divider 250.
#define SAMPLE_RATE       20000
#define BLOCK_SIZE        128
#define I2S_PORT          I2S_NUM_0

static_assert(SAMPLE_RATE >= 20000,
              "SAMPLE_RATE must be >= 20000 Hz for the ESP32 I2S clock divider");

// Divider: 220k top / 270 ohm bottom, output taken at the midpoint.
const float DAC_VREF_V = 3.3f;
const float DIVIDER_TOP_OHM = 220000.0f;
const float DIVIDER_BOTTOM_OHM = 270.0f;

// Output voltage step per DAC code:
//   (3.3V / 255) * (270 / (220000 + 270)) * 1000 = ~0.015863 mV
const float DAC_STEP_MV =
  (DAC_VREF_V / 255.0f) *
  (DIVIDER_BOTTOM_OHM / (DIVIDER_TOP_OHM + DIVIDER_BOTTOM_OHM)) *
  1000.0f;

// DAC code used for waveform zero. The R wave is +1.0 and the deepest
// negative deflection (VT S wave) is about -0.448. At 2.8 mV the peak needs
// ~175 codes and the VT trough needs ~79 codes, so a baseline of 80 keeps the
// whole waveform inside the 0..255 DAC range without clipping.
const int DAC_BASELINE = 80;

// R-wave amplitude at the divider midpoint, in millivolts.
const float MIN_AMPLITUDE_MV = 1.36f;
const float MAX_AMPLITUDE_MV = 2.8f;

// --------------------------------------------------
// Runtime settings
// --------------------------------------------------

enum RhythmType {
  RHYTHM_NSR,
  RHYTHM_VT
};

volatile int heartRate = 75;
volatile float amplitudeMv = 1.36f;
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
// DAC output task
// --------------------------------------------------

void dacOutputTask(void* parameter) {

  uint16_t samples[BLOCK_SIZE];

  float phase = 0.0f;

  while (true) {

    int bpm;
    float amplitude;
    bool enabled;
    RhythmType rhythm;

    // Read settings safely
    portENTER_CRITICAL(&settingsMux);

    bpm = heartRate;
    amplitude = amplitudeMv;
    enabled = outputEnabled;
    rhythm = selectedRhythm;

    portEXIT_CRITICAL(&settingsMux);

    for (int i = 0; i < BLOCK_SIZE; i++) {

      int dacValue = DAC_BASELINE;

      if (enabled) {

        float waveform = generateECG(phase, rhythm);

        // Convert requested R-wave amplitude in mV (measured at the
        // divider midpoint) into DAC code changes.
        float voltageChangeCodes =
          waveform * amplitude / DAC_STEP_MV;

        dacValue =
          DAC_BASELINE + (int)roundf(voltageChangeCodes);

        // Keep the DAC within its valid range.
        dacValue = constrain(dacValue, 0, 255);

        // Advance phase according to heart rate.
        phase += (float)bpm / (60.0f * SAMPLE_RATE);

        if (phase >= 1.0f) {
          phase -= 1.0f;
        }
      }

      // Built-in I2S DAC uses the upper 8 bits.
      samples[i] = ((uint16_t)dacValue) << 8;
    }

    size_t bytesWritten = 0;

    i2s_write(
      I2S_PORT,
      samples,
      sizeof(samples),
      &bytesWritten,
      portMAX_DELAY
    );
  }
}

// --------------------------------------------------
// I2S DAC initialization
// --------------------------------------------------

void initializeDAC() {

  i2s_config_t i2sConfig = {};

  i2sConfig.mode =
    (i2s_mode_t)(I2S_MODE_MASTER |
                 I2S_MODE_TX |
                 I2S_MODE_DAC_BUILT_IN);

  i2sConfig.sample_rate = SAMPLE_RATE;
  i2sConfig.bits_per_sample = I2S_BITS_PER_SAMPLE_16BIT;

  i2sConfig.channel_format =
    I2S_CHANNEL_FMT_ONLY_LEFT;

  i2sConfig.communication_format =
    I2S_COMM_FORMAT_STAND_MSB;

  i2sConfig.intr_alloc_flags = 0;
  i2sConfig.dma_buf_count = 8;
  i2sConfig.dma_buf_len = BLOCK_SIZE;
  i2sConfig.use_apll = false;
  i2sConfig.tx_desc_auto_clear = true;
  i2sConfig.fixed_mclk = 0;

  esp_err_t result = i2s_driver_install(
    I2S_PORT,
    &i2sConfig,
    0,
    NULL
  );

  if (result != ESP_OK) {
    Serial.printf("I2S driver install failed: %d\n", result);
    while (true) delay(1000);
  }

  // In ESP-IDF's built-in DAC mapping, the I2S "left" channel is DAC2 on
  // GPIO26 (I2S_DAC_CHANNEL_RIGHT_EN would select DAC1 on GPIO25).
  result = i2s_set_dac_mode(I2S_DAC_CHANNEL_LEFT_EN);

  if (result != ESP_OK) {
    Serial.printf("DAC initialization failed: %d\n", result);
    while (true) delay(1000);
  }

  i2s_zero_dma_buffer(I2S_PORT);

  Serial.println("Internal DAC2 initialized on GPIO26");
  Serial.printf("Sample rate: %d Hz, DAC step: %.5f mV/code\n",
                SAMPLE_RATE, DAC_STEP_MV);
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
    ECG R-wave amplitude:
    <span class="value" id="ampValue">1.36</span> mV
  </label>

  <input
    type="range"
    id="amplitude"
    min="1.36"
    max="2.8"
    step="0.01"
    value="1.36"
    oninput="document.getElementById('ampValue').innerText=this.value"
  >

  <button onclick="applySettings()">Apply settings</button>
  <button onclick="startOutput()">Start output</button>
  <button class="stop" onclick="stopOutput()">Stop output</button>

</div>

<div class="panel">
  <h3>Output configuration</h3>
  <p>DAC: GPIO26 (DAC2, I2S left channel)</p>
  <p>Sample rate: 20000 samples/second</p>
  <p>Divider: 220 kΩ / 270 Ω</p>
  <p>Output: 220 kΩ / 270 Ω junction (across 270 Ω) relative to GND</p>
  <p>R-wave amplitude: 1.36–2.8 mV at the divider midpoint</p>
  <p>Amplitude is a nominal setting, not a calibrated measurement.</p>
</div>

</div>

<script>

const canvas = document.getElementById("ecgCanvas");
const ctx = canvas.getContext("2d");

let bpm = 75;
let amplitude = 1.36;
let rhythm = "nsr";
let running = true;
const MAX_AMPLITUDE_MV = 2.8;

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

    // Scale the canvas to the 2.8 mV full-scale range so the larger
    // R-wave amplitudes stay inside the plot.
    let yValue = running
      ? waveform(phase) * (amplitude / MAX_AMPLITUDE_MV)
      : 0;

    let y = h / 2 - yValue * h / 3;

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
      " | R-wave " + amplitude.toFixed(2) + " mV";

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

  // Start continuous DAC generation.
  xTaskCreatePinnedToCore(
    dacOutputTask,
    "ECG_DAC_Task",
    4096,
    NULL,
    3,
    NULL,
    1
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
