/*
  ESP32 TCS3200 — Reliable Color Reader (interrupt counting + averaging + calibration)
  - Counts pulses on OUT pin with interrupt for stable frequency (Hz).
  - Averages several short windows to reduce noise.
  - Normalizes to 0-255 RGB using a saved white reference (press 'c' to calibrate).
  - Saves white calibration in Preferences (persistent).
  - Serial Monitor: 115200 baud.
*/

#include <Preferences.h>

/////////////////////
// --- PINOUT ---- //
/////////////////////
const int S0 = 19;     // frequency scaling
const int S1 = 18;
const int S2 = 2;      // filter select
const int S3 = 4;
const int OUT_PIN = 15; // sensor OUT -> interrupt pin

/////////////////////
// --- SETTINGS --- //
/////////////////////
const unsigned long measureWindowMs = 120UL; // ms per sub-measure (120ms is a good starting point)
const uint8_t windowsToAverage = 4;          // number of windows to average for each color
const uint8_t whiteSimilarPct = 18;          // percent tolerance to consider color 'white'

// Frequency scaling chosen: 20% (S0 HIGH, S1 LOW) to avoid saturation in bright lighting
const bool scalingS0 = true;
const bool scalingS1 = false;

/////////////////////
// --- STATE ----- //
/////////////////////
volatile unsigned long pulseCount = 0; // incremented in ISR

Preferences prefs;

unsigned long freqR = 0, freqG = 0, freqB = 0, freqC = 0; // last measured averaged frequencies (Hz)

// White calibration reference (per-channel frequency at white)
float calibWhiteR = 1.0;
float calibWhiteG = 1.0;
float calibWhiteB = 1.0;

/////////////////////
// --- ISR ------- //
/////////////////////
void IRAM_ATTR onPulse() {
  pulseCount++;
}

/////////////////////
// --- HELPERS --- //
/////////////////////

// count pulses for window ms and return hz
float measureOneWindowHz(unsigned long windowMs) {
  // clear counter
  noInterrupts();
  pulseCount = 0;
  interrupts();

  unsigned long start = millis();
  while (millis() - start < windowMs) {
    // waiting; ISR increments pulseCount
  }

  noInterrupts();
  unsigned long count = pulseCount;
  interrupts();

  // Hz = counts / (windowMs / 1000)
  float hz = (float)count * (1000.0f / (float)windowMs);
  return hz;
}

// measure frequency for a given S2,S3 filter setting, averaged across windowsToAverage windows
float measureFilterAvg(uint8_t s2state, uint8_t s3state) {
  digitalWrite(S2, s2state);
  digitalWrite(S3, s3state);
  delay(10); // let filter lines settle

  float sum = 0.0f;
  for (uint8_t i = 0; i < windowsToAverage; ++i) {
    float h = measureOneWindowHz(measureWindowMs);
    sum += h;
    // tiny pause to let sensor breathe
    delay(5);
  }
  return sum / (float)windowsToAverage;
}

// clamp helper
uint8_t clamp8(int v) {
  if (v < 0) return 0;
  if (v > 255) return 255;
  return (uint8_t)v;
}

// check near-equality (percent)
bool nearPercent(float a, float b, uint8_t pct) {
  if (a <= 0 || b <= 0) return false;
  float diff = fabsf(a - b);
  float minab = fminf(a, b);
  return (diff * 100.0f) <= (pct * minab);
}

// save calibration to Preferences
void saveCalibration() {
  prefs.putFloat("wR", calibWhiteR);
  prefs.putFloat("wG", calibWhiteG);
  prefs.putFloat("wB", calibWhiteB);
}

// load calibration from Preferences; returns true if something present
bool loadCalibration() {
  if (!prefs.isKey("wR")) return false;
  calibWhiteR = prefs.getFloat("wR", 1.0f);
  calibWhiteG = prefs.getFloat("wG", 1.0f);
  calibWhiteB = prefs.getFloat("wB", 1.0f);
  // defensively avoid zeros
  if (calibWhiteR <= 0.0f) calibWhiteR = 1.0f;
  if (calibWhiteG <= 0.0f) calibWhiteG = 1.0f;
  if (calibWhiteB <= 0.0f) calibWhiteB = 1.0f;
  return true;
}

/////////////////////
// --- SETUP ----- //
/////////////////////
void setup() {
  Serial.begin(115200);
  delay(200);
  Serial.println();
  Serial.println("TCS3200 — ESP32 stable color reader");
  Serial.println("Serial: 115200  —  send 'c' to calibrate white reference");
  Serial.println();

  pinMode(S0, OUTPUT);
  pinMode(S1, OUTPUT);
  pinMode(S2, OUTPUT);
  pinMode(S3, OUTPUT);
  pinMode(OUT_PIN, INPUT_PULLUP); // try internal pullup to stabilize OUT line

  // set frequency scaling (20% recommended; adjust if needed)
  digitalWrite(S0, scalingS0 ? HIGH : LOW);
  digitalWrite(S1, scalingS1 ? HIGH : LOW);

  // attach interrupt on rising edges
  attachInterrupt(digitalPinToInterrupt(OUT_PIN), onPulse, RISING);

  // load calibration
  prefs.begin("tcs3200", false);
  if (loadCalibration()) {
    Serial.println("Loaded saved white calibration.");
  } else {
    Serial.println("No saved calibration found — use 'c' to calibrate white.");
  }

  Serial.println();
}

/////////////////////
// --- LOOP ------ //
/////////////////////
void loop() {
  // Read Serial commands (non-blocking)
  if (Serial.available()) {
    char cmd = Serial.read();
    if (cmd == 'c' || cmd == 'C') {
      // Calibrate white: measure current readings and save them as white reference
      Serial.println();
      Serial.println("Calibrating WHITE reference: place a white card under sensor and keep still...");
      delay(600);
      // measure raw frequencies
      float r = measureFilterAvg(LOW, LOW);   // RED
      float b = measureFilterAvg(LOW, HIGH);  // BLUE
      float c = measureFilterAvg(HIGH, LOW);  // CLEAR (not used for normalization here)
      float g = measureFilterAvg(HIGH, HIGH); // GREEN

      // store per-channel as "white maxima"
      calibWhiteR = (r > 1.0f) ? r : 1.0f;
      calibWhiteG = (g > 1.0f) ? g : 1.0f;
      calibWhiteB = (b > 1.0f) ? b : 1.0f;

      saveCalibration();

      Serial.println("White calibration saved:");
      Serial.print("  wR = "); Serial.println(calibWhiteR);
      Serial.print("  wG = "); Serial.println(calibWhiteG);
      Serial.print("  wB = "); Serial.println(calibWhiteB);
      Serial.println();
      delay(300);
    }
  }

  // Regular measurement cycle
  freqR = (unsigned long)measureFilterAvg(LOW, LOW);   // RED
  freqB = (unsigned long)measureFilterAvg(LOW, HIGH);  // BLUE
  freqC = (unsigned long)measureFilterAvg(HIGH, LOW);  // CLEAR
  freqG = (unsigned long)measureFilterAvg(HIGH, HIGH); // GREEN

  // Print raw frequencies for debugging
  Serial.print("RAW Hz -> R: "); Serial.print(freqR);
  Serial.print("  G: "); Serial.print(freqG);
  Serial.print("  B: "); Serial.print(freqB);
  Serial.print("  C: "); Serial.print(freqC);
  Serial.println(" (Hz)");

  // Normalize to 0-255 using calibrated white reference (per-channel)
  // If no calibration present, we'll normalize relative to the maximum channel
  float rNormF, gNormF, bNormF;
  if (prefs.isKey("wR")) {
    rNormF = (calibWhiteR > 0.0f) ? (freqR / calibWhiteR) * 255.0f : 0.0f;
    gNormF = (calibWhiteG > 0.0f) ? (freqG / calibWhiteG) * 255.0f : 0.0f;
    bNormF = (calibWhiteB > 0.0f) ? (freqB / calibWhiteB) * 255.0f : 0.0f;
  } else {
    // fallback: scale by the maximum of the three channels measured (avoid division by zero)
    float mx = fmaxf(freqR, fmaxf(freqG, freqB));
    if (mx <= 0.0f) mx = 1.0f;
    rNormF = (freqR / mx) * 255.0f;
    gNormF = (freqG / mx) * 255.0f;
    bNormF = (freqB / mx) * 255.0f;
  }

  // clamp to [0..255]
  uint8_t r8 = clamp8((int)roundf(rNormF));
  uint8_t g8 = clamp8((int)roundf(gNormF));
  uint8_t b8 = clamp8((int)roundf(bNormF));

  Serial.print("Normalized RGB -> R: "); Serial.print(r8);
  Serial.print("  G: "); Serial.print(g8);
  Serial.print("  B: "); Serial.print(b8);
  Serial.println();

  // Simple color decision
  String detected = "Undefined";

  // Check for white/clear: all channels similar
  if ( nearPercent((float)freqR, (float)freqG, whiteSimilarPct) &&
       nearPercent((float)freqR, (float)freqB, whiteSimilarPct) ) {
    detected = "White/Clear";
  } else {
    // choose the highest raw frequency channel as the color (strongest reflection -> higher Hz)
    if (freqR >= freqG && freqR >= freqB) detected = "Red";
    else if (freqG >= freqR && freqG >= freqB) detected = "Green";
    else if (freqB >= freqR && freqB >= freqG) detected = "Blue";
  }

  Serial.print("Detected color: ");
  Serial.println(detected);
  Serial.println("---------------------------------------");

  delay(300); // main loop pause; tune to taste
}
