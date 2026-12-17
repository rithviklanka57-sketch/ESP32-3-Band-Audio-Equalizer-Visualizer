#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SH110X.h>
#include "BluetoothA2DPSink.h"
#include "driver/dac_continuous.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/stream_buffer.h"
#include <math.h>

#define SCREEN_WIDTH 128
#define SCREEN_HEIGHT 64
#define OLED_RESET -1

Adafruit_SH1106G display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
BluetoothA2DPSink a2dp_sink;
bool oledOk = false;

// ---- Potentiometer pins (must be ADC1 pins: ADC2 doesn't work with Bluetooth) ----
const int POT_BASS   = 34;
const int POT_MID    = 35;
const int POT_TREBLE = 32;

// ---- Volume steps: knob fully left = -VOL_MAX (mute), fully right = +VOL_MAX (0 dB, full volume) ----
const int VOL_MAX = 9;

// ---- Band gains: linear values used by the audio callback (written by loop()) ----
volatile float gainBass   = 1.0f;
volatile float gainMid    = 1.0f;
volatile float gainTreble = 1.0f;
const float    gainMaster = 1.0f;

// ---- Volume steps shown on the display ----
volatile int volBass   = VOL_MAX;
volatile int volMid    = VOL_MAX;
volatile int volTreble = VOL_MAX;

// ---- Band split points ----
const float SAMPLE_RATE   = 44100.0f;
const float BASS_CUTOFF   = 250.0f;
const float TREBLE_CUTOFF = 4000.0f;

// ---- Filter state (only used inside the audio callback) ----
float aBass, aTreb;
float lpB1 = 0, lpB2 = 0, lpT = 0;

// ---- DAC output ----
const int DAC_CHUNK = 512;
StreamBufferHandle_t dacStream;
dac_continuous_handle_t dacHandle;

// ---- Display level measurement (shared between audio callback and loop) ----
const char* LABELS[3] = { "BASS", "MID", "TREB" };
const float DB_FLOOR = -60.0f;                      // level shown as 0%
const float DB_CEIL  = -12.0f;                      // level shown as 100%
const float DISPLAY_OFFSET_DB[3] = { 0.0f, 3.0f, 10.0f };  // display only: treble/mid carry less energy

portMUX_TYPE mux = portMUX_INITIALIZER_UNLOCKED;
double sumSq[3] = { 0, 0, 0 };
uint32_t sampleCount = 0;
float level[3] = { 0, 0, 0 };

// Volume step (-9..+9) -> linear gain. -9 = silence (-infinity dB), +9 = 1.0 (0 dB).
// A cubic curve gives an audio-style taper: fine control near the top, long fade to silence at the bottom.
float volToGain(int v) {
  if (v <= -VOL_MAX) return 0.0f;
  float x = (v + VOL_MAX) / (2.0f * VOL_MAX);   // 0..1
  return x * x * x;
}

// Called by the Bluetooth stack with raw 16-bit stereo audio from the phone
void read_data_stream(const uint8_t *data, uint32_t length) {
  const int16_t *s = (const int16_t *)data;
  uint32_t frames = length / 4;  // 2 channels x 2 bytes

  const float gB = gainBass, gM = gainMid, gT = gainTreble, gAll = gainMaster;

  double acc[3] = { 0, 0, 0 };

  static uint8_t out[256];
  uint32_t i = 0;
  while (i < frames) {
    uint32_t n = frames - i;
    if (n > 256) n = 256;

    for (uint32_t k = 0; k < n; k++) {
      float x = (s[2 * (i + k)] + s[2 * (i + k) + 1]) / 65536.0f;  // mono, -1..1

      lpB1 += aBass * (x - lpB1);
      lpB2 += aBass * (lpB1 - lpB2);
      lpT  += aTreb * (x - lpT);

      float bass   = lpB2 * gB;
      float mid    = (lpT - lpB2) * gM;
      float treble = (x - lpT) * gT;

      acc[0] += bass * bass;      // for the OLED bars (after your volumes)
      acc[1] += mid * mid;
      acc[2] += treble * treble;

      float y = (bass + mid + treble) * gAll;

      int o = 128 + (int)(y * 127.0f);   // centered at 128 (about 1.65 V)
      if (o < 0) o = 0;
      if (o > 255) o = 255;
      out[k] = (uint8_t)o;
    }

    if (xStreamBufferSpacesAvailable(dacStream) >= n) {
      xStreamBufferSend(dacStream, out, n, 0);
    }
    i += n;
  }

  portENTER_CRITICAL(&mux);
  for (int b = 0; b < 3; b++) sumSq[b] += acc[b];
  sampleCount += frames;
  portEXIT_CRITICAL(&mux);
}

// Feeds the DAC from the queue; the DAC driver paces this at 44.1 kHz
void dacTask(void *arg) {
  static uint8_t buf[DAC_CHUNK];
  for (;;) {
    size_t got = xStreamBufferReceive(dacStream, buf, DAC_CHUNK, pdMS_TO_TICKS(20));
    if (got == 0) {  // nothing playing: output silence (mid-level)
      memset(buf, 128, DAC_CHUNK);
      got = DAC_CHUNK;
    }
    size_t written = 0;
    dac_continuous_write(dacHandle, buf, got, &written, -1);
  }
}

// Read one pot and return a whole-number volume step (-VOL_MAX .. +VOL_MAX).
// 'smooth' removes jitter; 'step' remembers the current value so it only changes
// once the knob has clearly moved past the halfway point to the next step.
int readPotStep(int pin, float &smooth, int &step) {
  long sum = 0;
  for (int i = 0; i < 8; i++) sum += analogRead(pin);
  float raw = sum / 8.0f / 4095.0f;          // 0..1

  smooth += 0.15f * (raw - smooth);          // low-pass to remove jitter

  // Small dead zone at both ends so the knob can always reach full mute and full volume
  float r = (smooth - 0.03f) / 0.94f;
  if (r < 0.0f) r = 0.0f;
  if (r > 1.0f) r = 1.0f;

  float c = r * 2.0f * VOL_MAX - VOL_MAX;    // continuous -9..+9
  if (fabsf(c - step) > 0.65f) step = (int)lroundf(c);   // hysteresis: avoids flicker between two steps
  if (step > VOL_MAX) step = VOL_MAX;
  if (step < -VOL_MAX) step = -VOL_MAX;
  return step;
}

// Turn the accumulated audio energy into smoothed 0..100 bar levels
void updateLevels() {
  double s[3];
  uint32_t n;

  portENTER_CRITICAL(&mux);
  for (int b = 0; b < 3; b++) { s[b] = sumSq[b]; sumSq[b] = 0; }
  n = sampleCount;
  sampleCount = 0;
  portEXIT_CRITICAL(&mux);

  for (int b = 0; b < 3; b++) {
    float pct = 0;
    if (n > 0) {
      float rms = sqrtf((float)(s[b] / n));
      float db = 20.0f * log10f(rms + 1e-6f) + DISPLAY_OFFSET_DB[b];
      pct = (db - DB_FLOOR) * 100.0f / (DB_CEIL - DB_FLOOR);
      if (pct < 0) pct = 0;
      if (pct > 100) pct = 100;
    }
    // Fast attack, slow decay
    if (pct > level[b]) level[b] = pct;
    else level[b] = level[b] * 0.8f + pct * 0.2f;
  }
}

void drawScreen() {
  int d[3] = { volBass, volMid, volTreble };

  display.clearDisplay();
  display.setTextSize(1);
  display.setTextColor(SH110X_WHITE);

  // Outer box + title (title doubles as the Bluetooth status)
  display.drawRect(0, 0, 128, 64, SH110X_WHITE);
  const char* title = a2dp_sink.is_connected() ? "AUDIO VISUALIZER" : "WAITING FOR BT";
  display.setCursor((128 - strlen(title) * 6) / 2, 3);
  display.print(title);
  display.drawFastHLine(0, 13, 128, SH110X_WHITE);

  // Three rows: label, audio-level bar with volume tick, volume step
  const int barX = 30, barW = 78, fillW = 74;   // bar runs from x=30 to x=107, just short of the value text
  for (int b = 0; b < 3; b++) {
    int y = 19 + b * 15;
    int pct = (int)(level[b] + 0.5f);

    display.setCursor(3, y);
    display.print(LABELS[b]);

    // Bar outline + fill that follows the audio level
    display.drawRect(barX, y - 1, barW, 9, SH110X_WHITE);
    display.fillRect(barX + 2, y + 1, pct * fillW / 100, 5, SH110X_WHITE);

    // Tick mark that follows the knob: far left = -9, middle = 0, far right = +9
    float gp = (d[b] + VOL_MAX) / (2.0f * VOL_MAX);
    if (gp < 0.0f) gp = 0.0f;
    if (gp > 1.0f) gp = 1.0f;
    int tick = barX + 2 + (int)(gp * (fillW - 1) + 0.5f);
    display.drawFastVLine(tick, y, 7, SH110X_INVERSE);   // inverted so it shows on filled and empty parts

    // Volume step (-9 to +9), right-aligned
    char buf[6];
    if (d[b] == 0) snprintf(buf, sizeof(buf), "0");
    else snprintf(buf, sizeof(buf), "%+d", d[b]);
    display.setCursor(124 - strlen(buf) * 6, y);
    display.print(buf);
  }

  display.display();
}

void setup() {
  Serial.begin(115200);

  // OLED on the default I2C pins: SDA = GPIO21, SCL = GPIO22
  oledOk = display.begin(0x3C, true);
  if (oledOk) Wire.setClock(400000);
  else Serial.println("SH1106 not found - continuing without display");

  analogReadResolution(12);
  analogSetPinAttenuation(POT_BASS,   ADC_11db);
  analogSetPinAttenuation(POT_MID,    ADC_11db);
  analogSetPinAttenuation(POT_TREBLE, ADC_11db);

  aBass = 1.0f - expf(-2.0f * PI * BASS_CUTOFF / SAMPLE_RATE);
  aTreb = 1.0f - expf(-2.0f * PI * TREBLE_CUTOFF / SAMPLE_RATE);

  // Built-in DAC, channel 0 only = GPIO25, 44.1 kHz
  dac_continuous_config_t cfg = {};
  cfg.chan_mask = DAC_CHANNEL_MASK_CH0;
  cfg.desc_num  = 4;
  cfg.buf_size  = 2048;
  cfg.freq_hz   = 44100;
  cfg.offset    = 0;
  cfg.clk_src   = DAC_DIGI_CLK_SRC_APLL;
  cfg.chan_mode = DAC_CHANNEL_MODE_SIMUL;
  if (dac_continuous_new_channels(&cfg, &dacHandle) != ESP_OK ||
      dac_continuous_enable(dacHandle) != ESP_OK) {
    Serial.println("DAC init failed");
  }

  dacStream = xStreamBufferCreate(8192, 256);
  xTaskCreatePinnedToCore(dacTask, "dac", 4096, NULL, 5, NULL, 1);

  a2dp_sink.set_stream_reader(read_data_stream, false);
  a2dp_sink.start("Magic8Ball");
}

void loop() {
  static float sB = 1.0f, sM = 1.0f, sT = 1.0f;   // smoothed knob positions
  static int   nB = VOL_MAX, nM = VOL_MAX, nT = VOL_MAX;   // current steps, start at +9 (full volume)

  int b = readPotStep(POT_BASS,   sB, nB);
  int m = readPotStep(POT_MID,    sM, nM);
  int t = readPotStep(POT_TREBLE, sT, nT);

  volBass = b;  volMid = m;  volTreble = t;
  gainBass   = volToGain(b);   // step -> linear gain for the audio
  gainMid    = volToGain(m);
  gainTreble = volToGain(t);

  // Redraw the OLED about 20 times a second
  static unsigned long lastDraw = 0;
  if (oledOk && millis() - lastDraw >= 50) {
    lastDraw = millis();
    updateLevels();
    drawScreen();
  }

  // Print the volumes twice a second (Serial Monitor at 115200)
  static unsigned long lastPrint = 0;
  if (millis() - lastPrint > 500) {
    lastPrint = millis();
    Serial.printf("Bass %+d  Mid %+d  Treb %+d\n", b, m, t);
  }

  delay(10);
}