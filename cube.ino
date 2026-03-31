/*
  synesDJ CUBE — 3-Panel 8×8 BPM Lightshow
  Inspired by "Just the Way You Are" — Milky
  130 BPM, 3 chained 8×8 WS2812B panels (192 LEDs total)

  6 patterns auto-cycle every 8 bars (~14.8s each):
    0. PULSE    — ambient breathe + beat flash + sparkles
    1. CHECKER  — pink/purple squares that flip on every beat
    2. SWEEP    — columns chase left→right in beat color
    3. RADIATE  — ripple ring expands from center each beat
    4. GLIMMER  — soft sparkles + gentle shimmer
    5. WAVE     — folded diagonal wave across faces

  Per-panel cascade: Panel 0 flashes on beat, panels 1&2 delayed by panelDelayMs.
  Default cascade delay is 0ms (no visible ripple).

  Serial protocol:
    PALRGB:r,g,b,... (12 vals)\n → set RGB palette, reply "PALRGB received: ...\nACK\n"
    PALC:i,r,g,b\n              → set one palette color by index (0-3), reply "PALC i r,g,b\nACK\n"
    SYNC\n                    → reset beat/bar phase + fire first beat
    AUTO:0/1\n                → disable/enable auto pattern cycling
    WHITE[:0/1]\n             → force all LEDs white on/off
    SPEC[:0/1]\n              → show full-spectrum test pattern on/off
    GRID[:0/1]\n              → show RGB/gray grid test pattern on/off
    LABEL[:0/1]\n             → show panel index labels (0/1/2) on/off
    COL[:0/1]\n               → left column red, rest white on/off
    RCOL[:0/1]\n              → right column blue, rest white on/off
    BPM:130\n                 → set BPM, reply "BPM set: 130\n"
    DLY:80\n                  → set cascade delay ms, reply "DLY set: 80\n"
    PTN:2\n                   → set pattern 0-5 + reset bar, reply "Pattern 2\n"

  Wiring: DATA_PIN=6, Panel 0=LEDs 0–63, Panel 1=64–127, Panel 2=128–191
*/

#include <Adafruit_NeoPixel.h>
#include <math.h>

#define DATA_PIN          6
#define NUM_LEDS          192
#define NUM_PANELS        3
#define PANEL_LEDS        64    // 8×8 per panel
#define BRIGHTNESS        90
#define COLOR_ORDER       NEO_GRB
#define PALETTE_SIZE      4
#define BPM_SCALE         1.08f

#define BARS_PER_PATTERN  8

// Runtime-tunable timing (updated via serial commands)
uint16_t      bpmVal       = 130;
unsigned long beatMs       = 60000UL / 130;  // ~461 ms per beat
unsigned long panelDelayMs = 0;              // default: no cascade

// ── Default palette (HSV hue used only for initializing GRB palette) ─────────
// [0]=ACCENT  [1]=BASE  [2]=SECONDARY  [3]=ALT
const uint16_t DEFAULT_HUES[PALETTE_SIZE] = { 58000, 54000, 49000, 44000 };
uint8_t paletteRgb[PALETTE_SIZE][3];

// Beat accent hue: which palette slot per quarter-note beat
const uint8_t BEAT_PAL[4] = { 0, 3, 2, 1 };  // ACCENT, ALT, SECONDARY, BASE

Adafruit_NeoPixel strip(NUM_LEDS, DATA_PIN, COLOR_ORDER + NEO_KHZ800);

// ── Panel pixel mapping ──────────────────────────────────────────────────────
// Maps panel (0–2) + row (0–7) + col (0–7) → strip LED index
// Panel wiring is serpentine (zig-zag by row).
inline int px(int panel, int row, int col) {
  row = 7 - row;
  col = 7 - col;
  if (panel == 1 || panel == 2) {
    col = 7 - col; // flip columns for bottom + back panels
  }
  int c = (row % 2 == 0) ? col : (7 - col);
  return panel * PANEL_LEDS + row * 8 + c;
}

// ── Timing ───────────────────────────────────────────────────────────────────
unsigned long lastBeat   = 0;
unsigned long beatTime   = 0;   // millis() when current beat fired
uint8_t       beatNum    = 0;   // 0–3 (beat within bar)
uint8_t       barNum     = 0;   // bar counter
uint8_t       patternIdx = 0;   // 0–5
bool          autoCycle  = true;
bool          whiteOverride = false;
bool          spectrumOverride = false;
bool          gridOverride = false;
bool          labelOverride = false;
bool          colOverride = false;
bool          rightColOverride = false;

// ── Per-panel beat state (cascade) ──────────────────────────────────────────
unsigned long flashStart[NUM_PANELS] = { 0, 0, 0 };
uint32_t      flashCol[NUM_PANELS]   = { 0, 0, 0 };
bool          panelFired[NUM_PANELS] = { true, true, true }; // true = done for this beat

// ── Sparkle / pattern state ───────────────────────────────────────────────────
uint8_t sparkBright[NUM_LEDS];
uint8_t sparkColor[NUM_LEDS];
bool    checkerPhase = false;

// ── Serial input buffer ───────────────────────────────────────────────────────
char    serialBuf[128];
uint8_t serialPos = 0;

// ── Color helpers ─────────────────────────────────────────────────────────────

uint32_t hsvG(uint16_t hue, uint8_t sat = 255, uint8_t val = 255) {
  return strip.gamma32(strip.ColorHSV(hue, sat, val));
}

uint32_t rgbG(uint8_t r, uint8_t g, uint8_t b) {
  return strip.gamma32(strip.Color(r, g, b));
}

uint32_t rgbGs(uint8_t r, uint8_t g, uint8_t b, float t) {
  t = max(0.0f, min(1.0f, t));
  return strip.gamma32(strip.Color(
    (uint8_t)(r * t),
    (uint8_t)(g * t),
    (uint8_t)(b * t)
  ));
}

uint32_t addC(uint32_t a, uint32_t b) {
  return strip.Color(
    min(255, (int)((a >> 16) & 0xFF) + (int)((b >> 16) & 0xFF)),
    min(255, (int)((a >>  8) & 0xFF) + (int)((b >>  8) & 0xFF)),
    min(255, (int)( a        & 0xFF) + (int)( b        & 0xFF))
  );
}

uint32_t scaleC(uint32_t c, float t) {
  t = max(0.0f, min(1.0f, t));
  return strip.Color(
    (uint8_t)(((c >> 16) & 0xFF) * t),
    (uint8_t)(((c >>  8) & 0xFF) * t),
    (uint8_t)(( c        & 0xFF) * t)
  );
}

uint16_t rgbToHue(uint8_t r, uint8_t g, uint8_t b) {
  float rf = r / 255.0f;
  float gf = g / 255.0f;
  float bf = b / 255.0f;
  float maxv = max(rf, max(gf, bf));
  float minv = min(rf, min(gf, bf));
  float d = maxv - minv;
  if (d == 0.0f) return 0;
  float h;
  if (maxv == rf) h = fmodf((gf - bf) / d, 6.0f);
  else if (maxv == gf) h = (bf - rf) / d + 2.0f;
  else h = (rf - gf) / d + 4.0f;
  if (h < 0.0f) h += 6.0f;
  return (uint16_t)((h / 6.0f) * 65535.0f);
}

uint16_t lerpHue(uint16_t a, uint16_t b, float t) {
  int32_t da = (int32_t)b - (int32_t)a;
  if (da > 32767) da -= 65536;
  if (da < -32768) da += 65536;
  int32_t h = (int32_t)a + (int32_t)(da * t);
  if (h < 0) h += 65536;
  if (h > 65535) h -= 65536;
  return (uint16_t)h;
}

void drawDigit(int panel, uint8_t digit, uint32_t color) {
  static const uint8_t DIGITS[3][7] = {
    { 0x0E, 0x11, 0x13, 0x15, 0x19, 0x11, 0x0E }, // 0
    { 0x04, 0x0C, 0x04, 0x04, 0x04, 0x04, 0x0E }, // 1
    { 0x0E, 0x11, 0x01, 0x02, 0x04, 0x08, 0x1F }  // 2
  };
  if (digit > 2) return;
  for (int row = 0; row < 7; row++) {
    uint8_t bits = DIGITS[digit][row];
    for (int col = 0; col < 5; col++) {
      if (bits & (1 << (4 - col))) {
        int r = row + 1;
        int c = (4 - col) + 1;
        strip.setPixelColor(px(panel, r, c), color);
      }
    }
  }
}

// ── Fire a single panel's beat flash ─────────────────────────────────────────
void firePanel(int p) {
  uint8_t* c = paletteRgb[BEAT_PAL[beatNum % 4]];
  flashCol[p]   = rgbG(c[0], c[1], c[2]);
  flashStart[p] = millis();
  // Scatter sparkles across this panel's LEDs
  int n = (beatNum == 0) ? 5 : (beatNum == 2) ? 3 : 2;
  for (int i = 0; i < n; i++) {
    sparkBright[p * PANEL_LEDS + random(PANEL_LEDS)] = random(160, 255);
  }
}

// ── Called on every beat ──────────────────────────────────────────────────────
// Panel 0 fires immediately; panels 1 and 2 fire in updateCascade() below.
void onBeat() {
  beatTime = millis();
  for (int p = 0; p < NUM_PANELS; p++) panelFired[p] = false;

  firePanel(0);
  panelFired[0] = true;

  if (patternIdx == 1) checkerPhase = !checkerPhase;
}

// ── Cascade: schedule panels 1 and 2 on a delay after beat ───────────────────
void updateCascade(unsigned long now) {
  for (int p = 1; p < NUM_PANELS; p++) {
    if (!panelFired[p] && now >= beatTime + (unsigned long)p * panelDelayMs) {
      firePanel(p);
      panelFired[p] = true;
    }
  }
}

// Map panel+row+col to a shared 3D corner coordinate system.
// Corner is at (0,0,0) where the three LED faces meet.
// Axes: x→right, y→back, z→up.
void panelCoord(int panel, int row, int col, float* x, float* y, float* z) {
  switch (panel) {
    case 0: // Left face (x=0): y=row, z=col
      *x = 0.0f;
      *y = (float)row;
      *z = (float)col;
      break;
    case 1: // Bottom face (z=0): x=col, y=row
      *x = (float)col;
      *y = (float)row;
      *z = 0.0f;
      break;
    case 2: // Back face (y=0): x=col, z=row
      *x = (float)col;
      *y = 0.0f;
      *z = (float)row;
      break;
    default:
      *x = *y = *z = 0.0f;
      break;
  }
}

void panelCoordSweep(int panel, int row, int col, float* x, float* y, float* z) {
  if (panel == 1) {
    // bottom face rotated CW 90° for sweep (hardware)
    int rr = col;
    int cc = 7 - row;
    panelCoord(panel, rr, cc, x, y, z);
    return;
  }
  panelCoord(panel, row, col, x, y, z);
}

void panelCoordWave(int panel, int row, int col, float* x, float* y, float* z) {
  if (panel == 1) {
    // bottom face: flip vertical direction for wave (top→bottom)
    panelCoord(panel, row, col, x, y, z);
    *y = 7.0f - *y;
    return;
  }
  panelCoord(panel, row, col, x, y, z);
}


// ── Parse serial "PALRGB:r,g,b,..." (18 vals) ───────────────────────────────
void parsePaletteRgb(char* line) {
  char* p = line + 7;  // skip "PALRGB:"
  int vals[PALETTE_SIZE * 3];
  for (int i = 0; i < PALETTE_SIZE * 3; i++) {
    vals[i] = atoi(p);
    char* next = strchr(p, ',');
    if (!next) {
      if (i < (PALETTE_SIZE * 3 - 1)) {
        Serial.println("PALRGB ERR");
        return;
      }
      break;
    }
    p = next + 1;
  }
  for (int i = 0; i < PALETTE_SIZE; i++) {
    int base = i * 3;
    paletteRgb[i][0] = (uint8_t)constrain(vals[base + 0], 0, 255);
    paletteRgb[i][1] = (uint8_t)constrain(vals[base + 1], 0, 255);
    paletteRgb[i][2] = (uint8_t)constrain(vals[base + 2], 0, 255);
  }
  Serial.print("PALRGB received:");
  for (int i = 0; i < PALETTE_SIZE; i++) {
    Serial.print(' ');
    Serial.print(paletteRgb[i][0]); Serial.print(',');
    Serial.print(paletteRgb[i][1]); Serial.print(',');
    Serial.print(paletteRgb[i][2]);
  }
  Serial.println();
  Serial.println("ACK");
}

// Back-compat: accept "PAL:h0,h1,h2,h3,h4,h5" as HSV hues
void parsePaletteHSV(char* line) {
  char* p = line + 4;  // skip "PAL:"
  uint16_t hues[PALETTE_SIZE] = {0};
  for (int i = 0; i < PALETTE_SIZE; i++) {
    hues[i] = (uint16_t)atol(p);
    char* next = strchr(p, ',');
    if (!next) break;
    p = next + 1;
  }
  for (int i = 0; i < PALETTE_SIZE; i++) {
    uint32_t c = strip.ColorHSV(hues[i], 255, 255);
    paletteRgb[i][0] = (uint8_t)((c >> 16) & 0xFF);
    paletteRgb[i][1] = (uint8_t)((c >>  8) & 0xFF);
    paletteRgb[i][2] = (uint8_t)( c        & 0xFF);
  }
  Serial.print("PAL received:");
  for (int i = 0; i < PALETTE_SIZE; i++) { Serial.print(' '); Serial.print(hues[i]); }
  Serial.println();
  Serial.println("ACK");
}

// ── Parse serial "PALC:i,r,g,b" ─────────────────────────────────────────────
void parsePaletteColor(char* line) {
  char* p = line + 5;  // skip "PALC:"
  int idx = atoi(p);
  char* next = strchr(p, ',');
  if (!next) { Serial.println("PALC ERR"); return; }
  p = next + 1;
  int r = atoi(p);
  next = strchr(p, ',');
  if (!next) { Serial.println("PALC ERR"); return; }
  p = next + 1;
  int g = atoi(p);
  next = strchr(p, ',');
  if (!next) { Serial.println("PALC ERR"); return; }
  p = next + 1;
  int b = atoi(p);
  if (idx < 0 || idx >= PALETTE_SIZE) { Serial.println("PALC ERR"); return; }
  paletteRgb[idx][0] = (uint8_t)constrain(r, 0, 255);
  paletteRgb[idx][1] = (uint8_t)constrain(g, 0, 255);
  paletteRgb[idx][2] = (uint8_t)constrain(b, 0, 255);
  Serial.print("PALC ");
  Serial.print(idx);
  Serial.print(' ');
  Serial.print(paletteRgb[idx][0]); Serial.print(',');
  Serial.print(paletteRgb[idx][1]); Serial.print(',');
  Serial.print(paletteRgb[idx][2]);
  Serial.println();
  Serial.println("ACK");
}

void readSerial() {
  while (Serial.available()) {
    char c = (char)Serial.read();
    if (c == '\n' || c == '\r') {
      if (serialPos > 0) {
        serialBuf[serialPos] = '\0';
        if (strncmp(serialBuf, "PALRGB:", 7) == 0) {
          parsePaletteRgb(serialBuf);
        } else if (strncmp(serialBuf, "PALC:", 5) == 0) {
          parsePaletteColor(serialBuf);
        } else if (strncmp(serialBuf, "PAL:", 4) == 0) {
          parsePaletteHSV(serialBuf);
        } else if (strncmp(serialBuf, "BPM:", 4) == 0) {
          uint16_t v = (uint16_t)atol(serialBuf + 4);
          if (v >= 40 && v <= 300) {
            bpmVal = v;
            beatMs = (unsigned long)(60000.0f / (bpmVal * BPM_SCALE));
            Serial.print("BPM set: "); Serial.println(bpmVal);
          }
        } else if (strncmp(serialBuf, "SYNC", 4) == 0) {
          beatNum = 0;
          barNum = 0;
          lastBeat = millis();
          beatTime = lastBeat;
          onBeat();
          Serial.println("SYNC");
        } else if (strncmp(serialBuf, "DLY:", 4) == 0) {
          panelDelayMs = (unsigned long)atol(serialBuf + 4);
          Serial.print("DLY set: "); Serial.println(panelDelayMs);
        } else if (strncmp(serialBuf, "AUTO:", 5) == 0) {
          uint8_t v = (uint8_t)atol(serialBuf + 5);
          autoCycle = (v != 0);
          Serial.print("AUTO "); Serial.println(autoCycle ? "ON" : "OFF");
        } else if (strncmp(serialBuf, "WHITE", 5) == 0) {
          if (serialBuf[5] == ':' ) {
            uint8_t v = (uint8_t)atol(serialBuf + 6);
            whiteOverride = (v != 0);
          } else {
            whiteOverride = true;
          }
          Serial.print("WHITE "); Serial.println(whiteOverride ? "ON" : "OFF");
        } else if (strncmp(serialBuf, "SPEC", 4) == 0) {
          if (serialBuf[4] == ':' ) {
            uint8_t v = (uint8_t)atol(serialBuf + 5);
            spectrumOverride = (v != 0);
          } else {
            spectrumOverride = true;
          }
          Serial.print("SPEC "); Serial.println(spectrumOverride ? "ON" : "OFF");
        } else if (strncmp(serialBuf, "GRID", 4) == 0) {
          if (serialBuf[4] == ':' ) {
            uint8_t v = (uint8_t)atol(serialBuf + 5);
            gridOverride = (v != 0);
          } else {
            gridOverride = true;
          }
          Serial.print("GRID "); Serial.println(gridOverride ? "ON" : "OFF");
        } else if (strncmp(serialBuf, "LABEL", 5) == 0) {
          if (serialBuf[5] == ':' ) {
            uint8_t v = (uint8_t)atol(serialBuf + 6);
            labelOverride = (v != 0);
          } else {
            labelOverride = true;
          }
          Serial.print("LABEL "); Serial.println(labelOverride ? "ON" : "OFF");
        } else if (strncmp(serialBuf, "COL", 3) == 0) {
          if (serialBuf[3] == ':' ) {
            uint8_t v = (uint8_t)atol(serialBuf + 4);
            colOverride = (v != 0);
          } else {
            colOverride = true;
          }
          Serial.print("COL "); Serial.println(colOverride ? "ON" : "OFF");
        } else if (strncmp(serialBuf, "RCOL", 4) == 0) {
          if (serialBuf[4] == ':' ) {
            uint8_t v = (uint8_t)atol(serialBuf + 5);
            rightColOverride = (v != 0);
          } else {
            rightColOverride = true;
          }
          Serial.print("RCOL "); Serial.println(rightColOverride ? "ON" : "OFF");
        } else if (strncmp(serialBuf, "PTN:", 4) == 0) {
          uint8_t v = (uint8_t)atol(serialBuf + 4);
          if (v < 6) {
            patternIdx = v;
            barNum = 0;
            autoCycle = false;
            Serial.print("Pattern "); Serial.println(patternIdx);
          }
        }
        serialPos = 0;
      }
    } else if (serialPos < (uint8_t)(sizeof(serialBuf) - 1)) {
      serialBuf[serialPos++] = c;
    }
  }
}

// ── PATTERN 0: PULSE ──────────────────────────────────────────────────────────
// Slow ambient breathe + hard beat flash that decays per-panel, plus sparkles
void renderPulse(unsigned long now) {
  float breathe = 0.06f + 0.05f * sinf(now * 0.00314f);   // ~0.5 Hz
  uint8_t* a = paletteRgb[1];
  uint32_t base = rgbGs(a[0], a[1], a[2], breathe);  // VIOLET ambient

  for (int panel = 0; panel < NUM_PANELS; panel++) {
    unsigned long ft = now - flashStart[panel];
    float fd = (ft < beatMs) ? 1.0f - (float)ft / beatMs : 0.0f;
    fd *= fd;  // ease-out

    for (int row = 0; row < 8; row++) {
      for (int col = 0; col < 8; col++) {
        int i = px(panel, row, col);
        uint32_t c = addC(base, scaleC(flashCol[panel], fd));
        if (sparkBright[i] > 0) {
          uint8_t* s = paletteRgb[2];
          c = addC(c, rgbGs(s[0], s[1], s[2], sparkBright[i] / 255.0f));  // ROSE sparkles
          sparkBright[i] = (uint8_t)(sparkBright[i] * 0.82f);
        }
        strip.setPixelColor(i, c);
      }
    }
  }
}

// ── PATTERN 1: CHECKER ────────────────────────────────────────────────────────
// Alternating hot-pink / purple squares; polarity flips on every beat
void renderChecker(unsigned long now) {
  for (int panel = 0; panel < NUM_PANELS; panel++) {
    unsigned long ft = now - flashStart[panel];
    float fd = (ft < beatMs / 2) ? 1.0f - (float)ft / (beatMs / 2) : 0.0f;

    for (int row = 0; row < 8; row++) {
      for (int col = 0; col < 8; col++) {
        int i = px(panel, row, col);
        bool cell = ((row + col) % 2 == 0) ^ checkerPhase;
        uint8_t* base = cell ? paletteRgb[0] : paletteRgb[3];   // ACCENT : ALT
        float    val  = (cell ? 210 : 130) / 255.0f;
        uint32_t c    = rgbGs(base[0], base[1], base[2], val);
        c = addC(c, scaleC(flashCol[panel], fd * 0.45f));
        if (sparkBright[i] > 0) {
          uint8_t* s = paletteRgb[2];
          c = addC(c, rgbGs(s[0], s[1], s[2], sparkBright[i] / 255.0f));  // LAVENDER sparkles
          sparkBright[i] = (uint8_t)(sparkBright[i] * 0.78f);
        }
        strip.setPixelColor(i, c);
      }
    }
  }
}

// ── PATTERN 2: SWEEP ──────────────────────────────────────────────────────────
// A continuous band sweeps across all three faces (shared phase)
void renderSweep(unsigned long now) {
  const float span = 21.0f; // x+y+z max for 8x8x8 corner (0..7 * 3)
  float phase = fmodf((now / (float)beatMs) * 2.0f, span);

  for (int panel = 0; panel < NUM_PANELS; panel++) {
    unsigned long ft = now - flashStart[panel];
    float fd = (ft < beatMs) ? 1.0f - (float)ft / beatMs : 0.0f;

    for (int row = 0; row < 8; row++) {
      for (int col = 0; col < 8; col++) {
        float x, y, z;
        panelCoordSweep(panel, row, col, &x, &y, &z);
        float s = x + y + z;
        float dist = fabsf(s - phase);
        float bright = max(0.0f, 1.0f - dist * 0.35f) * (0.25f + 0.75f * fd);

        int i = px(panel, row, col);
        uint8_t* b = paletteRgb[BEAT_PAL[beatNum % 4]];
        uint32_t c = rgbGs(b[0], b[1], b[2], bright);
        if (sparkBright[i] > 0) {
          uint8_t* sCol = paletteRgb[2];
          c = addC(c, rgbGs(sCol[0], sCol[1], sCol[2], sparkBright[i] / 255.0f));
          sparkBright[i] = (uint8_t)(sparkBright[i] * 0.80f);
        }
        strip.setPixelColor(i, c);
      }
    }
  }
}

// ── PATTERN 3: RADIATE ────────────────────────────────────────────────────────
// A bright ring ripples outward from the center on each beat
void renderRadiate(unsigned long now) {
  uint8_t* amb = paletteRgb[3];
  uint32_t ambient = rgbGs(amb[0], amb[1], amb[2], 25.0f / 255.0f);  // dim PURPLE ambient

  for (int panel = 0; panel < NUM_PANELS; panel++) {
    float phase = (float)(now - flashStart[panel]) / beatMs;  // 0→1 per beat

    for (int row = 0; row < 8; row++) {
      for (int col = 0; col < 8; col++) {
        int i = px(panel, row, col);
        float dr   = (float)row - 3.5f;
        float dc   = (float)col - 3.5f;
        float dist = sqrtf(dr * dr + dc * dc);   // 0 (center) → ~5.66 (corner)

        float ring  = fabsf(dist - phase * 6.0f);
        float bright = max(0.0f, 1.0f - ring * 0.65f);
        bright *= bright;  // sharpen ring

        // Hue shifts outward: SECONDARY at center → ALT at edge
        uint8_t* base = paletteRgb[2];
        uint8_t* edge = paletteRgb[3];
        uint16_t baseHue = rgbToHue(base[0], base[1], base[2]);
        uint16_t edgeHue = rgbToHue(edge[0], edge[1], edge[2]);
        float t = min(1.0f, dist / 5.66f);
        uint16_t hue = lerpHue(baseHue, edgeHue, t);
        uint32_t c   = addC(ambient, hsvG(hue, 255, (uint8_t)(min(1.0f, bright) * 255)));
        if (sparkBright[i] > 0) {
          uint8_t* s = paletteRgb[2];
          c = addC(c, rgbGs(s[0], s[1], s[2], sparkBright[i] / 255.0f));  // LAVENDER sparkles
          sparkBright[i] = (uint8_t)(sparkBright[i] * 0.80f);
        }
        strip.setPixelColor(i, c);
      }
    }
  }
}

// ── PATTERN 4: GLIMMER ───────────────────────────────────────────────────────
// Sparse sparkles on near-black background
void renderGlimmer(unsigned long now) {
  (void)now;

  for (int panel = 0; panel < NUM_PANELS; panel++) {
    unsigned long ft = now - flashStart[panel];
    float fd = (ft < beatMs) ? 1.0f - (float)ft / beatMs : 0.0f;

    for (int row = 0; row < 8; row++) {
      for (int col = 0; col < 8; col++) {
        float bright = 0.00f + 0.04f * fd;

        int i = px(panel, row, col);
        uint8_t* b = paletteRgb[BEAT_PAL[beatNum % 4]];
        uint32_t c = rgbGs(b[0], b[1], b[2], bright);
        if (sparkBright[i] > 0) {
          uint8_t* s = paletteRgb[sparkColor[i] % PALETTE_SIZE];
          c = addC(c, rgbGs(s[0], s[1], s[2], sparkBright[i] / 255.0f));
          sparkBright[i] = (uint8_t)(sparkBright[i] * 0.90f);
        }
        strip.setPixelColor(i, c);
      }
    }
  }

  // Slow random sparkles across all panels
  if (random(1000) < 6) {
    int idx = random(NUM_LEDS);
    sparkBright[idx] = random(120, 220);
    sparkColor[idx] = random(PALETTE_SIZE);
  }
}

// ── PATTERN 5: WAVE ─────────────────────────────────────────────────────────
// Folded diagonal wave that spans all three faces
void renderWaveFold(unsigned long now) {
  float t = (float)now * 0.003f;

  for (int panel = 0; panel < NUM_PANELS; panel++) {
    unsigned long ft = now - flashStart[panel];
    float fd = (ft < beatMs) ? 1.0f - (float)ft / beatMs : 0.0f;

    for (int row = 0; row < 8; row++) {
      for (int col = 0; col < 8; col++) {
        float x, y, z;
        panelCoord(panel, row, col, &x, &y, &z);
        float s = (x + y + z) * 0.45f + t;
        if (panel == 1) {
          // bottom panel: diagonal sweep flipped horizontally + vertically
          int r = 7 - row;
          int c = 7 - col;
          s = (r + c) * 0.55f + t;
        }
        float w = sinf(s);
        float folded = 1.0f - fabsf(w);
        float bright = folded * (0.25f + 0.75f * fd);

        int i = px(panel, row, col);
        uint8_t* b = paletteRgb[BEAT_PAL[beatNum % 4]];
        uint32_t c = rgbGs(b[0], b[1], b[2], bright);
        if (sparkBright[i] > 0) {
          uint8_t* sCol = paletteRgb[2];
          c = addC(c, rgbGs(sCol[0], sCol[1], sCol[2], sparkBright[i] / 255.0f));
          sparkBright[i] = (uint8_t)(sparkBright[i] * 0.80f);
        }
        strip.setPixelColor(i, c);
      }
    }
  }
}

// ── Setup / Loop ──────────────────────────────────────────────────────────────
void setup() {
  Serial.begin(9600);
  strip.begin();
  strip.setBrightness(BRIGHTNESS);
  strip.clear();
  strip.show();

  for (int i = 0; i < PALETTE_SIZE; i++) {
    uint32_t c = strip.ColorHSV(DEFAULT_HUES[i], 255, 255);
    paletteRgb[i][0] = (uint8_t)((c >> 16) & 0xFF);
    paletteRgb[i][1] = (uint8_t)((c >>  8) & 0xFF);
    paletteRgb[i][2] = (uint8_t)( c        & 0xFF);
  }

  memset(sparkBright, 0, sizeof(sparkBright));
  memset(sparkColor, 0, sizeof(sparkColor));

  lastBeat = millis();
  Serial.println("synesDJ cube ready");
  onBeat();   // fire first beat immediately
}

void loop() {
  unsigned long now = millis();

  readSerial();
  updateCascade(now);   // fire panels 1 and 2 on schedule

  // Drift-corrected beat clock
  if (now - lastBeat >= beatMs) {
    lastBeat += beatMs;
    onBeat();
    beatNum = (beatNum + 1) % 4;
    if (beatNum == 0) {
      barNum++;
      if (autoCycle && (barNum % BARS_PER_PATTERN == 0)) {
        patternIdx = (patternIdx + 1) % 6;
        Serial.print("Pattern ");
        Serial.println(patternIdx);
      }
    }
  }

  switch (patternIdx) {
    case 0: renderPulse(now);   break;
    case 1: renderChecker(now); break;
    case 2: renderSweep(now);   break;
    case 3: renderRadiate(now); break;
    case 4: renderGlimmer(now);  break;
    case 5: renderWaveFold(now); break;
  }
  if (whiteOverride) {
    uint32_t w = rgbG(255, 255, 255);
    for (int i = 0; i < NUM_LEDS; i++) strip.setPixelColor(i, w);
  }
  if (spectrumOverride) {
    for (int i = 0; i < NUM_LEDS; i++) {
      uint16_t hue = (uint16_t)((uint32_t)i * 65535UL / (NUM_LEDS - 1));
      strip.setPixelColor(i, strip.gamma32(strip.ColorHSV(hue, 255, 255)));
    }
  }
  if (gridOverride) {
    const uint32_t testCols[8] = {
      strip.Color(255, 0, 0),     // red
      strip.Color(0, 255, 0),     // green
      strip.Color(0, 0, 255),     // blue
      strip.Color(255, 255, 0),   // yellow
      strip.Color(0, 255, 255),   // cyan
      strip.Color(255, 0, 255),   // magenta
      strip.Color(255, 255, 255), // white
      strip.Color(128, 128, 128)  // mid gray
    };
    for (int panel = 0; panel < NUM_PANELS; panel++) {
      for (int row = 0; row < 8; row++) {
        for (int col = 0; col < 8; col++) {
          uint32_t c = testCols[col];
          if (row >= 4) {
            uint8_t r = (uint8_t)((c >> 16) & 0xFF);
            uint8_t g = (uint8_t)((c >>  8) & 0xFF);
            uint8_t b = (uint8_t)( c        & 0xFF);
            c = strip.Color(r / 2, g / 2, b / 2);
          }
          strip.setPixelColor(px(panel, row, col), strip.gamma32(c));
        }
      }
    }
  }
  if (labelOverride) {
    strip.clear();
    uint32_t w = rgbG(255, 255, 255);
    drawDigit(0, 0, w);
    drawDigit(1, 1, w);
    drawDigit(2, 2, w);
  }
  if (colOverride) {
    uint32_t w = rgbG(255, 255, 255);
    uint32_t r = rgbG(255, 0, 0);
    for (int panel = 0; panel < NUM_PANELS; panel++) {
      for (int row = 0; row < 8; row++) {
        for (int col = 0; col < 8; col++) {
          uint32_t c = (col == 0) ? r : w;
          strip.setPixelColor(px(panel, row, col), c);
        }
      }
    }
  }
  if (rightColOverride) {
    uint32_t w = rgbG(255, 255, 255);
    uint32_t b = rgbG(0, 0, 255);
    for (int panel = 0; panel < NUM_PANELS; panel++) {
      for (int row = 0; row < 8; row++) {
        for (int col = 0; col < 8; col++) {
          uint32_t c = (col == 7) ? b : w;
          strip.setPixelColor(px(panel, row, col), c);
        }
      }
    }
  }
  strip.show();
}
