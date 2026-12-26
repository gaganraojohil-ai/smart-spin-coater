//MASTER PLUS

// ============================================================
// SPIN COATER  -  MASTER ESP32  v2   (display + touch + link)
// ILI9488 8-BIT PARALLEL + XPT2046 TOUCH  (display pins UNCHANGED)
//
// The master only does UI. Every touch action is sent to the
// SLAVE ESP32 over UART2; the slave runs the motors and streams
// telemetry (live RPM, state, vacuum, dispensing) back at 10 Hz.
//
// LINK WIRING (3.3 V, common GND):
//   Master GPIO17 (TX2) -> Slave GPIO16 (RX2)
//   Master GPIO16 (RX2) <- Slave GPIO17 (TX2)
//   Master GND          -- Slave GND
//
// Screens: HOME, RECIPE MENU, STAGE EDIT, KEYPAD, VACUUM, SETTINGS,
//          LIQUID DISPENSING, CALIBRATION, RUN (live), COMPLETE
// The rotary encoder (on the slave) works in every numeric input.
//
// VISUAL REFRESH: black/high-contrast palette, enlarged adaptive RPM/time graph,
// seconds/minutes stage-unit toggle, and smooth boot / shutdown / spinner animations.
// (all logic, protocol and pins are unchanged)
// ============================================================

#include <SPI.h>
#include <math.h>
#include "soc/gpio_struct.h"

// ============================================================
// TFT PINS  (unchanged)
// ============================================================
#define TFT_CS   25
#define TFT_DC   21
#define TFT_RST  26
#define TFT_WR   22
#define TFT_RD   23
#define TFT_BL   27

#define TFT_D0   4
#define TFT_D1   5
#define TFT_D2   13
#define TFT_D3   14
#define TFT_D4   32   // high GPIO bank (bit 0)
#define TFT_D5   33   // high GPIO bank (bit 1)
#define TFT_D6   18
#define TFT_D7   19

// ============================================================
// XPT2046 TOUCH PINS  (unchanged)
// ============================================================
#define T_CLK   12
#define T_CS     2
#define T_DIN   15
#define T_DOUT  34

SPIClass touchSPI(VSPI);

// ============================================================
// LINK TO SLAVE (UART2 - keeps USB Serial free for debugging)
// ============================================================
#define LINK_RX   16
#define LINK_TX   17
#define LINK_BAUD 460800     // must match the slave (was 115200: 4x faster link)
HardwareSerial &LINK = Serial2;

#define SCREEN_W 480
#define SCREEN_H 320

#define RPM_LIMIT 16000    // 0..16000, must match slave

// ============================================================
// TOUCH CALIBRATION
// ============================================================
const float calA = -0.00159332f;
const float calB =  0.13181540f;
const float calC = -24.04980087f;
const float calD = -0.08613825f;
const float calE =  0.00082155f;
const float calF =  326.30990601f;

#define Z_THRESHOLD 400
// #define TOUCH_RAW_DEBUG

// ============================================================
// COLOR PALETTE: black + cool cyan + soft violet + mint
// High contrast, with accents used selectively for clear hierarchy.
// ============================================================
#define BG_R         0
#define BG_G         0
#define BG_B         0
#define PANEL_R     12
#define PANEL_G     17
#define PANEL_B     31
#define BORDER_R    80
#define BORDER_G    104
#define BORDER_B   145
#define LINE_R       0
#define LINE_G     229
#define LINE_B     255
#define ACCENT2_R  255
#define ACCENT2_G   45
#define ACCENT2_B  190
#define WHITE_R    255
#define WHITE_G    255
#define WHITE_B    255
#define GREY_R     185
#define GREY_G     198
#define GREY_B     220
#define GREEN_R     70
#define GREEN_G    255
#define GREEN_B    125
#define RED_R      255
#define RED_G       55
#define RED_B       82
#define YELLOW_R   255
#define YELLOW_G   238
#define YELLOW_B    55
#define PEACH_R    255
#define PEACH_G    180
#define PEACH_B    135
#define PINK_R     255
#define PINK_G     105
#define PINK_B     220
#define ROSE_R     255
#define ROSE_G      85
#define ROSE_B     145

// ============================================================
// FAST BUS  (unchanged)
// ============================================================

#define BITV(p) (1UL << (p))

#define DATA_LO_MASK (BITV(TFT_D0) | BITV(TFT_D1) | BITV(TFT_D2) | BITV(TFT_D3) | BITV(TFT_D6) | BITV(TFT_D7))
#define DATA_HI_MASK (BITV(TFT_D4 - 32) | BITV(TFT_D5 - 32))
#define WR_MASK      BITV(TFT_WR)
#define DC_MASK      BITV(TFT_DC)

#define WR_PAUSE()

static uint32_t loT[256];
static uint32_t hiT[256];

void buildBusTables()
{
  for (int v = 0; v < 256; v++)
  {
    uint32_t lo = 0, hi = 0;
    if (v & 0x01) lo |= BITV(TFT_D0);
    if (v & 0x02) lo |= BITV(TFT_D1);
    if (v & 0x04) lo |= BITV(TFT_D2);
    if (v & 0x08) lo |= BITV(TFT_D3);
    if (v & 0x10) hi |= BITV(TFT_D4 - 32);
    if (v & 0x20) hi |= BITV(TFT_D5 - 32);
    if (v & 0x40) lo |= BITV(TFT_D6);
    if (v & 0x80) lo |= BITV(TFT_D7);
    loT[v] = lo;
    hiT[v] = hi;
  }
}

#define PUT_MASKS(lo, hi)                                  \
  {                                                        \
    GPIO.out_w1tc = DATA_LO_MASK | WR_MASK;                \
    GPIO.out1_w1tc.val = DATA_HI_MASK;                     \
    GPIO.out_w1ts = (lo);                                  \
    GPIO.out1_w1ts.val = (hi);                             \
    WR_PAUSE();                                            \
    GPIO.out_w1ts = WR_MASK;                               \
  }

static inline void IRAM_ATTR write8(uint8_t d)
{
  PUT_MASKS(loT[d], hiT[d]);
}

void writeCommand(uint8_t cmd)
{
  GPIO.out_w1tc = DC_MASK;
  write8(cmd);
  GPIO.out_w1ts = DC_MASK;
}

void writeData(uint8_t data)
{
  write8(data);
}


// ============================================================
// ILI9488 INIT  (unchanged)
// ============================================================

void initILI9488()
{
  digitalWrite(TFT_RST, HIGH);
  delay(20);
  digitalWrite(TFT_RST, LOW);
  delay(20);
  digitalWrite(TFT_RST, HIGH);
  delay(150);

  writeCommand(0x01);
  delay(150);

  writeCommand(0xE0);
  uint8_t gammaP[] = {0x00,0x03,0x09,0x08,0x16,0x0A,0x3F,0x78,
                       0x4C,0x09,0x0A,0x08,0x16,0x1A,0x0F};
  for (int i = 0; i < 15; i++) writeData(gammaP[i]);

  writeCommand(0xE1);
  uint8_t gammaN[] = {0x00,0x16,0x19,0x03,0x0F,0x05,0x32,0x45,
                       0x46,0x04,0x0E,0x0D,0x35,0x37,0x0F};
  for (int i = 0; i < 15; i++) writeData(gammaN[i]);

  writeCommand(0xC0); writeData(0x17); writeData(0x15);
  writeCommand(0xC1); writeData(0x41);
  writeCommand(0xC5); writeData(0x00); writeData(0x12); writeData(0x80);

  writeCommand(0x36); writeData(0x28);
  writeCommand(0x3A); writeData(0x66);
  writeCommand(0xB0); writeData(0x00);
  writeCommand(0xB1); writeData(0xA0);
  writeCommand(0x20);

  writeCommand(0x11); delay(150);
  writeCommand(0x29); delay(50);
}


// ============================================================
// WINDOW / PIXEL / FILL PRIMITIVES  (unchanged)
// ============================================================

void setWindow(uint16_t x0, uint16_t y0, uint16_t x1, uint16_t y1)
{
  writeCommand(0x2A);
  write8(x0 >> 8); write8(x0 & 0xFF);
  write8(x1 >> 8); write8(x1 & 0xFF);

  writeCommand(0x2B);
  write8(y0 >> 8); write8(y0 & 0xFF);
  write8(y1 >> 8); write8(y1 & 0xFF);

  writeCommand(0x2C);
}

// NOTE: the panel needs R and G swapped - bytes go out as G, R, B
void drawPixel(int x, int y, uint8_t r, uint8_t g, uint8_t b)
{
  if (x < 0 || x >= SCREEN_W || y < 0 || y >= SCREEN_H) return;
  setWindow(x, y, x, y);
  write8(g); write8(r); write8(b);
}

static void streamSolid(uint32_t pixels, uint8_t r, uint8_t g, uint8_t b)
{
  uint32_t l0 = loT[g], h0 = hiT[g];
  uint32_t l1 = loT[r], h1 = hiT[r];
  uint32_t l2 = loT[b], h2 = hiT[b];

  for (uint32_t i = 0; i < pixels; i++)
  {
    PUT_MASKS(l0, h0);
    PUT_MASKS(l1, h1);
    PUT_MASKS(l2, h2);
  }
}

void fillScreen(uint8_t r, uint8_t g, uint8_t b)
{
  setWindow(0, 0, SCREEN_W - 1, SCREEN_H - 1);
  streamSolid((uint32_t)SCREEN_W * SCREEN_H, r, g, b);
}

void fillRect(int x, int y, int w, int h, uint8_t r, uint8_t g, uint8_t b)
{
  if (x < 0) { w += x; x = 0; }
  if (y < 0) { h += y; y = 0; }
  if (x + w > SCREEN_W) w = SCREEN_W - x;
  if (y + h > SCREEN_H) h = SCREEN_H - y;
  if (w <= 0 || h <= 0) return;

  setWindow(x, y, x + w - 1, y + h - 1);
  streamSolid((uint32_t)w * h, r, g, b);
}

void drawRect(int x, int y, int w, int h, uint8_t r, uint8_t g, uint8_t b)
{
  fillRect(x, y, w, 2, r, g, b);
  fillRect(x, y + h - 2, w, 2, r, g, b);
  fillRect(x, y, 2, h, r, g, b);
  fillRect(x + w - 2, y, 2, h, r, g, b);
}


// ============================================================
// CIRCLE / ARC / LINE PRIMITIVES
// (arc steps are now 0.5 deg so arcs are solid, no dotted gaps)
// ============================================================

void fillCircle(int cx, int cy, int rad, uint8_t r, uint8_t g, uint8_t b)
{
  for (int yy = -rad; yy <= rad; yy++)
  {
    int dx = (int)sqrt((float)(rad * rad - yy * yy));
    fillRect(cx - dx, cy + yy, dx * 2 + 1, 1, r, g, b);
  }
}

void drawCircleOutline(int cx, int cy, int rad, int thickness,
                        uint8_t r, uint8_t g, uint8_t b)
{
  for (int rr = rad - thickness + 1; rr <= rad; rr++)
    for (float a = 0; a < 360; a += 1.0)
    {
      float rad_a = a * 3.14159265 / 180.0;
      drawPixel(cx + (int)(rr * cos(rad_a)), cy + (int)(rr * sin(rad_a)), r, g, b);
    }
}

void drawArc(int cx, int cy, int rad, int thickness,
             float startDeg, float endDeg, uint8_t r, uint8_t g, uint8_t b)
{
  for (int rr = rad - thickness + 1; rr <= rad; rr++)
    for (float a = startDeg; a <= endDeg; a += 0.5)
    {
      float rad_a = a * 3.14159265 / 180.0;
      drawPixel(cx + (int)(rr * cos(rad_a)), cy + (int)(rr * sin(rad_a)), r, g, b);
    }
}

void drawArcGradient(int cx, int cy, int rad, int thickness,
                      float startDeg, float endDeg,
                      uint8_t r1, uint8_t g1, uint8_t b1,
                      uint8_t r2, uint8_t g2, uint8_t b2)
{
  float span = endDeg - startDeg;
  if (span <= 0) return;

  for (float a = startDeg; a <= endDeg; a += 1.0)
  {
    float t = (a - startDeg) / span;
    uint8_t r = r1 + (r2 - r1) * t;
    uint8_t g = g1 + (g2 - g1) * t;
    uint8_t b = b1 + (b2 - b1) * t;

    float rad_a = a * 3.14159265 / 180.0;
    for (int rr = rad - thickness + 1; rr <= rad; rr++)
      drawPixel(cx + (int)(rr * cos(rad_a)), cy + (int)(rr * sin(rad_a)), r, g, b);
  }
}

void drawGaugeSegment(int cx, int cy, int rad, int thickness, float fromDeg, float toDeg)
{
  for (float a = fromDeg; a <= toDeg; a += 0.5)
  {
    float t = (a + 225.0) / 270.0;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    uint8_t r = LINE_R + (ACCENT2_R - LINE_R) * t;
    uint8_t g = LINE_G + (ACCENT2_G - LINE_G) * t;
    uint8_t b = LINE_B + (ACCENT2_B - LINE_B) * t;

    float rad_a = a * 3.14159265 / 180.0;
    float c = cos(rad_a), s = sin(rad_a);
    for (int rr = rad - thickness + 1; rr <= rad; rr++)
      drawPixel(cx + (int)(rr * c), cy + (int)(rr * s), r, g, b);
  }
}

void drawLine(int x0, int y0, int x1, int y1, uint8_t r, uint8_t g, uint8_t b)
{
  int dx = abs(x1 - x0), sx = x0 < x1 ? 1 : -1;
  int dy = -abs(y1 - y0), sy = y0 < y1 ? 1 : -1;
  int err = dx + dy, e2;

  while (true)
  {
    drawPixel(x0, y0, r, g, b);
    if (x0 == x1 && y0 == y1) break;
    e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}


// ============================================================
// FONT: 5x7  (0-9, A-Z, : % . - + < _  and NEW: / ( ) > = )
// scale 1 is now drawn at 1.5x (8x11 px, 9 px advance)
// ============================================================

static const uint8_t FONT[][5] = {
  {0x3E,0x51,0x49,0x45,0x3E}, // 0
  {0x00,0x42,0x7F,0x40,0x00}, // 1
  {0x42,0x61,0x51,0x49,0x46}, // 2
  {0x21,0x41,0x45,0x4B,0x31}, // 3
  {0x18,0x14,0x12,0x7F,0x10}, // 4
  {0x27,0x45,0x45,0x45,0x39}, // 5
  {0x3C,0x4A,0x49,0x49,0x30}, // 6
  {0x01,0x71,0x09,0x05,0x03}, // 7
  {0x36,0x49,0x49,0x49,0x36}, // 8
  {0x06,0x49,0x49,0x29,0x1E}, // 9
  {0x7E,0x11,0x11,0x11,0x7E}, // A
  {0x7F,0x49,0x49,0x49,0x36}, // B
  {0x3E,0x41,0x41,0x41,0x22}, // C
  {0x7F,0x41,0x41,0x22,0x1C}, // D
  {0x7F,0x49,0x49,0x49,0x41}, // E
  {0x7F,0x09,0x09,0x09,0x01}, // F
  {0x3E,0x41,0x49,0x49,0x7A}, // G
  {0x7F,0x08,0x08,0x08,0x7F}, // H
  {0x00,0x41,0x7F,0x41,0x00}, // I
  {0x20,0x40,0x41,0x3F,0x01}, // J
  {0x7F,0x08,0x14,0x22,0x41}, // K
  {0x7F,0x40,0x40,0x40,0x40}, // L
  {0x7F,0x02,0x0C,0x02,0x7F}, // M
  {0x7F,0x04,0x08,0x10,0x7F}, // N
  {0x3E,0x41,0x41,0x41,0x3E}, // O
  {0x7F,0x09,0x09,0x09,0x06}, // P
  {0x3E,0x41,0x51,0x21,0x5E}, // Q
  {0x7F,0x09,0x19,0x29,0x46}, // R
  {0x46,0x49,0x49,0x49,0x31}, // S
  {0x01,0x01,0x7F,0x01,0x01}, // T
  {0x3F,0x40,0x40,0x40,0x3F}, // U
  {0x1F,0x20,0x40,0x20,0x1F}, // V
  {0x3F,0x40,0x38,0x40,0x3F}, // W
  {0x63,0x14,0x08,0x14,0x63}, // X
  {0x07,0x08,0x70,0x08,0x07}, // Y
  {0x61,0x51,0x49,0x45,0x43}, // Z
  {0x00,0x36,0x36,0x00,0x00}, // : (36)
  {0x23,0x13,0x08,0x64,0x62}, // % (37)
  {0x00,0x60,0x60,0x00,0x00}, // . (38)
  {0x08,0x08,0x08,0x08,0x08}, // - (39)
  {0x08,0x08,0x3E,0x08,0x08}, // + (40)
  {0x08,0x14,0x22,0x41,0x00}, // < (41)
  {0x40,0x40,0x40,0x40,0x40}, // _ (42)
  {0x20,0x10,0x08,0x04,0x02}, // / (43)
  {0x00,0x1C,0x22,0x41,0x00}, // ( (44)
  {0x00,0x41,0x22,0x1C,0x00}, // ) (45)
  {0x00,0x41,0x22,0x14,0x08}, // > (46)
  {0x14,0x14,0x14,0x14,0x14}  // = (47)
};

int glyphIndex(char c)
{
  if (c >= '0' && c <= '9') return c - '0';
  if (c >= 'a' && c <= 'z') c = c - 'a' + 'A';
  if (c >= 'A' && c <= 'Z') return 10 + (c - 'A');
  switch (c)
  {
    case ':': return 36;
    case '%': return 37;
    case '.': return 38;
    case '-': return 39;
    case '+': return 40;
    case '<': return 41;
    case '_': return 42;
    case '/': return 43;
    case '(': return 44;
    case ')': return 45;
    case '>': return 46;
    case '=': return 47;
  }
  return -1;
}

void drawChar(char c, int x, int y, int scale, uint8_t r, uint8_t g, uint8_t b)
{
  int gi = glyphIndex(c);
  if (gi < 0) return;
  const uint8_t *p = FONT[gi];

  if (scale == 1)      // 1.5x text
  {
    static const uint8_t CX[6] = {0, 2, 3, 5, 6, 8};
    static const uint8_t RY[8] = {0, 2, 3, 5, 6, 8, 9, 11};
    for (int col = 0; col < 5; col++)
    {
      int row = 0;
      while (row < 7)
      {
        if (p[col] & (1 << row))
        {
          int start = row;
          while (row < 7 && (p[col] & (1 << row))) row++;
          fillRect(x + CX[col], y + RY[start], CX[col + 1] - CX[col], RY[row] - RY[start], r, g, b);
        }
        else row++;
      }
    }
    return;
  }

  for (int col = 0; col < 5; col++)
  {
    int row = 0;
    while (row < 7)
    {
      if (p[col] & (1 << row))
      {
        int start = row;
        while (row < 7 && (p[col] & (1 << row))) row++;
        fillRect(x + col * scale, y + start * scale, scale, (row - start) * scale, r, g, b);
      }
      else row++;
    }
  }
}

void drawText(const char *text, int x, int y, int scale, uint8_t r, uint8_t g, uint8_t b)
{
  int adv = (scale == 1) ? 9 : 6 * scale;
  while (*text)
  {
    drawChar(*text, x, y, scale, r, g, b);
    x += adv;
    text++;
  }
}

void drawIntPadded(int value, int digits, int x, int y, int scale,
                    uint8_t r, uint8_t g, uint8_t b)
{
  char buf[12], fmt[8];
  sprintf(fmt, "%%0%dd", digits);
  sprintf(buf, fmt, value);
  drawText(buf, x, y, scale, r, g, b);
}


// ============================================================
// BUTTON HELPERS
// ============================================================

void drawButton(int x, int y, int w, int h,
                 uint8_t fillR, uint8_t fillG, uint8_t fillB,
                 uint8_t bordR, uint8_t bordG, uint8_t bordB,
                 const char *label, int textScale)
{
  fillRect(x, y, w, h, fillR, fillG, fillB);
  drawRect(x, y, w, h, bordR, bordG, bordB);
  if (w > 12 && h > 12)      // soft highlight along the top edge
    fillRect(x + 2, y + 2, w - 4, 1,
             (uint8_t)min(255, fillR + 45), (uint8_t)min(255, fillG + 45), (uint8_t)min(255, fillB + 45));

  int textW = strlen(label) * ((textScale == 1) ? 9 : 6 * textScale);
  int tx = x + (w - textW) / 2;
  int ty = y + (h - 7 * textScale) / 2;
  drawText(label, tx, ty, textScale, WHITE_R, WHITE_G, WHITE_B);
}

void flashButton(int x, int y, int w, int h,
                  uint8_t flashR, uint8_t flashG, uint8_t flashB)
{
  fillRect(x, y, w, h, flashR, flashG, flashB);
  delay(12);          // short: taps are queued by the touch task, so nothing is lost
}


// ============================================================
// TOUCH  (unchanged)
// ============================================================

uint16_t readTouch(uint8_t command)
{
  digitalWrite(T_CS, LOW);
  touchSPI.beginTransaction(SPISettings(2500000, MSBFIRST, SPI_MODE0));
  touchSPI.transfer(command);
  uint16_t value = touchSPI.transfer16(0x0000);
  touchSPI.endTransaction();
  digitalWrite(T_CS, HIGH);
  return value >> 3;
}

static uint16_t median5(uint16_t *a)
{
  for (int i = 1; i < 5; i++)
  {
    uint16_t v = a[i];
    int j = i - 1;
    while (j >= 0 && a[j] > v) { a[j + 1] = a[j]; j--; }
    a[j + 1] = v;
  }
  return a[2];
}

bool getTouch(int &x, int &y)
{
  int z1 = readTouch(0xB1);
  int z2 = readTouch(0xC1);
  if (z1 + 4095 - z2 < Z_THRESHOLD) return false;

  delay(4);
  readTouch(0xD0);
  readTouch(0x90);

  uint16_t xs[5], ys[5];

  readTouch(0xD0);
  for (int i = 0; i < 5; i++) xs[i] = readTouch(0xD0);

  readTouch(0x90);
  for (int i = 0; i < 5; i++) ys[i] = readTouch(0x90);

  uint16_t xMin = xs[0], xMax = xs[0], yMin = ys[0], yMax = ys[0];
  for (int i = 1; i < 5; i++)
  {
    if (xs[i] < xMin) xMin = xs[i];
    if (xs[i] > xMax) xMax = xs[i];
    if (ys[i] < yMin) yMin = ys[i];
    if (ys[i] > yMax) yMax = ys[i];
  }

  if ((xMax - xMin) > 120 || (yMax - yMin) > 120) return false;

  uint16_t rawX = median5(xs);
  uint16_t rawY = median5(ys);

  if (rawX < 50 || rawX > 4050 || rawY < 50 || rawY > 4050) return false;

  z1 = readTouch(0xB1);
  z2 = readTouch(0xC1);
  if (z1 + 4095 - z2 < Z_THRESHOLD) return false;

  float fx = calA * rawX + calB * rawY + calC;
  float fy = calD * rawX + calE * rawY + calF;

  x = constrain((int)lroundf(fx), 0, SCREEN_W - 1);
  y = constrain((int)lroundf(fy), 0, SCREEN_H - 1);

#ifdef TOUCH_RAW_DEBUG
  Serial.printf("rawX=%u rawY=%u -> x=%d y=%d\n", rawX, rawY, x, y);
#endif

  return true;
}

bool inside(int x, int y, int bx, int by, int bw, int bh)
{
  return (x >= bx && x <= bx + bw && y >= by && y <= by + bh);
}


// ============================================================
// APP STATE
// ============================================================

enum Screen {
  SCR_BOOT, SCR_HOME, SCR_MENU, SCR_STAGE_EDIT, SCR_KEYPAD,
  SCR_VAC, SCR_SETTINGS, SCR_DISPENSE, SCR_CALIB,
  SCR_RUN, SCR_COMPLETE, SCR_SHUTDOWN, SCR_SLEEP
};
Screen currentScreen = SCR_BOOT;

#define MAX_STAGES 4

struct Stage {
  int rpm;
  int rampSec;
  int durationSec;
  int dispenseAtSec;     // -1 = no dispense this stage
  int dispenseTenths;    // dispense volume in 0.1 ml units (max 200)
};

Stage stages[MAX_STAGES] = {
  { 500,  2,  5,  2, 10 },
  { 3000, 3, 20, -1,  0 },
  { 0, 0, 0, -1, 0 },
  { 0, 0, 0, -1, 0 }
};
int stageCount = 2;

// Time values are stored internally in seconds for the existing slave protocol.
// This switch changes stage-entry/display units only; it does not change pin or motor logic.
bool stageTimeInMinutes = false;

int timeUnitScale() { return stageTimeInMinutes ? 60 : 1; }
const char* timeUnitShort() { return stageTimeInMinutes ? "m" : "s"; }
const char* timeUnitLong()  { return stageTimeInMinutes ? "MIN" : "SEC"; }
int secondsToDisplayUnits(int seconds)
{
  if (seconds <= 0) return 0;
  return stageTimeInMinutes ? (seconds + 30) / 60 : seconds;
}
int displayUnitsToSeconds(int value)
{
  long result = (long)max(0, value) * timeUnitScale();
  if (result > 2147483647L) result = 2147483647L;
  return (int)result;
}
void formatStageTime(int seconds, char *out, size_t outSize)
{
  if (!stageTimeInMinutes)
  {
    snprintf(out, outSize, "%d", max(0, seconds));
    return;
  }
  // Show tenths of a minute when a stored value is not an exact minute,
  // so changing display units never silently changes the recipe.
  unsigned long tenths = ((unsigned long)max(0, seconds) * 10UL + 30UL) / 60UL;
  if ((seconds % 60) == 0)
    snprintf(out, outSize, "%lu", tenths / 10UL);
  else
    snprintf(out, outSize, "%lu.%lu", tenths / 10UL, tenths % 10UL);
}
void drawStageTime(int seconds, int x, int y, int scale,
                   uint8_t r, uint8_t g, uint8_t b)
{
  if (!stageTimeInMinutes)
    drawIntPadded(max(0, seconds), 3, x, y, scale, r, g, b);
  else
  {
    char value[16];
    formatStageTime(seconds, value, sizeof(value));
    drawText(value, x, y, scale, r, g, b);
  }
}
unsigned long totalRecipeDurationSeconds()
{
  unsigned long total = 0;
  for (int i = 0; i < stageCount; i++)
    if (stages[i].durationSec > 0) total += (unsigned long)stages[i].durationSec;
  return total;
}

// MUST be identical on master and slave
uint32_t recipeHash()
{
  uint32_t h = (uint32_t)stageCount;
  for (int i = 0; i < stageCount; i++)
  {
    h = h * 31u + (uint32_t)stages[i].rpm;
    h = h * 31u + (uint32_t)stages[i].rampSec;
    h = h * 31u + (uint32_t)stages[i].durationSec;
    h = h * 31u + (uint32_t)(stages[i].dispenseAtSec + 1);
    h = h * 31u + (uint32_t)stages[i].dispenseTenths;
  }
  return h;
}

// ---- telemetry received from the slave ----
struct Telemetry {
  int state = 0;        // 0 idle, 1 run, 2 manual, 3 stopping
  int stage = 0;
  int rpm = 0;          // MEASURED rpm (TCRT5000)
  int tgt = 0;
  int rem = 0;
  int vac = 0;
  int ang = 0;
  int disp = 0;
  int dsec = 0;         // dispense time left, 0.1 s
  int end = 0;          // 1 finished, 2 stopped by user
  int man = 1000;
  int encPos = 0;       // cumulative encoder counter
  int btnSeq = 0;       // button event counter
  int btnType = 0;      // 1 short, 2 long
  int calSpeed = 56;    // display speed 1..100; slave maps to 20..2 ms
  int calSec = 48;      // seconds for 1 ml, 0.1 s units
  uint32_t rv = 0;
  unsigned long lastMs = 0;
  bool valid = false;
  bool fresh = false;
} tel;

bool linkOK() { return tel.valid && (millis() - tel.lastMs) < 1000; }

portMUX_TYPE telMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint32_t telSeq = 0;      // +1 for every telemetry frame the link task commits

// knob state, written by the link task the moment a K (or TEL) frame arrives
volatile int      knobPos = 0;
volatile int      knobBtnSeq = 0;
volatile int      knobBtnType = 0;
volatile bool     knobValid = false;
volatile uint32_t knobSeq = 0;

// ---- run state ----
bool running = false;
bool runManual = false;
int currentRPM = 0;
unsigned long lastGraphUpdate = 0;
unsigned long lastDynamicUpdate = 0;
unsigned long sessionRuntimeSec = 0;
unsigned long runtimeAccumStart = 0;
unsigned long completeScreenStart = 0;

// Larger live chart. The horizontal range follows the recipe duration and the
// selected stage time unit; long sessions roll the graph instead of overflowing.
#define GRAPH_X 38
#define GRAPH_Y 253
#define GRAPH_W 432
#define GRAPH_H 45

int gaugeMax = 3000;          // gauge/graph full-scale, follows the recipe
int peakTarget = 0;
int graphPrevX = -1, graphPrevY = -1;
int graphPrevTargetY = -1;
int graphPeakRPM = 0;            // highest measured RPM in this run
int graphRangeUnits = 40;        // horizontal scale in selected units
unsigned long graphRangeSeconds = 40;
unsigned long graphLastCycle = 0;
float gaugeDrawnDeg = -225;
int lastShownRPM = -1;
int lastShownTgt = -1;
int lastInfoKey = -1;
int lastHdrKey = -1;
int prevDisp = 0;
int spinA = 0;
bool spinDrawn = false;

// ---- home ----
unsigned long stopPressStart = 0;
bool stopHeld = false;
unsigned long lastHoldBarUpdate = 0;
unsigned long lastPulse = 0;
bool pulseState = false;
int homeRpmShown = -1, homeVacKey = -1, homeLinkKey = -1;

// ---- editing ----
int editingStageIndex = -1;
int stageFocus = 0;           // row the encoder edits on the stage screen

enum EditField { FIELD_RPM, FIELD_RAMP, FIELD_DURATION, FIELD_DISP_AT, FIELD_DISP_VOL,
                 FIELD_MANUAL, FIELD_DISP_ML, FIELD_CAL_SPEED, FIELD_CAL_SEC };
EditField editingField;

char keypadBuffer[7] = "";
int keypadLen = 0;

int manualRpmUi = 1000;
int lastTelMan = -1;
int dispMlUi = 1;             // liquid dispensing volume 1..20 ml
int calSpeedUi = 56;          // display speed 1..100; slave maps to 20..2 ms
int calSecUi = 48;
int calFocus = 0;             // encoder focus on the calibration screen

// ---- encoder events from the slave ----
bool encInit = false;
int lastEncPos = 0;
int lastBtnSeq = 0;

// forward declarations
void startRun();
void drawHomeScreen();
void drawMenuScreen();
void drawStageEditScreen();
void drawKeypadScreen();
void drawVacScreen();
void drawSettingsScreen();
void drawDispenseScreen();
void drawCalibScreen();
void drawCompleteScreen();
void drawRunScreenStatic();
void enterRunScreen(bool manual);
int vacShown();
int angShown();
void updateHomeLive();
const char* encName(int e);


// ============================================================
// LINK PROTOCOL   $PAYLOAD*HH\n   (HH = XOR of payload, hex)
//
//  master -> slave                      slave -> master
//   RCP,n,{rpm,ramp,dur,dispAt,tenths}   TEL,state,stage,rpm,tgt,rem,vac,angle,
//   GO,<recipeHash>                          disp,dsec,rv,end,man,encPos,btnSeq,
//   MAN,<rpm>                                btnType,calSpeed,calSec
//   STP
//   VAC,<0|1>      VSV,<0..180>
//   DSP,<dir>,<tenths>    DSX
//   CAL,<speedValue>,<secTenths>    CTS,<speedValue>,<secTenths>
// ============================================================

uint8_t xorSum(const char *s)
{
  uint8_t c = 0;
  while (*s) c ^= (uint8_t)*s++;
  return c;
}

void sendCmd(const char *payload)
{
  char out[200];
  int n = snprintf(out, sizeof(out), "$%s*%02X\n", payload, xorSum(payload));
  LINK.write((const uint8_t *)out, n);
}

int splitFields(char *s, char **f, int maxF)
{
  int n = 0;
  f[n++] = s;
  while (*s && n < maxF)
  {
    if (*s == ',') { *s = 0; f[n++] = s + 1; }
    s++;
  }
  return n;
}

void handleLinkLine(char *line)
{
  if (line[0] != '$') return;
  char *star = strrchr(line, '*');
  if (!star) return;
  *star = 0;
  uint8_t rx = (uint8_t)strtol(star + 1, NULL, 16);
  char *payload = line + 1;
  if (xorSum(payload) != rx) return;

  char *f[24];
  int n = splitFields(payload, f, 24);

  if (!strcmp(f[0], "TEL") && n >= 18)
  {
    Telemetry t;
    t.state    = atoi(f[1]);
    t.stage    = atoi(f[2]);
    t.rpm      = atoi(f[3]);
    t.tgt      = atoi(f[4]);
    t.rem      = atoi(f[5]);
    t.vac      = atoi(f[6]);
    t.ang      = atoi(f[7]);
    t.disp     = atoi(f[8]);
    t.dsec     = atoi(f[9]);
    t.rv       = (uint32_t)strtoul(f[10], NULL, 10);
    t.end      = atoi(f[11]);
    t.man      = atoi(f[12]);
    t.encPos   = atoi(f[13]);
    t.btnSeq   = atoi(f[14]);
    t.btnType  = atoi(f[15]);
    t.calSpeed = atoi(f[16]);
    t.calSec   = atoi(f[17]);
    t.lastMs   = millis();
    t.valid    = true;

    portENTER_CRITICAL(&telMux);       // commit the whole frame at once
    tel = t;
    telSeq = telSeq + 1;
    knobPos = t.encPos; knobBtnSeq = t.btnSeq; knobBtnType = t.btnType;
    knobValid = true; knobSeq = knobSeq + 1;
    portEXIT_CRITICAL(&telMux);
  }
  else if (!strcmp(f[0], "K") && n >= 4)      // tiny knob frame
  {
    int p = atoi(f[1]), bs = atoi(f[2]), bt = atoi(f[3]);
    portENTER_CRITICAL(&telMux);
    knobPos = p; knobBtnSeq = bs; knobBtnType = bt;
    knobValid = true; knobSeq = knobSeq + 1;
    portEXIT_CRITICAL(&telMux);
  }
}

void linkPoll()
{
  static char buf[200];
  static uint8_t n = 0;
  while (LINK.available())
  {
    char c = LINK.read();
    if (c == '\n')
    {
      buf[n] = 0;
      if (n > 0) handleLinkLine(buf);
      n = 0;
    }
    else if (c != '\r')
    {
      if (n < sizeof(buf) - 1) buf[n++] = c;
      else n = 0;
    }
  }
}

void sendRecipe()
{
  char b[180];
  int p = sprintf(b, "RCP,%d", stageCount);
  for (int i = 0; i < stageCount; i++)
    p += sprintf(b + p, ",%d,%d,%d,%d,%d", stages[i].rpm, stages[i].rampSec,
                 stages[i].durationSec, stages[i].dispenseAtSec, stages[i].dispenseTenths);
  sendCmd(b);
}

// ---- run commands: one pending slot, retried until the slave confirms ----
enum Pend { P_NONE, P_GO, P_MAN, P_STP };
Pend pend = P_NONE;
int pendArg = 0;
unsigned long pendLast = 0;
uint8_t pendTries = 0;

void pendSendNow()
{
  char b[40];
  switch (pend)
  {
    case P_GO:
      if (tel.valid && tel.rv != recipeHash()) sendRecipe();
      sprintf(b, "GO,%lu", (unsigned long)recipeHash());
      sendCmd(b);
      break;
    case P_MAN:
      sprintf(b, "MAN,%d", pendArg);
      sendCmd(b);
      break;
    case P_STP:
      sendCmd("STP");
      break;
    default: return;
  }
  pendLast = millis();
  pendTries++;
}

void startPending(int p, int arg)
{
  pend = (Pend)p;
  pendArg = arg;
  pendTries = 0;
  pendSendNow();
}

bool pendAcked()
{
  if (!tel.valid) return false;
  switch (pend)
  {
    case P_GO:  return tel.state == 1;
    case P_MAN: return tel.state == 2 && tel.man == pendArg;
    case P_STP: return tel.state == 0 || tel.state == 3;
    default:    return true;
  }
}

void pendService()
{
  if (pend == P_NONE) return;
  if (pendAcked()) { pend = P_NONE; return; }
  if (millis() - pendLast > 300)
  {
    if (pendTries >= 6) pend = P_NONE;
    else pendSendNow();
  }
}

// ---- vacuum / calibration values: sent until the slave's telemetry agrees ----
struct SyncVal { int want; bool dirty; uint8_t tries; unsigned long last; };
SyncVal svVac = { 0, false, 0, 0 };
SyncVal svAng = { 0, false, 0, 0 };

int calWantSpeed = 88, calWantSec = 48;
bool calDirty = false;
uint8_t calTries = 0;
unsigned long calLast = 0;

int vacShown() { return svVac.dirty ? svVac.want : tel.vac; }
int angShown() { return svAng.dirty ? svAng.want : tel.ang; }
int calSpeedShown() { return calDirty ? calWantSpeed : tel.calSpeed; }
int calSecShown()   { return calDirty ? calWantSec : tel.calSec; }

void setVacuum(bool on)
{
  svVac.want = on ? 1 : 0; svVac.dirty = true; svVac.tries = 0; svVac.last = 0;
}
void setVacAngle(int a)
{
  svAng.want = constrain(a, 0, 180); svAng.dirty = true; svAng.tries = 0; svAng.last = 0;
}
void setCalibration(int speed, int s)
{
  calWantSpeed = constrain(speed, 1, 100); calWantSec = s; calDirty = true; calTries = 0; calLast = 0;
}

void syncService()
{
  if (!tel.valid) return;
  char b[32];

  if (svVac.dirty)
  {
    if (tel.vac == svVac.want) svVac.dirty = false;
    else if (millis() - svVac.last > 250)
    {
      if (svVac.tries++ >= 6) svVac.dirty = false;
      else { sprintf(b, "VAC,%d", svVac.want); sendCmd(b); svVac.last = millis(); }
    }
  }
  if (svAng.dirty)
  {
    if (tel.ang == svAng.want) svAng.dirty = false;
    else if (millis() - svAng.last > 250)
    {
      if (svAng.tries++ >= 6) svAng.dirty = false;
      else { sprintf(b, "VSV,%d", svAng.want); sendCmd(b); svAng.last = millis(); }
    }
  }
  if (calDirty)
  {
    if (tel.calSpeed == calWantSpeed && tel.calSec == calWantSec) calDirty = false;
    else if (millis() - calLast > 300)
    {
      if (calTries++ >= 6) calDirty = false;
      else { sprintf(b, "CAL,%d,%d", calWantSpeed, calWantSec); sendCmd(b); calLast = millis(); }
    }
  }
}

// keep the slave's recipe equal to ours whenever it is idle
void recipeSyncService()
{
  static unsigned long lastSend = 0;
  if (!tel.valid || pend != P_NONE || tel.state != 0) return;
  if (tel.rv != recipeHash() && millis() - lastSend > 400)
  {
    lastSend = millis();
    sendRecipe();
  }
}

void sendDispense(int dir, int tenths)
{
  char b[32];
  sprintf(b, "DSP,%d,%d", dir, tenths);
  sendCmd(b);
}

void sendDispenseStop() { sendCmd("DSX"); }

void sendTestShot(int speedValue, int secTenths)
{
  char b[32];
  sprintf(b, "CTS,%d,%d", speedValue, secTenths);
  sendCmd(b);
}

// every encoder detent changes a value by exactly one step;
// only an extremely fast spin (5+ detents in one update) is multiplied
#define ENC_STEP_RPM   100      // RPM per detent
#define ENC_STEP_ANGLE 5        // vacuum servo degrees per detent
// knob acceleration is based on turning SPEED (the knob is now read per click, not per telemetry batch)
#define KNOB_ACCEL_GAP_MS 60     // clicks closer together than this count as one fast burst
#define KNOB_ACCEL_COUNT  5      // clicks in a burst before x5 kicks in
uint32_t knobLastMs = 0;
int knobBurst = 0;
void knobNote(int d)
{
  uint32_t now = millis();
  if (now - knobLastMs > KNOB_ACCEL_GAP_MS) knobBurst = 0;
  knobBurst += abs(d);
  knobLastMs = now;
}
int accel(int d) { return (abs(d) >= 5 || knobBurst >= KNOB_ACCEL_COUNT) ? 5 : 1; }


// ============================================================
// UI HELPERS (gradient bars, headers, panels)
// ============================================================

void drawGradLine(int y)
{
  for (int i = 0; i < 30; i++)
  {
    float t = i / 29.0f;
    uint8_t r = LINE_R + (ACCENT2_R - LINE_R) * t;
    uint8_t g = LINE_G + (ACCENT2_G - LINE_G) * t;
    uint8_t b = LINE_B + (ACCENT2_B - LINE_B) * t;
    fillRect(i * 16, y, 16, 2, r, g, b);
  }
}

// header bar: 50 px tall so the buttons inside can be big (40 px)
void drawHeader(const char *title, int titleX)
{
  fillRect(0, 0, 480, 50, PANEL_R, PANEL_G, PANEL_B);
  drawGradLine(50);
  drawText(title, titleX, 19, 2, PEACH_R, PEACH_G, PEACH_B);
}

void drawBackButton(const char *label)
{
  drawButton(6, 6, 96, 40, PANEL_R, PANEL_G, PANEL_B, GREY_R, GREY_G, GREY_B, label, 2);
}

bool inBack(int x, int y) { return inside(x, y, 6, 6, 96, 40); }

void drawCorners(int x, int y, int w, int h, uint8_t r, uint8_t g, uint8_t b)
{
  const int L = 14;
  fillRect(x, y, L, 3, r, g, b);               fillRect(x, y, 3, L, r, g, b);
  fillRect(x + w - L, y, L, 3, r, g, b);       fillRect(x + w - 3, y, 3, L, r, g, b);
  fillRect(x, y + h - 3, L, 3, r, g, b);       fillRect(x, y + h - L, 3, L, r, g, b);
  fillRect(x + w - L, y + h - 3, L, 3, r, g, b); fillRect(x + w - 3, y + h - L, 3, L, r, g, b);
}

void drawPanel(int x, int y, int w, int h, bool accent)
{
  fillRect(x, y, w, h, PANEL_R, PANEL_G, PANEL_B);
  drawRect(x, y, w, h, BORDER_R, BORDER_G, BORDER_B);
  if (accent) drawCorners(x, y, w, h, ACCENT2_R, ACCENT2_G, ACCENT2_B);
}

const char* encName(int e)
{
  if (e == 1) return "VAC";
  if (e == 2) return "RECIPE";
  return "RPM";
}

void redrawCurrent()
{
  if (currentScreen == SCR_HOME) drawHomeScreen();
  else if (currentScreen == SCR_MENU) drawMenuScreen();
  else if (currentScreen == SCR_SETTINGS) drawSettingsScreen();
  else if (currentScreen == SCR_DISPENSE) drawDispenseScreen();
  else if (currentScreen == SCR_CALIB) drawCalibScreen();
  else if (currentScreen == SCR_VAC) drawVacScreen();
}

bool toastActive = false;
unsigned long toastUntil = 0;

// non-blocking: the box stays for ~1 s (or until the next tap), the loop keeps running
void toast(const char *msg)
{
  int w = strlen(msg) * 12 + 40;
  int x = (SCREEN_W - w) / 2;
  fillRect(x, 130, w, 60, 80, 34, 44);
  drawRect(x, 130, w, 60, RED_R, RED_G, RED_B);
  drawText(msg, x + 20, 153, 2, WHITE_R, WHITE_G, WHITE_B);
  toastActive = true;
  toastUntil = millis() + 900;
}


// ============================================================
// BOOT / SHUTDOWN ANIMATION
// ============================================================

// ring segment with a gradient fixed to the absolute angle (-90..270)
void drawRingSeg(int cx, int cy, int rad, int th, float from, float to)
{
  for (float a = from; a <= to; a += 0.5)
  {
    float t = (a + 90.0) / 360.0;
    if (t < 0) t = 0;
    if (t > 1) t = 1;
    uint8_t r = LINE_R + (ACCENT2_R - LINE_R) * t;
    uint8_t g = LINE_G + (ACCENT2_G - LINE_G) * t;
    uint8_t b = LINE_B + (ACCENT2_B - LINE_B) * t;

    float ra = a * 3.14159265 / 180.0;
    float c = cos(ra), s = sin(ra);
    for (int rr = rad - th + 1; rr <= rad; rr++)
      drawPixel(cx + (int)(rr * c), cy + (int)(rr * s), r, g, b);
  }
}

// ---------- animation helpers ----------
static inline uint8_t mix8(uint8_t a, uint8_t b, float t)
{
  if (t < 0) t = 0;
  if (t > 1) t = 1;
  return (uint8_t)(a + (b - a) * t);
}
static inline float clamp01(float t) { return t < 0 ? 0 : (t > 1 ? 1 : t); }
static inline float easeOut(float t)   { t = clamp01(t); float u = 1.0f - t; return 1.0f - u * u * u; }
static inline float easeInOut(float t) { t = clamp01(t); return t * t * (3.0f - 2.0f * t); }

static void eraseRingSeg(int cx, int cy, int rad, int th, float from, float to)
{
  for (float a = from; a <= to; a += 0.5)
  {
    float ra = a * 3.14159265 / 180.0;
    float c = cos(ra), s = sin(ra);
    for (int rr = rad - th; rr <= rad + 1; rr++)
      drawPixel(cx + (int)(rr * c), cy + (int)(rr * s), BG_R, BG_G, BG_B);
  }
}

static void drawCentered(const char *t, int y, int scale, uint8_t r, uint8_t g, uint8_t b)
{
  int w = strlen(t) * ((scale == 1) ? 9 : 6 * scale);
  drawText(t, (SCREEN_W - w) / 2, y, scale, r, g, b);
}

// teal -> violet gradient text, fade 0..1 (from background), whiteMix 0..1
static void drawGradText(const char *t, int y, int scale, float fade, float whiteMix)
{
  int n = strlen(t);
  int adv = (scale == 1) ? 9 : 6 * scale;
  int x = (SCREEN_W - n * adv) / 2;
  for (int i = 0; i < n; i++)
  {
    float u = (n > 1) ? (float)i / (n - 1) : 0;
    uint8_t r = mix8(mix8(LINE_R, ACCENT2_R, u), WHITE_R, whiteMix);
    uint8_t g = mix8(mix8(LINE_G, ACCENT2_G, u), WHITE_G, whiteMix);
    uint8_t b = mix8(mix8(LINE_B, ACCENT2_B, u), WHITE_B, whiteMix);
    drawChar(t[i], x + i * adv, y, scale,
             mix8(BG_R, r, fade), mix8(BG_G, g, fade), mix8(BG_B, b, fade));
  }
}

#define COMET_N 7
static const uint8_t COMET_SZ[COMET_N] = {5, 4, 4, 3, 3, 2, 2};

// comet with a fading tail (erase=true paints the same dots in background colour)
static void cometDraw(int cx, int cy, int rad, float angDeg, bool erase, float fade)
{
  for (int k = COMET_N - 1; k >= 0; k--)
  {
    float a = (angDeg - k * 11.0f) * 3.14159265f / 180.0f;
    int px = cx + (int)lroundf(rad * cosf(a));
    int py = cy + (int)lroundf(rad * sinf(a));
    if (erase) { fillCircle(px, py, COMET_SZ[k] + 1, BG_R, BG_G, BG_B); continue; }
    float t = (float)k / (COMET_N - 1);
    uint8_t r, g, b;
    if (k == 0) { r = WHITE_R; g = WHITE_G; b = WHITE_B; }
    else
    {
      r = mix8(LINE_R, ACCENT2_R, t); g = mix8(LINE_G, ACCENT2_G, t); b = mix8(LINE_B, ACCENT2_B, t);
    }
    float f = (1.0f - t * 0.8f) * fade;
    fillCircle(px, py, COMET_SZ[k], mix8(BG_R, r, f), mix8(BG_G, g, f), mix8(BG_B, b, f));
  }
}

static void orbitDots(int cx, int cy, int rad, float angDeg, bool erase, float fade)
{
  for (int k = 0; k < 3; k++)
  {
    float a = (angDeg + k * 120.0f) * 3.14159265f / 180.0f;
    int px = cx + (int)lroundf(rad * cosf(a));
    int py = cy + (int)lroundf(rad * sinf(a));
    if (erase) { fillCircle(px, py, 5, BG_R, BG_G, BG_B); continue; }
    float u = k / 2.0f;
    fillCircle(px, py, 3,
               mix8(BG_R, mix8(ACCENT2_R, LINE_R, u), fade),
               mix8(BG_G, mix8(ACCENT2_G, LINE_G, u), fade),
               mix8(BG_B, mix8(ACCENT2_B, LINE_B, u), fade));
  }
}

static void barCol(int bx, int by, int bw, int bh, int c, bool filled, float glow)
{
  uint8_t r, g, b;
  if (filled)
  {
    float u = (float)c / bw;
    r = mix8(mix8(LINE_R, ACCENT2_R, u), WHITE_R, glow);
    g = mix8(mix8(LINE_G, ACCENT2_G, u), WHITE_G, glow);
    b = mix8(mix8(LINE_B, ACCENT2_B, u), WHITE_B, glow);
  }
  else { r = BORDER_R; g = BORDER_G; b = BORDER_B; }
  fillRect(bx + c, by, 1, bh, r, g, b);
}

// ============================================================
// BOOT ANIMATION
// ============================================================
void bootAnimation()
{
  fillScreen(BG_R, BG_G, BG_B);

  const int cx = 240, cy = 88, RING_R = 50;
  const int bx = 120, by = 252, bw = 240, bh = 6, SW = 18;
  const float BAR_T0 = 1100, BAR_T1 = 3700, T_END = 4300;
  static const char *LBL[4] = { "INITIALIZING", "CONNECTING TO CONTROLLER",
                                "WAITING FOR CONTROLLER", "LINK ESTABLISHED" };

  float pc = 0, po = 0, sweptTo = -90;
  bool drawn = false, barInit = false;
  int wordDrawn = -1, subDrawn = -1, barFilled = 0, shimPrev = -100, labelId = -1;
  unsigned long t0 = millis();

  drawCircleOutline(cx, cy, 58, 1, BORDER_R, BORDER_G, BORDER_B);

  for (;;)
  {
    unsigned long tf = millis();
    float t = (float)(tf - t0);
    if (t >= T_END) break;

    // erase last frame's moving dots
    if (drawn) { cometDraw(cx, cy, 68, pc, true, 0); orbitDots(cx, cy, 34, po, true, 0); }

    // gradient ring sweeps in
    float target = -90.0f + 360.0f * easeOut(t / 1100.0f);
    if (target > sweptTo + 0.5f)
    {
      drawRingSeg(cx, cy, RING_R, 5, sweptTo, target);
      sweptTo = target;
    }

    // pulsing core + halo
    if (t > 250)
    {
      float pulse = 0.5f + 0.5f * sinf(t * 0.0075f);
      int cr = 3 + (int)(11 * easeOut((t - 250) / 400.0f));
      fillCircle(cx, cy, cr, mix8(ACCENT2_R, LINE_R, pulse), mix8(ACCENT2_G, LINE_G, pulse), mix8(ACCENT2_B, LINE_B, pulse));
      fillCircle(cx, cy, cr / 2, WHITE_R, WHITE_G, WHITE_B);
      if (t > 650)
        drawCircleOutline(cx, cy, 20, 1, mix8(BG_R, LINE_R, pulse * 0.8f),
                          mix8(BG_G, LINE_G, pulse * 0.8f), mix8(BG_B, LINE_B, pulse * 0.8f));
    }

    // comet (clockwise) + three counter-rotating dots
    float fade = clamp01((t - 200.0f) / 600.0f);
    pc = t * 0.30f;
    po = -t * 0.21f;
    if (fade > 0)
    {
      cometDraw(cx, cy, 68, pc, false, fade);
      if (t > 500) orbitDots(cx, cy, 34, po, false, fade);
      drawn = true;
    }

    // wordmark + subtitle fade in
    int ws = (int)((t - 600.0f) / 60.0f); if (ws > 8) ws = 8;
    if (ws > wordDrawn) { wordDrawn = ws; drawGradText("SPINCOATER", 172, 4, ws / 8.0f, 0.25f); }

    int ss = (int)((t - 1000.0f) / 60.0f); if (ss > 6) ss = 6;
    if (ss > subDrawn)
    {
      subDrawn = ss;
      float f = ss / 6.0f;
      drawCentered("THIN FILM COATING CONTROLLER", 210, 1,
                   mix8(BG_R, GREY_R, f), mix8(BG_G, GREY_G, f), mix8(BG_B, GREY_B, f));
    }

    // loading bar with shimmer + live link status
    if (t >= BAR_T0)
    {
      if (!barInit) { barInit = true; fillRect(bx, by, bw, bh, BORDER_R, BORDER_G, BORDER_B); }

      float q = easeInOut((t - BAR_T0) / (BAR_T1 - BAR_T0));
      int want = (int)(bw * q);
      for (; barFilled < want; barFilled++) barCol(bx, by, bw, bh, barFilled, true, 0);

      if (shimPrev > -100)
        for (int c = shimPrev; c < shimPrev + SW; c++)
          if (c >= 0 && c < bw) barCol(bx, by, bw, bh, c, c < barFilled, 0);

      int sx = (int)fmodf(t * 0.30f, (float)(bw + 40)) - 20;
      for (int c = sx; c < sx + SW; c++)
        if (c >= 0 && c < barFilled)
        {
          float u = (float)(c - sx) / SW;
          barCol(bx, by, bw, bh, c, true, 0.6f * (1.0f - fabsf(2.0f * u - 1.0f)));
        }
      shimPrev = sx;

      int step = (int)(q * 40.0f);
      int id = (step >= 30) ? (tel.valid ? 3 : 2) : ((step >= 14) ? 1 : 0);
      if (id != labelId)
      {
        labelId = id;
        fillRect(60, 266, 360, 14, BG_R, BG_G, BG_B);
        if (id == 3) drawCentered(LBL[id], 267, 1, GREEN_R, GREEN_G, GREEN_B);
        else         drawCentered(LBL[id], 267, 1, GREY_R, GREY_G, GREY_B);
      }
    }

    while (millis() - tf < 20) delay(1);      // ~50 fps pacing
  }

  // exit: a glowing scan line wipes the screen clean
  for (int y = 0; y < SCREEN_H; y += 16)
  {
    fillRect(0, y, SCREEN_W, 16, BG_R, BG_G, BG_B);
    float u = (float)y / SCREEN_H;
    fillRect(0, y + 16, SCREEN_W, 2, mix8(LINE_R, ACCENT2_R, u), mix8(LINE_G, ACCENT2_G, u), mix8(LINE_B, ACCENT2_B, u));
    delay(6);
  }
  fillScreen(BG_R, BG_G, BG_B);
}

// ============================================================
// SHUTDOWN ANIMATION
// ============================================================
void shutdownAnimation()
{
  fillScreen(BG_R, BG_G, BG_B);

  const int cx = 240, cy = 150, RING_R = 50;
  const float T_UNWIND = 450, T_SPIRAL = 1600, T_FLASH = 2300, T_TOTAL = 3300;

  float sweptTo = -90, erasedTo = 270, pc = 0, pr = 68;
  bool drawn = false, flashed = false;
  int titleDrawn = -1, byeDrawn = -1;
  unsigned long t0 = millis();

  for (;;)
  {
    unsigned long tf = millis();
    float t = (float)(tf - t0);
    if (t >= T_TOTAL) break;

    if (t < T_FLASH)
    {
      if (drawn) cometDraw(cx, cy, (int)pr, pc, true, 0);

      // ring draws in, then unwinds backwards
      float target = -90.0f + 360.0f * easeOut(t / T_UNWIND);
      if (target > sweptTo + 0.5f) { drawRingSeg(cx, cy, RING_R, 5, sweptTo, target); sweptTo = target; }
      if (t >= T_UNWIND)
      {
        float ea = 270.0f - 360.0f * easeInOut((t - T_UNWIND) / (T_SPIRAL - T_UNWIND)) - 1.0f;
        if (ea < erasedTo - 0.5f) { eraseRingSeg(cx, cy, RING_R, 5, ea, erasedTo); erasedTo = ea; }
      }

      // title
      int ts = (int)(t / 50.0f); if (ts > 8) ts = 8;
      if (ts > titleDrawn) { titleDrawn = ts; drawGradText("SHUTTING DOWN", 24, 3, ts / 8.0f, 0.3f); }

      // core + halo
      float pulse = 0.5f + 0.5f * sinf(t * 0.009f);
      int cr = 3 + (int)(11 * easeOut(t / T_UNWIND));
      fillCircle(cx, cy, cr, mix8(ACCENT2_R, LINE_R, pulse), mix8(ACCENT2_G, LINE_G, pulse), mix8(ACCENT2_B, LINE_B, pulse));
      fillCircle(cx, cy, cr / 2, WHITE_R, WHITE_G, WHITE_B);
      if (t > T_UNWIND)
        drawCircleOutline(cx, cy, 20, 1, mix8(BG_R, LINE_R, pulse * 0.8f),
                          mix8(BG_G, LINE_G, pulse * 0.8f), mix8(BG_B, LINE_B, pulse * 0.8f));

      // comet orbits, then spirals into the core
      float sp = (t > T_SPIRAL) ? clamp01((t - T_SPIRAL) / (T_FLASH - T_SPIRAL)) : 0.0f;
      pr = 68.0f * (1.0f - sp * sp);
      pc = t * 0.30f + ((t > T_SPIRAL) ? (t - T_SPIRAL) * (t - T_SPIRAL) * 0.0006f : 0.0f);
      cometDraw(cx, cy, (int)pr, pc, false, clamp01(t / 300.0f));
      drawn = true;
    }
    else
    {
      if (!flashed)      // glow flash: expanding disc fading into the background
      {
        flashed = true;
        fillRect(60, 20, 360, 30, BG_R, BG_G, BG_B);
        for (int i = 0; i <= 6; i++)
        {
          float f = i / 6.0f;
          fillCircle(cx, cy, 14 + i * 5, mix8(WHITE_R, BG_R, f), mix8(WHITE_G, BG_G, f), mix8(WHITE_B, BG_B, f));
          delay(18);
        }
      }
      int bs = (int)((t - T_FLASH - 100.0f) / 50.0f); if (bs > 8) bs = 8;
      if (bs > byeDrawn && bs >= 0) { byeDrawn = bs; drawGradText("SEE YOU NEXT SPIN", 146, 2, bs / 8.0f, 0.3f); }
    }

    while (millis() - tf < 20) delay(1);
  }

  // CRT-style power-off: squeeze to a line, shrink the line to a dot
  unsigned long c0 = millis();
  int top = 0;
  for (;;)
  {
    float u = clamp01((millis() - c0) / 380.0f);
    int s = (int)(158 * u * u);
    if (s > top)
    {
      fillRect(0, top, SCREEN_W, s - top, BG_R, BG_G, BG_B);
      fillRect(0, SCREEN_H - s, SCREEN_W, s - top, BG_R, BG_G, BG_B);
      top = s;
    }
    if (u >= 1) break;
    delay(2);
  }
  fillRect(0, 158, SCREEN_W, 4, WHITE_R, WHITE_G, WHITE_B);
  delay(60);
  c0 = millis();
  int left = 0;
  for (;;)
  {
    float u = clamp01((millis() - c0) / 300.0f);
    int s = (int)(236 * u * u);
    if (s > left)
    {
      fillRect(left, 158, s - left, 4, BG_R, BG_G, BG_B);
      fillRect(SCREEN_W - s, 158, s - left, 4, BG_R, BG_G, BG_B);
      left = s;
    }
    if (u >= 1) break;
    delay(2);
  }
  delay(90);

  fillScreen(0, 0, 0);
  digitalWrite(TFT_BL, LOW);
}

void wakeFromSleep()
{
  digitalWrite(TFT_BL, HIGH);
  bootAnimation();
  currentScreen = SCR_HOME;
  drawHomeScreen();
}

void goHome()
{
  currentScreen = SCR_HOME;
  drawHomeScreen();
}


// ============================================================
// HOME SCREEN
// ============================================================

void drawHomeScreen()
{
  fillScreen(BG_R, BG_G, BG_B);

  fillRect(0, 0, 480, 46, PANEL_R, PANEL_G, PANEL_B);
  drawGradLine(46);
  drawText("SPINCOATER", 15, 12, 3, PEACH_R, PEACH_G, PEACH_B);

  drawPanel(15, 65, 275, 150, true);
  drawText("CURRENT RECIPE", 30, 80, 1, GREY_R, GREY_G, GREY_B);

  drawText("STAGES", 30, 105, 2, GREY_R, GREY_G, GREY_B);
  drawIntPadded(stageCount, 1, 220, 105, 2, WHITE_R, WHITE_G, WHITE_B);

  unsigned long totalSec = totalRecipeDurationSeconds();
  drawText("TOTAL TIME", 30, 135, 2, GREY_R, GREY_G, GREY_B);
  char totalTimeText[16];
  formatStageTime((int)min(totalSec, 2147483647UL), totalTimeText, sizeof(totalTimeText));
  drawText(totalTimeText, 195, 135, 2, WHITE_R, WHITE_G, WHITE_B);
  drawText(timeUnitShort(), 274, 135, 2, WHITE_R, WHITE_G, WHITE_B);

  drawText("MAX RPM", 30, 165, 2, GREY_R, GREY_G, GREY_B);
  int maxRpm = 0;
  for (int i = 0; i < stageCount; i++) if (stages[i].rpm > maxRpm) maxRpm = stages[i].rpm;
  drawIntPadded(maxRpm, 5, 195, 165, 2, WHITE_R, WHITE_G, WHITE_B);

  drawText("LIVE RPM", 30, 190, 2, GREY_R, GREY_G, GREY_B);

  drawButton(310, 65, 155, 48, 22, 92, 84, GREEN_R, GREEN_G, GREEN_B, "START", 2);
  drawButton(310, 118, 155, 48, 30, 66, 72, LINE_R, LINE_G, LINE_B, "RECIPE", 2);
  drawButton(310, 171, 155, 48, 112, 52, 62, RED_R, RED_G, RED_B, "SHUTDOWN", 2);

  fillRect(310, 221, 155, 5, PANEL_R, PANEL_G, PANEL_B);

  drawPanel(15, 230, 140, 70, false);
  drawText("SESSION", 30, 240, 1, GREY_R, GREY_G, GREY_B);
  drawIntPadded((int)(sessionRuntimeSec / 60), 2, 30, 265, 2, WHITE_R, WHITE_G, WHITE_B);
  drawText(":", 65, 265, 2, WHITE_R, WHITE_G, WHITE_B);
  drawIntPadded((int)(sessionRuntimeSec % 60), 2, 78, 265, 2, WHITE_R, WHITE_G, WHITE_B);

  // Direct shortcut to the liquid dispenser, with a two-line label for readability.
  drawButton(315, 230, 150, 70, 18, 20, 42, LINE_R, LINE_G, LINE_B, "", 2);
  drawText("LIQUID", 354, 242, 2, LINE_R, LINE_G, LINE_B);
  drawText("DISPENSER", 336, 264, 2, ACCENT2_R, ACCENT2_G, ACCENT2_B);

  drawText("HOLD SHUTDOWN 1.5S", 15, 306, 1, GREY_R, GREY_G, GREY_B);
  drawText("PRESS KNOB = START", 303, 306, 1, GREY_R, GREY_G, GREY_B);

  homeRpmShown = -1; homeVacKey = -1; homeLinkKey = -1;
  updateHomeLive();
}

void updateHomeLive()
{
  bool ok = linkOK();

  int linkKey = ok ? 1 : 0;
  if (linkKey != homeLinkKey)
  {
    homeLinkKey = linkKey;
    fillRect(358, 8, 122, 30, PANEL_R, PANEL_G, PANEL_B);
    fillCircle(372, 20, 5, ok ? GREEN_R : RED_R, ok ? GREEN_G : RED_G, ok ? GREEN_B : RED_B);
    if (ok) drawText("READY", 385, 12, 2, GREEN_R, GREEN_G, GREEN_B);
    else    drawText("NO LINK", 385, 12, 2, RED_R, RED_G, RED_B);
  }

  int r = ok ? tel.rpm : 0;
  if (homeRpmShown < 0 || abs(r - homeRpmShown) >= 2 || (r == 0 && homeRpmShown != 0))
  {
    homeRpmShown = r;
    fillRect(195, 188, 80, 18, PANEL_R, PANEL_G, PANEL_B);
    drawIntPadded(r, 5, 195, 190, 2, WHITE_R, WHITE_G, WHITE_B);
  }

  bool on = vacShown() != 0;
  int ang = angShown();
  int vkey = (on ? 1000 : 0) + ang;
  if (vkey != homeVacKey)
  {
    homeVacKey = vkey;
    int vx = 165, vy = 230, vw = 140, vh = 70;
    if (on) { fillRect(vx, vy, vw, vh, 20, 70, 64); drawRect(vx, vy, vw, vh, GREEN_R, GREEN_G, GREEN_B); }
    else    { fillRect(vx, vy, vw, vh, PANEL_R, PANEL_G, PANEL_B); drawRect(vx, vy, vw, vh, BORDER_R, BORDER_G, BORDER_B); }
    drawText("VACUUM", vx + 14, vy + 12, 2, WHITE_R, WHITE_G, WHITE_B);
    char s[16];
    if (on) sprintf(s, "ON %03d", ang); else strcpy(s, "OFF");
    if (on) drawText(s, vx + 14, vy + 42, 2, GREEN_R, GREEN_G, GREEN_B);
    else    drawText(s, vx + 14, vy + 42, 2, GREY_R, GREY_G, GREY_B);
  }
}

// status dot halo + START border "breathe" smoothly (~20 fps)
void pulseHomeStatusDot()
{
  if (millis() - lastPulse < 50) return;
  lastPulse = millis();

  float ph = 0.5f + 0.5f * sinf(millis() * 0.0052f);      // ~1.2 s breathing
  bool ok = linkOK();
  uint8_t cr = ok ? GREEN_R : RED_R, cg = ok ? GREEN_G : RED_G, cb = ok ? GREEN_B : RED_B;

  drawCircleOutline(372, 20, 9, 1, mix8(PANEL_R, cr, ph * 0.9f),
                    mix8(PANEL_G, cg, ph * 0.9f), mix8(PANEL_B, cb, ph * 0.9f));

  if (ok)
    drawRect(310, 65, 155, 48, mix8(30, GREEN_R, ph), mix8(120, GREEN_G, ph), mix8(95, GREEN_B, ph));
}

void updateHoldProgressBar(float pct)
{
  if (millis() - lastHoldBarUpdate < 40) return;
  lastHoldBarUpdate = millis();

  if (pct > 1.0) pct = 1.0;
  int w = (int)(155 * pct);

  fillRect(310, 221, 155, 5, PANEL_R, PANEL_G, PANEL_B);
  uint8_t r = RED_R + (WHITE_R - RED_R) * pct;
  uint8_t g = RED_G + (WHITE_G - RED_G) * pct;
  uint8_t b = RED_B + (WHITE_B - RED_B) * pct;
  fillRect(310, 221, w, 5, r, g, b);
}


// ============================================================
// RECIPE MENU SCREEN
// ============================================================

#define CARD_H 56
#define CARD_GAP 6
#define CARD_Y0 58

void drawMenuScreen()
{
  fillScreen(BG_R, BG_G, BG_B);

  drawHeader("RECIPE MENU", 118);
  drawBackButton("<BACK");
  drawButton(370, 6, 104, 40, 22, 92, 84, GREEN_R, GREEN_G, GREEN_B, "START", 2);

  for (int i = 0; i < stageCount; i++)
  {
    int cy = CARD_Y0 + i * (CARD_H + CARD_GAP);
    fillRect(15, cy, 450, CARD_H, PANEL_R, PANEL_G, PANEL_B);
    drawRect(15, cy, 450, CARD_H, BORDER_R, BORDER_G, BORDER_B);
    fillRect(15, cy, 4, CARD_H, LINE_R, LINE_G, LINE_B);

    char label[12];
    sprintf(label, "STAGE %d", i + 1);
    drawText(label, 30, cy + 8, 2, PINK_R, PINK_G, PINK_B);

    char line[32];
    sprintf(line, "RPM %d", stages[i].rpm);
    drawText(line, 30, cy + 32, 1, WHITE_R, WHITE_G, WHITE_B);

    char rampValue[16], durationValue[16];
    formatStageTime(stages[i].rampSec, rampValue, sizeof(rampValue));
    formatStageTime(stages[i].durationSec, durationValue, sizeof(durationValue));
    sprintf(line, "RAMP %s%s", rampValue, timeUnitShort());
    drawText(line, 150, cy + 32, 1, WHITE_R, WHITE_G, WHITE_B);

    sprintf(line, "DUR %s%s", durationValue, timeUnitShort());
    drawText(line, 245, cy + 32, 1, WHITE_R, WHITE_G, WHITE_B);

    if (stages[i].dispenseAtSec >= 0 && stages[i].dispenseTenths > 0)
    {
      fillCircle(440, cy + 15, 5, YELLOW_R, YELLOW_G, YELLOW_B);
      char dispenseAtValue[16];
      formatStageTime(stages[i].dispenseAtSec, dispenseAtValue, sizeof(dispenseAtValue));
      sprintf(line, "DISP %d.%dML@%s%s", stages[i].dispenseTenths / 10,
              stages[i].dispenseTenths % 10, dispenseAtValue, timeUnitShort());
      drawText(line, 325, cy + 32, 1, YELLOW_R, YELLOW_G, YELLOW_B);
    }
  }

  if (stageCount < MAX_STAGES)
  {
    int cy = CARD_Y0 + stageCount * (CARD_H + CARD_GAP);
    drawButton(15, cy, 450, 42, 30, 66, 72, LINE_R, LINE_G, LINE_B, "+  ADD STAGE", 2);
  }
}

void handleMenuTouch(int x, int y)
{
  if (inBack(x, y))
  {
    flashButton(6, 6, 96, 40, GREY_R, GREY_G, GREY_B);
    goHome();
    return;
  }

  if (inside(x, y, 370, 6, 104, 40))
  {
    flashButton(370, 6, 104, 40, 150, 240, 220);
    startRun();
    return;
  }

  for (int i = 0; i < stageCount; i++)
  {
    int cy = CARD_Y0 + i * (CARD_H + CARD_GAP);
    if (inside(x, y, 15, cy, 450, CARD_H))
    {
      flashButton(15, cy, 450, CARD_H, 30, 66, 72);
      editingStageIndex = i;
      stageFocus = 0;
      currentScreen = SCR_STAGE_EDIT;
      drawStageEditScreen();
      return;
    }
  }

  if (stageCount < MAX_STAGES)
  {
    int cy = CARD_Y0 + stageCount * (CARD_H + CARD_GAP);
    if (inside(x, y, 15, cy, 450, 42))
    {
      flashButton(15, cy, 450, 42, 70, 120, 128);
      stages[stageCount] = { 1000, 2, 10, -1, 0 };
      stageCount++;
      drawMenuScreen();
      return;
    }
  }
}


// ============================================================
// STAGE EDIT SCREEN  (RPM, RAMP, DURATION, DISPENSE AT, DISPENSE VOLUME)
// ============================================================

static const int ROW_Y[5] = { 58, 100, 142, 184, 226 };
#define ROW_H 38

void drawStageRow(int i)
{
  Stage &s = stages[editingStageIndex];
  int y = ROW_Y[i];

  fillRect(40, y, 400, ROW_H, PANEL_R, PANEL_G, PANEL_B);
  if (i == stageFocus) drawRect(40, y, 400, ROW_H, LINE_R, LINE_G, LINE_B);
  else                 drawRect(40, y, 400, ROW_H, BORDER_R, BORDER_G, BORDER_B);

  switch (i)
  {
    case 0:
      drawText("RPM", 55, y + 12, 2, GREY_R, GREY_G, GREY_B);
      drawIntPadded(s.rpm, 5, 300, y + 9, 3, WHITE_R, WHITE_G, WHITE_B);
      break;
    case 1:
      drawText(stageTimeInMinutes ? "RAMP TIME (MIN)" : "RAMP TIME (SEC)", 55, y + 12, 2, GREY_R, GREY_G, GREY_B);
      drawStageTime(s.rampSec, 300, y + 9, 3, WHITE_R, WHITE_G, WHITE_B);
      break;
    case 2:
      drawText(stageTimeInMinutes ? "DURATION (MIN)" : "DURATION (SEC)", 55, y + 12, 2, GREY_R, GREY_G, GREY_B);
      drawStageTime(s.durationSec, 300, y + 9, 3, WHITE_R, WHITE_G, WHITE_B);
      break;
    case 3:
      drawText(stageTimeInMinutes ? "DISPENSE AT (MIN)" : "DISPENSE AT (SEC)", 55, y + 12, 2, GREY_R, GREY_G, GREY_B);
      if (s.dispenseAtSec < 0) drawText("OFF", 300, y + 9, 3, GREY_R, GREY_G, GREY_B);
      else drawStageTime(s.dispenseAtSec, 300, y + 9, 3, YELLOW_R, YELLOW_G, YELLOW_B);
      drawButton(372, y + 3, 64, 32, 112, 52, 62, RED_R, RED_G, RED_B, "OFF", 1);
      break;
    default:
    {
      drawText("DISPENSE (ML)", 55, y + 12, 2, GREY_R, GREY_G, GREY_B);
      char vb[12];
      sprintf(vb, "%d.%d", s.dispenseTenths / 10, s.dispenseTenths % 10);
      drawText(vb, 300, y + 9, 3, WHITE_R, WHITE_G, WHITE_B);
      break;
    }
  }
}

void drawStageEditScreen()
{
  fillScreen(BG_R, BG_G, BG_B);

  char header[16];
  sprintf(header, "STAGE %d", editingStageIndex + 1);
  drawHeader(header, 118);
  drawText("TURN=CHANGE PRESS=NEXT", 215, 22, 1, GREY_R, GREY_G, GREY_B);
  drawBackButton("<MENU");

  for (int i = 0; i < 5; i++) drawStageRow(i);

  drawButton(20, 274, 130, 38, 70, 24, 42, RED_R, RED_G, RED_B, "DELETE STAGE", 1);
  drawButton(160, 274, 150, 38, 24, 26, 58, ACCENT2_R, ACCENT2_G, ACCENT2_B,
             stageTimeInMinutes ? "TIME: MIN" : "TIME: SEC", 1);
  drawButton(330, 274, 135, 38, 18, 78, 70, GREEN_R, GREEN_G, GREEN_B, "DONE", 2);
}

// redraw ONLY the number of a row (about 8x less drawing than the whole row)
void drawStageValue(int i)
{
  Stage &s = stages[editingStageIndex];
  int y = ROW_Y[i];
  fillRect(296, y + 4, (i == 3) ? 74 : 96, 30, PANEL_R, PANEL_G, PANEL_B);
  switch (i)
  {
    case 0: drawIntPadded(s.rpm, 5, 300, y + 9, 3, WHITE_R, WHITE_G, WHITE_B); break;
    case 1: drawStageTime(s.rampSec, 300, y + 9, 3, WHITE_R, WHITE_G, WHITE_B); break;
    case 2: drawStageTime(s.durationSec, 300, y + 9, 3, WHITE_R, WHITE_G, WHITE_B); break;
    case 3:
      if (s.dispenseAtSec < 0) drawText("OFF", 300, y + 9, 3, GREY_R, GREY_G, GREY_B);
      else drawStageTime(s.dispenseAtSec, 300, y + 9, 3, YELLOW_R, YELLOW_G, YELLOW_B);
      break;
    default:
    {
      char vb[12];
      sprintf(vb, "%d.%d", s.dispenseTenths / 10, s.dispenseTenths % 10);
      drawText(vb, 300, y + 9, 3, WHITE_R, WHITE_G, WHITE_B);
      break;
    }
  }
}

// rotary encoder edits the highlighted row directly (right = up, left = down)
void stageEncoder(int d)
{
  Stage &s = stages[editingStageIndex];
  const int unit = timeUnitScale();
  const int maxStoredTime = 9999 * unit;
  const int step = d * accel(d);
  switch (stageFocus)
  {
    case 0: s.rpm = constrain(s.rpm + d * ENC_STEP_RPM * accel(d), 0, RPM_LIMIT); break;
    case 1:
      s.rampSec = constrain(secondsToDisplayUnits(s.rampSec) + step, 0, 9999) * unit;
      break;
    case 2:
      s.durationSec = constrain(secondsToDisplayUnits(s.durationSec) + step, 0, 9999) * unit;
      if (s.dispenseAtSec > s.durationSec) s.dispenseAtSec = s.durationSec;
      break;
    case 3:
      if (s.dispenseAtSec < 0)
      {
        if (step > 0) s.dispenseAtSec = min(maxStoredTime, step * unit);
      }
      else
      {
        int maxAtUnits = min(9999, secondsToDisplayUnits(s.durationSec));
        int atUnits = constrain(secondsToDisplayUnits(s.dispenseAtSec) + step,
                                0, maxAtUnits);
        s.dispenseAtSec = atUnits * unit;
      }
      break;
    default: s.dispenseTenths = constrain(s.dispenseTenths + d, 0, 200); break;
  }
  drawStageValue(stageFocus);
  if (stageFocus == 2) drawStageValue(3);
}

void openKeypad(int f)
{
  editingField = (EditField)f;
  keypadLen = 0;
  keypadBuffer[0] = '\0';
  currentScreen = SCR_KEYPAD;
  drawKeypadScreen();
}

void handleStageEditTouch(int x, int y)
{
  if (inBack(x, y))
  {
    flashButton(6, 6, 96, 40, GREY_R, GREY_G, GREY_B);
    currentScreen = SCR_MENU;
    drawMenuScreen();
    return;
  }

  if (inside(x, y, 372, ROW_Y[3] + 3, 64, 32))
  {
    stages[editingStageIndex].dispenseAtSec = -1;
    stageFocus = 3;
    drawStageEditScreen();
    return;
  }

  if (inside(x, y, 40, ROW_Y[0], 400, ROW_H)) { stageFocus = 0; openKeypad(FIELD_RPM);      return; }
  if (inside(x, y, 40, ROW_Y[1], 400, ROW_H)) { stageFocus = 1; openKeypad(FIELD_RAMP);     return; }
  if (inside(x, y, 40, ROW_Y[2], 400, ROW_H)) { stageFocus = 2; openKeypad(FIELD_DURATION); return; }
  if (inside(x, y, 40, ROW_Y[3], 400, ROW_H)) { stageFocus = 3; openKeypad(FIELD_DISP_AT);  return; }
  if (inside(x, y, 40, ROW_Y[4], 400, ROW_H)) { stageFocus = 4; openKeypad(FIELD_DISP_VOL); return; }

  if (inside(x, y, 160, 274, 150, 38))
  {
    stageTimeInMinutes = !stageTimeInMinutes;
    drawStageEditScreen();
    return;
  }

  if (inside(x, y, 20, 274, 130, 38))
  {
    flashButton(20, 274, 130, 38, 255, 150, 140);
    if (stageCount > 1)
    {
      for (int i = editingStageIndex; i < stageCount - 1; i++)
        stages[i] = stages[i + 1];
      stageCount--;
    }
    currentScreen = SCR_MENU;
    drawMenuScreen();
    return;
  }

  if (inside(x, y, 330, 274, 135, 38))
  {
    flashButton(330, 274, 135, 38, 150, 240, 220);
    currentScreen = SCR_MENU;
    drawMenuScreen();
    return;
  }
}


// ============================================================
// KEYPAD SCREEN  (touch keys + rotary encoder)
// ============================================================

#define KEY_W 140
#define KEY_H 44
#define KEY_GAP_X 10
#define KEY_GAP_Y 8
#define KEY_X0 30
#define KEY_Y0 96

struct KeyDef { char label; int col; int row; };
KeyDef keys[12] = {
  {'1',0,0}, {'2',1,0}, {'3',2,0},
  {'4',0,1}, {'5',1,1}, {'6',2,1},
  {'7',0,2}, {'8',1,2}, {'9',2,2},
  {'D',0,3}, {'0',1,3}, {'E',2,3}
};

int keyX(int col) { return KEY_X0 + col * (KEY_W + KEY_GAP_X); }
int keyY(int row) { return KEY_Y0 + row * (KEY_H + KEY_GAP_Y); }

const char* fieldLabel()
{
  switch (editingField)
  {
    case FIELD_RPM:       return "SET RPM";
    case FIELD_RAMP:      return stageTimeInMinutes ? "SET RAMP TIME (MIN)" : "SET RAMP TIME (SEC)";
    case FIELD_DURATION:  return stageTimeInMinutes ? "SET DURATION (MIN)" : "SET DURATION (SEC)";
    case FIELD_DISP_AT:   return stageTimeInMinutes ? "SET DISPENSE AT (MIN)" : "SET DISPENSE AT (SEC)";
    case FIELD_DISP_VOL:  return "SET DISPENSE (0.1 ML)";
    case FIELD_DISP_ML:   return "SET VOLUME (1-20 ML)";
    case FIELD_CAL_SPEED: return "STEPPER SPEED (1-100)";
    case FIELD_CAL_SEC:   return "SET SECONDS/ML (0.1 S)";
    default:              return "SET MANUAL RPM";
  }
}

int fieldMin()
{
  switch (editingField)
  {
    case FIELD_DISP_ML:
    case FIELD_CAL_SPEED:
    case FIELD_CAL_SEC:   return 1;
    default:              return 0;
  }
}

int fieldMax()
{
  switch (editingField)
  {
    case FIELD_RPM:       return RPM_LIMIT;
    case FIELD_RAMP:      return 9999;
    case FIELD_DURATION:  return 9999;
    case FIELD_DISP_AT:   return min(9999, secondsToDisplayUnits(stages[editingStageIndex].durationSec));
    case FIELD_DISP_VOL:  return 200;
    case FIELD_DISP_ML:   return 20;
    case FIELD_CAL_SPEED: return 100;
    case FIELD_CAL_SEC:   return 600;
    default:              return RPM_LIMIT;
  }
}

int fieldStep()
{
  return (editingField == FIELD_RPM || editingField == FIELD_MANUAL) ? ENC_STEP_RPM : 1;
}

int fieldCurrent()
{
  switch (editingField)
  {
    case FIELD_RPM:       return stages[editingStageIndex].rpm;
    case FIELD_RAMP:      return secondsToDisplayUnits(stages[editingStageIndex].rampSec);
    case FIELD_DURATION:  return secondsToDisplayUnits(stages[editingStageIndex].durationSec);
    case FIELD_DISP_AT:   return secondsToDisplayUnits(max(0, stages[editingStageIndex].dispenseAtSec));
    case FIELD_DISP_VOL:  return stages[editingStageIndex].dispenseTenths;
    case FIELD_DISP_ML:   return dispMlUi;
    case FIELD_CAL_SPEED: return calSpeedUi;
    case FIELD_CAL_SEC:   return calSecUi;
    default:              return manualRpmUi;
  }
}

void redrawKeypadValue()
{
  fillRect(30, 56, 190, 34, BG_R, BG_G, BG_B);
  if (keypadLen == 0)
    drawText("-", 30, 58, 4, GREY_R, GREY_G, GREY_B);
  else
    drawText(keypadBuffer, 30, 58, 4, WHITE_R, WHITE_G, WHITE_B);
}

void drawKeypadScreen()
{
  fillScreen(BG_R, BG_G, BG_B);

  drawHeader(fieldLabel(), 15);
  drawButton(380, 6, 94, 40, PANEL_R, PANEL_G, PANEL_B, GREY_R, GREY_G, GREY_B, "X", 3);

  redrawKeypadValue();

  for (int i = 0; i < 12; i++)
  {
    int kx = keyX(keys[i].col);
    int ky = keyY(keys[i].row);

    char lbl[2] = { keys[i].label, '\0' };
    const char *text = lbl;
    uint8_t fr = PANEL_R, fg = PANEL_G, fb = PANEL_B;
    uint8_t br = BORDER_R, bg = BORDER_G, bb = BORDER_B;

    if (keys[i].label == 'D') { text = "DEL"; fr=112; fg=52;  fb=62; br=RED_R; bg=RED_G; bb=RED_B; }
    if (keys[i].label == 'E') { text = "OK";  fr=22;  fg=92;  fb=84; br=GREEN_R; bg=GREEN_G; bb=GREEN_B; }

    drawButton(kx, ky, KEY_W, KEY_H, fr, fg, fb, br, bg, bb, text, 2);
  }

  char hint[72];
  sprintf(hint, "RANGE %d-%d   TURN=ADJUST  PRESS=OK  HOLD=EXIT", fieldMin(), fieldMax());
  drawText(hint, 20, 306, 1, GREY_R, GREY_G, GREY_B);
}

void returnFromKeypad()
{
  switch (editingField)
  {
    case FIELD_MANUAL:    currentScreen = SCR_SETTINGS; drawSettingsScreen(); break;
    case FIELD_DISP_ML:   currentScreen = SCR_DISPENSE; drawDispenseScreen(); break;
    case FIELD_CAL_SPEED:
    case FIELD_CAL_SEC:   currentScreen = SCR_CALIB;    drawCalibScreen();    break;
    default:              currentScreen = SCR_STAGE_EDIT; drawStageEditScreen(); break;
  }
}

void keypadCommit()
{
  if (keypadLen > 0)
  {
    int value = constrain(atoi(keypadBuffer), fieldMin(), fieldMax());
    switch (editingField)
    {
      case FIELD_MANUAL:    manualRpmUi = value; break;
      case FIELD_DISP_ML:   dispMlUi = value; break;
      case FIELD_CAL_SPEED: calSpeedUi = value; break;
      case FIELD_CAL_SEC:   calSecUi = value; break;
      default:
      {
        Stage &s = stages[editingStageIndex];
        if (editingField == FIELD_RPM) s.rpm = value;
        else if (editingField == FIELD_RAMP)
          s.rampSec = displayUnitsToSeconds(value);
        else if (editingField == FIELD_DURATION)
        {
          s.durationSec = displayUnitsToSeconds(value);
          if (s.dispenseAtSec > s.durationSec) s.dispenseAtSec = s.durationSec;
        }
        else if (editingField == FIELD_DISP_AT)
          s.dispenseAtSec = min(s.durationSec, displayUnitsToSeconds(value));
        else if (editingField == FIELD_DISP_VOL) s.dispenseTenths = value;
        break;
      }
    }
  }
  returnFromKeypad();
}

void keypadEncoder(int d)
{
  int v = (keypadLen > 0) ? atoi(keypadBuffer) : fieldCurrent();
  v = constrain(v + d * fieldStep() * accel(d), fieldMin(), fieldMax());
  sprintf(keypadBuffer, "%d", v);
  keypadLen = strlen(keypadBuffer);
  redrawKeypadValue();
}

void handleKeypadTouch(int x, int y)
{
  if (inside(x, y, 380, 6, 94, 40))
  {
    flashButton(380, 6, 94, 40, GREY_R, GREY_G, GREY_B);
    returnFromKeypad();
    return;
  }

  for (int i = 0; i < 12; i++)
  {
    int kx = keyX(keys[i].col);
    int ky = keyY(keys[i].row);

    if (inside(x, y, kx, ky, KEY_W, KEY_H))
    {
      char k = keys[i].label;

      if (k == 'D')
      {
        flashButton(kx, ky, KEY_W, KEY_H, 240, 120, 125);
        drawButton(kx, ky, KEY_W, KEY_H, 112, 52, 62, RED_R, RED_G, RED_B, "DEL", 2);
        if (keypadLen > 0) { keypadLen--; keypadBuffer[keypadLen] = '\0'; }
        redrawKeypadValue();
        return;
      }

      if (k == 'E')
      {
        flashButton(kx, ky, KEY_W, KEY_H, 170, 245, 225);
        keypadCommit();
        return;
      }

      flashButton(kx, ky, KEY_W, KEY_H, 70, 120, 128);
      char lbl[2] = { k, '\0' };
      drawButton(kx, ky, KEY_W, KEY_H, PANEL_R, PANEL_G, PANEL_B, BORDER_R, BORDER_G, BORDER_B, lbl, 2);
      if (keypadLen < 5)
      {
        keypadBuffer[keypadLen] = k;
        keypadLen++;
        keypadBuffer[keypadLen] = '\0';
      }
      redrawKeypadValue();
      return;
    }
  }
}


// ============================================================
// VACUUM SCREEN  (relay on/off + servo angle 0-180)
// ============================================================

int vacOnKey = -1, vacAngKey = -1;
static const int ADJ_X[4] = { 40, 143, 246, 349 };
static const int ADJ_D[4] = { -10, -1, 1, 10 };

void updateVacLive()
{
  int on = vacShown() ? 1 : 0;
  int ang = angShown();

  if (on != vacOnKey)
  {
    vacOnKey = on;
    if (on) drawButton(40, 62, 400, 66, 22, 92, 84, GREEN_R, GREEN_G, GREEN_B, "VACUUM ON", 3);
    else    drawButton(40, 62, 400, 66, 112, 52, 62, RED_R, RED_G, RED_B, "VACUUM OFF", 3);
  }

  if (ang != vacAngKey)
  {
    bool vacFirst = (vacAngKey < 0);
    vacAngKey = ang;
    fillRect(330, 144, 74, 32, PANEL_R, PANEL_G, PANEL_B);
    drawIntPadded(ang, 3, 330, 146, 4, WHITE_R, WHITE_G, WHITE_B);

    int w = 370 * ang / 180;
    static int barW = 0;
    if (vacFirst)
    {
      fillRect(55, 196, 370, 18, BORDER_R, BORDER_G, BORDER_B);
      if (w > 0) fillRect(55, 196, w, 18, LINE_R, LINE_G, LINE_B);
    }
    else if (w > barW) fillRect(55 + barW, 196, w - barW, 18, LINE_R, LINE_G, LINE_B);
    else if (w < barW) fillRect(55 + w, 196, barW - w, 18, BORDER_R, BORDER_G, BORDER_B);
    barW = w;
  }
}

void drawVacScreen()
{
  fillScreen(BG_R, BG_G, BG_B);

  drawHeader("VACUUM", 118);
  drawBackButton("<BACK");

  drawPanel(40, 138, 400, 102, true);
  drawText("MOTOR SPEED KNOB", 55, 150, 2, GREY_R, GREY_G, GREY_B);
  drawText("DEG", 408, 164, 1, GREY_R, GREY_G, GREY_B);
  drawText("0", 55, 220, 1, GREY_R, GREY_G, GREY_B);
  drawText("180", 407, 220, 1, GREY_R, GREY_G, GREY_B);

  const char *lbl[4] = { "-10", "-1", "+1", "+10" };
  for (int i = 0; i < 4; i++)
    drawButton(ADJ_X[i], 250, 91, 54, 30, 66, 72, LINE_R, LINE_G, LINE_B, lbl[i], 2);

  vacOnKey = -1;
  vacAngKey = -1;
  updateVacLive();
}

void handleVacTouch(int x, int y)
{
  if (inBack(x, y))
  {
    flashButton(6, 6, 96, 40, GREY_R, GREY_G, GREY_B);
    goHome();
    return;
  }

  if (inside(x, y, 40, 62, 400, 66))
  {
    setVacuum(!vacShown());
    return;
  }

  for (int i = 0; i < 4; i++)
  {
    if (inside(x, y, ADJ_X[i], 250, 91, 54))
    {
      setVacAngle(angShown() + ADJ_D[i]);
      return;
    }
  }
}


// ============================================================
// SETTINGS SCREEN  (manual spin, liquid dispensing entry, link)
// ============================================================

int setKey = -1;
char diagLast[64] = "";      // last diagnostics text drawn (see updateDiagLine)

void updateSettingsLive()
{
  bool ok = linkOK();
  int key = manualRpmUi * 2 + (ok ? 1 : 0);
  if (key == setKey) return;

  if (setKey < 0 || (key / 2) != (setKey / 2))
  {
    fillRect(170, 74, 100, 34, PANEL_R, PANEL_G, PANEL_B);
    drawIntPadded(manualRpmUi, 5, 170, 78, 3, WHITE_R, WHITE_G, WHITE_B);
  }

  if (setKey < 0 || (key & 1) != (setKey & 1))
  {
    fillRect(172, 208, 100, 20, PANEL_R, PANEL_G, PANEL_B);
    if (ok) drawText("OK", 175, 210, 2, GREEN_R, GREEN_G, GREEN_B);
    else    drawText("LOST", 175, 210, 2, RED_R, RED_G, RED_B);
  }

  setKey = key;
}

void drawSettingsScreen()
{
  fillScreen(BG_R, BG_G, BG_B);

  drawHeader("SETTINGS", 118);
  drawBackButton("<BACK");

  drawPanel(15, 62, 450, 60, true);
  drawText("MANUAL", 30, 72, 2, GREY_R, GREY_G, GREY_B);
  drawText("RPM", 30, 90, 2, GREY_R, GREY_G, GREY_B);
  drawButton(300, 68, 150, 48, 22, 92, 84, GREEN_R, GREEN_G, GREEN_B, "SPIN", 2);

  drawButton(15, 132, 450, 56, 30, 66, 72, LINE_R, LINE_G, LINE_B, "LIQUID DISPENSING >", 2);

  drawPanel(15, 198, 450, 44, false);
  drawText("SLAVE LINK:", 30, 210, 2, GREY_R, GREY_G, GREY_B);

  drawText("KNOB: TURN = CHANGE VALUE", 20, 256, 1, GREY_R, GREY_G, GREY_B);
  drawText("PRESS = OK / START    HOLD = BACK", 20, 270, 1, GREY_R, GREY_G, GREY_B);

  setKey = -1;
  diagLast[0] = 0;
  updateSettingsLive();
}

void settingsSpin()
{
  if (manualRpmUi <= 0) return;
  if (!linkOK()) { toast("NO LINK TO SLAVE"); return; }
  startPending(P_MAN, manualRpmUi);
  enterRunScreen(true);
}

void handleSettingsTouch(int x, int y)
{
  if (inBack(x, y))
  {
    flashButton(6, 6, 96, 40, GREY_R, GREY_G, GREY_B);
    goHome();
    return;
  }

  if (inside(x, y, 300, 68, 150, 48))
  {
    flashButton(300, 68, 150, 48, 150, 240, 220);
    settingsSpin();
    return;
  }

  if (inside(x, y, 15, 62, 270, 60)) { openKeypad(FIELD_MANUAL); return; }

  if (inside(x, y, 15, 132, 450, 56))
  {
    flashButton(15, 132, 450, 56, 90, 150, 156);
    currentScreen = SCR_DISPENSE;
    drawDispenseScreen();
    return;
  }
}


// ============================================================
// LIQUID DISPENSING SCREEN  (1-20 ml, uses the calibration)
// ============================================================

int dispMlKey = -1, dispStatKey = -1, dispCalKey = -1;

void drawDispenseValue()
{
  fillRect(225, 80, 130, 50, PANEL_R, PANEL_G, PANEL_B);
  char b[8];
  sprintf(b, "%d", dispMlUi);
  drawText(b, 230, 84, 6, WHITE_R, WHITE_G, WHITE_B);
  drawText("ML", 230 + (int)strlen(b) * 36 + 10, 100, 3, GREY_R, GREY_G, GREY_B);
}

void updateDispenseLive()
{
  if (dispMlUi != dispMlKey) { dispMlKey = dispMlUi; drawDispenseValue(); }

  int sk = tel.disp ? (tel.dsec + 1) : 0;
  int ck = calSecShown() * 100 + calSpeedShown();
  if (sk != dispStatKey || ck != dispCalKey)
  {
    dispStatKey = sk;
    dispCalKey = ck;
    fillRect(48, 258, 244, 40, PANEL_R, PANEL_G, PANEL_B);
    char b[40];
    if (tel.disp)
    {
      drawText("DISPENSING", 58, 262, 2, YELLOW_R, YELLOW_G, YELLOW_B);
      sprintf(b, "%d.%d S LEFT", tel.dsec / 10, tel.dsec % 10);
      drawText(b, 58, 282, 1, WHITE_R, WHITE_G, WHITE_B);
    }
    else
    {
      drawText("IDLE", 58, 262, 2, GREY_R, GREY_G, GREY_B);
      sprintf(b, "%d.%d S/ML  SPEED %d/100", calSecShown() / 10, calSecShown() % 10, calSpeedShown());
      drawText(b, 58, 282, 1, GREY_R, GREY_G, GREY_B);
    }
  }
}

void drawDispenseScreen()
{
  fillScreen(BG_R, BG_G, BG_B);

  drawHeader("LIQUID DISPENSER", 112);
  drawBackButton("<BACK");
  drawButton(346, 6, 128, 40, 30, 66, 72, LINE_R, LINE_G, LINE_B, "CALIBRATE", 2);

  drawPanel(40, 64, 400, 92, true);
  drawText("VOLUME", 58, 76, 2, GREY_R, GREY_G, GREY_B);
  drawText("TAP TO TYPE 1-20 ML", 58, 130, 1, GREY_R, GREY_G, GREY_B);

  drawButton(40, 178, 195, 64, 22, 92, 84, GREEN_R, GREEN_G, GREEN_B, "DISPENSE", 2);
  drawButton(245, 178, 195, 64, 30, 66, 72, LINE_R, LINE_G, LINE_B, "RETRACT", 2);

  drawPanel(40, 252, 256, 52, false);
  drawButton(310, 252, 130, 52, 112, 52, 62, RED_R, RED_G, RED_B, "STOP", 2);

  dispMlKey = -1; dispStatKey = -1; dispCalKey = -1;
  updateDispenseLive();
}

void dispenseNow(int dir)
{
  if (!linkOK()) { toast("NO LINK TO SLAVE"); return; }
  sendDispense(dir, dispMlUi * 10);
}

void openCalibration()
{
  calSpeedUi = calSpeedShown();
  calSecUi = calSecShown();
  calFocus = 0;
  currentScreen = SCR_CALIB;
  drawCalibScreen();
}

void handleDispenseTouch(int x, int y)
{
  if (inBack(x, y))
  {
    flashButton(6, 6, 96, 40, GREY_R, GREY_G, GREY_B);
    goHome();
    return;
  }

  if (inside(x, y, 346, 6, 128, 40))
  {
    flashButton(346, 6, 128, 40, 90, 150, 156);
    openCalibration();
    return;
  }

  if (inside(x, y, 40, 64, 400, 92)) { openKeypad(FIELD_DISP_ML); return; }

  if (inside(x, y, 40, 178, 195, 64))
  {
    flashButton(40, 178, 195, 64, 150, 240, 220);
    dispenseNow(+1);
    drawButton(40, 178, 195, 64, 22, 92, 84, GREEN_R, GREEN_G, GREEN_B, "DISPENSE", 2);
    return;
  }

  if (inside(x, y, 245, 178, 195, 64))
  {
    flashButton(245, 178, 195, 64, 90, 150, 156);
    dispenseNow(-1);
    drawButton(245, 178, 195, 64, 30, 66, 72, LINE_R, LINE_G, LINE_B, "RETRACT", 2);
    return;
  }

  if (inside(x, y, 310, 252, 130, 52))
  {
    sendDispenseStop();
    return;
  }
}


// ============================================================
// CALIBRATION SCREEN  (speed + seconds that dispense exactly 1 ml)
// ============================================================

int calKey = -1;

void drawCalibRows()
{
  for (int i = 0; i < 2; i++)
  {
    int y = 62 + i * 56;
    fillRect(40, y, 400, 50, PANEL_R, PANEL_G, PANEL_B);
    if (calFocus == i) drawRect(40, y, 400, 50, LINE_R, LINE_G, LINE_B);
    else               drawRect(40, y, 400, 50, BORDER_R, BORDER_G, BORDER_B);
  }
  drawText("STEPPER SPEED (1-100)", 55, 62 + 18, 2, GREY_R, GREY_G, GREY_B);
  drawIntPadded(calSpeedUi, 3, 324, 62 + 14, 3, WHITE_R, WHITE_G, WHITE_B);

  drawText("SECONDS FOR 1ML", 55, 118 + 18, 2, GREY_R, GREY_G, GREY_B);
  char b[12];
  sprintf(b, "%d.%d", calSecUi / 10, calSecUi % 10);
  drawText(b, 300, 118 + 14, 3, WHITE_R, WHITE_G, WHITE_B);
  drawText("S", 300 + (int)strlen(b) * 18 + 6, 118 + 22, 2, GREY_R, GREY_G, GREY_B);
}

void drawCalibValues()
{
  fillRect(320, 70, 72, 34, PANEL_R, PANEL_G, PANEL_B);
  drawIntPadded(calSpeedUi, 3, 324, 62 + 14, 3, WHITE_R, WHITE_G, WHITE_B);

  fillRect(296, 126, 104, 34, PANEL_R, PANEL_G, PANEL_B);
  char b[12];
  sprintf(b, "%d.%d", calSecUi / 10, calSecUi % 10);
  drawText(b, 300, 118 + 14, 3, WHITE_R, WHITE_G, WHITE_B);
  drawText("S", 300 + (int)strlen(b) * 18 + 6, 118 + 22, 2, GREY_R, GREY_G, GREY_B);
}

void updateCalibLive()
{
  int key = calSpeedUi * 1000 + calSecUi + calFocus * 100000 + (tel.disp ? 200000 : 0);
  if (key == calKey) return;
  bool dispChanged = (calKey < 0) || ((key / 200000) != (calKey / 200000));
  int oldCalKey = calKey;
  calKey = key;

  if (oldCalKey < 0 || (key / 100000) != (oldCalKey / 100000)) drawCalibRows();   // focus / state changed
  else drawCalibValues();                                                         // only numbers changed

  if (dispChanged)
  {
    if (tel.disp) drawButton(40, 208, 190, 50, 120, 86, 50, YELLOW_R, YELLOW_G, YELLOW_B, "TESTING...", 2);
    else          drawButton(40, 208, 190, 50, 30, 66, 72, LINE_R, LINE_G, LINE_B, "TEST SHOT", 2);
  }
}

void drawCalibScreen()
{
  fillScreen(BG_R, BG_G, BG_B);

  drawHeader("CALIBRATION", 118);
  drawBackButton("<BACK");

  drawText("RUN A TEST SHOT. ADJUST SPEED AND SECONDS UNTIL", 40, 176, 1, GREY_R, GREY_G, GREY_B);
  drawText("IT DISPENSES EXACTLY 1 ML, THEN PRESS COMPLETE.", 40, 190, 1, GREY_R, GREY_G, GREY_B);

  drawButton(250, 208, 190, 50, 112, 52, 62, RED_R, RED_G, RED_B, "STOP", 2);
  drawButton(40, 266, 400, 44, 22, 92, 84, GREEN_R, GREEN_G, GREEN_B, "CALIBRATION COMPLETE", 2);

  calKey = -1;
  updateCalibLive();
}

void calibComplete()
{
  setCalibration(calSpeedUi, calSecUi);     // saved in the slave's flash
  currentScreen = SCR_DISPENSE;             // back to ml dispensing
  drawDispenseScreen();
}

void handleCalibTouch(int x, int y)
{
  if (inBack(x, y))
  {
    flashButton(6, 6, 96, 40, GREY_R, GREY_G, GREY_B);
    currentScreen = SCR_DISPENSE;
    drawDispenseScreen();
    return;
  }

  if (inside(x, y, 40, 62, 400, 50))  { calFocus = 0; openKeypad(FIELD_CAL_SPEED); return; }
  if (inside(x, y, 40, 118, 400, 50)) { calFocus = 1; openKeypad(FIELD_CAL_SEC);   return; }

  if (inside(x, y, 40, 208, 190, 50))
  {
    if (!linkOK()) { toast("NO LINK TO SLAVE"); return; }
    sendTestShot(calSpeedUi, calSecUi);
    return;
  }

  if (inside(x, y, 250, 208, 190, 50)) { sendDispenseStop(); return; }

  if (inside(x, y, 40, 266, 400, 44))
  {
    flashButton(40, 266, 400, 44, 150, 240, 220);
    calibComplete();
    return;
  }
}


// ============================================================
// RUN SCREEN  (live data from the slave)
// ============================================================

int niceMax(int r)
{
  int m = ((int)(r * 1.2f) + 999) / 1000 * 1000;
  if (m < 1000) m = 1000;
  if (m > 20000) m = 20000;
  return m;
}

int graphTargetRPM()
{
  int target = (tel.state == 3) ? 0 : tel.tgt;
  if (pend == P_MAN) target = pendArg;
  return constrain(target, 0, gaugeMax > 0 ? gaugeMax : 1);
}

int graphYForRPM(int rpm)
{
  if (gaugeMax <= 0) return GRAPH_Y + GRAPH_H - 1;
  rpm = constrain(rpm, 0, gaugeMax);
  return GRAPH_Y + GRAPH_H - 1 - (int)(((long)rpm * (GRAPH_H - 1)) / gaugeMax);
}

void formatRPMCompact(int rpm, char *out, size_t outSize)
{
  if (rpm >= 1000)
  {
    int tenths = (rpm + 50) / 100;
    if ((tenths % 10) == 0) snprintf(out, outSize, "%dK", tenths / 10);
    else                    snprintf(out, outSize, "%d.%dK", tenths / 10, tenths % 10);
  }
  else snprintf(out, outSize, "%d", rpm);
}

// Configure an automatic x-axis range from the planned recipe runtime.
// The displayed range is capped at 9999 units, matching the stage input range.
void configureRunGraphTimeRange()
{
  unsigned long totalSeconds = runManual ? 0UL : totalRecipeDurationSeconds();
  unsigned long totalUnits = (totalSeconds + (unsigned long)timeUnitScale() - 1UL)
                             / (unsigned long)timeUnitScale();
  if (totalUnits == 0UL) totalUnits = stageTimeInMinutes ? 10UL : 40UL;
  if (!stageTimeInMinutes && totalUnits < 40UL) totalUnits = 40UL;

  static const unsigned int niceRanges[] = {
    2, 3, 4, 5, 6, 8, 10, 12, 15, 20, 25, 30, 40, 50, 60, 75, 80, 90,
    100, 120, 150, 160, 180, 200, 240, 300, 400, 450, 600, 800, 900,
    1000, 1200, 1500, 1800, 2000, 2400, 3000, 3600, 4000, 6000, 8000, 9999
  };
  graphRangeUnits = 9999;
  for (unsigned int i = 0; i < sizeof(niceRanges) / sizeof(niceRanges[0]); i++)
  {
    if (niceRanges[i] >= totalUnits)
    {
      graphRangeUnits = niceRanges[i];
      break;
    }
  }
  graphRangeSeconds = (unsigned long)graphRangeUnits * (unsigned long)timeUnitScale();
  if (graphRangeSeconds == 0UL) graphRangeSeconds = 1UL;
}

void formatGraphTimeTick(int tick, char *out, size_t outSize)
{
  // Integer tenths avoid float printf dependencies on the ESP32 toolchain.
  unsigned long tenths = ((unsigned long)graphRangeUnits * (unsigned long)tick * 10UL + 2UL) / 4UL;
  if ((tenths % 10UL) == 0UL)
    snprintf(out, outSize, "%lu %s", tenths / 10UL, timeUnitShort());
  else
    snprintf(out, outSize, "%lu.%lu %s", tenths / 10UL, tenths % 10UL, timeUnitShort());
}

// Draw the larger chart and add clear spacing around all x-axis tick labels.
void drawRunGraphGrid()
{
  fillRect(GRAPH_X, GRAPH_Y, GRAPH_W, GRAPH_H, BG_R, BG_G, BG_B);

  uint8_t gridR = mix8(BG_R, BORDER_R, 0.55f);
  uint8_t gridG = mix8(BG_G, BORDER_G, 0.55f);
  uint8_t gridB = mix8(BG_B, BORDER_B, 0.55f);
  for (int i = 0; i <= 4; i++)
  {
    int yy = GRAPH_Y + ((GRAPH_H - 1) * i) / 4;
    int xx = GRAPH_X + ((GRAPH_W - 1) * i) / 4;
    fillRect(GRAPH_X, yy, GRAPH_W, 1, gridR, gridG, gridB);
    fillRect(xx, GRAPH_Y, 1, GRAPH_H, gridR, gridG, gridB);
  }

  drawRect(GRAPH_X - 2, GRAPH_Y - 2, GRAPH_W + 4, GRAPH_H + 4,
           BORDER_R, BORDER_G, BORDER_B);

  // RPM scale, top to bottom.
  for (int i = 0; i <= 4; i++)
  {
    int value = (gaugeMax * (4 - i)) / 4;
    int yy = GRAPH_Y + ((GRAPH_H - 1) * i) / 4 - 5;
    char label[12];
    formatRPMCompact(value, label, sizeof(label));
    drawText(label, 1, yy, 1, GREY_R, GREY_G, GREY_B);
  }

  // Five evenly spaced time marks. A space separates each value from its unit,
  // e.g. "0 s", "10 s", "20 s" or the equivalent in minutes.
  for (int i = 0; i <= 4; i++)
  {
    char tick[20];
    formatGraphTimeTick(i, tick, sizeof(tick));
    int tickX = GRAPH_X + ((GRAPH_W - 1) * i) / 4;
    int labelW = (int)strlen(tick) * 9;
    int tx = tickX - labelW / 2;
    if (tx < 0) tx = 0;
    if (tx + labelW > SCREEN_W - 1) tx = SCREEN_W - 1 - labelW;
    drawText(tick, tx, GRAPH_Y + GRAPH_H + 2, 1, GREY_R, GREY_G, GREY_B);
  }
}

void drawRunGraphMetrics()
{
  // Live readouts map to actual/target/peak RPM and elapsed run time.
  fillRect(0, 238, SCREEN_W, 14, BG_R, BG_G, BG_B);
  char value[24];
  snprintf(value, sizeof(value), "NOW %d", max(0, currentRPM));
  drawText(value, 4, 240, 1, LINE_R, LINE_G, LINE_B);

  snprintf(value, sizeof(value), "TGT %d", graphTargetRPM());
  drawText(value, 122, 240, 1, ACCENT2_R, ACCENT2_G, ACCENT2_B);

  snprintf(value, sizeof(value), "PEAK %d", graphPeakRPM);
  drawText(value, 235, 240, 1, GREEN_R, GREEN_G, GREEN_B);

  unsigned long elapsedSeconds = (millis() - runtimeAccumStart) / 1000UL;
  unsigned long elapsedUnits = elapsedSeconds / (unsigned long)timeUnitScale();
  if (elapsedUnits > 9999UL) elapsedUnits = 9999UL;
  snprintf(value, sizeof(value), "TIME %lu%s", elapsedUnits, timeUnitShort());
  drawText(value, 354, 240, 1, WHITE_R, WHITE_G, WHITE_B);
}

void setGaugeMax(int m)
{
  gaugeMax = m;
  drawArc(240, 150, 90, 8, -225, 45, BORDER_R, BORDER_G, BORDER_B);
  gaugeDrawnDeg = -225;
  graphPrevX = -1;
  graphPrevY = -1;
  graphPrevTargetY = -1;
  drawRunGraphGrid();
}

void drawRunScreenStatic()
{
  fillScreen(BG_R, BG_G, BG_B);

  fillRect(0, 0, 480, 50, PANEL_R, PANEL_G, PANEL_B);
  drawGradLine(50);

  drawButton(350, 6, 124, 40, 112, 52, 62, RED_R, RED_G, RED_B, "STOP", 2);

  drawArc(240, 150, 90, 8, -225, 45, BORDER_R, BORDER_G, BORDER_B);

  if (runManual)
  {
    drawButton(25, 100, 80, 50, 30, 66, 72, LINE_R, LINE_G, LINE_B, "-100", 2);
    drawButton(375, 100, 80, 50, 30, 66, 72, LINE_R, LINE_G, LINE_B, "+100", 2);
  }

  graphPrevX = -1;
  graphPrevY = -1;
  graphPrevTargetY = -1;
  graphPeakRPM = 0;
  graphLastCycle = 0;
  gaugeDrawnDeg = -225;
  lastShownRPM = -1;
  lastShownTgt = -1;
  lastInfoKey = -1;
  lastHdrKey = -1;
  prevDisp = 0;
  spinA = 0;
  spinDrawn = false;

  drawRunGraphGrid();
  drawRunGraphMetrics();
}

// comet that circles inside the gauge while the motor turns (smooth, speeds up with RPM)
void drawSpinner(bool erase)
{
  for (int k = 5; k >= 0; k--)
  {
    float ang = (spinA - k * 14) * 3.14159265 / 180.0;
    int px = 240 + (int)lroundf(70 * cos(ang));
    int py = 150 + (int)lroundf(70 * sin(ang));
    if (erase) { fillCircle(px, py, 4, BG_R, BG_G, BG_B); continue; }

    float t = k / 5.0f;
    uint8_t r = (k == 0) ? WHITE_R : mix8(LINE_R, ACCENT2_R, t);
    uint8_t g = (k == 0) ? WHITE_G : mix8(LINE_G, ACCENT2_G, t);
    uint8_t b = (k == 0) ? WHITE_B : mix8(LINE_B, ACCENT2_B, t);
    float f = 1.0f - t * 0.75f;
    fillCircle(px, py, (k == 0) ? 4 : (k < 3 ? 3 : 2),
               mix8(BG_R, r, f), mix8(BG_G, g, f), mix8(BG_B, b, f));
  }
}

void updateSpinner()
{
  bool spinning = currentRPM > 0;
  if (spinDrawn) drawSpinner(true);
  if (spinning)
  {
    float p = (float)currentRPM / gaugeMax; if (p > 1.0f) p = 1.0f;
    spinA = (spinA + 5 + (int)(14.0f * p)) % 360;
    drawSpinner(false);
    spinDrawn = true;
  }
  else spinDrawn = false;
}

void updateRunGauge()
{
  if (tel.tgt > peakTarget) peakTarget = tel.tgt;
  if (pend == P_MAN && pendArg > peakTarget) peakTarget = pendArg;
  int need = niceMax(peakTarget);
  if (need > gaugeMax) setGaugeMax(need);

  float pct = (float)currentRPM / gaugeMax;
  if (pct > 1.0) pct = 1.0;
  float newDeg = -225 + pct * 270.0;

  if (newDeg > gaugeDrawnDeg + 0.99)
  {
    drawGaugeSegment(240, 150, 90, 8, gaugeDrawnDeg, newDeg);
    gaugeDrawnDeg = newDeg;
  }
  else if (newDeg < gaugeDrawnDeg - 0.99)
  {
    drawArc(240, 150, 90, 8, newDeg, gaugeDrawnDeg, BORDER_R, BORDER_G, BORDER_B);
    gaugeDrawnDeg = newDeg;
  }

  if (lastShownRPM < 0 || abs(currentRPM - lastShownRPM) >= 3 ||
      (currentRPM == 0 && lastShownRPM != 0))
  {
    lastShownRPM = currentRPM;
    fillRect(190, 130, 100, 40, BG_R, BG_G, BG_B);
    drawIntPadded(currentRPM, 5, 195, 130, 3, WHITE_R, WHITE_G, WHITE_B);
  }

  int tgt = (tel.state == 3) ? 0 : tel.tgt;
  if (tgt != lastShownTgt)
  {
    lastShownTgt = tgt;
    char s[16];
    sprintf(s, "TGT %d", tgt);
    fillRect(180, 175, 120, 13, BG_R, BG_G, BG_B);
    drawText(s, 240 - (int)strlen(s) * 4, 176, 1, GREY_R, GREY_G, GREY_B);
  }
}

void updateRunGraphPoint()
{
  if (currentRPM > graphPeakRPM) graphPeakRPM = currentRPM;

  unsigned long elapsedMs = millis() - runtimeAccumStart;
  unsigned long graphRangeMs = graphRangeSeconds * 1000UL;
  if (graphRangeMs == 0UL) graphRangeMs = 1000UL;
  unsigned long cycle = elapsedMs / graphRangeMs;
  unsigned long timeInWindowMs = elapsedMs % graphRangeMs;

  // Once the selected range is full, clear and begin a new window.
  if (cycle != graphLastCycle)
  {
    graphLastCycle = cycle;
    drawRunGraphGrid();
    graphPrevX = -1;
    graphPrevY = -1;
    graphPrevTargetY = -1;
  }

  int x = GRAPH_X + (int)(((uint64_t)timeInWindowMs * (GRAPH_W - 1)) / graphRangeMs);
  if (x >= GRAPH_X + GRAPH_W) x = GRAPH_X + GRAPH_W - 1;
  int y = graphYForRPM(currentRPM);
  int targetY = graphYForRPM(graphTargetRPM());

  if (graphPrevX == -1)
  {
    fillRect(x, y, 2, 2, LINE_R, LINE_G, LINE_B);
    fillRect(x, targetY, 3, 1, ACCENT2_R, ACCENT2_G, ACCENT2_B);
  }
  else
  {
    // Actual RPM is a solid cyan trace; target RPM is a dashed magenta trace.
    drawLine(graphPrevX, graphPrevY, x, y, LINE_R, LINE_G, LINE_B);
    if (((x - GRAPH_X) / 6) % 2 == 0)
      drawLine(graphPrevX, graphPrevTargetY, x, targetY,
               ACCENT2_R, ACCENT2_G, ACCENT2_B);
  }

  graphPrevX = x;
  graphPrevY = y;
  graphPrevTargetY = targetY;
  drawRunGraphMetrics();
}

void markDispenseOnGraph()
{
  if (graphPrevX != -1)
    fillCircle(graphPrevX, graphPrevY, 3, YELLOW_R, YELLOW_G, YELLOW_B);
}

void updateRunHeader()
{
  bool ok = linkOK();
  int vac = vacShown() ? 1 : 0;
  int key = (ok ? 1 : 0) | (vac ? 2 : 0) | (tel.disp ? 4 : 0) | (tel.state << 3) | (runManual ? 64 : 0);
  if (key == lastHdrKey) return;
  lastHdrKey = key;

  fillRect(10, 8, 125, 36, PANEL_R, PANEL_G, PANEL_B);
  const char *title = (tel.state == 3) ? "STOPPING" : (runManual ? "MANUAL" : "RUNNING");
  drawText(title, 15, 19, 2, WHITE_R, WHITE_G, WHITE_B);

  fillRect(135, 8, 210, 36, PANEL_R, PANEL_G, PANEL_B);
  if (!ok)
  {
    drawText("NO LINK", 145, 19, 2, RED_R, RED_G, RED_B);
  }
  else
  {
    if (vac) drawText("VAC ON", 145, 19, 2, GREEN_R, GREEN_G, GREEN_B);
    else     drawText("VAC OFF", 145, 19, 2, GREY_R, GREY_G, GREY_B);
    if (tel.disp)
    {
      drawText("DISP", 245, 19, 2, YELLOW_R, YELLOW_G, YELLOW_B);
      fillCircle(315, 26, 7, YELLOW_R, YELLOW_G, YELLOW_B);
    }
  }
}

void updateRunInfoPanel()
{
  int remainingShown = stageTimeInMinutes ? (max(0, tel.rem) + 59) / 60 : max(0, tel.rem);
  int key = tel.state * 100000 + tel.stage * 10000 + (remainingShown % 10000);
  if (key == lastInfoKey) return;
  lastInfoKey = key;

  fillRect(15, 218, 270, 20, BG_R, BG_G, BG_B);
  char label[24];
  if (tel.state == 3)       strcpy(label, "SPINNING DOWN");
  else if (runManual)       strcpy(label, "MANUAL SPIN");
  else                      sprintf(label, "STAGE %d OF %d", tel.stage + 1, stageCount);
  drawText(label, 15, 218, 2, GREY_R, GREY_G, GREY_B);

  fillRect(350, 218, 130, 20, BG_R, BG_G, BG_B);
  if (!runManual && tel.state == 1)
  {
    drawIntPadded(remainingShown, 1, 354, 218, 2, WHITE_R, WHITE_G, WHITE_B);
    drawText(timeUnitLong(), 414, 218, 1, GREY_R, GREY_G, GREY_B);
  }
}

void updateRunScreen()
{
  if (linkOK()) currentRPM = tel.rpm;

  if (tel.disp && !prevDisp) markDispenseOnGraph();
  prevDisp = tel.disp;

  updateRunGauge();
  updateRunInfoPanel();
  updateRunHeader();
  // spinner is animated separately in loop() at ~30 fps
}


// ============================================================
// COMPLETION SCREEN
// ============================================================

void drawCompleteScreen()
{
  fillScreen(BG_R, BG_G, BG_B);

  // Centered success badge: cyan ring, violet outer accent, mint OK.
  drawCircleOutline(240, 105, 53, 2, ACCENT2_R, ACCENT2_G, ACCENT2_B);
  fillCircle(240, 105, 43, 20, 31, 43);
  drawCircleOutline(240, 105, 43, 3, LINE_R, LINE_G, LINE_B);
  drawText("OK", 222, 93, 3, GREEN_R, GREEN_G, GREEN_B);

  // Centered completion title and instruction with generous spacing.
  drawText("COATING COMPLETE", 138, 174, 2, WHITE_R, WHITE_G, WHITE_B);
  fillRect(100, 205, 280, 3, LINE_R, LINE_G, LINE_B);
  drawText("TAP OR PRESS KNOB TO CONTINUE", 100, 228, 1, GREY_R, GREY_G, GREY_B);

  completeScreenStart = millis();
}

// Smooth expanding cyan/violet rings; non-blocking and does not affect controls.
void updateCompleteAnimation()
{
  static unsigned long lastFrame = 0;
  static int phase = 0;
  unsigned long now = millis();
  if (now - lastFrame < 90) return;
  lastFrame = now;

  // Erase the previous ring, keeping the badge and text intact.
  drawCircleOutline(240, 105, 49 + (phase % 3) * 5, 2, BG_R, BG_G, BG_B);
  int radius = 49 + ((phase + 1) % 3) * 5;
  bool violet = (phase % 2) != 0;
  uint8_t rr = violet ? ACCENT2_R : LINE_R;
  uint8_t gg = violet ? ACCENT2_G : LINE_G;
  uint8_t bb = violet ? ACCENT2_B : LINE_B;
  drawCircleOutline(240, 105, radius, 2, rr, gg, bb);
  phase = (phase + 1) % 6;
}


// ============================================================
// RUN CONTROL  (commands go to the slave, the slave runs it)
// ============================================================

void enterRunScreen(bool manual)
{
  runManual = manual;
  running = true;
  runtimeAccumStart = millis();
  currentScreen = SCR_RUN;

  peakTarget = 0;
  if (manual) peakTarget = max(manualRpmUi, tel.man);
  else for (int i = 0; i < stageCount; i++) if (stages[i].rpm > peakTarget) peakTarget = stages[i].rpm;
  gaugeMax = niceMax(peakTarget);
  configureRunGraphTimeRange();

  drawRunScreenStatic();
  lastDynamicUpdate = 0;
  lastGraphUpdate = millis();
}

void leaveRun(bool finished)
{
  running = false;
  sessionRuntimeSec += (millis() - runtimeAccumStart) / 1000;

  if (finished)
  {
    currentScreen = SCR_COMPLETE;
    drawCompleteScreen();
  }
  else goHome();
}

void startRun()
{
  if (!linkOK()) { toast("NO LINK TO SLAVE"); return; }
  startPending(P_GO, 0);
  enterRunScreen(false);
}

void requestStop()
{
  startPending(P_STP, 0);
}


// ============================================================
// ROTARY ENCODER IN THE UI  (events arrive inside telemetry)
// ============================================================

void uiEncoder(int d)
{
  switch (currentScreen)
  {
    case SCR_KEYPAD:
      keypadEncoder(d);
      break;

    case SCR_STAGE_EDIT:
      stageEncoder(d);
      break;

    case SCR_VAC:
      setVacAngle(angShown() + d * ENC_STEP_ANGLE * accel(d));
      break;

    case SCR_SETTINGS:
      manualRpmUi = constrain(manualRpmUi + d * ENC_STEP_RPM * accel(d), 0, RPM_LIMIT);
      break;

    case SCR_DISPENSE:
      dispMlUi = constrain(dispMlUi + d, 1, 20);
      break;

    case SCR_CALIB:
      if (calFocus == 0) calSpeedUi = constrain(calSpeedUi + d, 1, 100);
      else               calSecUi   = constrain(calSecUi + d * accel(d), 1, 600);
      break;

    case SCR_RUN:
      if (runManual)
      {
        int base = (pend == P_MAN) ? pendArg : tel.man;
        startPending(P_MAN, constrain(base + d * ENC_STEP_RPM * accel(d), 0, RPM_LIMIT));
      }
      break;

    default:
      break;
  }
}

void uiButton(int type)
{
  if (currentScreen == SCR_SLEEP) { wakeFromSleep(); return; }

  switch (currentScreen)
  {
    case SCR_HOME:
      if (type == 1) startRun();
      break;

    case SCR_MENU:
      if (type == 1) startRun();
      else goHome();
      break;

    case SCR_STAGE_EDIT:
      if (type == 1)
      {
        int old = stageFocus;
        stageFocus = (stageFocus + 1) % 5;
        drawStageRow(old);
        drawStageRow(stageFocus);
      }
      else { currentScreen = SCR_MENU; drawMenuScreen(); }
      break;

    case SCR_KEYPAD:
      if (type == 1) keypadCommit();
      else returnFromKeypad();
      break;

    case SCR_VAC:
      if (type == 1) setVacuum(!vacShown());
      else goHome();
      break;

    case SCR_SETTINGS:
      if (type == 1) settingsSpin();
      else goHome();
      break;

    case SCR_DISPENSE:
      if (type == 1) dispenseNow(+1);
      else goHome();
      break;

    case SCR_CALIB:
      if (type == 1) { calFocus = 1 - calFocus; }
      else calibComplete();
      break;

    case SCR_COMPLETE:
      goHome();
      break;

    default:
      break;     // RUN: the slave already stopped the motor on a short press
  }
}

// called at the very top of every loop(): acts on the knob the moment its frame has arrived,
// independent of the 10 Hz telemetry
void handleEncoderEvents()
{
  if (!knobValid) return;

  int pos, bseq, btype;
  portENTER_CRITICAL(&telMux);
  pos = knobPos; bseq = knobBtnSeq; btype = knobBtnType;
  portEXIT_CRITICAL(&telMux);

  if (!encInit)
  {
    lastEncPos = pos;
    lastBtnSeq = bseq;
    encInit = true;
    return;
  }

  int d = pos - lastEncPos;
  lastEncPos = pos;
  bool b = (bseq != lastBtnSeq);
  lastBtnSeq = bseq;

  if (d) { knobNote(d); uiEncoder(d); }
  if (b) uiButton(btype);
}

// keeps the master screen in step with whatever the slave is doing
// (also covers runs started / stopped with the rotary encoder)
void followSlave()
{
  static uint32_t lastSeq = 0;
  if (telSeq == lastSeq) return;
  lastSeq = telSeq;

  if (tel.man != lastTelMan)
  {
    lastTelMan = tel.man;
    manualRpmUi = tel.man;
  }

  if (pend != P_NONE) return;

  bool active = (tel.state == 1 || tel.state == 2 || tel.state == 3);

  if (currentScreen == SCR_SLEEP)
  {
    if (active)
    {
      wakeFromSleep();
      enterRunScreen(tel.state == 2);
    }
    return;
  }
  if (currentScreen == SCR_SHUTDOWN) return;

  if (active && currentScreen != SCR_RUN)
  {
    enterRunScreen(tel.state == 2);
  }
  else if (!active && currentScreen == SCR_RUN)
  {
    leaveRun(tel.end == 1);
  }
}


// ============================================================
// INPUT TASKS  (run on core 0, independent of the display loop)
//   touchTask : reads the touch panel every ~1 ms and queues taps
//   linkTask  : reads telemetry from the slave
// Drawing (core 1) can take as long as it likes - no tap and no
// telemetry frame is missed while the screen is being redrawn.
// ============================================================

#define TOUCH_RELEASE_MS       40    // finger off the glass this long = released
#define TOUCH_EVENT_MAX_AGE_MS 400   // taps older than this are discarded

struct TouchEvt { int16_t x; int16_t y; uint32_t t; };
QueueHandle_t touchQ = NULL;
volatile bool touchHeld = false;     // finger currently down (used by hold-to-power-down)

void touchTask(void *arg)
{
  bool latched = false;
  unsigned long lastTouchMs = 0;

  for (;;)
  {
    int x = 0, y = 0;
    bool raw = getTouch(x, y);
    unsigned long now = millis();

    if (raw)
    {
      lastTouchMs = now;
      if (!latched)                          // ONE event per touch
      {
        latched = true;
        touchHeld = true;
        TouchEvt ev = { (int16_t)x, (int16_t)y, (uint32_t)now };
        xQueueSend(touchQ, &ev, 0);
      }
    }
    else if (latched && now - lastTouchMs > TOUCH_RELEASE_MS)
    {
      latched = false;
      touchHeld = false;
    }

    vTaskDelay(1);
  }
}

void linkTask(void *arg)
{
  // poll every ~100 us instead of every 1 ms tick; yield a full tick every 8th round so the
  // idle task / watchdog on core 0 still gets its time
  uint8_t n = 0;
  for (;;)
  {
    linkPoll();
    if (++n >= 8) { n = 0; vTaskDelay(1); }
    else delayMicroseconds(100);
  }
}


// ============================================================
// SETUP
// ============================================================

void setup()
{
  Serial.begin(115200);

  pinMode(TFT_CS, OUTPUT);
  pinMode(TFT_DC, OUTPUT);
  pinMode(TFT_RST, OUTPUT);
  pinMode(TFT_WR, OUTPUT);
  pinMode(TFT_RD, OUTPUT);
  pinMode(TFT_BL, OUTPUT);

  pinMode(TFT_D0, OUTPUT);
  pinMode(TFT_D1, OUTPUT);
  pinMode(TFT_D2, OUTPUT);
  pinMode(TFT_D3, OUTPUT);
  pinMode(TFT_D4, OUTPUT);
  pinMode(TFT_D5, OUTPUT);
  pinMode(TFT_D6, OUTPUT);
  pinMode(TFT_D7, OUTPUT);

  digitalWrite(TFT_WR, HIGH);
  digitalWrite(TFT_RD, HIGH);
  digitalWrite(TFT_DC, HIGH);
  digitalWrite(TFT_BL, HIGH);
  digitalWrite(TFT_CS, LOW);

  buildBusTables();

  pinMode(T_CS, OUTPUT);
  digitalWrite(T_CS, HIGH);
  touchSPI.begin(T_CLK, T_DOUT, T_DIN, T_CS);

  LINK.setRxBufferSize(512);
#if defined(ESP_ARDUINO_VERSION_MAJOR) && ESP_ARDUINO_VERSION_MAJOR >= 3
  LINK.setTxBufferSize(512);
#endif
  LINK.begin(LINK_BAUD, SERIAL_8N1, LINK_RX, LINK_TX);

  touchQ = xQueueCreate(4, sizeof(TouchEvt));
  xTaskCreatePinnedToCore(touchTask, "touch", 5120, NULL, 2, NULL, 0);
  xTaskCreatePinnedToCore(linkTask,  "link",  5120, NULL, 2, NULL, 0);

  Serial.println();
  Serial.println("==============================");
  Serial.println("   SPIN COATER MASTER UI v2");
  Serial.println("==============================");

  initILI9488();
  delay(200);

  bootAnimation();

  currentScreen = SCR_HOME;
  drawHomeScreen();

  Serial.println("UI READY");
}


// ============================================================
// TOUCH HANDLERS  (called from loop() with queued taps)
// ============================================================

void handleHomeTouch(int x, int y)
{
  if (inside(x, y, 310, 65, 155, 48))
  {
    flashButton(310, 65, 155, 48, 150, 240, 220);
    startRun();
    return;
  }

  if (inside(x, y, 310, 118, 155, 48))
  {
    flashButton(310, 118, 155, 48, 90, 150, 156);
    currentScreen = SCR_MENU;
    drawMenuScreen();
    return;
  }

  if (inside(x, y, 310, 171, 155, 48))
  {
    stopHeld = true;                  // hold 1.5 s to power down (checked in loop)
    stopPressStart = millis();
    return;
  }

  if (inside(x, y, 165, 230, 140, 70))
  {
    currentScreen = SCR_VAC;
    drawVacScreen();
    return;
  }

  if (inside(x, y, 315, 230, 150, 70))
  {
    flashButton(315, 230, 150, 70, 0, 229, 255);
    currentScreen = SCR_DISPENSE;
    drawDispenseScreen();
    return;
  }
}

void handleRunTouch(int x, int y)
{
  if (inside(x, y, 350, 6, 124, 40))
  {
    flashButton(350, 6, 124, 40, 255, 150, 140);
    requestStop();
    lastHdrKey = -1;
    lastInfoKey = -1;
    drawButton(350, 6, 124, 40, 112, 52, 62, RED_R, RED_G, RED_B, "STOP", 2);
  }
  else if (runManual && inside(x, y, 25, 100, 80, 50))
  {
    int base = (pend == P_MAN) ? pendArg : tel.man;
    startPending(P_MAN, constrain(base - 100, 0, RPM_LIMIT));
  }
  else if (runManual && inside(x, y, 375, 100, 80, 50))
  {
    int base = (pend == P_MAN) ? pendArg : tel.man;
    startPending(P_MAN, constrain(base + 100, 0, RPM_LIMIT));
  }
}

void handleTouch(int x, int y)
{
  if (currentScreen == SCR_SLEEP)    { wakeFromSleep(); return; }
  if (currentScreen == SCR_COMPLETE) { goHome(); return; }

  switch (currentScreen)
  {
    case SCR_HOME:       handleHomeTouch(x, y);     break;
    case SCR_MENU:       handleMenuTouch(x, y);     break;
    case SCR_STAGE_EDIT: handleStageEditTouch(x, y); break;
    case SCR_KEYPAD:     handleKeypadTouch(x, y);   break;
    case SCR_VAC:        handleVacTouch(x, y);      break;
    case SCR_SETTINGS:   handleSettingsTouch(x, y); break;
    case SCR_DISPENSE:   handleDispenseTouch(x, y); break;
    case SCR_CALIB:      handleCalibTouch(x, y);    break;
    case SCR_RUN:        handleRunTouch(x, y);      break;
    default: break;
  }
}


// ============================================================
// LOOP  (drawing + logic only; input is handled by the tasks)
// ============================================================

// diagnostics: where does the knob input get lost?  (shown at the bottom of SETTINGS)
//   KNOB POS   = encoder counter reported by the slave (must change on EVERY click)
//   FRAMES/S   = telemetry frames received per second (should be ~10 or more)
//   LOOP MAX   = longest time the display loop was busy in the last second
unsigned long diagLastLoop = 0, diagWinStart = 0;
unsigned long diagLoopMax = 0, diagLoopShown = 0;
uint32_t diagSeq0 = 0, diagFps = 0;

void updateDiagLine()
{
  static unsigned long lastDiagDraw = 0;
  if (millis() - lastDiagDraw < 250) return;     // never let the diagnostics line slow the knob
  lastDiagDraw = millis();
  char b[64];
  sprintf(b, "DIAG: KNOB POS %d  FRAMES/S %lu  LOOP MAX %lu MS",
          (int)knobPos, (unsigned long)diagFps, diagLoopShown);
  if (strcmp(b, diagLast) == 0) return;
  strcpy(diagLast, b);
  fillRect(15, 290, 450, 14, BG_R, BG_G, BG_B);
  drawText(b, 20, 293, 1, YELLOW_R, YELLOW_G, YELLOW_B);
}

void loop()
{
  unsigned long tLoop = millis();
  unsigned long dLoop = tLoop - diagLastLoop;
  diagLastLoop = tLoop;
  if (dLoop > diagLoopMax) diagLoopMax = dLoop;
  if (tLoop - diagWinStart >= 1000)
  {
    diagFps = telSeq - diagSeq0;
    diagSeq0 = telSeq;
    diagWinStart = tLoop;
    diagLoopShown = diagLoopMax;
    diagLoopMax = 0;
  }

  // ---------------- knob first, then link housekeeping ----------------
  handleEncoderEvents();

  pendService();
  syncService();
  recipeSyncService();
  followSlave();

  unsigned long now = millis();

  if (toastActive && now > toastUntil)
  {
    toastActive = false;
    redrawCurrent();
  }

  // ---------------- live screen updates ----------------
  if (currentScreen == SCR_RUN)
  {
    if (now - lastDynamicUpdate >= 150)
    {
      lastDynamicUpdate = now;
      updateRunScreen();
    }
    if (currentScreen == SCR_RUN && now - lastGraphUpdate >= 300)
    {
      lastGraphUpdate = now;
      updateRunGraphPoint();
    }
    static unsigned long lastSpin = 0;
    if (currentScreen == SCR_RUN && now - lastSpin >= 33)      // smooth ~30 fps spinner
    {
      lastSpin = now;
      updateSpinner();
    }
  }
  else if (currentScreen == SCR_HOME)
  {
    updateHomeLive();
    if (!stopHeld) pulseHomeStatusDot();
  }
  else if (currentScreen == SCR_VAC)       updateVacLive();
  else if (currentScreen == SCR_SETTINGS)  { updateSettingsLive(); updateDiagLine(); }
  else if (currentScreen == SCR_DISPENSE)  updateDispenseLive();
  else if (currentScreen == SCR_CALIB)     updateCalibLive();

  if (currentScreen == SCR_COMPLETE) updateCompleteAnimation();
  if (currentScreen == SCR_COMPLETE && now - completeScreenStart > 4000) goHome();

  // ---------------- hold STOP on HOME to power down ----------------
  if (currentScreen == SCR_HOME && stopHeld)
  {
    if (touchHeld)
    {
      float pct = (float)(millis() - stopPressStart) / 1500.0;
      updateHoldProgressBar(pct);

      if (millis() - stopPressStart > 1500)
      {
        stopHeld = false;
        currentScreen = SCR_SHUTDOWN;
        shutdownAnimation();
        currentScreen = SCR_SLEEP;
      }
    }
    else
    {
      stopHeld = false;
      fillRect(310, 221, 155, 5, PANEL_R, PANEL_G, PANEL_B);
    }
  }

  // ---------------- taps queued by the touch task ----------------
  TouchEvt ev;
  int handled = 0;
  while (handled < 3 && xQueueReceive(touchQ, &ev, 0) == pdTRUE)
  {
    handled++;
    if ((uint32_t)(millis() - ev.t) > TOUCH_EVENT_MAX_AGE_MS) continue;   // stale tap
    if (toastActive) { toastActive = false; redrawCurrent(); continue; }  // tap closes the message
    handleTouch(ev.x, ev.y);
  }
}
