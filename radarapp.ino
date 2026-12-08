// ============================================================
//  Arduino Uno R3 - Mini Radar (0..180 derece Yarim Daire, 50 cm)
//  Parcalar: HC-SR04, SG90 servo, Nokia 5110 (PCD8544), buzzer
//  Harici kutuphane gerekmez.
//
//  OZELLIKLER:
//  - 0..180 derece mutlak kalibrasyonlu tarama (600..2400 us).
//    Hangi acida reset atilirsa atilsin servo yalnizca 0..180
//    fiziksel yayinda hareket eder; 180..360 kaymasi imkansizdir.
//  - Nokia 5110 (84x48, kontrast=45, LED kapali) tam ekran yarim
//    daire radar arayuzu. Ekranda yazi/aci gosterilmez, yalnizca
//    tespit edilen SON 5 NOKTANIN konumu cizilir.
//  - 50 cm ve altinda cisim goruldugunde cizer ve buzzer oter.
//  - Dusuk akim korumali (Soft-Duty PWM) servo surucusu + LCD tazeleme.
//
//  DEBUG: Seri Monitor 9600 baud. 'h' gonderin -> komut listesi.
// ============================================================
#include <avr/pgmspace.h>
#include <avr/wdt.h>
#include <util/atomic.h>

// ------------------------------------------------------------
// Pin Baglantilari
// ------------------------------------------------------------
// Nokia 5110 : RST->D12, CE->D11, DC->D10, DIN->D9, CLK->D8,
//              VCC->3.3V, BL->BOS (isik kapali), GND->GND
const uint8_t LCD_RST_PIN = 12;
const uint8_t LCD_CE_PIN  = 11;
const uint8_t LCD_DC_PIN  = 10;
const uint8_t LCD_DIN_PIN = 9;
const uint8_t LCD_CLK_PIN = 8;

// HC-SR04    : VCC->5V, Trig->A1, Echo->A0, GND->GND
const uint8_t TRIG_PIN = A1;
const uint8_t ECHO_PIN = A0;

// Buzzer     : (+) uzun bacak -> D3, (-) -> GND
const uint8_t BUZZER_PIN = 3;

// SG90 Servo : Turuncu(sinyal)->D2, Kirmizi->5V, Kahverengi->GND
const uint8_t SERVO_PIN = 2;

// ------------------------------------------------------------
// Ayarlar
// ------------------------------------------------------------
const uint8_t  LCD_CONTRAST     = 36;     // Nokia 5110 ideal kontrast (Vop)
const uint16_t BEEP_MS          = 35;     // Cisim tespitinde bip suresi (ms)

const int      ANGLE_MIN        = 0;
const int      ANGLE_MAX        = 180;
const int      ANGLE_STEP       = 2;
const int      RANGE_CM         = 50;     // 50 cm'e kadar cizer ve oter
const uint8_t  MAX_RECENT_HITS  = 5;      // Ekranda yalnizca son 5 nokta gorunur

// SABIT ADIM PERYODU: onune cisim ciksa da cikmasa da, JSON veya Normal modda
// her adim esit ve akici surede akar!
const uint16_t STEP_PERIOD_MS   = 230;    // Her 2* adim icin sabit toplam sure (ms)
const uint16_t ECHO_TIMEOUT_US  = 12000;  // ~200 cm tavan (50 cm radar icin fazlasiyla yeterli; 25 ms/200 ms takilmayi onler!)

const uint16_t SERVO_SETTLE_MS  = 25;     // Darbe sonrasi sakinlesme suresi
const uint16_t VCC_WARN_MV      = 4400;   // Bunun alti "VOLTAJ DUSUK" uyarisi
const uint16_t VCC_CRIT_MV      = 3200;   // Sert voltaj cukurunda LCD donanim reseti
const uint16_t SERVO_OFF_WAIT   = 200;    // Servo kapaliyken olcum araligi (ms)

// Ekran geometrisi: Tam ekran YARIM DAIRE (84x48)
// Merkez alt-orta (42, 46), yaricap 41 -> X: 1..83, Y: 5..46
const uint8_t LCD_W    = 84;
const uint8_t LCD_H    = 48;
const int     CX       = 42;
const int     CY       = 46;
const int     RADIUS   = 41;              // 50 cm = 41 piksel yarim daire

// ------------------------------------------------------------
// Canli degistirilebilen debug ayarlari (Seri Monitor komutlari)
// ------------------------------------------------------------
bool     enableServo        = true;   // 'v'
bool     enableBuzzer       = true;   // 'z'
bool     buzzerPassive      = true;   // 'm'  true: tone(), false: aktif buzzer HIGH/LOW
bool     enableWatchdog     = true;   // 'w'
bool     watchdogArmed      = false;
bool     verbose            = false;  // 'd'  zamanlama + RAM bilgisi
bool     paused             = false;  // 'p'
bool     quiet              = false;  // 'q'  adim satirlarini gizle
bool     pcAppMode          = false;  // 'j'  PC uygulamasi icin JSON telemetri modu <-> Normal cikti
bool     lcdBlinkTest       = false;  // 'l'  LCD yan-son donanim testi
uint8_t  contrast           = LCD_CONTRAST;  // '+' '-'
uint8_t  lcdBias            = 0x14;          // 'b'

// SG90 Mutlak Aci Kalibrasyonu (0..180 derece tam haritalama!)
// SG90 fiziksel olarak yalnizca bu darbe araliginda (0..180*) doner;
// disina cikmasi veya 180..360'a kaymasi donanimsal olarak imkansizdir.
int      servoUs0           = 680;    // '[' ']'  0 derece darbe genisligi (us) - mekanik stoper oncesi guvenli sinir
int      servoUs180         = 2250;   // '{' '}'  180 derece darbe genisligi (us) - mekanik stoper oncesi guvenli sinir
uint8_t  servoFrameMs       = 55;     // 'f' 'F'  darbe sonrasi bekleme (ms - dusuk akim korumasi)
uint8_t  servoPulsesPerStep = 1;      // Tek mikro darbe: ikili H-koprusu kalkis cokmesini (brownout) kesin onler!

// ------------------------------------------------------------
// Son 5 tespit noktasi tamponu (FIFO / dairesel kuyruk)
// ------------------------------------------------------------
struct HitPoint {
  uint8_t angle;
  uint8_t cm;
  bool    valid;
};

HitPoint recentHits[MAX_RECENT_HITS];
uint8_t  hitHead  = 0;   // Siradaki yazilacak indeks
uint8_t  hitCount = 0;   // Gecerli nokta sayisi (en fazla 5)

// ------------------------------------------------------------
// Reset/kilitlenme ve son servo acisi izleme (.noinit RAM)
// Reset aninda servo hangi acidaysa (orn. 180*), yeni baslangicta
// darbe dogrudan o acidan devam eder -> ani sicrama ve yon sasirmasi olmaz!
// ------------------------------------------------------------
enum Stage : uint8_t {
  ST_BOOT = 0, ST_SETUP, ST_SERIAL, ST_SERVO, ST_MEASURE, ST_BUZZER, ST_DRAW, ST_PRINT, ST_PAUSE
};
const char *const STAGE_NAMES[] = {
  "BOOT", "SETUP", "SERI", "SERVO", "OLCUM", "BUZZER", "EKRAN", "YAZDIRMA", "DURAKLAT"
};

const uint16_t CRUMB_MAGIC = 0xA55E;
struct Crumb {
  uint16_t magic;
  uint8_t  stage;
  uint8_t  angle;
  int8_t   dir;
  uint8_t  wdtFired;
  uint8_t  lastMcusr;
  uint16_t lastVminMv;
  uint16_t resetCount;
  // Reset olsa bile ekranda kaybolmamasi icin son 5 nokta, kontrast ve PC JSON modu korunur!
  uint8_t  savedContrast;
  uint8_t  savedPcMode;
  uint8_t  savedHitHead;
  uint8_t  savedHitCount;
  HitPoint savedHits[MAX_RECENT_HITS];
};
Crumb crumb __attribute__((section(".noinit")));

void syncHitsToCrumb() {
  crumb.savedHitHead  = hitHead;
  crumb.savedHitCount = hitCount;
  for (uint8_t i = 0; i < MAX_RECENT_HITS; i++) {
    crumb.savedHits[i] = recentHits[i];
  }
}

void clearHits() {
  for (uint8_t i = 0; i < MAX_RECENT_HITS; i++) {
    recentHits[i].valid = false;
  }
  hitHead  = 0;
  hitCount = 0;
  syncHitsToCrumb();
}

void recordHit(int angle, int cm) {
  if (hitCount > 0) {
    uint8_t lastIdx = (hitHead + MAX_RECENT_HITS - 1) % MAX_RECENT_HITS;
    if (recentHits[lastIdx].valid && recentHits[lastIdx].angle == (uint8_t)angle) {
      recentHits[lastIdx].cm = (uint8_t)cm;
      syncHitsToCrumb();
      return;
    }
  }
  recentHits[hitHead].angle = (uint8_t)angle;
  recentHits[hitHead].cm    = (uint8_t)cm;
  recentHits[hitHead].valid = true;
  hitHead = (hitHead + 1) % MAX_RECENT_HITS;
  if (hitCount < MAX_RECENT_HITS) hitCount++;
  syncHitsToCrumb();
}

uint8_t  prevResetStage  = 0;
uint8_t  prevResetAngle  = 90;
int8_t   prevResetDir    = ANGLE_STEP;
uint8_t  prevWdtFired    = 0;
uint8_t  prevMcusr       = 0;
uint16_t prevLastVminMv  = 0;
bool     hadValidCrumb   = false;

void setStage(uint8_t s) { crumb.stage = s; }

ISR(WDT_vect) {
  crumb.wdtFired = 1;
}

void watchdogStart() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    wdt_reset();
    WDTCSR = _BV(WDCE) | _BV(WDE);
    WDTCSR = _BV(WDIE) | _BV(WDE) | _BV(WDP2) | _BV(WDP1) | _BV(WDP0); // ~2 sn
  }
}

void watchdogStop() {
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    wdt_reset();
    MCUSR &= ~_BV(WDRF);
    WDTCSR = _BV(WDCE) | _BV(WDE);
    WDTCSR = 0;
  }
}

inline void feedWatchdog() {
  if (enableWatchdog && watchdogArmed) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
      wdt_reset();
      WDTCSR |= _BV(WDIE);
    }
    if (crumb.wdtFired) {
      crumb.wdtFired = 0;
      Serial.println(F("!! UYARI: Bir adim 2 sn'den uzun surdu (watchdog esigi)"));
    }
  }
}

// ------------------------------------------------------------
// Global degiskenler
// ------------------------------------------------------------
uint8_t lcdBuffer[LCD_W * LCD_H / 8];

int     currentAngle = 0;
int     sweepDir     = ANGLE_STEP;

enum EchoStatus : uint8_t { ECHO_OK, ECHO_NONE, ECHO_NO_START, ECHO_STUCK, ECHO_TOO_CLOSE };
const char *const ECHO_NAMES[] = { "OK", "MENZIL_DISI", "SENSOR_CEVAPSIZ", "ECHO_TAKILI", "COK_YAKIN" };
EchoStatus    lastStatus    = ECHO_NONE;
unsigned long lastEchoUs    = 0;
unsigned long lastWaitLowUs = 0;

uint16_t statCount[5]   = {0, 0, 0, 0, 0};
uint16_t statRecover    = 0;
uint16_t statLcdReset   = 0;
uint8_t  failStreak     = 0;
uint16_t statVminMv     = 9999;
uint16_t stepVminMv     = 9999;
uint16_t stepVccMv      = 0;
uint32_t frameSeq       = 0;   // PC uygulamasi icin artan paket sira numarasi

// Kontrast taramasi ('s') icin minimal 5x7 font
struct Glyph { char ch; uint8_t cols[5]; };
const Glyph FONT[] PROGMEM = {
  {'0', {0x3E, 0x51, 0x49, 0x45, 0x3E}},
  {'1', {0x00, 0x42, 0x7F, 0x40, 0x00}},
  {'2', {0x42, 0x61, 0x51, 0x49, 0x46}},
  {'3', {0x21, 0x41, 0x45, 0x4B, 0x31}},
  {'4', {0x18, 0x14, 0x12, 0x7F, 0x10}},
  {'5', {0x27, 0x45, 0x45, 0x45, 0x39}},
  {'6', {0x3C, 0x4A, 0x49, 0x49, 0x30}},
  {'7', {0x01, 0x71, 0x09, 0x05, 0x03}},
  {'8', {0x36, 0x49, 0x49, 0x49, 0x36}},
  {'9', {0x06, 0x49, 0x49, 0x29, 0x1E}},
  {'C', {0x3E, 0x41, 0x41, 0x41, 0x22}},
  {':', {0x00, 0x14, 0x14, 0x00, 0x00}},
};
const uint8_t FONT_COUNT = sizeof(FONT) / sizeof(FONT[0]);

// ============================================================
// Besleme voltaji olcumu (dahili 1.1V referansa gore Vcc)
// ============================================================
void adcSetupBandgap() {
  ADMUX = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  delay(2);
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC)) {}
}

uint16_t readVccMv() {
  const uint8_t muxBg = _BV(REFS0) | _BV(MUX3) | _BV(MUX2) | _BV(MUX1);
  if (ADMUX != muxBg) {
    ADMUX = muxBg;
    delayMicroseconds(350);
  }
  ADCSRA |= _BV(ADSC);
  while (bit_is_set(ADCSRA, ADSC)) {}
  uint16_t raw = ADC;
  if (raw < 180 || raw > 460) return 0;
  return (uint16_t)(1125300UL / raw);
}

void sampleVcc() {
  uint16_t mv = readVccMv();
  stepVccMv = mv;
  if (mv > 0 && mv < stepVminMv) stepVminMv = mv;
}

// ============================================================
// Servo surucusu: Mutlak 0..180* Sinirli & Akim Korumali (Soft-Duty)
// ============================================================
int servoCurrentUs = -1;

int angleToUs(int angle) {
  int clamped = constrain(angle, ANGLE_MIN, ANGLE_MAX);
  int us = map(clamped, 0, 180, servoUs0, servoUs180);
  int lo = min(servoUs0, servoUs180);
  int hi = max(servoUs0, servoUs180);
  return constrain(us, lo, hi);
}

void servoSendOnePulse(int us) {
  // Donanim guvenlik kilidi: SG90 darbesi asla 500..2500 us disina cikamaz
  us = constrain(us, 500, 2500);
  ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
    digitalWrite(SERVO_PIN, HIGH);
    delayMicroseconds(us);
    digitalWrite(SERVO_PIN, LOW);
  }
}

void servoStart() {
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(SERVO_PIN, LOW);
}

void servoStop() {
  digitalWrite(SERVO_PIN, LOW);
}

void servoMoveSmooth(int angle) {
  angle = constrain(angle, ANGLE_MIN, ANGLE_MAX);
  int target = angleToUs(angle);
  if (servoCurrentUs < 0) servoCurrentUs = target;

  if (target == servoCurrentUs) {
    servoSendOnePulse(target);
    unsigned long t = millis();
    while (millis() - t < SERVO_SETTLE_MS) sampleVcc();
    return;
  }

  // Her 2 derecelik adimda TEK darbe gonderilir (2'li darbe 35ms aralikta USB 5V hattini cokertiyordu!)
  while (servoCurrentUs != target) {
    if (servoCurrentUs < target) servoCurrentUs = min(servoCurrentUs + 22, target);
    else                         servoCurrentUs = max(servoCurrentUs - 22, target);

    uint8_t guard = 0;
    while (readVccMv() < 4750 && guard++ < 15) {
      delay(6);
    }
    servoSendOnePulse(servoCurrentUs);
    unsigned long t = millis();
    while (millis() - t < servoFrameMs) {
      sampleVcc();
    }
    feedWatchdog();
  }
}

// ============================================================
// Nokia 5110 (PCD8544) surucusu
// ============================================================
void lcdSend(uint8_t dc, uint8_t value) {
  digitalWrite(LCD_DC_PIN, dc);
  digitalWrite(LCD_CE_PIN, LOW);
  shiftOut(LCD_DIN_PIN, LCD_CLK_PIN, MSBFIRST, value);
  digitalWrite(LCD_CE_PIN, HIGH);
}

void lcdApplyConfig() {
  lcdSend(LOW, 0x21);                     // Genisletilmis komut seti
  lcdSend(LOW, 0x80 | (contrast & 0x7F)); // Kontrast (Vop = 45)
  lcdSend(LOW, 0x04);                     // Sicaklik katsayisi
  lcdSend(LOW, lcdBias);                  // Bias (0x14 veya 0x13)
  lcdSend(LOW, 0x20);                     // Temel komut seti
  lcdSend(LOW, 0x0C);                     // Normal goruntu modu
}

void lcdInit() {
  pinMode(LCD_RST_PIN, OUTPUT);
  pinMode(LCD_CE_PIN,  OUTPUT);
  pinMode(LCD_DC_PIN,  OUTPUT);
  pinMode(LCD_DIN_PIN, OUTPUT);
  pinMode(LCD_CLK_PIN, OUTPUT);

  digitalWrite(LCD_CLK_PIN, LOW);
  digitalWrite(LCD_CE_PIN, HIGH);
  digitalWrite(LCD_RST_PIN, LOW);
  delay(60);
  digitalWrite(LCD_RST_PIN, HIGH);
  delay(15);

  lcdApplyConfig();
}

void lcdClear() { memset(lcdBuffer, 0, sizeof(lcdBuffer)); }

void lcdDisplay() {
  lcdApplyConfig();
  lcdSend(LOW, 0x80);  // X = 0
  lcdSend(LOW, 0x40);  // Y = 0
  digitalWrite(LCD_DC_PIN, HIGH);
  digitalWrite(LCD_CE_PIN, LOW);
  for (uint16_t i = 0; i < sizeof(lcdBuffer); i++) {
    shiftOut(LCD_DIN_PIN, LCD_CLK_PIN, MSBFIRST, lcdBuffer[i]);
  }
  digitalWrite(LCD_CE_PIN, HIGH);
}

void lcdPixel(int x, int y) {
  if (x < 0 || x >= LCD_W || y < 0 || y >= LCD_H) return;
  lcdBuffer[x + (y >> 3) * LCD_W] |= (1 << (y & 7));
}

void lcdLine(int x0, int y0, int x1, int y1) {
  int dx = abs(x1 - x0), sx = (x0 < x1) ? 1 : -1;
  int dy = -abs(y1 - y0), sy = (y0 < y1) ? 1 : -1;
  int err = dx + dy;
  uint16_t maxIter = 200;  // Sonsuz dongu korumasi
  while (maxIter--) {
    lcdPixel(x0, y0);
    if (x0 == x1 && y0 == y1) break;
    int e2 = 2 * err;
    if (e2 >= dy) { err += dy; x0 += sx; }
    if (e2 <= dx) { err += dx; y0 += sy; }
  }
}

// Ust YARIM DAIRE yayi (0..180 derece: y <= cy olan tum oktantlar)
void lcdUpperSemiArc(int cx, int cy, int r) {
  int x = r, y = 0, err = 1 - r;
  while (x >= y) {
    lcdPixel(cx + x, cy - y);  // 0..45*
    lcdPixel(cx + y, cy - x);  // 45..90*
    lcdPixel(cx - y, cy - x);  // 90..135*
    lcdPixel(cx - x, cy - y);  // 135..180*
    y++;
    if (err < 0) err += 2 * y + 1;
    else { x--; err += 2 * (y - x) + 1; }
  }
}

void lcdDottedRay(int angleDeg, int r) {
  float rad = angleDeg * DEG_TO_RAD;
  for (int i = 6; i <= r; i += 4) {
    lcdPixel(CX + (int)round(cos(rad) * i), CY - (int)round(sin(rad) * i));
  }
}

// Belirgin hedef noktasi (3x3 dolu + arti seklinde vurgulu blip)
void lcdBlip(int x, int y, bool isNewest) {
  for (int dx = -1; dx <= 1; dx++) {
    for (int dy = -1; dy <= 1; dy++) {
      lcdPixel(x + dx, y + dy);
    }
  }
  if (isNewest) {
    lcdPixel(x - 2, y);
    lcdPixel(x + 2, y);
    lcdPixel(x, y - 2);
    lcdPixel(x, y + 2);
  }
}

void lcdChar(int x, int y, char c) {
  for (uint8_t i = 0; i < FONT_COUNT; i++) {
    if ((char)pgm_read_byte(&FONT[i].ch) == c) {
      for (uint8_t col = 0; col < 5; col++) {
        uint8_t bits = pgm_read_byte(&FONT[i].cols[col]);
        for (uint8_t row = 0; row < 7; row++) {
          if (bits & (1 << row)) lcdPixel(x + col, y + row);
        }
      }
      return;
    }
  }
}

void lcdString(int x, int y, const char *s) {
  while (*s) { lcdChar(x, y, *s++); x += 6; }
}

// ============================================================
// HC-SR04 olcumu
// ============================================================
unsigned long rawPing(uint8_t trigPin, uint8_t echoPin) {
  pinMode(trigPin, OUTPUT);
  pinMode(echoPin, INPUT);
  digitalWrite(trigPin, LOW);
  delayMicroseconds(4);
  digitalWrite(trigPin, HIGH);
  delayMicroseconds(10);
  digitalWrite(trigPin, LOW);
  unsigned long t0 = micros();
  while (digitalRead(echoPin) == LOW) {
    if (micros() - t0 > 10000UL) return 0;
  }
  unsigned long start = micros();
  while (digitalRead(echoPin) == HIGH) {
    if (micros() - start > 30000UL) break;
  }
  return micros() - start;
}

void sensorWiringTest() {
  Serial.println(F("---- HC-SR04 KABLO TESTI ----"));
  feedWatchdog();

  digitalWrite(TRIG_PIN, LOW);
  delay(60);
  pinMode(ECHO_PIN, INPUT_PULLUP);
  delay(5);
  bool echoHighWithPullup = digitalRead(ECHO_PIN);
  pinMode(ECHO_PIN, INPUT);
  Serial.print(F("1) Echo(A0) pull-up ile: "));
  Serial.println(echoHighWithPullup ? F("HIGH -> Echo kablosu KOPUK/bosta olabilir")
                                    : F("LOW  -> Echo bir cikisa bagli (normal)"));

  uint8_t okNormal = 0;
  for (uint8_t i = 0; i < 5; i++) {
    unsigned long us = rawPing(TRIG_PIN, ECHO_PIN);
    if (us > 0) okNormal++;
    Serial.print(F("2) Normal (Trig=A1, Echo=A0) deneme ")); Serial.print(i + 1);
    Serial.print(F(": ")); Serial.print(us); Serial.println(F(" us"));
    delay(60);
    feedWatchdog();
  }

  uint8_t okSwapped = 0;
  for (uint8_t i = 0; i < 5; i++) {
    if (rawPing(ECHO_PIN, TRIG_PIN) > 0) okSwapped++;
    delay(60);
    feedWatchdog();
  }
  pinMode(TRIG_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  pinMode(ECHO_PIN, INPUT);
  Serial.print(F("3) Ters baglanti denemesi cevap: ")); Serial.print(okSwapped); Serial.println(F("/5"));

  Serial.print(F("SONUC: "));
  if (okNormal >= 3)       Serial.println(F("Sensor CALISIYOR."));
  else if (okSwapped >= 3) Serial.println(F("Trig ve Echo kablolari TERS bagli!"));
  else                     Serial.println(F("Sensor cevap vermiyor: VCC/GND/Trig/Echo kontrol edin."));
}

int measureDistanceCm() {
  // Bazi klon HC-SR04'ler onunde hicbir sey yokken Echo pinini 150-200 ms HIGH
  // tutar ve siradaki adim buradaki while dongusunde 0.2..0.9 sn DURAKSARDI!
  // Eger Echo hala onceki bos olcumden HIGH kaldiysa max 25 ms bekle; dusmezse
  // kisa Trig darbesiyle yeniden senkronla, yine dusmezse bloklamadan MENZIL_DISI don!
  unsigned long t0 = micros();
  if (digitalRead(ECHO_PIN) == HIGH) {
    while (digitalRead(ECHO_PIN) == HIGH && (micros() - t0 < 25000UL)) {}
    lastWaitLowUs = micros() - t0;
    if (digitalRead(ECHO_PIN) == HIGH) {
      lastStatus = ECHO_NONE;  // Onceki yankisiz atistan hala HIGH -> bos alan, takilmadan gec!
      lastEchoUs = ECHO_TIMEOUT_US;
      return 0;
    }
  } else {
    lastWaitLowUs = 0;
  }

  digitalWrite(TRIG_PIN, LOW);
  delayMicroseconds(4);
  digitalWrite(TRIG_PIN, HIGH);
  delayMicroseconds(10);
  digitalWrite(TRIG_PIN, LOW);

  t0 = micros();
  while (digitalRead(ECHO_PIN) == LOW) {
    if (micros() - t0 > 6000UL) {
      lastStatus = ECHO_NO_START;
      lastEchoUs = 0;
      return 0;
    }
  }

  unsigned long start = micros();
  while (digitalRead(ECHO_PIN) == HIGH) {
    if (micros() - start > ECHO_TIMEOUT_US) {
      lastStatus = ECHO_NONE;
      lastEchoUs = ECHO_TIMEOUT_US;
      return 0;
    }
  }
  lastEchoUs = micros() - start;

  int cm = (int)(lastEchoUs / 58UL);
  if (cm < 2) {
    lastStatus = ECHO_TOO_CLOSE;
    return 0;
  }
  lastStatus = ECHO_OK;
  return cm;
}

// ============================================================
// Buzzer (LCD cizimi bittikten sonra izole calisir)
// ============================================================
void buzzerOff() {
  noTone(BUZZER_PIN);
  digitalWrite(BUZZER_PIN, LOW);
}

void beepSync(int cm) {
  if (buzzerPassive) {
    unsigned int freq = map(constrain(cm, 2, RANGE_CM), 2, RANGE_CM, 2800, 1100);
    tone(BUZZER_PIN, freq);
    delay(BEEP_MS);
    noTone(BUZZER_PIN);
    digitalWrite(BUZZER_PIN, LOW);
  } else {
    digitalWrite(BUZZER_PIN, HIGH);
    delay(BEEP_MS);
    digitalWrite(BUZZER_PIN, LOW);
  }
}

// ============================================================
// Ekran cizimi: Tam ekran YARIM DAIRE (0..180*), yazi yok,
// yalnizca tarama cizgisi ve SON 5 NOKTA
// ============================================================
void drawRadar(int angle) {
  lcdClear();

  // Taban ekseni (0* sag .. 180* sol) ve merkez isareti
  lcdLine(CX - RADIUS, CY, CX + RADIUS, CY);
  lcdPixel(CX, CY - 1);

  // Yarim daire menzil halkalari: 25 cm (ic) ve 50 cm (dis)
  lcdUpperSemiArc(CX, CY, RADIUS / 2);
  lcdUpperSemiArc(CX, CY, RADIUS);

  // 45*, 90*, 135* ince noktali referans isinlari
  lcdDottedRay(45,  RADIUS);
  lcdDottedRay(90,  RADIUS);
  lcdDottedRay(135, RADIUS);

  // Yalnizca SON 5 TESPIT NOKTASI
  uint8_t newestIdx = (hitHead + MAX_RECENT_HITS - 1) % MAX_RECENT_HITS;
  for (uint8_t i = 0; i < MAX_RECENT_HITS; i++) {
    if (!recentHits[i].valid) continue;
    float rad = recentHits[i].angle * DEG_TO_RAD;
    float r   = (float)recentHits[i].cm * RADIUS / RANGE_CM;
    int bx    = CX + (int)round(cos(rad) * r);
    int by    = CY - (int)round(sin(rad) * r);
    lcdBlip(bx, by, (hitCount > 0 && i == newestIdx));
  }

  // Anlik tarama cizgisi
  float rad = angle * DEG_TO_RAD;
  int lx = CX + (int)round(cos(rad) * RADIUS);
  int ly = CY - (int)round(sin(rad) * RADIUS);
  lcdLine(CX, CY, lx, ly);

  lcdDisplay();
}

void runContrastSweep() {
  Serial.println(F(">> Kontrast taramasi basladi (25 -> 95)..."));
  for (uint8_t c = 25; c <= 95; c += 5) {
    contrast = c;
    lcdClear();
    lcdUpperSemiArc(CX, CY, RADIUS);
    lcdLine(CX - RADIUS, CY, CX + RADIUS, CY);
    char buf[10];
    snprintf(buf, sizeof(buf), "C:%d", contrast);
    lcdString(30, 24, buf);
    lcdDisplay();

    Serial.print(F("   Kontrast = ")); Serial.println(contrast);
    for (uint8_t w = 0; w < 12; w++) {
      feedWatchdog();
      delay(50);
    }
  }
  Serial.println(F(">> Tarama bitti. '+' / '-' ile istediginiz degere getirin."));
}

// ============================================================
// Debug yardimcilari
// ============================================================
int freeRam() {
  extern int __heap_start, *__brkval;
  int v;
  return (int)&v - (__brkval == 0 ? (int)&__heap_start : (int)__brkval);
}

void printHelp() {
  Serial.println(F("---- KOMUTLAR ----"));
  Serial.println(F(" j  PC UYGULAMA MODU (JSON tum veriler) <-> NORMAL seri cikti"));
  Serial.println(F(" h  yardim            g  istatistik + son 5 nokta listesi"));
  Serial.println(F(" p  duraklat/devam    q  adim satirlarini gizle/goster"));
  Serial.println(F(" d  ayrintili debug   r  istatistikleri ve noktalari sifirla"));
  Serial.println(F(" v  servo ac/kapa     f/F servo darbe araligi -/+5ms (akim ayari)"));
  Serial.println(F(" z  buzzer ac/kapa    m  buzzer pasif(tone)/aktif(HIGH)"));
  Serial.println(F(" w  watchdog ac/kapa  k  HC-SR04 kablo testi"));
  Serial.println(F(" + -  kontrast (1'er) s  otomatik kontrast taramasi (25..95)"));
  Serial.println(F(" b  bias 0x13/0x14    i  LCD donanim reseti (lcdInit)"));
  Serial.println(F(" t  LCD tum pikseller testi (1.5 sn)   l  LCD surekli yan-son testi"));
  Serial.println(F(" [ ]  0* darbe -/+10us     { }  180* darbe -/+10us"));
  Serial.println(F(" 0 / 5 / 8  servoyu 0* / 90* / 180* konumuna goturup duraklat"));
}

void printStatus() {
  Serial.println(F("---- DURUM ----"));
  Serial.print(F("Olcum OK:"));          Serial.print(statCount[ECHO_OK]);
  Serial.print(F("  MENZIL_DISI:"));     Serial.print(statCount[ECHO_NONE]);
  Serial.print(F("  SENSOR_CEVAPSIZ:")); Serial.print(statCount[ECHO_NO_START]);
  Serial.print(F("  ECHO_TAKILI:"));     Serial.print(statCount[ECHO_STUCK]);
  Serial.print(F("  COK_YAKIN:"));       Serial.println(statCount[ECHO_TOO_CLOSE]);
  Serial.print(F("Sensor kurtarma: "));  Serial.print(statRecover);
  Serial.print(F("  LCD kurtarma: "));   Serial.println(statLcdReset);
  Serial.print(F("En dusuk Vcc: "));     Serial.print(statVminMv); Serial.print(F(" mV"));
  Serial.print(F("  Simdi: "));          Serial.print(readVccMv()); Serial.println(F(" mV"));
  Serial.print(F("Reset sayisi: "));     Serial.print(crumb.resetCount);
  if (crumb.resetCount > 0) {
    uint8_t st = prevResetStage < (sizeof(STAGE_NAMES) / sizeof(STAGE_NAMES[0])) ? prevResetStage : 0;
    Serial.print(F(" (SonReset Asama:")); Serial.print(STAGE_NAMES[st]);
    Serial.print(F(" Aci:"));             Serial.print(prevResetAngle);
    Serial.print(F("* Vmin:"));           Serial.print(prevLastVminMv);
    Serial.print(F("mV WDT:"));           Serial.print(prevWdtFired);
    Serial.print(')');
  }
  Serial.println();
  Serial.print(F("Servo:"));             Serial.print(enableServo ? F("ACIK") : F("KAPALI"));
  Serial.print(F(" Aci:"));              Serial.print(currentAngle);
  Serial.print(F("* (0d="));             Serial.print(servoUs0);
  Serial.print(F("us 180d="));           Serial.print(servoUs180);
  Serial.print(F("us Aralik="));         Serial.print(servoFrameMs);
  Serial.print(F("ms) Kontrast:"));      Serial.print(contrast);
  Serial.print(F(" SeriMod:"));          Serial.print(pcAppMode ? F("PC_JSON") : F("NORMAL"));
  Serial.print(F(" RAM:"));              Serial.println(freeRam());

  Serial.print(F("Son 5 Nokta (")); Serial.print(hitCount); Serial.print(F("/5): "));
  if (hitCount == 0) {
    Serial.println(F("yok"));
  } else {
    for (uint8_t n = 0; n < hitCount; n++) {
      uint8_t idx = (hitHead + MAX_RECENT_HITS - hitCount + n) % MAX_RECENT_HITS;
      if (!recentHits[idx].valid) continue;
      Serial.print('(');
      Serial.print(recentHits[idx].angle);
      Serial.print(F("*,"));
      Serial.print(recentHits[idx].cm);
      Serial.print(F("cm) "));
    }
    Serial.println();
  }
}

void printBootReport(uint8_t mcusr) {
  Serial.println();
  Serial.println(F("=== RADAR (0-180* Yarim Daire, 50 cm, Son 5 Nokta) ==="));
  Serial.print(F("MCUSR=0x")); Serial.print(mcusr, HEX);
  if (mcusr & _BV(PORF))  Serial.print(F(" GUC_ACILISI"));
  if (mcusr & _BV(EXTRF)) Serial.print(F(" HARICI_RESET"));
  if (mcusr & _BV(BORF))  Serial.print(F(" BROWNOUT(voltaj cokmesi)"));
  if (mcusr & _BV(WDRF))  Serial.print(F(" WATCHDOG"));
  if (mcusr == 0)         Serial.print(F(" (normal/seri reset)"));
  Serial.println();

  if (!hadValidCrumb) {
    Serial.println(F("Baslangic: Ilk guc acilisi (orta noktadan 0*'ye yumusak gecis)."));
  } else {
    uint8_t st = prevResetStage < (sizeof(STAGE_NAMES) / sizeof(STAGE_NAMES[0])) ? prevResetStage : 0;
    if (prevWdtFired) {
      Serial.print(F("!!! KILITLENME tespit edildi (watchdog). Kilitlendigi asama: "));
    } else {
      Serial.print(F("Reset sonrasi devam (No:"));
      Serial.print(crumb.resetCount);
      Serial.print(F("). Son asama: "));
    }
    Serial.print(STAGE_NAMES[st]);
    Serial.print(F(", kaldigi aci: ")); Serial.print(prevResetAngle);
    Serial.print(F("*, son Vmin: "));   Serial.print(prevLastVminMv);
    Serial.println(F(" mV"));
  }
  Serial.println(F("Komutlar icin 'h' gonderin."));
}

void waitWithSerial(unsigned long ms);

void checkSerial() {
  uint8_t prevStage = crumb.stage;
  setStage(ST_SERIAL);
  while (Serial.available() > 0) {
    char c = Serial.read();
    switch (c) {
      case 'h': case 'H': case '?': printHelp(); break;
      case 'j': case 'J':
        pcAppMode = !pcAppMode;
        crumb.savedPcMode = pcAppMode ? 1 : 0;
        if (pcAppMode) {
          Serial.println(F("{\"type\":\"mode\",\"mode\":\"pc\",\"angleMin\":0,\"angleMax\":180,\"step\":2,\"rangeCm\":50,\"maxHits\":5}"));
        } else {
          Serial.println(F("Seri cikti: NORMAL insan okunabilir mod ('j' ile PC JSON moduna gecilir)"));
        }
        Serial.flush();
        break;
      case 'k': case 'K': sensorWiringTest(); break;
      case 'g': case 'G': printStatus(); break;
      case 's': case 'S': runContrastSweep(); break;
      case 'p': case 'P':
        paused = !paused;
        Serial.println(paused ? F("DURAKLATILDI") : F("DEVAM"));
        break;
      case 'q': case 'Q':
        quiet = !quiet;
        Serial.println(quiet ? F("Adim satirlari GIZLI") : F("Adim satirlari ACIK"));
        break;
      case 'd': case 'D':
        verbose = !verbose;
        Serial.println(verbose ? F("Ayrintili debug ACIK") : F("Ayrintili debug KAPALI"));
        break;
      case 'r': case 'R':
        memset(statCount, 0, sizeof(statCount));
        clearHits();
        statRecover = 0;
        statLcdReset = 0;
        statVminMv = 9999;
        drawRadar(currentAngle);
        Serial.println(F("Istatistikler ve son 5 nokta sifirlandi"));
        break;
      case 'v': case 'V':
        enableServo = !enableServo;
        if (!enableServo) servoStop();
        Serial.println(enableServo ? F("Servo ACIK") : F("Servo KAPALI (sadece sensor olcumu)"));
        break;
      case 'f':
        if (servoFrameMs > 20) servoFrameMs -= 5;
        Serial.print(F("Servo darbe araligi: ")); Serial.print(servoFrameMs); Serial.println(F(" ms"));
        break;
      case 'F':
        if (servoFrameMs < 120) servoFrameMs += 5;
        Serial.print(F("Servo darbe araligi: ")); Serial.print(servoFrameMs); Serial.println(F(" ms"));
        break;
      case 'z': case 'Z':
        enableBuzzer = !enableBuzzer;
        buzzerOff();
        Serial.println(enableBuzzer ? F("Buzzer ACIK") : F("Buzzer KAPALI"));
        break;
      case 'm': case 'M':
        buzzerPassive = !buzzerPassive;
        buzzerOff();
        Serial.println(buzzerPassive ? F("Buzzer modu: PASIF (tone)") : F("Buzzer modu: AKTIF (HIGH/LOW)"));
        break;
      case 'w': case 'W':
        enableWatchdog = !enableWatchdog;
        if (enableWatchdog) { watchdogStart(); watchdogArmed = true; }
        else                { watchdogArmed = false; watchdogStop(); }
        Serial.println(enableWatchdog ? F("Watchdog ACIK") : F("Watchdog KAPALI"));
        break;
      case 'l': case 'L':
        lcdBlinkTest = !lcdBlinkTest;
        if (!lcdBlinkTest) lcdInit();
        Serial.println(lcdBlinkTest ? F("LCD yan-son testi ACIK (cikmak icin tekrar 'l')")
                                    : F("LCD yan-son testi KAPALI"));
        break;
      case '+':
        if (contrast < 127) contrast++;
        crumb.savedContrast = contrast;
        lcdApplyConfig();
        Serial.print(F("Kontrast: ")); Serial.println(contrast);
        break;
      case '-':
        if (contrast > 0) contrast--;
        crumb.savedContrast = contrast;
        lcdApplyConfig();
        Serial.print(F("Kontrast: ")); Serial.println(contrast);
        break;
      case 'b': case 'B':
        lcdBias = (lcdBias == 0x14) ? 0x13 : 0x14;
        lcdApplyConfig();
        Serial.print(F("Bias: 0x")); Serial.println(lcdBias, HEX);
        break;
      case 'i': case 'I':
        lcdInit();
        drawRadar(currentAngle);
        Serial.println(F("LCD yeniden baslatildi"));
        break;
      case 't': case 'T':
        Serial.println(F("LCD testi: tum pikseller SIYAH (1.5 sn)"));
        lcdInit();
        lcdSend(LOW, 0x20);
        lcdSend(LOW, 0x09);
        waitWithSerial(1500);
        lcdSend(LOW, 0x0C);
        drawRadar(currentAngle);
        break;
      case '[':
        servoUs0 = constrain(servoUs0 - 10, 500, 1000);
        Serial.print(F("0* = ")); Serial.print(servoUs0); Serial.println(F(" us"));
        if (enableServo) servoMoveSmooth(0);
        break;
      case ']':
        servoUs0 = constrain(servoUs0 + 10, 500, 1000);
        Serial.print(F("0* = ")); Serial.print(servoUs0); Serial.println(F(" us"));
        if (enableServo) servoMoveSmooth(0);
        break;
      case '{':
        servoUs180 = constrain(servoUs180 - 10, 1800, 2500);
        Serial.print(F("180* = ")); Serial.print(servoUs180); Serial.println(F(" us"));
        if (enableServo) servoMoveSmooth(180);
        break;
      case '}':
        servoUs180 = constrain(servoUs180 + 10, 1800, 2500);
        Serial.print(F("180* = ")); Serial.print(servoUs180); Serial.println(F(" us"));
        if (enableServo) servoMoveSmooth(180);
        break;
      case '0': case '5': case '8':
        if (enableServo) {
          int a = (c == '0') ? 0 : ((c == '5') ? 90 : 180);
          servoMoveSmooth(a);
          currentAngle = a;
          sweepDir = (a == 180) ? -ANGLE_STEP : ANGLE_STEP;
          crumb.angle = currentAngle;
          crumb.dir   = sweepDir;
          paused = true;
          drawRadar(currentAngle);
          Serial.print(F("Servo ")); Serial.print(a);
          Serial.println(F("* konumunda, DURAKLATILDI ('p' ile devam)"));
        }
        break;
      default: break;
    }
  }
  setStage(prevStage);
}

void waitWithSerial(unsigned long ms) {
  unsigned long t = millis();
  while (millis() - t < ms) {
    feedWatchdog();
    checkSerial();
    delay(5);
  }
}

// PC uygulamasi icin tek satirda ayristirilmasi kolay, eksiksiz JSON telemetri paketi
void printPcJsonStep(int angle, int cm, bool detected, unsigned long tServo, unsigned long tMeas, unsigned long tDraw) {
  Serial.print(F("{\"t\":\"s\",\"q\":"));  Serial.print(frameSeq);
  Serial.print(F(",\"ms\":"));             Serial.print(millis());
  Serial.print(F(",\"a\":"));              Serial.print(angle);
  Serial.print(F(",\"d\":"));              Serial.print(sweepDir);
  Serial.print(F(",\"us\":"));             Serial.print(angleToUs(angle));
  Serial.print(F(",\"cm\":"));             Serial.print(cm);
  Serial.print(F(",\"eu\":"));             Serial.print(lastEchoUs);
  Serial.print(F(",\"st\":"));             Serial.print((uint8_t)lastStatus);
  Serial.print(F(",\"hit\":"));            Serial.print(detected ? 1 : 0);
  Serial.print(F(",\"rng\":"));            Serial.print(RANGE_CM);
  Serial.print(F(",\"pts\":["));
  bool first = true;
  for (uint8_t n = 0; n < hitCount; n++) {
    uint8_t idx = (hitHead + MAX_RECENT_HITS - hitCount + n) % MAX_RECENT_HITS;
    if (!recentHits[idx].valid) continue;
    if (!first) Serial.print(',');
    first = false;
    Serial.print('[');
    Serial.print(recentHits[idx].angle);
    Serial.print(',');
    Serial.print(recentHits[idx].cm);
    Serial.print(']');
  }
  Serial.print(F("],\"vcc\":"));           Serial.print(stepVccMv);
  Serial.print(F(",\"vmin\":"));          Serial.print(stepVminMv);
  Serial.print(F(",\"c\":"));              Serial.print(contrast);
  Serial.print(F(",\"sv\":"));             Serial.print(enableServo ? 1 : 0);
  Serial.print(F(",\"bz\":"));             Serial.print(enableBuzzer ? 1 : 0);
  Serial.print(F(",\"rst\":"));            Serial.print(crumb.resetCount);
  Serial.print(F(",\"ram\":"));            Serial.print(freeRam());
  Serial.print(F(",\"tm\":["));
  Serial.print(tServo); Serial.print(',');
  Serial.print(tMeas);  Serial.print(',');
  Serial.print(tDraw);  Serial.print(',');
  Serial.print(lastWaitLowUs / 1000UL);
  Serial.println(F("]}"));
}

void printStep(int angle, int cm, bool detected, unsigned long tServo, unsigned long tMeas, unsigned long tDraw) {
  setStage(ST_PRINT);
  frameSeq++;
  if (quiet) return;
  if (pcAppMode) {
    printPcJsonStep(angle, cm, detected, tServo, tMeas, tDraw);
    return;
  }
  // Normal temiz cikti
  Serial.print(F("Aci: "));    Serial.print(angle);
  Serial.print(F(" | Mesafe: ")); Serial.print(cm);
  Serial.print(F(" cm ["));    Serial.print(ECHO_NAMES[lastStatus]);
  Serial.print(F("] | Nokta: ")); Serial.print(hitCount);
  Serial.print(F("/5"));
  if (detected) Serial.print(F(" <- CISIM"));
  if (verbose) {
    Serial.print(F(" | Vcc:")); Serial.print(stepVccMv);
    Serial.print(F(" Vmin:"));  Serial.print(stepVminMv);
    Serial.print(F(" us:"));    Serial.print(angleToUs(angle));
    Serial.print(F(" t:"));
    Serial.print(tServo); Serial.print('/');
    Serial.print(tMeas);  Serial.print('/');
    Serial.print(tDraw);
    Serial.print(F("ms wLow:")); Serial.print(lastWaitLowUs);
    Serial.print(F("us ram:")); Serial.print(freeRam());
  }
  Serial.println();
}

// ============================================================
// Kurulum ve ana dongu
// ============================================================
void setup() {
  uint8_t mcusr = MCUSR;
  MCUSR = 0;
  wdt_disable();

  // Reset oncesi servo acisini ve yonunu koru!
  // Eger 180 derecedeyken reset atilirsa servo aniden 0'a savrulmaz,
  // tam kaldigi acidan (180*) 0*'ye dogru yumusakca donmeye devam eder.
  if (crumb.magic == CRUMB_MAGIC && crumb.angle <= ANGLE_MAX) {
    hadValidCrumb  = true;
    prevResetStage = crumb.stage;
    prevResetAngle = crumb.angle;
    prevResetDir   = (crumb.dir == ANGLE_STEP || crumb.dir == -ANGLE_STEP) ? crumb.dir : ANGLE_STEP;
    prevWdtFired   = crumb.wdtFired;
    prevMcusr      = mcusr;
    prevLastVminMv = crumb.lastVminMv;
    crumb.lastMcusr = mcusr;
    crumb.resetCount++;
    if (crumb.savedContrast >= 10 && crumb.savedContrast <= 120) {
      contrast = crumb.savedContrast;
    }
    pcAppMode = (crumb.savedPcMode == 1);
    if (crumb.savedHitCount <= MAX_RECENT_HITS && crumb.savedHitHead < MAX_RECENT_HITS) {
      hitHead  = crumb.savedHitHead;
      hitCount = crumb.savedHitCount;
      for (uint8_t i = 0; i < MAX_RECENT_HITS; i++) {
        recentHits[i] = crumb.savedHits[i];
      }
    } else {
      clearHits();
    }
  } else {
    hadValidCrumb       = false;
    crumb.magic         = CRUMB_MAGIC;
    crumb.resetCount    = 0;
    crumb.angle         = 0;
    crumb.dir           = ANGLE_STEP;
    crumb.savedContrast = LCD_CONTRAST;
    crumb.savedPcMode   = 0;
    clearHits();
  }
  crumb.wdtFired   = 0;
  crumb.lastVminMv = 0;
  setStage(ST_SETUP);

  pinMode(TRIG_PIN, OUTPUT);
  pinMode(ECHO_PIN, INPUT);
  pinMode(BUZZER_PIN, OUTPUT);
  pinMode(SERVO_PIN, OUTPUT);
  digitalWrite(TRIG_PIN, LOW);
  digitalWrite(BUZZER_PIN, LOW);
  digitalWrite(SERVO_PIN, LOW);

  // Hizli baslangic (50 ms): olasi resetlerde bile hic duraksama hissedilmez
  delay(50);

  Serial.begin(9600);
  adcSetupBandgap();
  if (!pcAppMode) {
    printBootReport(mcusr);
    Serial.print(F("Acilis Vcc: ")); Serial.print(readVccMv()); Serial.println(F(" mV"));
  }

  // 1) Ekrani baslat ve temiz yarim daire radar sahnesini goster
  lcdInit();

  // 2) Servo baslangici:
  //    - Reset atildiysa: fiziksel olarak kaldigi acidan (prevResetAngle) hic sicramadan devam et!
  //    - Ilk guc acilisiysa: orta noktadan (90*) 0*'ye yumusakca in.
  servoStart();
  if (hadValidCrumb) {
    currentAngle   = prevResetAngle;
    sweepDir       = prevResetDir;
    servoCurrentUs = angleToUs(currentAngle);
    if (currentAngle >= ANGLE_MAX) sweepDir = -ANGLE_STEP;
    if (currentAngle <= ANGLE_MIN) sweepDir = ANGLE_STEP;
  } else {
    currentAngle   = ANGLE_MIN;
    sweepDir       = ANGLE_STEP;
    servoCurrentUs = angleToUs(90);
    if (enableServo) servoMoveSmooth(ANGLE_MIN);
  }

  lcdInit();
  drawRadar(currentAngle);

  if (enableWatchdog) {
    watchdogStart();
    watchdogArmed = true;
  }
  if (!pcAppMode) {
    Serial.println(F("[HAZIR] 0..180* yarim daire tarama basliyor"));
  }
}

void loop() {
  feedWatchdog();
  checkSerial();

  if (lcdBlinkTest) {
    lcdInit();
    lcdSend(LOW, 0x20);
    lcdSend(LOW, 0x09);
    Serial.println(F("[LCD TEST] SIYAH (0x09)"));
    waitWithSerial(700);
    if (!lcdBlinkTest) return;
    lcdSend(LOW, 0x20);
    lcdSend(LOW, 0x08);
    Serial.println(F("[LCD TEST] BOS (0x08)"));
    waitWithSerial(500);
    return;
  }

  if (paused) {
    setStage(ST_PAUSE);
    waitWithSerial(50);
    return;
  }

  unsigned long stepStartMs = millis();

  // Aci sinir guvenligi (0..180 disina cikmasi imkansiz)
  currentAngle = constrain(currentAngle, ANGLE_MIN, ANGLE_MAX);
  crumb.angle  = (uint8_t)currentAngle;
  crumb.dir    = (int8_t)sweepDir;
  stepVminMv   = 9999;

  // 1) Servo adimi
  setStage(ST_SERVO);
  unsigned long t0 = millis();
  if (enableServo) {
    servoMoveSmooth(currentAngle);
  } else {
    sampleVcc();
  }
  unsigned long tServo = millis() - t0;
  feedWatchdog();

  if (stepVminMv < VCC_CRIT_MV) {
    lcdInit();
    statLcdReset++;
  }

  // 2) HC-SR04 Olcumu
  setStage(ST_MEASURE);
  t0 = millis();
  int cm = measureDistanceCm();
  sampleVcc();
  unsigned long tMeas = millis() - t0;
  statCount[lastStatus]++;

  if (lastStatus == ECHO_NO_START || lastStatus == ECHO_STUCK) {
    if (++failStreak >= 5) {
      failStreak = 0;
      statRecover++;
      if (!pcAppMode) {
        Serial.print(F("!! Sensor 5 kez cevap vermedi ("));
        Serial.print(ECHO_NAMES[lastStatus]);
        Serial.println(F("), kurtarma deneniyor..."));
      }
      pinMode(TRIG_PIN, INPUT);
      waitWithSerial(300);
      pinMode(TRIG_PIN, OUTPUT);
      digitalWrite(TRIG_PIN, LOW);
      delay(10);
      cm = measureDistanceCm();
      if (!pcAppMode) {
        Serial.print(F("   Kurtarma sonrasi: "));
        Serial.println(ECHO_NAMES[lastStatus]);
      }
    }
  } else {
    failStreak = 0;
  }
  if (stepVminMv < statVminMv) statVminMv = stepVminMv;
  crumb.lastVminMv = stepVminMv;

  // 50 cm icindeyse SON 5 NOKTA kuyruguna ekle
  bool detected = (lastStatus == ECHO_OK && cm <= RANGE_CM);
  if (detected) {
    recordHit(currentAngle, cm);
  }
  feedWatchdog();

  // 3) Yarim daire ekran cizimi (yazi/aci yok, yalnizca son 5 nokta + tarama cizgisi)
  setStage(ST_DRAW);
  t0 = millis();
  drawRadar(currentAngle);
  unsigned long tDraw = millis() - t0;
  feedWatchdog();

  // 4) Buzzer (cisim <= 50 cm ise kisa bip; oncesinde Vcc'nin 4.8V+ oturmasini bekle)
  setStage(ST_BUZZER);
  if (detected && enableBuzzer) {
    uint8_t bg = 0;
    while (readVccMv() < 4800 && bg++ < 10) delay(5);
    beepSync(cm);
    delay(6);  // Buzzer kapandiktan sonra 5V rayi durulsun, sonraki servo darbesiyle ust uste binmesin!
    sampleVcc();
  }

  // 5) Seri cikti
  printStep(currentAngle, cm, detected, tServo, tMeas, tDraw);

  // 6) Sabit adim temposu: cisim olsa da olmasa da her adimi STEP_PERIOD_MS'e tamamla
  if (enableServo) {
    while (millis() - stepStartMs < STEP_PERIOD_MS) {
      feedWatchdog();
      checkSerial();
      delay(2);
    }
    currentAngle += sweepDir;
    if (currentAngle >= ANGLE_MAX) {
      currentAngle = ANGLE_MAX;
      sweepDir = -ANGLE_STEP;
    } else if (currentAngle <= ANGLE_MIN) {
      currentAngle = ANGLE_MIN;
      sweepDir = ANGLE_STEP;
    }
    crumb.angle = (uint8_t)currentAngle;
    crumb.dir   = (int8_t)sweepDir;
  } else {
    waitWithSerial(SERVO_OFF_WAIT);
  }
}
