/*
 * GSR_Firmware.ino  -  Firmware ESP32 cho thiet bi do do dan da (GSR/EDA)
 * Do an Cau kien dien tu - Nhom 48 (Lop 176181)
 * Phien ban v3.2 (10/12/2026)
 *
 * Lich su:
 *   v1 (tuan 8):  tinh R_skin truc tiep tu V_OUT tho, nguong ho 23,7 mV, chua lay nen.
 *   v2 (tuan 11-14): them hieu chuan (25), nguong ho 35,0 mV, gia tri linh kien do,
 *                 lay nen 120 s, S100/S10, coi, CSV 10 Hz.
 *   v3:           giu hang so do va dinh dang CSV cua v2; sua cho khop Bang 2 va Muc 2.7:
 *                 6 nhan muc va bien coi dung Bang 2, FR4; mau so G_base,eff = max(G_base, 1 uS);
 *                 ADS1115 chay 475 SPS de 16 mau x 10 Hz kip trong 100 ms;
 *                 tu do dia chi LCD 0x27/0x3F; lay nen lai bang SW2 hoac lenh 'b'.
 *   v3.1:         chi doi phan hien thi LCD (thuat toan, hang so, CSV, coi giu nguyen v3):
 *                 - man hinh chao khi bat nguon, kem che do SW2 hien tai;
 *                 - trang thai khi do: "DANG DO NEN" (lay nen), "HOAN THANH LAY NEN"
 *                   (2,5 s, hien muc nen), "DANG DO" (tinh diem va hien ket qua);
 *                 - dong 1 luon co nhan che do SW2 ("SW2:DO" hoac "SW2:KT");
 *                 - khi gat SW2, hien thong bao che do 1,5 s;
 *                 - sua truy cap LEVEL_LCD[-1] o thoi diem vua lay nen xong.
 *   v3.2:         chi sua phan LCD (thuat toan, hang so, CSV, coi giu nguyen v3.1):
 *                 - chi ghi lai dong LCD nao doi noi dung (bo dem 4 dong): giam thoi
 *                   gian chan vong lap khi ve LCD, nhip mau 10 Hz va coi deu hon;
 *                 - man hinh loi ADS1115 cung hien che do SW2;
 *                 - do LCD o moi dia chi PCF8574/PCF8574A, tu do lai moi 2 s neu
 *                   chua thay; in danh sach thiet bi I2C ra Serial khi khoi dong;
 *                 - chay pin: cho 500 ms truoc khi khoi tao LCD, khoi tao lai sau man
 *                   hinh chao; LCD mat roi co lai thi tu khoi tao lai.
 *
 * Phan cung (theo bao cao):
 *   ADS1115  I2C 0x48, kenh A0, PGA +-0,512 V (LSB = 15,625 uV), 475 SPS (Muc 2.6: >= 250 SPS)
 *   LCD 2004 + PCF8574, I2C 0x27 hoac 0x3F (tu do), qua chuyen muc BSS138
 *   I2C: SDA = GPIO19, SCL = GPIO18 (v3.2: doi tu 21/22, nghi chan 21/22 hong)
 *   Coi (2N2222) = GPIO27, muc HIGH = keu
 *   SW2 che do   = GPIO33, pull-up noi, doc vi tri gat
 *
 * Luong xu ly moi mau (10 Hz):
 *   1. Trung binh 16 lan doc ADC (ADS1115 chay 475 SPS, >= 250 SPS)
 *   2. Kiem tra loi tren dien ap tho V_OUT:
 *        V_OUT < 35,0 mV  -> HO DIEN CUC  ("CHUA DAT TAY")
 *        V_OUT > 431,6 mV -> CHAP DIEN CUC ("LOI DIEN CUC")
 *      Khi loi: khong tinh diem, tat coi, khong lay mau nen;
 *      loi xay ra trong luc lay nen -> lay nen lai tu dau.
 *   3. Hieu chuan mien dien ap (25): V_corr = (V_OUT - beta) / alpha
 *      roi tinh R_skin theo (6), G theo (1).
 *   4. Nen: pha nghi 120 s; G_base = trung vi 600 mau G cua 60 s cuoi.
 *   5. Diem: G_base,eff = max(G_base, 1 uS)
 *            dG% = (G - G_base) / G_base,eff * 100
 *            S100 = clamp(50 + k (G - G_base) / G_base,eff, 0, 100), k = 100
 *            S10 = S100 / 10
 *      Muc theo Bang 2; coi tat khi S100 < 76, ngat quang 76-85, lien tuc >= 86 (FR4).
 *
 * Xuat CSV qua USB (115200 baud), 10 dong/giay. Cot status: BASELINE/SCORE/OPEN/SHORT.
 * Lenh qua Serial Monitor: 'b' = lay nen lai, 'h' = in lai dong tieu de CSV,
 *                          's' = quet bus I2C, in cac dia chi tra loi,
 *                          'p' = thu cac cap chan GPIO khac de tim LCD (chan doan).
 *
 * Thu vien can cai (Arduino Library Manager):
 *   - "Adafruit ADS1X15" (Adafruit)  [tu keo theo "Adafruit BusIO"]
 *   - "LiquidCrystal I2C" (Frank de Brabander)
 */

#include <Arduino.h>
#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <LiquidCrystal_I2C.h>
#include <algorithm>
#include <math.h>
#include <stdio.h>
#include <string.h>

// ============================================================================
// 1. HANG SO CAN KIEM TRA / DIEN THEO SO DO THAT TRUOC KHI NAP
// ============================================================================

// Gia tri linh kien do bang UT61E+ (bao cao, dau Chuong 5, cot "LT (R do)"):
// V_CC = 3,292 V; R1 = 5618; R2 = 1003; R_prot = 9982; R_ref = 99860 Ohm
// -> V_th = 0,49870 V; R_th = 851,1 Ohm; R_eff = 10833 Ohm.
const float VTH_V     = 0.49870f;   // V_th: dien ap nut EX khi ho dien cuc (V)
const float RREF_OHM  = 99860.0f;   // R4 = R_ref (Ohm)
const float REFF_OHM  = 10833.0f;   // R_eff = R_prot + R_th (Ohm), cong thuc (3)

// He so hieu chuan (25) tu TN5 (Muc TN5, R^2 = 0,999998): V_OUT = alpha * V_S,LT + beta
const float CAL_ALPHA   = 0.9969f;
const float CAL_BETA_MV = 3.243f;    // mV

// He so thang diem (co dinh k = 100 cho ca 36 phien TN8)
const float K_SCORE = 100.0f;

// Nguong loi tren V_OUT tho (mV)
const float VOUT_OPEN_MV  = 35.0f;   // nho hon -> ho dien cuc
const float VOUT_SHORT_MV = 431.6f;  // lon hon -> chap dien cuc

// SW2: bao cao (Phu luc D) chi ghi "chon che do bang cong tac SW2", khong
// quy dinh che do nao o vi tri nao. Firmware quy uoc:
//   LOW  = SW2 gat ve phia GND  -> che do DO (lay nen + tinh diem)
//   HIGH = SW2 gat ve phia de trong -> che do KY THUAT (hien so tho, khong coi)
// Neu bao cao quy dinh nguoc lai, doi LOW thanh HIGH.
const int SW2_LEVEL_MEASURE = LOW;

// Nhip coi ngat quang (ms)
const uint32_t BEEP_ON_MS  = 250;
const uint32_t BEEP_OFF_MS = 250;

// ============================================================================
// 2. CAU HINH CO DINH THEO THIET KE (khong can sua)
// ============================================================================
const int PIN_SDA    = 19;   // goc: 21 (doi tam vi nghi chan 21/22 hong)
const int PIN_SCL    = 18;   // goc: 22
const int PIN_BUZZER = 27;
const int PIN_SW2    = 33;

const uint8_t ADS_ADDR = 0x48;
const float   ADS_LSB_MV = 0.015625f;     // +-0,512 V / 32768
const int     ADC_AVG_N  = 16;            // so lan doc lay trung binh

const uint32_t SAMPLE_PERIOD_MS = 100;    // 10 Hz
const int BASE_TOTAL_SAMPLES = 1200;      // 120 s
const int BASE_MEDIAN_SAMPLES = 600;      // 60 s cuoi
const float GBASE_MIN_US = 1.0f;          // chan duoi mau so

const uint32_t LCD_PERIOD_MS = 500;       // cap nhat LCD 2 lan/giay
const uint32_t SW2_DEBOUNCE_MS = 50;

// Thoi gian hien cac man hinh thong bao tren LCD (ms)
const uint32_t WELCOME_MS  = 2500;        // man hinh chao khi bat nguon
const uint32_t OVL_MODE_MS = 1500;        // thong bao khi gat SW2
const uint32_t OVL_DONE_MS = 2500;        // thong bao "HOAN THANH LAY NEN"

// ============================================================================
// 3. KIEU DU LIEU
// ============================================================================
enum Mode  { MODE_MEASURE, MODE_TECH };
enum State { ST_BASELINE, ST_SCORE, ST_OPEN, ST_SHORT };
enum Level { LV_NONE = -1, LV_RELAX = 0, LV_NORMAL, LV_MILD, LV_MODERATE, LV_SEVERE, LV_VSEVERE };
enum Overlay { OVL_NONE, OVL_MODE, OVL_DONE };

const char* const LEVEL_LCD[] = {
  "THU GIAN", "BINH THUONG", "CANG THANG NHE",
  "CANG THANG VUA", "CANG THANG NANG", "CANG THANG RAT NANG"
};

struct Sample {
  float vout_mV  = NAN;
  float vcorr_mV = NAN;
  float r_ohm    = NAN;
  float g_uS     = NAN;
  bool  open     = false;
  bool  shorted  = false;
};

// ============================================================================
// 4. HAM TINH TOAN (thuan tuy, khong phu thuoc phan cung)
// ============================================================================

// (25): V_corr = (V_OUT - beta) / alpha
float calibrate_mV(float vout_mV) {
  return (vout_mV - CAL_BETA_MV) / CAL_ALPHA;
}

// (6): R_skin = R_ref (V_th - V) / V - R_eff ; V tinh bang V
float skinResistance(float v_mV) {
  float v = v_mV / 1000.0f;
  if (v <= 0.0f || v >= VTH_V) return NAN;
  return RREF_OHM * (VTH_V - v) / v - REFF_OHM;
}

// (1): G[uS] = 1e6 / R[Ohm]
float conductance_uS(float r_ohm) {
  if (!(r_ohm > 0.0f)) return NAN;
  return 1.0e6f / r_ohm;
}

Sample processVout(float vout_mV) {
  Sample s;
  s.vout_mV = vout_mV;
  s.open    = (vout_mV < VOUT_OPEN_MV);
  s.shorted = (vout_mV > VOUT_SHORT_MV);
  if (s.open || s.shorted) return s;          // loi: khong tinh R, G
  s.vcorr_mV = calibrate_mV(vout_mV);
  s.r_ohm    = skinResistance(s.vcorr_mV);
  s.g_uS     = conductance_uS(s.r_ohm);
  if (isnan(s.g_uS)) s.shorted = true;        // R <= 0: coi nhu chap
  return s;
}

float gBaseEff(float gBase_uS) {
  return (gBase_uS > GBASE_MIN_US) ? gBase_uS : GBASE_MIN_US;
}

float deltaGpct(float g_uS, float gBase_uS) {
  return (g_uS - gBase_uS) / gBaseEff(gBase_uS) * 100.0f;
}

float scoreS100(float g_uS, float gBase_uS) {
  float s = 50.0f + K_SCORE * (g_uS - gBase_uS) / gBaseEff(gBase_uS);
  if (s < 0.0f)   s = 0.0f;
  if (s > 100.0f) s = 100.0f;
  return s;
}

// Bang 2 (cot S100: 0-30 | 31-55 | 56-65 | 66-75 | 76-85 | 86-100) va FR4
// (coi tat khi S100 < 76; ngat quang 76-85; lien tuc >= 86, Bang B.1).
Level levelOf(float s100) {
  if (s100 < 31.0f) return LV_RELAX;
  if (s100 < 56.0f) return LV_NORMAL;
  if (s100 < 66.0f) return LV_MILD;
  if (s100 < 76.0f) return LV_MODERATE;
  if (s100 < 86.0f) return LV_SEVERE;
  return LV_VSEVERE;
}

float medianOf(const float* x, int n) {
  static float tmp[BASE_MEDIAN_SAMPLES];
  for (int i = 0; i < n; i++) tmp[i] = x[i];
  std::sort(tmp, tmp + n);
  if (n % 2) return tmp[n / 2];
  return 0.5f * (tmp[n / 2 - 1] + tmp[n / 2]);
}

// ============================================================================
// 5. BIEN TOAN CUC
// ============================================================================
Adafruit_ADS1115 ads;
LiquidCrystal_I2C* lcd = nullptr;
uint8_t lcdAddr = 0;

Mode  mode  = MODE_MEASURE;
State state = ST_BASELINE;

float baseBuf[BASE_MEDIAN_SAMPLES];
int   baseCount = 0;          // so mau hop le da lay trong pha nen (0..1200)
float gBase_uS  = NAN;
bool  haveBase  = false;

Sample last;
float  lastS100 = NAN;
Level  lastLevel = LV_NONE;

uint32_t nextSampleMs = 0;
uint32_t lastLcdMs = 0;
bool adsOk = false;

int  sw2Stable = HIGH, sw2Raw = HIGH;
uint32_t sw2ChangedMs = 0;

// Man hinh thong bao tam thoi (che do SW2, hoan thanh lay nen)
Overlay  overlay = OVL_NONE;
uint32_t overlayUntilMs = 0;
bool     lcdForce = false;    // ve lai LCD ngay, khong cho het chu ky 500 ms

// Bo dem noi dung 4 dong LCD: chi gui qua I2C dong nao thay doi
char lcdCache[4][21];

// ============================================================================
// 6. PHAN CUNG
// ============================================================================
bool i2cPresent(uint8_t addr) {
  Wire.beginTransmission(addr);
  return Wire.endTransmission() == 0;
}

// In tat ca dia chi I2C tra loi (de chan doan LCD/ADS)
void i2cScanPrint() {
  Serial.printf("# Muc chan: SDA(GPIO%d)=%d, SCL(GPIO%d)=%d (1 = binh thuong, 0 = bi keo xuong)\n",
                PIN_SDA, digitalRead(PIN_SDA), PIN_SCL, digitalRead(PIN_SCL));
  Serial.print("# I2C thay:");
  int n = 0;
  for (uint8_t a = 0x08; a < 0x78; a++) {
    if (i2cPresent(a)) { Serial.printf(" 0x%02X", a); n++; }
  }
  Serial.println(n ? "" : " (khong co thiet bi nao)");
}

// Chan doan: thu cac cap chan GPIO khac lam I2C (bus phu Wire1) de tim LCD
// khi day SDA/SCL cua LCD cam nham chan. Bo qua 18/19 (bus chinh), 21/22, 27 (coi),
// 33 (SW2), chan strapping 0/2/12/15, chan flash 6-11, chan chi-vao 34-39.
void pinPairScan() {
  static const uint8_t pins[] = {4, 5, 13, 14, 16, 17, 23, 25, 26, 32};
  const int np = sizeof(pins) / sizeof(pins[0]);
  int found = 0;
  Serial.println("# Quet cap chan I2C phu (co the mat ~10 s)...");
  for (int i = 0; i < np; i++) {
    for (int j = 0; j < np; j++) {
      if (i == j) continue;
      Wire1.begin(pins[i], pins[j], 100000);
      Wire1.setTimeOut(5);
      for (uint8_t a = 0x20; a <= 0x3F; a++) {
        if (a > 0x27 && a < 0x38) continue;
        Wire1.beginTransmission(a);
        if (Wire1.endTransmission() == 0) {
          Serial.printf("# THAY 0x%02X o SDA=GPIO%u, SCL=GPIO%u\n", a, pins[i], pins[j]);
          found++;
        }
      }
      Wire1.end();
      pinMode(pins[i], INPUT);
      pinMode(pins[j], INPUT);
    }
  }
  Serial.println(found ? "# Xong quet cap chan" : "# Khong thay LCD o cap chan nao");
}

void lcdReinit();

// Tim LCD: uu tien 0x27/0x3F, roi toan bo dai PCF8574 (0x20-0x27) va PCF8574A (0x38-0x3F)
bool lcdTryInit() {
  static const uint8_t cand[] = {0x27, 0x3F, 0x20, 0x21, 0x22, 0x23, 0x24, 0x25, 0x26,
                                 0x38, 0x39, 0x3A, 0x3B, 0x3C, 0x3D, 0x3E};
  for (uint8_t a : cand) {
    if (!i2cPresent(a)) continue;
    lcdAddr = a;
    if (lcd) delete lcd;
    lcd = new LiquidCrystal_I2C(lcdAddr, 20, 4);
    lcdReinit();
    Serial.printf("# LCD tim thay o 0x%02X\n", lcdAddr);
    return true;
  }
  return false;
}

// Khoi tao lai LCD da biet dia chi (sau khi nguon on dinh, hoac LCD mat roi co lai)
void lcdReinit() {
  if (!lcd) return;
  memset(lcdCache, 0, sizeof(lcdCache));     // 0 khac moi dong da dem -> ghi lai het
  lcd->init();
  lcd->backlight();
}

float readVout_mV() {
  int32_t sum = 0;
  for (int i = 0; i < ADC_AVG_N; i++) sum += ads.readADC_SingleEnded(0);
  return (float)sum / ADC_AVG_N * ADS_LSB_MV;
}

void buzzerUpdate(Level lv, bool active) {
  bool on = false;
  if (active && lv == LV_VSEVERE) {
    on = true;                                         // lien tuc
  } else if (active && lv == LV_SEVERE) {
    uint32_t t = millis() % (BEEP_ON_MS + BEEP_OFF_MS);
    on = (t < BEEP_ON_MS);                             // ngat quang
  }
  digitalWrite(PIN_BUZZER, on ? HIGH : LOW);
}

// Ghi mot dong 20 ky tu da dem san; bo qua neu giong noi dung dang hien
void lcdPut(uint8_t row, const char* buf20) {
  if (!lcd || row > 3) return;
  if (memcmp(lcdCache[row], buf20, 20) == 0) return;
  memcpy(lcdCache[row], buf20, 20);
  lcdCache[row][20] = '\0';
  lcd->setCursor(0, row);
  lcd->print(lcdCache[row]);
}

// In mot dong 20 ky tu (tu dong chen khoang trang cho du 20 ky tu)
void lcdLine(uint8_t row, const char* text) {
  if (!lcd) return;
  char buf[21];
  snprintf(buf, sizeof(buf), "%-20s", text);
  lcdPut(row, buf);
}

// In mot dong gom chu ben trai va chu ben phai (can le phai); chu trai bi cat neu qua dai
void lcdLineLR(uint8_t row, const char* left, const char* right) {
  if (!lcd) return;
  char buf[21];
  memset(buf, ' ', 20);
  buf[20] = '\0';
  int rl = (int)strlen(right);
  if (rl > 20) rl = 20;
  int maxLeft = 20 - rl - 1;                 // chua 1 khoang trang giua hai ben
  if (maxLeft < 0) maxLeft = 0;
  int ll = (int)strlen(left);
  if (ll > maxLeft) ll = maxLeft;
  memcpy(buf, left, ll);
  memcpy(buf + (20 - rl), right, rl);
  lcdPut(row, buf);
}

const char* modeName(Mode m) { return m == MODE_MEASURE ? "DO" : "KY THUAT"; }
const char* modeTag(Mode m)  { return m == MODE_MEASURE ? "SW2:DO" : "SW2:KT"; }

void showOverlay(Overlay o, uint32_t ms) {
  overlay = o;
  overlayUntilMs = millis() + ms;
  lcdForce = true;
}

// ============================================================================
// 7. NEN VA TRANG THAI
// ============================================================================
void restartBaseline() {
  baseCount = 0;
  haveBase  = false;
  gBase_uS  = NAN;
  state     = ST_BASELINE;
  lastS100  = NAN;
  lastLevel = LV_NONE;
  if (overlay == OVL_DONE) overlay = OVL_NONE;
}

void stepMeasure(const Sample& s) {
  if (s.open || s.shorted) {
    state = s.open ? ST_OPEN : ST_SHORT;
    lastS100 = NAN;
    lastLevel = LV_NONE;
    if (!haveBase) baseCount = 0;        // loi trong luc lay nen -> lay lai tu dau
    return;
  }

  if (!haveBase) {
    state = ST_BASELINE;
    int first = BASE_TOTAL_SAMPLES - BASE_MEDIAN_SAMPLES;   // 600
    if (baseCount >= first) baseBuf[baseCount - first] = s.g_uS;
    baseCount++;
    if (baseCount >= BASE_TOTAL_SAMPLES) {
      gBase_uS = medianOf(baseBuf, BASE_MEDIAN_SAMPLES);
      haveBase = true;
      state = ST_SCORE;
      Serial.printf("# G_base = %.4f uS (trung vi 600 mau, 60 s cuoi)\n", gBase_uS);
      showOverlay(OVL_DONE, OVL_DONE_MS);
    }
    return;
  }

  state = ST_SCORE;
  lastS100  = scoreS100(s.g_uS, gBase_uS);
  lastLevel = levelOf(lastS100);
}

// ============================================================================
// 8. XUAT DU LIEU
// ============================================================================
void printCsvHeader() {
  Serial.println("time_ms,mode,v_out_mV,v_corr_mV,r_skin_ohm,g_uS,g_base_uS,dG_pct,s100,s10,level,status");
}

const char* stateName(State st) {
  switch (st) {
    case ST_BASELINE: return "BASELINE";
    case ST_SCORE:    return "SCORE";
    case ST_OPEN:     return "OPEN";
    case ST_SHORT:    return "SHORT";
  }
  return "?";
}

void printCsv(uint32_t t, const Sample& s) {
  char line[200];
  float dg = (haveBase && !isnan(s.g_uS)) ? deltaGpct(s.g_uS, gBase_uS) : NAN;
  bool scored = (mode == MODE_MEASURE && state == ST_SCORE);
  snprintf(line, sizeof(line), "%lu,%s,%.3f,%.3f,%.1f,%.4f,%.4f,%.2f,%.1f,%.2f,%d,%s",
           (unsigned long)t,
           mode == MODE_MEASURE ? "DO" : "KT",
           s.vout_mV, s.vcorr_mV, s.r_ohm, s.g_uS,
           haveBase ? gBase_uS : NAN,
           dg,
           scored ? lastS100 : NAN,
           scored ? lastS100 / 10.0f : NAN,
           scored ? (int)lastLevel : -1,
           stateName(state));
  Serial.println(line);
}

// Man hinh chao khi bat nguon (hien kem che do SW2 hien tai)
void drawWelcome() {
  if (!lcd) return;
  char b[32];
  lcdLine(0, "XIN CHAO!");
  lcdLine(1, "THIET BI DO GSR");
  lcdLine(2, "Nhom 48 - CKDT");
  snprintf(b, sizeof(b), "SW2: CHE DO %s", modeName(mode));
  lcdLine(3, b);
}

// Thong bao khi gat SW2
void drawModeOverlay() {
  char b[32];
  snprintf(b, sizeof(b), "CHE DO: %s", modeName(mode));
  lcdLine(0, b);
  if (mode == MODE_MEASURE) {
    lcdLine(1, "Lay nen 120 s,");
    lcdLine(2, "roi tinh diem + coi");
    lcdLine(3, "");
  } else {
    lcdLine(1, "Hien Vo, Vcorr, R, G");
    lcdLine(2, "Khong tinh diem");
    lcdLine(3, "Khong co coi");
  }
}

// Thong bao khi lay nen xong
void drawDoneOverlay() {
  char b[32];
  lcdLine(0, "HOAN THANH LAY NEN");
  snprintf(b, sizeof(b), "NEN=%.3f uS", gBase_uS);
  lcdLine(1, b);
  lcdLine(2, "Bat dau tinh diem");
  lcdLine(3, "Giu yen tay");
}

void drawLcd() {
  if (!lcd) return;
  char b[32];

  if (!adsOk) {
    lcdLine(0, "LOI ADS1115 (0x48)");
    lcdLine(1, "Kiem tra day I2C");
    lcdLine(2, "va nguon 3,3 V");
    lcdLine(3, modeTag(mode));
    return;
  }

  // Thong bao tam thoi: hien den khi het thoi gian
  if (overlay != OVL_NONE) {
    if ((int32_t)(millis() - overlayUntilMs) < 0) {
      if (overlay == OVL_MODE) drawModeOverlay();
      else                     drawDoneOverlay();
      return;
    }
    overlay = OVL_NONE;
  }

  const char* tag = modeTag(mode);

  if (mode == MODE_TECH) {
    snprintf(b, sizeof(b), "Vo=%.2fmV", last.vout_mV);                      lcdLineLR(0, b, tag);
    if (last.open)         lcdLine(1, "CHUA DAT TAY");
    else if (last.shorted) lcdLine(1, "LOI DIEN CUC");
    else { snprintf(b, sizeof(b), "Vcorr=%.2f mV", last.vcorr_mV);         lcdLine(1, b); }
    if (isnan(last.r_ohm)) lcdLine(2, "R = ---");
    else { snprintf(b, sizeof(b), "R=%.2f kOhm", last.r_ohm / 1000.0f);    lcdLine(2, b); }
    if (isnan(last.g_uS))  lcdLine(3, "G = ---");
    else { snprintf(b, sizeof(b), "G=%.4f uS", last.g_uS);                 lcdLine(3, b); }
    return;
  }

  // Che do DO
  switch (state) {
    case ST_OPEN:
    case ST_SHORT:
      lcdLineLR(0, "CHO DO", tag);
      if (haveBase) { snprintf(b, sizeof(b), "NEN=%.3f uS", gBase_uS); lcdLine(1, b); }
      else lcdLine(1, "NEN: CHUA CO");
      lcdLine(2, "DIEM: ---");
      lcdLine(3, state == ST_OPEN ? "CHUA DAT TAY" : "LOI DIEN CUC");
      break;
    case ST_BASELINE: {
      lcdLineLR(0, "DANG DO NEN", tag);
      if (isnan(last.g_uS)) lcdLine(1, "G = --- uS");
      else { snprintf(b, sizeof(b), "G=%.3f uS", last.g_uS); lcdLine(1, b); }
      char bar[11];
      int filled = baseCount * 10 / BASE_TOTAL_SAMPLES;       // 0..10
      if (filled > 10) filled = 10;
      for (int i = 0; i < 10; i++) bar[i] = (i < filled) ? '#' : '-';
      bar[10] = '\0';
      snprintf(b, sizeof(b), "[%s] %3d/120", bar, baseCount / 10);
      lcdLine(2, b);
      lcdLine(3, "NGOI YEN, THA LONG");
      break;
    }
    case ST_SCORE:
      lcdLineLR(0, "DANG DO", tag);
      snprintf(b, sizeof(b), "G=%.3f NEN=%.2f", last.g_uS, gBase_uS);
      lcdLine(1, b);
      if (isnan(lastS100)) {
        lcdLine(2, "S100= --- S10= ---");
        lcdLine(3, "");
      } else {
        snprintf(b, sizeof(b), "S100=%5.1f S10=%4.1f", lastS100, lastS100 / 10.0f);
        lcdLine(2, b);
        lcdLine(3, lastLevel == LV_NONE ? "" : LEVEL_LCD[lastLevel]);
      }
      break;
  }
}

// ============================================================================
// 9. SETUP / LOOP
// ============================================================================
Mode readModeDebounced() {
  int r = digitalRead(PIN_SW2);
  uint32_t now = millis();
  if (r != sw2Raw) { sw2Raw = r; sw2ChangedMs = now; }
  if ((now - sw2ChangedMs) >= SW2_DEBOUNCE_MS) sw2Stable = sw2Raw;
  return (sw2Stable == SW2_LEVEL_MEASURE) ? MODE_MEASURE : MODE_TECH;
}

void setup() {
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_SW2, INPUT_PULLUP);

  Serial.begin(115200);
  delay(200);

  // Doc vi tri SW2 truoc de man hinh chao hien dung che do
  sw2Raw = sw2Stable = digitalRead(PIN_SW2);
  mode = (sw2Stable == SW2_LEVEL_MEASURE) ? MODE_MEASURE : MODE_TECH;

  Wire.begin(PIN_SDA, PIN_SCL);
  Wire.setClock(100000);

  delay(500);                                // cho nguon 5 V (MT3608) va LCD on dinh
  i2cScanPrint();
  if (lcdTryInit()) drawWelcome();

  adsOk = ads.begin(ADS_ADDR, &Wire);
  if (adsOk) {
    ads.setGain(GAIN_EIGHT);                 // +-0,512 V
    ads.setDataRate(RATE_ADS1115_475SPS);    // >= 250 SPS
  }

  Serial.printf("# GSR firmware | LCD 0x%02X | ADS1115 %s\n", lcdAddr, adsOk ? "OK" : "KHONG THAY");
  Serial.printf("# v3.2 | V_th=%.5f V, R_ref=%.0f, R_eff=%.0f Ohm, alpha=%.4f, beta=%.3f mV, k=%.0f\n",
                VTH_V, RREF_OHM, REFF_OHM, CAL_ALPHA, CAL_BETA_MV, K_SCORE);
  printCsvHeader();

  restartBaseline();
  delay(WELCOME_MS);                         // giu man hinh chao
  lcdReinit();                               // khoi tao lai: phong lan dau LCD chua san sang
  nextSampleMs = millis();
  lcdForce = true;
}

void loop() {
  // Lenh tu Serial Monitor
  while (Serial.available()) {
    char c = Serial.read();
    if (c == 'b' || c == 'B') { restartBaseline(); Serial.println("# Lay nen lai"); }
    if (c == 'h' || c == 'H') printCsvHeader();
    if (c == 's' || c == 'S') i2cScanPrint();
    if (c == 'p' || c == 'P') pinPairScan();
  }

  // Doi che do: vao lai che do DO thi lay nen lai tu dau
  Mode m = readModeDebounced();
  if (m != mode) {
    mode = m;
    if (mode == MODE_MEASURE) restartBaseline();
    showOverlay(OVL_MODE, OVL_MODE_MS);
    Serial.printf("# Che do: %s\n", mode == MODE_MEASURE ? "DO" : "KY THUAT");
  }

  uint32_t now = millis();
  if ((int32_t)(now - nextSampleMs) >= 0) {
    nextSampleMs += SAMPLE_PERIOD_MS;
    if ((int32_t)(now - nextSampleMs) > (int32_t)SAMPLE_PERIOD_MS) nextSampleMs = now + SAMPLE_PERIOD_MS;

    if (adsOk) {
      last = processVout(readVout_mV());
      if (mode == MODE_MEASURE) stepMeasure(last);
      else state = last.open ? ST_OPEN : (last.shorted ? ST_SHORT : ST_SCORE);
      printCsv(now, last);
    }
  }

  bool buzzActive = adsOk && mode == MODE_MEASURE && state == ST_SCORE;
  buzzerUpdate(lastLevel, buzzActive);

  // Chua thay LCD luc khoi dong (vd. LCD len nguon cham): thu lai moi 2 s
  static uint32_t lastLcdRetryMs = 0;
  // Da co LCD: kiem tra con tra loi; mat roi co lai (long day, sut nguon) -> khoi tao lai
  static bool lcdLost = false;
  if (now - lastLcdRetryMs >= 2000) {
    lastLcdRetryMs = now;
    if (!lcd) {
      if (lcdTryInit()) lcdForce = true;
      else Serial.println("# KHONG THAY LCD (0x20-0x27, 0x38-0x3F) - kiem tra day SDA/SCL, nguon 5 V");
    } else if (!i2cPresent(lcdAddr)) {
      if (!lcdLost) Serial.printf("# MAT LCD o 0x%02X - kiem tra day, nguon 5 V\n", lcdAddr);
      lcdLost = true;
    } else if (lcdLost) {
      lcdLost = false;
      lcdReinit();
      lcdForce = true;
      Serial.println("# LCD tra loi lai - da khoi tao lai");
    }
  }

  if (lcdForce || (now - lastLcdMs >= LCD_PERIOD_MS)) {
    lastLcdMs = now;
    lcdForce = false;
    drawLcd();
  }
}
