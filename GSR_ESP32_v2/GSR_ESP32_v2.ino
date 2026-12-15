/*
 * GSR_ESP32_v2.ino — Phiên bản hoàn thiện sau cải tiến (Tuần 11 – 14)
 * Nhóm 48 (Hoàng Đức Minh - 202514766, Nguyễn Đức Trọng - 202514785)
 * Đề tài: Thiết bị đo điện trở da (GSR/EDA) đánh giá mức độ căng thẳng
 *
 * Cải tiến so với v1.0 (khớp Bảng C.1 & TN5):
 * 1. Tích hợp hiệu chuẩn hồi quy tuyến tính miền điện áp (25):
 *    V_corr = (V_OUT - beta) / alpha, với alpha = 0.9969, beta = 3.243 mV (R^2 = 0.999998)
 * 2. Nâng ngưỡng phát hiện hở điện cực lên 35.0 mV (tránh sàn V_OL = 32.40 mV của LM358)
 * 3. Dùng giá trị linh kiện đo thực trên mạch (V_th = 0.49870 V, R_ref = 99860 Ohm, R_eff = 10833 Ohm)
 * 4. Chuẩn hóa nền cá nhân G_base (trung vị 60 s cuối của pha nghỉ 120 s), tính S_100/S_10, 6 mức LCD & còi
 * 5. Xuất luồng CSV 10 Hz chuẩn qua cổng USB phục vụ TN4, TN5, TN8 và kiểm chứng FR6
 */

#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <LiquidCrystal_I2C.h>

#define PIN_SDA      21
#define PIN_SCL      22
#define PIN_BUZZER   27   // Tránh strapping pins GPIO0, 2, 12, 15
#define PIN_SW2      33   // Công tắc chọn chế độ (pull-up nội)

// Giá trị linh kiện đo thực bằng UNI-T UT61E+
const float V_TH_V     = 0.49870f;   // V
const float R_REF_OHM  = 99860.0f;   // Ohm
const float R_EFF_OHM  = 10833.0f;   // R_prot + R_th

// Tham số hiệu chuẩn miền điện áp — Công thức (25) từ TN5
const float CAL_ALPHA  = 0.9969f;
const float CAL_BETA_MV = 3.243f;    // mV

// Ngưỡng phát hiện lỗi — FR5 & Bảng 2
const float V_OPEN_MV  = 35.0f;      // Hở điện cực (G < 0.75 uS)
const float V_SHORT_MV = 431.6f;     // Chập điện cực

// Tham số lấy nền 120 s (trung vị 60 s cuối ở 10 Hz -> 600 mẫu)
const int   SAMPLE_HZ        = 10;
const int   BASELINE_SEC     = 120;
const int   MEDIAN_WINDOW_N  = 600;
const float SCORE_K          = 1.0f; // Hệ số k cố định sau thí điểm

Adafruit_ADS1115 ads;
LiquidCrystal_I2C lcd(0x27, 20, 4);

float baseBuf[MEDIAN_WINDOW_N];
int   baseTick   = 0;
bool  baseReady  = false;
float gBase_uS   = 0.0f;

float computeMedian(float *arr, int n) {
  static float tmp[MEDIAN_WINDOW_N];
  for (int i = 0; i < n; i++) tmp[i] = arr[i];
  // Insertion sort (nhanh và không tốn heap trên ESP32)
  for (int i = 1; i < n; i++) {
    float key = tmp[i];
    int j = i - 1;
    while (j >= 0 && tmp[j] > key) {
      tmp[j + 1] = tmp[j];
      j--;
    }
    tmp[j + 1] = key;
  }
  return (n % 2 == 0) ? 0.5f * (tmp[n / 2 - 1] + tmp[n / 2]) : tmp[n / 2];
}

const char* stressLabel(float s100) {
  if (s100 < 25.0f) return "Thu gian     ";
  if (s100 < 45.0f) return "Binh thuong  ";
  if (s100 < 60.0f) return "Tap trung    ";
  if (s100 < 76.0f) return "Cang thang nhe";
  if (s100 < 86.0f) return "Cang thang   ";
  return                   "Cang thang cao";
}

void updateBuzzer(float s100, unsigned long nowMs) {
  if (s100 < 76.0f) {
    digitalWrite(PIN_BUZZER, LOW);
  } else if (s100 < 86.0f) {
    // Ngắt quãng: 250 ms bật / 250 ms tắt
    digitalWrite(PIN_BUZZER, ((nowMs / 250) % 2 == 0) ? HIGH : LOW);
  } else {
    // Liên tục khi S_100 >= 86
    digitalWrite(PIN_BUZZER, HIGH);
  }
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_BUZZER, OUTPUT);
  digitalWrite(PIN_BUZZER, LOW);
  pinMode(PIN_SW2, INPUT_PULLUP);

  Wire.begin(PIN_SDA, PIN_SCL);
  ads.setGain(GAIN_EIGHT); // +/-0.512 V -> 15.625 uV/LSB
  ads.begin(0x48);

  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("GSR/EDA Nhom 48 v2.0");
  Serial.println("time_ms,v_out_mV,v_corr_mV,r_skin_ohm,g_uS,g_base_uS,s100,s10,status");
}

void loop() {
  static unsigned long lastTick = 0;
  unsigned long nowMs = millis();
  if (nowMs - lastTick < (1000 / SAMPLE_HZ)) return;
  lastTick = nowMs;

  // Trung bình 16 mẫu ADS1115 giảm nhiễu lượng tử & nhiễu lưới
  long sumRaw = 0;
  for (int i = 0; i < 16; i++) {
    sumRaw += ads.readADC_SingleEnded(0);
  }
  float vOut_mV = (sumRaw / 16.0f) * 0.015625f;

  // Kiểm tra lỗi hở / chập điện cực (FR5)
  if (vOut_mV < V_OPEN_MV) {
    digitalWrite(PIN_BUZZER, LOW);
    if (!baseReady) baseTick = 0; // Lấy nền lại từ đầu nếu hở trong pha nghỉ
    lcd.setCursor(0, 1); lcd.print("CHUA DAT TAY        ");
    lcd.setCursor(0, 2); lcd.printf("Vout:%6.2f mV      ", vOut_mV);
    Serial.printf("%lu,%.3f,NaN,NaN,0.0000,%.4f,0.0,0.0,OPEN\n", nowMs, vOut_mV, gBase_uS);
    return;
  }
  if (vOut_mV > V_SHORT_MV) {
    digitalWrite(PIN_BUZZER, LOW);
    if (!baseReady) baseTick = 0;
    lcd.setCursor(0, 1); lcd.print("LOI DIEN CUC        ");
    lcd.setCursor(0, 2); lcd.printf("Vout:%6.2f mV      ", vOut_mV);
    Serial.printf("%lu,%.3f,NaN,0.0,NaN,%.4f,0.0,0.0,SHORT\n", nowMs, vOut_mV, gBase_uS);
    return;
  }

  // Hiệu chuẩn miền điện áp — Công thức (25)
  float vCorr_mV = (vOut_mV - CAL_BETA_MV) / CAL_ALPHA;
  float vCorr_V  = vCorr_mV / 1000.0f;

  // Tính điện trở da & độ dẫn da — Công thức (6)
  float rSkin = R_REF_OHM * ((V_TH_V - vCorr_V) / vCorr_V) - R_EFF_OHM;
  if (rSkin < 1.0f) rSkin = 1.0f;
  float g_uS  = 1e6f / rSkin;

  // Chế độ đo trực tiếp / lấy nền qua SW2
  bool directMode = (digitalRead(PIN_SW2) == LOW);
  if (!directMode && !baseReady) {
    int totalBaseSamples = BASELINE_SEC * SAMPLE_HZ; // 1200 mẫu
    if (baseTick >= (totalBaseSamples - MEDIAN_WINDOW_N)) {
      baseBuf[baseTick - (totalBaseSamples - MEDIAN_WINDOW_N)] = g_uS;
    }
    baseTick++;
    int remSec = (totalBaseSamples - baseTick) / SAMPLE_HZ;
    lcd.setCursor(0, 1); lcd.printf("Lay nen: %3ds       ", remSec);
    lcd.setCursor(0, 2); lcd.printf("G:%6.3f uS         ", g_uS);
    if (baseTick >= totalBaseSamples) {
      gBase_uS  = computeMedian(baseBuf, MEDIAN_WINDOW_N);
      baseReady = true;
    }
    Serial.printf("%lu,%.3f,%.3f,%.1f,%.4f,%.4f,0.0,0.0,BASELINE\n",
                  nowMs, vOut_mV, vCorr_mV, rSkin, g_uS, gBase_uS);
    return;
  }

  float refBase = (gBase_uS > 0.01f) ? gBase_uS : g_uS;
  float deltaPct = ((g_uS - refBase) / refBase) * 100.0f;
  float s100 = 50.0f + SCORE_K * deltaPct;
  if (s100 < 0.0f) s100 = 0.0f;
  if (s100 > 100.0f) s100 = 100.0f;
  float s10 = s100 / 10.0f;

  updateBuzzer(s100, nowMs);

  lcd.setCursor(0, 1); lcd.printf("G:%6.2fuS R:%6.1fk", g_uS, rSkin / 1000.0f);
  lcd.setCursor(0, 2); lcd.printf("S100:%5.1f S10:%4.1f ", s100, s10);
  lcd.setCursor(0, 3); lcd.print(stressLabel(s100));

  Serial.printf("%lu,%.3f,%.3f,%.1f,%.4f,%.4f,%.1f,%.2f,OK\n",
                nowMs, vOut_mV, vCorr_mV, rSkin, g_uS, refBase, s100, s10);
}
