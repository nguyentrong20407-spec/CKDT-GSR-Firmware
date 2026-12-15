/*
 * GSR_ESP32_v1.ino — Phiên bản đầu tiên (Tuần 8)
 * Nhóm 48 (Hoàng Đức Minh - 202514766, Nguyễn Đức Trọng - 202514785)
 * Đề tài: Thiết bị đo điện trở da (GSR/EDA) đánh giá mức độ căng thẳng
 *
 * Đặc điểm v1.0 (trước hiệu chuẩn và cải tiến):
 * - Đọc ADS1115 (I2C 0x48, PGA +/-0.512 V, 15.625 uV/LSB), trung bình 16 mẫu -> 10 Hz
 * - Tính trực tiếp R_skin theo công thức (6) từ V_OUT thô (chưa áp dụng hiệu chuẩn miền điện áp 25)
 * - Ngưỡng phát hiện hở ban đầu 23.7 mV (sau đó TN2 & Multisim phát hiện sàn V_OL ~ 32.4 mV -> nâng lên 35.0 mV ở v2)
 */

#include <Wire.h>
#include <Adafruit_ADS1X15.h>
#include <LiquidCrystal_I2C.h>

#define PIN_SDA      21
#define PIN_SCL      22
#define PIN_BUZZER   27
#define PIN_SW2      33

// Thông số danh định ban đầu (v1.0)
const float V_TH_V     = 0.5000f;    // V
const float R_REF_OHM  = 100000.0f;  // 100 kOhm
const float R_EFF_OHM  = 10848.0f;   // R_prot + R_th
const float V_OPEN_MV  = 23.7f;      // Ngưỡng hở ban đầu (bị lỗi do V_OL LM358 ~ 32.4 mV)
const float V_SHORT_MV = 431.6f;     // Ngưỡng chập điện cực

Adafruit_ADS1115 ads;
LiquidCrystal_I2C lcd(0x27, 20, 4);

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
  lcd.print("GSR/EDA Nhom 48 v1.0");
  Serial.println("time_ms,v_out_mV,r_skin_ohm,g_uS,status");
}

void loop() {
  static unsigned long lastTick = 0;
  if (millis() - lastTick < 100) return; // 10 Hz
  lastTick = millis();

  long sumRaw = 0;
  for (int i = 0; i < 16; i++) {
    sumRaw += ads.readADC_SingleEnded(0);
  }
  float vOut_mV = (sumRaw / 16.0f) * 0.015625f;
  float vOut_V  = vOut_mV / 1000.0f;

  lcd.setCursor(0, 1);
  if (vOut_mV < V_OPEN_MV) {
    lcd.print("CHUA DAT TAY        ");
    Serial.printf("%lu,%.3f,NaN,0.000,OPEN\n", lastTick, vOut_mV);
    return;
  }
  if (vOut_mV > V_SHORT_MV) {
    lcd.print("LOI DIEN CUC        ");
    Serial.printf("%lu,%.3f,0,NaN,SHORT\n", lastTick, vOut_mV);
    return;
  }

  float rSkin = R_REF_OHM * ((V_TH_V - vOut_V) / vOut_V) - R_EFF_OHM;
  float g_uS  = (rSkin > 1.0f) ? (1e6f / rSkin) : 0.0f;

  lcd.printf("V:%6.2fmV G:%5.2fuS", vOut_mV, g_uS);
  Serial.printf("%lu,%.3f,%.1f,%.4f,OK\n", lastTick, vOut_mV, rSkin, g_uS);
}
