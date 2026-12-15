# CKDT-GSR-Firmware

Firmware ESP32 của đồ án môn Cấu kiện điện tử (ET2041E), Nhóm 48: thiết bị đo độ dẫn da (GSR/EDA) bằng hai điện cực inox đặt dưới ngón trỏ và ngón giữa, hiển thị trên LCD 20×4 và có còi báo.

Thành viên: Hoàng Đức Minh (202514766), Nguyễn Đức Trọng (202514785).

Thiết bị cho chỉ số kích thích sinh lý tương đối, phục vụ học tập và thử nghiệm. Thiết bị không dùng để chẩn đoán y tế.

## Các phiên bản

Mỗi phiên bản nằm trong một thư mục cùng tên với tệp `.ino`, nên mở trực tiếp được bằng Arduino IDE.

| Thư mục | Thời điểm | Nội dung chính | Dùng cho |
|---|---|---|---|
| `GSR_ESP32_v1` | Tuần 8 | Đọc ADS1115 kênh A0 (±0,512 V), trung bình 16 lần đọc, tính R theo công thức (6) với giá trị linh kiện danh định, ngưỡng hở 23,7 mV. ADS1115 để tốc độ mặc định 128 mẫu/s. | TN5 |
| `GSR_ESP32_v2` | Tuần 11–12 | Giá trị linh kiện đo thực, hiệu chuẩn (25), ngưỡng hở 35,0 mV, lấy nền 1 200 mẫu, tính S100, còi, xuất CSV. Nhãn mức LCD còn khác Bảng 2 của báo cáo; ADS1115 vẫn 128 mẫu/s nên nhịp lấy mẫu dưới 8 Hz. | TN7 (điểm, còi), TN8 |
| `GSR_ESP32_v3` | 08/12/2026 | Sửa 6 nhãn và biên mức theo Bảng 2, thêm G_base,eff = max(G_base, 1 µS), ADS1115 475 mẫu/s, tự dò địa chỉ LCD, lấy nền lại bằng SW2 hoặc lệnh `b`. | Kiểm lại nhãn LCD của TN7 |
| `GSR_ESP32_V3.1` | 08/12/2026 | Chỉ đổi chữ hiển thị trên LCD. | |
| `GSR_ESP32_V3.2` | 08/12/2026 | Bản cuối, đang nạp trên sản phẩm. LCD chỉ ghi lại dòng thay đổi, tự dò lại LCD, thêm lệnh `s`, `p`; I2C dùng GPIO19 (SDA), GPIO18 (SCL). Đo ngày 08/12/2026: 600 dòng CSV trong 60 s (10 Hz). | Video demo |

Từ v2 đến v3.2, hằng số linh kiện, hiệu chuẩn, cách lấy nền và công thức điểm không đổi.

## Môi trường nạp

- Arduino IDE 2.3.11
- Gói board `esp32` của Espressif Systems 3.3.13, chọn board **ESP32 Dev Module**
- Thư viện: Adafruit ADS1X15 2.6.2, Adafruit BusIO 1.17.4, LiquidCrystal I2C 1.1.2
- Serial Monitor: 115 200 baud

## Nạp chương trình

1. Gạt SW1 về vị trí tắt, cắm cáp USB vào ESP32.
2. Trong Arduino IDE, thêm địa chỉ gói board `https://espressif.github.io/arduino-esp32/package_esp32_index.json` ở File → Preferences, rồi cài `esp32` 3.3.13 trong Boards Manager.
3. Cài các thư viện ở trên bằng Library Manager.
4. Mở `GSR_ESP32_V3.2/GSR_ESP32_V3.2.ino`, chọn board ESP32 Dev Module và cổng COM của kit.
5. Bấm Upload. Nếu IDE dừng ở `Connecting...`, giữ nút BOOT trên kit.
6. Mở Serial Monitor 115 200 baud, bấm EN; màn hình in dòng `# v3.2 | V_th=0.49870 V, ...` và tiêu đề CSV.

## Nối chân chính (bản v3.2)

| ESP32 | Nối tới |
|---|---|
| VIN | +5 V từ MT3608 |
| 3V3 | Thanh +3,3 V của khối tương tự |
| GPIO19 | SDA: ADS1115, BSS138 LV1 |
| GPIO18 | SCL: ADS1115, BSS138 LV2 |
| GPIO27 | R5 1 kΩ đến cực gốc 2N2222 (còi) |
| GPIO33 | SW2 xuống GND (thấp: chế độ ĐO, cao: KỸ THUẬT) |

ADS1115 ở địa chỉ 0x48 (ADDR nối GND), đọc kênh A0 từ ngõ ra LM358. LCD 2004 qua PCF8574 ở 0x27 hoặc 0x3F, nối qua module chuyển mức BSS138. Bảng ánh xạ chân đầy đủ nằm ở Phụ lục G của báo cáo.

## Lệnh Serial

`b` lấy nền lại, `h` in lại tiêu đề CSV, `s` quét bus I2C, `p` thử các cặp chân I2C khác.

## Định dạng CSV (v3 trở đi)

`time_ms, mode, v_out_mV, v_corr_mV, r_skin_ohm, g_uS, g_base_uS, dG_pct, s100, s10, level, status`
