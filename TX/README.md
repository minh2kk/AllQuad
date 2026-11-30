# Tay TX AllQuad (ESP32 + SX1278 LoRa / nRF24L01+)

Bản sửa từ dự án TXESP32 cho FC AllQuad. Phần cứng của tay giữ nguyên: ESP32, SX1278 hoặc nRF24L01+,
màn SH1106, encoder, 4 cần, 2 núm xoay, 4 công tắc. Phía FC không cần receiver: **cắm thẳng chip radio
cùng loại vào SPI1 của FC H743**, rồi đặt `rx_radio`.

| | LoRa SX1278 (`RF 0`) | nRF24L01+ (`RF 1`) |
|---|---|---|
| FC | `set rx_radio 1` | `set rx_radio 2` |
| Tần số | 433.5 MHz, SF7, BW 500 kHz, CR 4/8, sync 0x12 | kênh 20 + 8 × (`LINK_ID` mod 8), 250 kbit/s |
| Gói điều khiển | ~21 gói/s (30 ms, cứ 4 gói thì 1 khe 100 ms chờ FC trả lời) | 100 gói/s |
| Telemetry | 1 gói mỗi 4 gói điều khiển | trong mọi gói ACK |
| Tầm | xa (vài km tuỳ ăng-ten) | ngắn (module PA/LNA xa hơn) |

Giao thức ở `aqradio_proto.h`. File này **phải giống hệt** `src/rx/aqradio_proto.h` (Arduino không
include được file ngoài thư mục sketch); test của firmware kiểm tra hai bản giống nhau.

## Nạp

1. Arduino IDE, board **ESP32 Dev Module**.
2. Thư viện (Library Manager): **LoRa** (Sandeep Mistry), **RF24** (TMRh20), **Adafruit SH110X**,
   **Adafruit GFX**. Encoder đọc bằng ngắt ngay trong sketch (bỏ thư viện ESP32Encoder: bản mới không
   biên dịch được với lõi ESP32 3.3). Nếu một nấc xoay nhảy 2 dòng hoặc phải xoay 2 nấc mới nhảy, đổi
   `ENC_COUNTS_PER_STEP` (4 hoặc 2).
3. Mở `TX/TX.ino`, chỉnh phần SETTINGS ở đầu file:
   - `RF`: 0 LoRa, 1 nRF24.
   - `LINK_ID`: mã liên kết, phải trùng tham số `radio_id` của FC (mặc định 0).
   - `LORA_POWER_DBM`: mặc định 10 dBm (10 mW).
   - `ARM_ON_LEVEL`, `RTH_ON_LEVEL`, `POSHOLD_ON_LEVEL`, `ALTHOLD_ON_LEVEL`: mức chân nghĩa là "bật".
     Giữ như bản cũ: công tắc mở (kéo lên) = bật.
4. Nạp. Lần đầu: vào menu **Stick calibration**, gạt từng cần / núm hết hai đầu, chọn **Save**.
   Hiệu chuẩn cũ trong EEPROM (cùng địa chỉ) được giữ nếu hợp lệ.

## Đấu dây tay TX (không đổi)

| Chức năng | Chân ESP32 |
|---|---|
| SX1278 SCK / MISO / MOSI / NSS / RST / DIO0 | 18 / 19 / 23 / 5 / 4 / 17 |
| nRF24 SCK / MISO / MOSI / CSN / CE | 18 / 19 / 23 / 5 / 4 |
| Cần ga / yaw / roll / pitch | 35 / 33 / 32 / 34 |
| Núm VRT / VRP | 25 / 26 |
| bt1 ARM / bt2 ANGLE-ALTHOLD | 14 / 27 |
| bp1 RTH / bp2 POSHOLD | 12 / 13 |
| Encoder CLK / DT / nút | 39 / 36 / 15 |
| OLED SH1106 (I2C 0x3C) SDA / SCL | 21 / 22 |

## Đấu dây phía FC (DevEBox / WeAct STM32H743)

| Chân module | SX1278 (Ra-02) | nRF24L01+ | Chân FC |
|---|---|---|---|
| Chip select | NSS | CSN | **PA4** |
| SCK | SCK | SCK | **PA5** |
| MISO | MISO | MISO | **PA6** |
| MOSI | MOSI | MOSI | **PA7** |
| Chân thứ hai | RST | CE | **PE4** |
| Ngắt | DIO0: **không cần** | IRQ: **không cần** | – |
| Nguồn | 3.3 V, GND | 3.3 V, GND (thêm tụ 10–100 µF sát module) | 3.3 V của FC |

- Các chân trên nằm ở **đầu cắm camera** của board: tháo camera ra.
- Module chỉ chạy 3.3 V. SX1278 phát 17 dBm kéo khoảng 120 mA: lấy 3.3 V từ một ổn áp đủ dòng nếu
  ổn áp của board yếu.
- Ăng-ten của FC đặt xa dây motor / ESC, dựng đứng; luôn cắm ăng-ten trước khi cấp nguồn (SX1278 phát
  không ăng-ten có thể hỏng).
- Đặt trên FC (CLI hoặc trang cấu hình, tab Receiver: "Radio trên FC"): `set rx_radio 1` (hoặc 2),
  `set radio_id 0`, `set radio_power 10`, `save`, khởi động lại. FC báo "Radio: no SX1278 on the radio
  SPI" nếu không thấy chip sau 5 s.
- Receiver UART (ELRS) bị bỏ qua khi `rx_radio` khác 0.

## Công tắc → kênh AllQuad (mặc định, không cần chỉnh gì trên FC)

| Kênh | Nguồn | Giá trị | Chế độ AllQuad mặc định |
|---|---|---|---|
| 1–4 | roll, pitch, ga, yaw | 1000–2000 | thứ tự AETR (`rc_map` mặc định) |
| 5 (AUX1) | bt1 | 2000 bật / 1000 | **ARM** |
| 6 (AUX2) | bt2 | 2000 / 1500 | **ALTHOLD** / ANGLE (không bao giờ ACRO) |
| 7 (AUX3) | bp1, bp2 | 2000 RTH / 1500 POSHOLD / 1000 | **RTH** (ưu tiên) / **POSHOLD** |
| 8–10 (AUX4–6) | – | 1000 | MISSION/LAND, BEEPER, TURTLE tắt |
| 11, 12 (AUX7, 8) | núm VRT, VRP | 1000–2000 | tự gán trong tab Chế độ (ví dụ BEEPER, profile) |

FC vẫn kiểm tra như mọi receiver: ga thấp, công tắc ARM không bật sẵn lúc cấp nguồn, cảm biến sẵn sàng…
Nếu không arm được, màn chính hiện lý do ("NO ARM: THROTTLE", "NO ARM: GPS"…).

## Màn hình và menu

- **Màn chính** (xoay encoder đổi trang; khi đã ARM thì nhấn nút để đổi trang):
  1. chế độ bay, ARMED, chất lượng link (%), pin (V, %, A), độ cao và tốc độ lên xuống, số vệ tinh, khoảng
     cách về nhà, cảnh báo (pin yếu, mất RC, lý do không arm, GPS glitch)
  2. toạ độ GPS, tốc độ, sai số, hướng và khoảng cách về nhà
  3. góc nghiêng, hướng mũi, RSSI hai chiều, mAh, tần số GPS
  - dòng cuối: tin nhắn mới nhất của FC (10 s), giống tin trên OSD.
- **Menu** (nhấn nút khi công tắc ARM tắt): **PID**, **Level & alt**, **GPS & RTH**, **Failsafe/bat** đọc
  giá trị thật từ FC khi mở; chọn một dòng, xoay để đổi, nhấn để gửi. FC trả lời giá trị đã nhận (đã
  giới hạn trong khoảng cho phép). Giá trị mới có hiệu lực ngay nhưng **chỉ giữ sau khi tắt nguồn nếu
  chọn "Save to FC flash"**. **Stick calibration**, **Link info**.
- Bật công tắc ARM: menu đóng ngay, mọi lệnh đổi tham số bị huỷ. FC cũng từ chối đổi tham số khi đã arm.

Muốn thêm tham số vào menu: thêm một dòng `{"tên_tham_số", "Nhãn", bước, số_lẻ}` vào các bảng `grp…`
trong `TX.ino` (tên như trong `docs/PARAMS.md`).

## Khác bản TXESP32 cũ

- Giao thức v4 của AllQuad thay v3 của FC Real_Drone: gói 22 byte 12 kênh × 11 bit, có mã liên kết.
  Không còn gói PID / flight config riêng: mọi tham số AllQuad đổi theo tên.
- Telemetry 32 byte có CRC16, 4 loại: trạng thái, vị trí, trả lời tham số, tin nhắn FC.
- nRF24 có telemetry (gói ACK), bản cũ thì không.
- Công suất LoRa mặc định 10 dBm thay vì 17 dBm.

## Trạng thái

Logic giao thức, driver SX1278 / nRF24 phía FC và phần đổi tham số đã có test trên máy tính (chip giả ở
mức thanh ghi). Sketch TX được kiểm tra cú pháp, **chưa nạp và chưa bay thử trên phần cứng thật**: thử trên
bàn, tháo cánh, trước khi bay.
