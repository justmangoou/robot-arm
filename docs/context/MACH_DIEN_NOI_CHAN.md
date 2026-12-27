# MẠCH ĐIỆN TAY MÁY: SƠ ĐỒ NỐI CHÂN (bàn giao cho Claude Code)

> Cập nhật: 27/12/2026 (thêm LM2596 riêng cho bơm + van; hình 01 chưa vẽ mạch này). Bản gốc: 14/12/2026 (chiều). Tổng hợp từ các buổi vẽ mạch với Claude (claude.ai).
> File này **chỉ nói về nối chân**: chân nào của linh kiện nào nối với chân nào.
> Vị trí vật lý của linh kiện trên mạch và trong hộp: xem `PROJECT_CONTEXT_ROBOT_ARM.md`.
> Nếu hai file nói khác nhau về **nối chân**, file này mới hơn (xem mục 7).

Hình kèm theo:
- `hinh/01_so_do_noi_chan.png`: sơ đồ nối chân của mạch đã nối xong (hiện tại).
- `hinh/02_tuong_lai_tay_master_ADS1115.png`: tay chủ qua 2 × ADS1115 (đã chốt, CHƯA làm).
  Tọa độ (cột, hàng) in trong hình 02 là theo bản vẽ cũ; khi nối thật thì theo **tên chân**.

---

## 1. Linh kiện

| Ký hiệu | Linh kiện | Ghi chú |
|---|---|---|
| PSU | Nguồn tổ ong 12V 10A | không cầu chì, không công tắc |
| XL4016 | Mạch hạ áp | chỉnh OUT = **6,0V** |
| LM2596 | Mạch hạ áp thứ hai (HW-411), thêm 27/12 | **riêng cho bơm + van**; OUT phải trong 5–6,2V, đo khi chưa nối tải |
| ESP32 | ESP32-C3 SuperMini | logic 3,3V; nguồn qua USB-C từ laptop |
| TMC2208 | Driver động cơ bước | lái NEMA 17 (J1) |
| NEMA 17 | Động cơ bước J1 | 4 dây: đỏ, xanh nước, đen, xanh lá |
| J2 | Servo 20 kg (kiểu DS3218) | vai |
| J3 | MG996R | khuỷu |
| J4 | MG90S | cổ tay |
| J5 | MG90S | xoay giác hút |
| HW-517 | Module MOSFET (2 × D4184 song song, 1 kênh) | đóng cắt bơm phía âm |
| Bơm | Bơm màng 370, 6V | |
| C1 | Tụ hóa 100µF 35V | sát chân VM của TMC2208 |
| C2 | Tụ hóa 1000µF 16V | trên đường 6V servo |
| D1 | Diode 1N5819 | song song với bơm, vạch trắng về phía + · **đã hàn** |
| Van | Van điện từ 3/2, 6V | song song với bơm trên OUT+/OUT− của HW-517 (Hai đã chốt, chạy tốt) |

Đã bỏ: AS5600, mạch hạ áp mini 5V, cầu chì, điện trở kéo lên cho EN.

---

## 2. Các đường nguồn (net)

| Net | Nối chung các chân |
|---|---|
| **12V** | PSU V+ · TMC2208 VM · C1 (+) · XL4016 IN+ · LM2596 IN+ |
| **6V** | XL4016 OUT+ · V+ của J2, J3, J4, J5 · C2 (+) |
| **6V bơm** | LM2596 OUT+ · HW-517 DC+ (**không** nối với 6V của XL4016) |
| **3V3** | ESP32 3V3 · TMC2208 VIO |
| **GND** | PSU V− · XL4016 IN− · XL4016 OUT− · LM2596 IN− · LM2596 OUT− · TMC2208 GND (2 chân) · TMC2208 EN · TMC2208 MS1 · TMC2208 MS2 · C1 (−) · C2 (−) · GND của J2–J5 · ESP32 GND · HW-517 DC− · HW-517 GND (lỗ tín hiệu) |
| **220V** | Ổ điện → PSU L, N, PE (bọc kín đầu dây) |
| 5V | ESP32 chân 5V: **không nối** (ESP32 ăn nguồn USB) |

GND của mọi thứ phải nối chung, kể cả GND của ESP32.

---

## 3. Nối chân theo từng linh kiện

### 3.1 ESP32-C3 SuperMini

| Chân | Nối tới | Ghi chú |
|---|---|---|
| GPIO0 | J2 dây S (cam) | servo 20 kg |
| GPIO1 | J3 dây S | MG996R |
| GPIO3 | J4 dây S | MG90S |
| GPIO10 | J5 dây S | MG90S. Chuyển sang đây vì GPIO4 cháy |
| GPIO20 | TMC2208 STEP | |
| GPIO21 | TMC2208 DIR | |
| GPIO5 | HW-517 PWM (lỗ to J1) | HIGH = bơm + van bật = hút · LOW = nhả |
| 3V3 | TMC2208 VIO | |
| GND | GND chung | |
| 5V | không nối | |
| GPIO4 | **ĐÃ CHÁY**, không dùng | |
| GPIO6, GPIO7 | trống (sẽ là SDA, SCL) | I2C cho 2 × ADS1115 của tay chủ (mục 6) |
| GPIO2, GPIO8, GPIO9 | trống | chân strapping lúc khởi động; GPIO9 là nút BOOT, GPIO8 có LED |

### 3.2 TMC2208

| Chân | Nối tới |
|---|---|
| VM | 12V (C1 100µF hàn sát chân) |
| GND (cạnh VM) | GND |
| M1B | NEMA 17 dây **đỏ** |
| M1A | NEMA 17 dây **xanh nước** |
| M2A | NEMA 17 dây **đen** |
| M2B | NEMA 17 dây **xanh lá** |
| VIO | 3V3 |
| GND (cạnh VIO) | GND |
| STEP | ESP32 GPIO20 |
| DIR | ESP32 GPIO21 |
| EN | GND → driver luôn bật, không có chân tắt |
| MS1, MS2 | GND → vi bước 1/8 |
| CLK, PDN, NC | không nối |

Cặp cuộn NEMA 17: đỏ–xanh nước (cuộn 1), đen–xanh lá (cuộn 2). **Đã lắp và chạy đúng.** Nếu cần đổi chiều quay thì đảo DIR trong code.

### 3.3 XL4016

| Chân | Nối tới |
|---|---|
| IN+ | 12V |
| IN− | GND |
| OUT+ | 6V |
| OUT− | GND |

### 3.3b LM2596 (chỉ cho bơm + van)

| Chân | Nối tới |
|---|---|
| IN+ | 12V (có thể bắt chung cổng IN+ của XL4016) |
| IN− | GND |
| OUT+ | HW-517 DC+ |
| OUT− | HW-517 DC− (GND) |

- Lý do: bơm chạy nghi làm sụt áp nguồn servo, J5 xoay yếu hoặc giật.
- Không nối OUT+ của hai mạch hạ áp với nhau.
- Module Vinh chụp ảnh 27/12 **thiếu biến trở chỉnh áp**: thay module thì phải đo OUT trước khi nối bơm.

### 3.4 Servo J2–J5 (cáp 3 dây: cam = S, đỏ = V+, nâu = GND)

| Servo | S | V+ | GND |
|---|---|---|---|
| J2 · 20 kg | GPIO0 | 6V | GND |
| J3 · MG996R | GPIO1 | 6V | GND |
| J4 · MG90S | GPIO3 | 6V | GND |
| J5 · MG90S | GPIO10 | 6V | GND |

### 3.5 HW-517 và bơm

| Chân HW-517 | Nối tới |
|---|---|
| DC+ | 6V bơm (LM2596 OUT+) |
| DC− | GND |
| PWM (lỗ to J1) | ESP32 GPIO5 |
| GND (lỗ to J1) | GND |
| OUT+ | Bơm (+) và Van (+) |
| OUT− | Bơm (−) và Van (−) |

- Bơm và van mắc **song song** trên OUT+/OUT−, dùng chung 1 MOSFET: bật là hút, tắt là nhả (Hai đã test, chạy tốt).
- HW-517 đóng cắt ở phía âm: tải nối **OUT+ / OUT−**, không nối dây âm của tải thẳng xuống GND.
- D1 1N5819 hàn song song hai cực bơm, vạch trắng (cathode) về phía (+).
- Hai lỗ to J1 trên HW-517 nối song song với hàng 4 lỗ nhỏ (PWM, PWM, GND, GND); hàn dây vào lỗ to.

---

## 4. Quy tắc an toàn điện (code và thao tác phải tôn trọng)

1. Chỉnh XL4016 = 6,0V bằng đồng hồ **khi chưa nối tải**. MG90S chịu tối đa 6V.
2. Đo thông mạch trước khi cấp điện: 12V–GND, 6V–GND, 3V3–GND phải **không** thông.
3. Bật: **cắm USB cho ESP32 chạy trước**, rồi mới bật 12V. Tắt: ngược lại.
4. Không cắm/rút dây motor khi TMC2208 đang có 12V.
5. Không đưa 5V hay 6V vào bất kỳ chân GPIO nào (ESP32-C3 chỉ chịu 3,3V).
6. TMC2208 luôn bật (EN = GND): có 12V là J1 bị khóa cứng, không xoay tay được.
7. Vref TMC2208: bắt đầu khoảng 0,8V, motor yếu thì tăng dần.

---

## 5. Hệ quả cho firmware (tay lớn)

- Servo: PWM 50 Hz trên GPIO0, 1, 3, 10.
- J1: phát xung STEP (GPIO20), DIR (GPIO21). Vi bước 1/8, đai 1:5 → **8000 bước = 1 vòng đế** (0,045°/bước).
- **J1 không còn cảm biến góc** (đã bỏ AS5600): ESP32 phải tự đếm bước.
  - **Điểm 0:** trước khi bật 12V, Hai xoay đế về đúng **vạch đánh dấu** bằng tay. Firmware coi vị trí lúc khởi động là 0°.
  - Không có công tắc hành trình, không có homing tự động.
  - Giới hạn tốc độ và gia tốc J1 để không mất bước (mất bước là góc đếm bị sai mà không có gì báo).
- Hút/nhả: GPIO5 HIGH = hút (bơm + van bật), LOW = nhả.
- Không dùng GPIO4 (cháy). Tránh GPIO2, 8, 9 cho tải (strapping).

---

## 6. TAY CHỦ (mimic): ĐÃ CHỐT 2 × ADS1115, CHƯA làm

Tay nhỏ có 5 chiết áp, tay lớn chép góc 1:1. **Hai chốt (14/12/2026): dùng 2 module ADS1115 nối vào chính ESP32 hiện tại** qua I2C trên GPIO6/GPIO7 (trống từ khi bỏ AS5600).
- Không cần ESP32 thứ hai, không ESP-NOW, không sửa mạch cũ. Một ESP32 làm hết: đọc tay chủ và điều khiển tay lớn.
- Tay chủ nối với hộp bằng 1 cáp 4 sợi (SDA, SCL, 3V3, GND), dài ≤ 50 cm.
- Phương án ESP32 thứ hai + ESP-NOW trong `PROJECT_CONTEXT_ROBOT_ARM.md` mục 4.2 và mục 6 **không dùng nữa**.
- Xem `hinh/02_tuong_lai_tay_master_ADS1115.png`.

### 6.1 Linh kiện cần mua
- 2 × ADS1115 (module xanh 10 chân: VDD, GND, SCL, SDA, ADDR, ALRT, A0, A1, A2, A3)
- 5–7 × chiết áp B10K tuyến tính (WH148, trục 6 mm, cổ ren M7)
- 5 × tụ gốm 100 nF (104), 1 × nút nhấn, 1 × điện trở 10 kΩ
- Cáp 4 sợi mềm ≤ 50 cm (tay master ↔ hộp)

### 6.2 Nối chân
| Từ | Tới |
|---|---|
| ESP32 GPIO6 | SDA của cả 2 ADS1115 |
| ESP32 GPIO7 | SCL của cả 2 ADS1115 |
| ESP32 3V3 | VDD của cả 2 ADS1115 |
| GND | GND của cả 2 ADS1115 |
| ADS1115 #1 ADDR | GND → địa chỉ **0x48** |
| ADS1115 #2 ADDR | 3V3 → địa chỉ **0x49** |
| ALRT (cả 2) | không nối |

| Kênh | Nối tới |
|---|---|
| #1 A3 | chiết áp J1 (chân giữa) |
| #1 A2 | chiết áp J2 |
| #1 A1 | chiết áp J3 |
| #1 A0 | trống (J5 cũ: app không dùng từ 23/12) |
| #2 A2 | chiết áp J4 (chuyển từ #1 A0 sang, 24/12) |
| #2 A1 | công tắc hút (nhả ≈ 0 V, hút ≈ 3,3 V) (chuyển từ #2 A2, 24/12) |
| #2 A3, A0 | trống (dự phòng) |

Mỗi chiết áp: chân 1 → GND, chân 2 (giữa) → kênh A, chân 3 → 3V3. Tụ 100 nF hàn sát giữa chân 2 và chân 1.
Gán kênh ngược (A3 = J1) chỉ để dây trên sơ đồ không chéo; trong code đọc đúng kênh là được.

**Phương án dự phòng (chưa làm, 23/12): J1 đo vi sai** chống nhiễu GND chung. Chân giữa J1 → #2 A0; dây đo hàn ngay tại chân GND của chiết áp J1 → #2 A1; dây đo hàn ngay tại chân 3V3 của chiết áp J1 → #2 A3; #1 A3 nối GND. Đổi 2 dòng trong `kMasterChannels` (xem ghi chú ở `include/config.h`) rồi nạp; app tự lấy tỉ lệ. Từ 24/12 #2 A2 là J4, #2 A1 là công tắc: làm vi sai thì phải dời hai dây này sang kênh khác.

### 6.3 Ghi chú firmware
- `Wire.begin(6, 7);` (nhãn SDA/SCL in trên ảnh pinout là GPIO8/9 mặc định: bỏ qua).
- Thư viện gợi ý: Adafruit ADS1X15. Gain `GAIN_ONE` (±4,096V) cho tín hiệu 0–3,3V.
- Hiệu chỉnh từng khớp: ghi giá trị ADC ở 2 góc đã biết, nội suy tuyến tính, đảo dấu nếu quay ngược, lưu bằng `Preferences`.
- Lọc: trung bình vài lần đọc + vùng chết khoảng 1°; giới hạn tốc độ servo (nhất là J2, J3).
- J1: góc chiết áp là góc mong muốn; so với số bước đã đếm rồi phát STEP.
- Điểm 0: trước khi bật 12V, căn vạch dấu đế tay lớn trùng vạch dấu đế tay chủ.
- Đọc 6 kênh qua I2C (ADS1115 tối đa 860 mẫu/giây cho mỗi module, chia cho số kênh): đủ cho vòng điều khiển khoảng 50 Hz. Đọc kênh ở chế độ không chặn (non-blocking) để không làm giật xung STEP của J1.
- Mất kết nối I2C (đọc lỗi liên tục quá khoảng 300 ms): giữ nguyên vị trí và vẫn giữ hút.

---

## 7. Chỗ khác với `PROJECT_CONTEXT_ROBOT_ARM.md` (về nối chân)

| Mục trong file kia | Hiện tại |
|---|---|
| 3.3: khuyên cầu chì T5A | Không dùng cầu chì |
| 3.3: diode "chưa rõ đã lắp" | Diode 1N5819 của bơm **đã hàn** |
| 4.2 và 6: tay chủ dùng ESP32 thứ hai + ESP-NOW | **Đã chốt 2 × ADS1115 trên GPIO6/7 của ESP32 hiện tại** (mục 6). Bỏ ESP-NOW |
| 6, mục 2: "Mất tín hiệu ESP-NOW quá 300 ms" | Áp dụng cho lỗi đọc I2C thay vì ESP-NOW |
| 3.5: So_do_noi_mach_v4.png | Đã cũ (J5 ở GPIO4, có AS5600, có cầu chì). Dùng `hinh/01_so_do_noi_chan.png` |

### Bản ESP32 30 chân (25/12, đang dùng để test chiết áp)

Hình: `hinh/09_mach_ESP32_30.png`. Không dùng ADS1115, chiết áp vào thẳng ADC1 của ESP32:

| J1 | J2 | J3 | J4 | J5 (tạm bỏ) | Công tắc |
|---|---|---|---|---|---|
| G36 (VP) | G39 (VN) | G34 | G35 | G32 | G33 |

Firmware test: `master_adc/` (`pio run -e master_adc -t upload`), chỉ đọc. ADC của ESP32 chỉ đọc được khoảng 0,14–3,1 V: hai đầu hành trình chiết áp bị cụt.
