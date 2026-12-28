# HANDOFF: robot-arm (5 trục, ESP32-C3) — tình trạng code

> File này là "bộ nhớ chung" giữa Claude Code **head** (lên kế hoạch, trao đổi với Vinh) và Claude Code **coder** (sửa code). Quy trình ở `CLAUDE.md`. Head ghi vào mục 0 và 7; coder cập nhật mục 1, 4, 5, 7, 8 sau mỗi việc.

## Trạng thái 27/12/2026: Vinh báo tay máy chạy mượt, tạm chốt, không đổi gì thêm

- **Động học ngược (IK), tay cầm Xbox:** đầu hút luôn song song mặt đất, đi thẳng; góc đã hiệu chỉnh theo số Vinh đo bằng điện thoại. Hệ số hiệu chỉnh nằm trong `settings.json` trên máy Vinh, **chưa có trên GitHub** (bản trên GitHub là số cũ).
- **Tay master:** chạy trong `arm_app` (C3 + 2 × ADS1115), lái J1–J4 và công tắc hút; J5 xoay bằng tay cầm. Có lọc gai, chốt dừng khi nhảy hẳn > 40°, 4 đồ thị J1–J4. Lưu ý phần cứng: chiết áp **J1 mòn** (nhiễu một dải góc), **J2 thỉnh thoảng gai**; ngày 26/12 nguồn 3V3 của J4 từng chập chờn (Vinh đã sửa). Muốn hết hẳn nhiễu thì thay chiết áp J1, J2.
- **Nguồn:** thêm một mạch hạ áp LM2596 riêng cho bơm + van, tách khỏi XL4016 của servo (`docs/context/MACH_DIEN_NOI_CHAN.md` mục 3.3b). Điện áp ra Vinh chưa báo.
- **Bơm bật:** chỉ J5 chậm hơn (30°/s), phần còn lại đủ tốc độ; chậm khi giữ LT.

## 0. Quyết định đã chốt (2026-12-14)

- **Bài thi:** 5 phút. ~~Điều khiển tay cầm Xbox~~ → **đổi 14/12 (Vinh chốt với head): điều khiển CHÍNH bằng tay master, Xbox là DỰ PHÒNG** (chỉ dùng khi master quá khó hoặc lỗi). **Không sửa gì cách điều khiển Xbox** (kể cả giữ song song), trừ phần bắt buộc do đổi servo J5 (việc 4). **Đổi 25/12 (Vinh): được sửa tay cầm Xbox cho mượt hơn và song song tốt hơn** (IK giữ nguyên cách điều khiển, đầu hút vẫn luôn song song).
- **Tay master (chốt 14/12):**
  - Phần cứng: 5 chiết áp WH148 B10K (J1–J5) + 1 nút, qua 2 × ADS1115 trên GPIO6/7 (xem mục 0 dòng dưới, `docs/context/MACH_DIEN_NOI_CHAN.md` mục 6).
  - **ESP32 chỉ đọc ADC và gửi số đo lên app; app PC tính góc, lọc, giới hạn tốc độ và gửi `JS`/`B` như tay cầm.** Không viết vòng bắt chước trong firmware.
  - **Chép góc 1:1 cả 5 khớp, kể cả cổ tay J4** (KHÔNG tự giữ đầu hút song song khi ở chế độ master). Không có chế độ tinh chỉnh.
  - **Hút/nhả bằng CÔNG TẮC GẠT 3 CHÂN** (đổi 14/12, thay nút nhấn): vị trí công tắc = trạng thái (phía 3V3 = hút, phía GND = nhả). Không cần điện trở kéo lên.
  - **Cơ khí: nửa cỡ tay lớn** (Vinh chốt 14/12): L1 ≈ 57,5, L2 ≈ 60, đầu tay ≈ 58 mm. Hệ quả: run tay 1 mm ở master ≈ 2 mm ở giác → lọc/vùng chết trong app (việc 5) càng quan trọng; khâu master phải có ma sát (O-ring) để không tự rơi khi buông tay.
  - **Bắt đầu:** Vinh đặt tay master về **tư thế bắt đầu** cố định trước, rồi bật chế độ master; tay lớn đi chậm tới đúng tư thế master rồi mới bám 1:1.
- **J5 đổi sang MG90S 180° (servo thường, biết góc)** thay cho MG90S 360°. Lý do: mức khó cần góc ±3,9° (tam giác), ±4,8° (vuông); servo 360° không biết góc. 180° đủ cho mọi vật.
- **Một người làm cả firmware lẫn app: Vinh.** Chỉ có **một** tay máy, dùng chung với Tuấn.
- **`settings.json`** (hiệu chỉnh của tay máy thật) giữ trong repo; **chỉ Vinh commit file này**.
- **Tốc độ đế:** giữ như hiện tại. Đang hút thì ×0,5. Chế độ chậm của tay cầm (giữ LT) vẫn giữ nguyên.
- **Cổ tay:** theo thông số mới nhất của Tuấn (90 °/s, 150 °/s²); app đã khớp theo.
- **Đế:** không encoder, không công tắc mốc. Đặt 0 bằng cách xoay đế thẳng vạch kẻ rồi `Z` (hoặc nút "Đặt 0 tại đây"). Cần xoay **đúng 1/5 vòng (72°)**: 72° = 1600 bước, số nguyên, không sai số làm tròn (khi `BSCALE` = 1).
- **Xoay đế 72°:** Vinh **chưa quyết** có cần hay bấm bằng gì. Chưa làm gì cho tới khi Vinh chốt.
- **Bản điều khiển trình duyệt** (`arm_control.html`, `arm_bridge.py`) đã xóa; chỉ dùng app Python.
- **Không cần giả lập/test** trong repo lúc này.
- **Bỏ phần chỉnh servo bằng camera (Vinh chốt 27/12):** không dùng dither, không tăng `DB`. Ưu tiên điều khiển tay cầm trên nền hiệu chỉnh góc thật chắc. Đừng thêm lại khi Vinh chưa đồng ý.
- **Sửa app xong thì mở luôn bản mới cho Vinh** (chốt 27/12), không hỏi lại: đóng app cũ, mở `tools/arm_app.py --port COM4 --open <phần mới>`, và trên app phải có nút dẫn tới phần vừa thêm. Không tự bật TAY MASTER hay tự cho tay chạy.
- **Context toàn dự án** (cơ khí, mạch, đề bài, brief báo cáo, ảnh) nằm ở `docs/context/`. Mục lục + bảng mâu thuẫn + lỗi code đã review: `docs/context/CONTEXT_INDEX.md`. Nguồn chuẩn theo chủ đề: nối chân → `MACH_DIEN_NOI_CHAN.md`; cơ khí/kế hoạch → `PROJECT_CONTEXT_ROBOT_ARM.md`; vật/khay → `DE_BAI_GAP_VAT.md`; báo cáo → `BRIEF_BAO_CAO_TINH_TOAN.md`. Chỗ context khác code: **code + mục 0 này đúng hơn**, trừ các mục ghi "CHƯA CHỐT" trong CONTEXT_INDEX mục 3 (hỏi Vinh).
- **Cập nhật 19/12 — tay master ĐÃ IN, LẮP VÀ NỐI XONG** (Vinh): 5 chiết áp WH148 B10K trục 15 mm, công tắc gạt 3 chân trên hộp ở đế, header 1×8 ở vách bên hộp, cáp 8 sợi về mạch 2 (2 × ADS1115) trong hộp, 4 dây I2C sang ESP32. **Chưa cấp điện thử lần nào.** Trình tự bắt buộc: thử I2C chỉ với USB (việc 6, mục 7) → đạt rồi mới cắm 12 V. STL và script Fusion: `D:\Robot arm\in master\`, `docs/context/hinh/src/fusion_mimic_v4.py`.
- **Gripper mềm (Vinh chốt 24/12, sau khi test):** (1) **gripper thổi v4** — màng bóng dạng ống lót trong vành Ø56, **thổi** khí vào để kẹp; (2) **gripper bã cà phê v5** — lõi + vỏ ngoài Ø68, **hút** để kẹp, bã phải **sấy khô** (bã ẩm vón cục, khó gắp lần sau). (3) **Gripper cánh hoa v4** thay origami magic ball: đang in, **chưa chốt**. Bỏ origami. Hình: `docs/context/hinh/07_…`, `08_…`; script Fusion: `docs/context/hinh/src/fusion_blow_gripper_v4.py`, `fusion_jamming_v5.py`. **Chưa có việc cho coder:** gripper thổi cần khí dương, mạch hiện chỉ hút; chờ Vinh quyết cách cấp khí.
- **Phần cứng tay master đã chốt trong `MACH_DIEN_NOI_CHAN.md` mục 6:** 2 × ADS1115 (0x48, 0x49) trên I2C GPIO6 (SDA) / GPIO7 (SCL) của chính ESP32 này. **Cập nhật 14/12: 2 ADS nằm trên MẠCH 2 trong hộp** (cạnh mạch 1, nối 4 dây ngắn); tay master nối về hộp bằng **cáp 8 sợi** (3V3, GND, J1–J5, SW). Sơ đồ mới: `docs/context/hinh/03_mach_tay_master_v2.png`. Không dùng ESP32 thứ hai, không ESP-NOW. Câu 2 ở mục 7 vì vậy đã có lời đáp về phần cứng; còn lại là đọc trong firmware hay app tính (chưa chốt).

## 1. Repo và GitHub

- **Repo:** https://github.com/justmangoou/robot-arm (public; SSH remote `git@github.com:justmangoou/robot-arm.git`, nhánh `main`).
- **Chủ repo:** Tuan Nguyen (`justmangoou`). Người thứ hai commit: Vinh.
- **Lịch sử `origin/main`** (cũ → mới):

| Commit | Tác giả | Nội dung |
|---|---|---|
| `2ae4b51` | Tuan Nguyen | initial commit |
| `c3d2a3f` | Tuan Nguyen | update |
| `c248e2f` | Vinh | Thêm app PC, J5 servo 360°, đế open-loop, chạy chậm khi đang hút (toàn bộ việc làm cùng Claude) |
| `7bc6917` | Vinh | Đưa `settings.json` vào repo |
| `ec83e8d` | Tuan Nguyen | "udpate": settings đọc từ `settings.json` ở gốc repo; nút J5 trong app; cổ tay chậm hơn trong firmware; platform pioarduino |

| (tiếp) | Vinh | Thêm `HANDOFF.md`, `CLAUDE.md`; cổ tay app khớp firmware; xóa bản trình duyệt |

- Luôn `git pull` trước khi sửa.

## 2. Phần cứng

| Phần | Linh kiện | GPIO |
|---|---|---|
| J1 đế | NEMA17 + TMC2208 (1/8 step, puly 20T→100T), **open loop, không còn encoder** | STEP 20, DIR 21 |
| J2 vai (S0) | servo 20 kg | 0 |
| J3 khuỷu (S1) | MG996R | 1 |
| J4 cổ tay (S2) | MG90S (đã thay con mới vì con cũ cháy) | 3 |
| J5 xoay đầu hút (S3) | **MG90S 180°** (đã thay 16/12, servo thường) | 10 |
| Bơm + van 3/2 | một module HW-517 | 5 |
| Tay master (19/12: đã nối) | 2 × ADS1115 (0x48, 0x49) trên mạch 2 | SDA 6, SCL 7 |

- Board: ESP32-C3 SuperMini, serial qua USB CDC 115200.
- Nguồn: 12 V cho TMC2208; buck XL4016 5,5 V cho servo; từ 27/12 thêm buck LM2596 riêng cho bơm + van (từ cùng nguồn 12 V, chung GND).
- GPIO6/7: I2C của tay master (2 × ADS1115, 0x48 và 0x49).
- Hình học (mm): H 103, L1 115, L2 120, **L4 114,5** (từ trục cổ tay đến mặt núm hút; đầu hút được làm dài thêm 11 mm). `TOOL_OFFSET` 90°.

## 3. Cấu trúc code

### Firmware (PlatformIO, Arduino) — `include/`, `src/`, `lib/arm-math/`

| File | Việc |
|---|---|
| `include/config.h` | **Mọi thông số cần chỉnh**, chia 6 mục: chân, bảng servo, J5, motor đế, chậm khi đang hút, tay master. Đầu file có bảng những gì đổi được bằng lệnh console mà không cần nạp lại. |
| `servo_joints.*` | Ramp hình thang, stream `JS` có feed-forward và bù vùng chết (DB), wake từng servo cách nhau 700 ms, lưu flash khi đứng yên 1 s, limits `LIM`, pose `SETHOME`/`SETREACH`, `OFF [n]`, `setCarry()` |
| `base_axis.*` | AccelStepper open loop; lưu góc đế vào flash sau khi đứng yên 1 s (khởi động lại vẫn nhớ); `Z`, `BSPEED`, `BSCALE`, `BFIX`; `setCarry()` |
| `console.*` | Lệnh serial |
| `suction.*` | Bơm/van |
| `master_pots.*` | Tay master: đọc 2 × ADS1115 không chặn (mỗi vòng `loop()` tối đa 1 giao dịch I2C), `MIMIC 1` → dòng `A ...` mỗi 20 ms |

**Lệnh serial chính:**
- Chuyển động: `B <deg>` · `S0..S3 <deg>` · `J a b c` (đồng bộ) · `JS a:v b:v c:v` (stream từ tay cầm, `v` = tốc độ deg/s)
- J5: `S3 <deg>` như các servo khác (cũng có trong `J`, `JS`, `H`, `REACH`)
- Tay master: `MIMIC 1` / `MIMIC 0` → `A j1 j2 j3 j4 j5 sw vref` (số ADC thô, -1 = kênh lỗi), `A ERR 0x48`/`0x49` tối đa 1 lần/giây
- Bơm: `U1` / `U0`
- Pose: `H` · `REACH`
- Dừng: `X` · `OFF [n]`
- Đọc: `P` · `?`
- Đế: `Z` · `BSPEED` · `BSCALE` · `BFIX c r`
- Servo: `LIM n a b` · `SETHOME [n d]` · `SETREACH [n d]` · `DB [n] d`

**Nguyên tắc an toàn (giữ nguyên):**
- Servo không nhận xung cho tới lệnh đầu tiên.
- Xung đầu tiên là góc đã lưu.
- Các servo được đánh thức lần lượt, mỗi lần một con.

### App PC (Python 3.12 + PySide6) — `tools/`

| File | Việc |
|---|---|
| `tools/arm_app.py` | Chạy app (`python tools/arm_app.py`). Đóng app trước khi nạp firmware (cổng serial). |
| `armapp/main_window.py` (~2400 dòng) | Toàn bộ UI, xử lý tay cầm (`_pad_tick` 50 Hz), đường đi thẳng đứng, preset độ cao, RT hạ nhanh, đọc phản hồi board (`RE`) |
| `armapp/kinematics.py` | Hình học, `chain`, `tool_dir` (= a1+a2+a3+90; 180 = chúi thẳng xuống), `ik_exact`, `solve_ik`, `workspace`, `default_pose`. `L4` đọc lúc chạy (là setting). |
| `armapp/autopick.py` | Dạy và chạy lại gắp-đặt 5 vật (`tru`, `vuong`, `luc`, `tam`, `trung`) |
| `armapp/gamepad.py`, `link.py`, `views.py`, `theme.py`, `settings.py` | Tay cầm Xbox, serial, hình mô phỏng, giao diện, cài đặt |
| `tools/shake_cam.py` | Đo độ rung tay máy bằng RealSense D435i, lớp phủ trực tiếp |
| `settings.json` (gốc repo) | **Cài đặt + hiệu chỉnh của tay máy thật** (từ `ec83e8d`; trước đó ở `%APPDATA%\robot-arm\settings.json`) |

**Hiệu chỉnh trong app:**
- `upright` là góc servo khi tay dựng đứng (từ SETHOME).
- `trim` + `wrist_cal` là bù cổ tay theo tư thế (chỉnh bằng ô "Hiệu chỉnh góc wrist" trong app).
- `flip` đảo chiều.
- `scale` = số độ servo cho 1° thật của khớp (thiếu = 1), do thẻ **"Hiệu chỉnh góc đầy đủ"** tính. Servo không báo góc: mọi góc trong app, kể cả J4, là góc **ra lệnh**.
- Thẻ **"Hiệu chỉnh góc đầy đủ"** (`calib_meas.py`, phép tính ở `calib_fit.py`): 9 tư thế tay + 6 dòng riêng J4 + tự thêm; đo ① tay trên ② cẳng tay ③ đầu hút (điện thoại) ④ độ cao (thước, chỉ để kiểm tra). Sửa cả vai, khuỷu, J4; đổi theo cả `heights`, `z_min/z_max`, điểm gắp đã dạy, `SETHOME`; có Hoàn tác (`calib_prev`). Số đo ở `calib_rows`, **bỏ hết khi tháo/lắp lại servo**.
- `safe_pose`.

**Tay cầm Xbox:**

| Nút | Việc |
|---|---|
| Cần trái | Ra/vào, lên/xuống; đầu hút luôn song song mặt đất |
| Cần phải ↔ | Xoay đế |
| RT | Hạ 18 mm thật nhanh, vẫn song song |
| LB / RB | Giữ để xoay J5 (60 °/s, `pad.j5_speed`; giữ LT: 10 °/s), thả là dừng |
| LT (giữ) | Chế độ chậm; ra/vào sẽ tự nhấc `hop_mm` |
| A / B | Hút / nhả |
| Y / X (giữ) | Đi thẳng lên / xuống, mượt |
| D-pad ↑ / ↓ (giữ) | Xoay **riêng J4** ra xa / thụt vào (30 °/s, LT: 10 °/s); sau đó tay giữ nguyên góc nghiêng đó |
| Bấm **cả hai cần** | Về chế độ **song song** (đầu hút tự xoay về 180°, mũi hút đứng yên) |
| D-pad ← / → (giữ) | Xoay J5 |
| LB + RB + D-pad ← | Home; sau đó vẩy cần trái xuống là về vị trí an toàn |
| LB + RB + D-pad → | Về vị trí an toàn |
| Menu | Tư thế Mặc định |
| View | DỪNG tất cả |
| Bấm một cần trái / phải | Độ cao preset 1 / 2 (chạy khi **thả** cần) |

## 4. Những gì đã làm (theo thứ tự)

1. **Thay servo cổ tay (con cũ cháy):**
   - Ô "đổi servo cổ tay" trong app: dời `upright`, `safe_pose`, `SETHOME 2`, `LIM 2` theo độ lệch, có nút đặt giới hạn an toàn.
   - Firmware có thêm `OFF [n]`, `SETHOME n d`, `SETREACH n d`.
2. **Tay cầm:**
   - LT + ra/vào tự nhấc nhẹ (`hop_mm`).
   - Preset độ cao trên nút bấm cần.
   - Y/X lên xuống mượt (S-curve 2 tầng).
   - RT hạ 18 mm nhanh, giữ song song. Đã thử "gập cổ tay trước rồi mới hạ" nhưng bị bỏ vì làm đầu hút nghiêng.
   - Sau Home, vẩy cần xuống là về vị trí an toàn.
3. **Gắp-đặt dạy-và-chạy-lại** (`autopick.py`). Giả lập: hạ trong ±0,15 mm, đầu hút 180 ±0,1°.
4. **Lỗi "đầu hút không còn song song":**
   - Nguyên nhân: ô "Hướng đầu hút" bị lăn chuột đổi sang "Tự do".
   - Sửa: tay cầm luôn dùng 180° khi ô đó là Tự do.
   - Thêm bộ lọc `NoWheel`: lăn chuột không đổi giá trị ô chọn hay ô số nếu chưa bấm vào ô.
5. **J5 đổi sang MG90S 360°:**
   - Firmware có lệnh `R`, timeout 0,4 s, dừng bằng cách cắt xung.
   - App: LB/RB 15 %, giữ LT thì 7 %.
   - Gắp-đặt bỏ bước xoay J5.
6. **Đầu hút dài thêm 11 mm:**
   - `L4` 103,5 → 114,5, thành ô "Chiều dài đầu hút (L4)" trong app.
   - `config.h` được sắp xếp lại cho dễ dùng.
7. **Bỏ AS5600 và các file `_test`:**
   - Đế chạy open loop và tự nhớ góc.
   - Bỏ `CAL`/`E`/`CLEAR`/`FORGET`, thư viện AS5600, thư mục `examples/`, card Encoder trong app.
   - README viết lại; bảng chân cũ trong README trước đó bị sai.
8. **Chậm khi đang hút** (`U1`):
   - Từ 27/12 (Vinh): **chỉ J5** ×0,5 tốc độ (`kCarryJ5Speed` trong `config.h`, `CARRY_J5` trong `main_window.py`); đế và tay chạy đủ tốc độ.
9. **Tuan (`ec83e8d`):**
   - Settings chuyển vào repo.
   - Hàng nút J5 trong app; J5 bị ẩn khỏi slider và limits.
   - Firmware cổ tay: speed 120 → 90, accel 300 → 150.
   - Platform đổi sang pioarduino.
10. **Sau khi chốt quyết định (mục 0, 14/12):**
   - App `SERVO_LIMITS["wrist"]` 120/300 → 90/150, khớp `config.h`.
   - Xóa `tools/arm_control.html`, `tools/arm_bridge.py`, task VS Code "Arm control", các comment nhắc tới chúng.
   - Thêm `HANDOFF.md` và `CLAUDE.md` (quy trình head ↔ coder).
11. **16/12, coder: việc 3, 2, 4** (một commit):
   - B1: dừng từ stream `JS` giờ lưu góc (`arrived()` ở nhánh kẹp về đích).
   - B2: hàm `takeJoint()` chỉ nhận số khớp nguyên; dùng cho `DB`, `OFF`, `SETHOME`, `SETREACH`, `LIM`.
   - Firmware tay master `master_pots.*` + lệnh `MIMIC` (tự ghi thanh ghi ADS1115, không thêm thư viện; Wire timeout 3 ms).
   - J5 → MG90S 180°: bỏ `R`/`spin`/`kSpin*`; hàng `gripper` 0–180°, 500/2400 µs, home 90, 90 °/s, 150 °/s². Lần khởi động đầu firmware xóa 1 lần góc/giới hạn/pose S3 cũ trong flash (cờ `j5_180`).
   - App: J5 có lại thanh trượt + ô giới hạn; LB/RB stream `JS * * * góc:tốc độ`; `autopick` gửi `S3 <góc đã dạy>` lúc đi và chờ J5 xong trước khi hạ; `SERVO_LIMITS["gripper"]`; `demo()` có S3.
   - Môi trường build: platform pioarduino cần `git` trong PATH (PowerShell: thêm `C:\Program Files\Git\cmd`). **Không build trong Git Bash** (bộ cài pioarduino báo MSys không hỗ trợ và làm hỏng penv; đã sửa bằng `pip install` lại các gói).

## 5. Việc còn mở và rủi ro

- **Hệ số "J5 chậm khi hút" bị lặp** ở 2 nơi (`config.h` và `main_window.py`). Đổi một bên phải đổi bên kia.
- **`settings.json`:** Tuấn chạy app cũng ghi vào file này. Nếu máy Tuấn sửa nó thì Tuấn đừng commit; `git checkout settings.json` trước khi pull.
- **72° chính xác** chỉ đúng khi `BSCALE` = 1. Nếu ai đó đã chạy `BFIX`/`BSCALE`, kiểm tra bằng lệnh `BSCALE` (phải in 22.22 steps/deg).
- **Đế open loop:** mất bước (kẹt, sụt 12 V) thì board không biết. Sửa bằng cách xoay về vạch 0 rồi `Z`.
- **Phần cứng chưa xong từ trước:**
  - Dây van và diode bảo vệ.
  - Vai/khuỷu có rơ khoảng 5°. `DB` về lại 0,40 / 0,65 / 0,30 (27/12); còn lại là siết cơ khí.
- **Tài liệu cũ:** `schematics/` vẫn vẽ AS5600.
- **Test:** `python -m unittest discover -s tools/tests` (51 test, board giả lập).

## 6. Cách làm việc

```sh
pio run -t upload                 # nạp firmware (đóng app trước)
pio device monitor                # console 115200
python tools/arm_app.py           # app
```

- **Kiểm tra không cần tay máy:**
  - Chạy app với `QT_QPA_PLATFORM=offscreen`, `MainWindow(use_link=False)`, `demo(win)`.
  - Thay `win.send` bằng hàm ghi lại lệnh, `win.pad_source` bằng hàm trả `gamepad.PadState`.
  - Đưa phản hồi board vào bằng `win.on_line("...")`.
- **Trên Windows với Git Bash:**
  - Heredoc hay làm hỏng `\r\n` trong chuỗi C. Sửa file C++ bằng công cụ Edit hoặc script Python để trong file riêng.
  - Phải dùng **Windows PowerShell 5.1** (không có `&&`).
- **Phong cách code:**
  - Comment tiếng Anh, ngắn, giải thích "vì sao".
  - Mọi thông số tinh chỉnh nằm ở `config.h` hoặc ở đầu `main_window.py`.
  - Thông báo trong app bằng tiếng Việt.

## 7. Việc cần làm (head ghi, coder cập nhật trạng thái)

| # | Việc | Trạng thái | Ghi chú |
|---|---|---|---|
| 1 | Xoay đế đúng 1/5 vòng (72°) | **tạm hoãn**, Vinh chưa quyết | Toán đã đúng: 1600 bước; `B 72` dùng được ngay |
| 2 | Firmware đọc tay master (ADS1115 → dòng `A`) | **xong**, chạy trên phần cứng thật | Chi tiết bên dưới. Làm TRƯỚC: thử được với ADS1115 + 1 chiết áp trên breadboard, chưa cần tay master |
| 3 | Sửa 2 lỗi review 14/12 (B1, B2) | **code xong 16/12, chưa thử trên tay thật** | Chi tiết bên dưới. Nhỏ, làm đầu tiên hoặc gộp với việc 2 (commit riêng) |
| 4 | J5 đổi sang servo 180° (firmware + app) | **xong**, chạy trên tay thật | Chi tiết bên dưới |
| 5 | Chế độ master trong app (hiệu chỉnh, lọc, bắt đầu an toàn, bám 1:1, công tắc hút) | **xong**, đã chạy với tay thật (Vinh báo ổn 27/12) | Theo yêu cầu Vinh 23/12: nút **Chuyển sang TAY MASTER** trên đầu app. **Khác spec:** không có hiệu chỉnh 2 điểm; dùng home của `master_sim.py` (`home_counts`/`home_deg`/`sign`, hàm chung `master_filter.master_deg`) để sim và app tính góc như nhau. Chưa chia cho `vref` (chưa nối). Chưa dùng được trên tay thật tới khi J3 (GND) + J4/J5 (chạm) sửa xong và ghi lại home |
| 6 | **Thử I2C tay master chỉ với USB, trước khi cắm 12 V** | **đang làm** (19/12): I2C đạt; còn xoay từng khớp + 12 V | Gộp với việc 2: lệnh `I2C` + `MIMIC`. Chi tiết bên dưới |
| 7 | **Vinh: nhận lại chân + giảm nhiễu tay master** (chỉ USB) | **chờ Vinh làm trên tay thật** (21/12): Vinh đang hàn lại / thay **tất cả** chiết áp, test từng cái J1→J5→công tắc bằng `tools/master_pottest.py` | Danh sách bên dưới. Chưa cắm 12 V |

Thứ tự (cập nhật 19/12, tay master đã nối xong): **6 + 2 → 3 → 4 → 5**. Việc 3 nhỏ, chen vào lúc nào cũng được. Hạn: đã trễ mốc 18/12; master phải bám được trên tay thật **sớm nhất có thể** để Vinh tập trên khay tới 23/12. Mỗi việc một commit (code + HANDOFF). Ghi rõ cái gì đã thử trên tay thật, cái gì chưa.

### Việc 7: Vinh làm trước, theo thứ tự (21/12, chỉ USB, 12 V vẫn rút)

Số đo 21/12 (sau khi Vinh cắm lại dây và biết đã cắm nhầm chân): I2C tốt (`0x48 0x49`, SDA/SCL ok), nhưng kênh J1 đứng ở 26 339 (≈ 3,3 V): một chân đầu (3V3) của chiết áp, hoặc dây 3V3, đang nằm ở đầu vào đó. Nhiễu (log 19/12, ~5 phút): khi đứng yên gần sạch (trừ J4: 25 gai/phút); khi xoay 40–150 gai/phút, dồn vào vài chỗ cố định của hành trình (J5 ở ~90 %, J4 ở ~40 %, J3 ở ~10 %, J1 ở ~60 %) → con chạy WH148 mất tiếp xúc, không phải nhiễu điện từ.

0. **Xoay đế làm mất kết nối (21/12): SCL bị kéo về 0 V.** Rút USB, đồng hồ thang Ω: que ở chân SCL của ADS (hoặc GPIO7) và GND, xoay đế từ từ hết tầm. Số **thay đổi theo góc đế** → SCL đang nối vào mạch chiết áp đế (dây J1/GND/3V3 cắm nhầm vào chân SCL): sửa dây. Số không đổi → thang thông mạch: SCL ↔ từng dây trong cáp 8 sợi: không được kêu. Không dây nào → dây bị kẹp/trầy cách điện ở chỗ cáp đi qua đế (hoặc mối hàn chạm): xoay đế, nhìn chỗ dây bị kéo.
1. **Đóng mọi app**, chạy `python tools/master_pins.py`: xoay lần lượt J1…J5, gạt công tắc. Tool tự tìm đầu vào ADS của từng khớp, cảnh báo dây sai (không cột nào chạy = chân giữa chiết áp không tới ADS; cột luôn 3,3 V = chân đầu cắm vào đó; chạm đầu hành trình). Bấm **Lưu** → `settings.json` `master.channel_map` (sim + monitor dùng luôn, không cần nạp firmware). Đổi bảng thì home cũ bị xóa.
2. Khớp nào **không cột nào chạy**: rút USB, đo thông mạch chân GIỮA chiết áp ↔ chân A0–A3 tương ứng; chân hai đầu ↔ 3V3 và GND. Sửa dây rồi làm lại bước 1.
3. **Hàn tụ 100 nF** (gốm, mã 104) từ mỗi chân A0…A3 của cả hai ADS xuống GND, đặt sát ADS (8 tụ).
4. **J4**: hàn lại 3 chân chiết áp và dây của nó (nhiễu cả khi đứng yên). Dupont mạch 1 ↔ mạch 2: cố định bằng keo nóng hoặc thay bằng dây hàn.
5. Xoay từng chiết áp hết tầm 20–30 lần (hoặc xịt contact cleaner). J3: lắp lại trục cho home nằm giữa hành trình (đang sát 0 V).
6. Nếu J4/J5 vẫn nhiều gai: thay chiết áp (loại tốt hơn WH148).
7. Mở `python tools/master_sim.py`, đặt tay master về tư thế home, bấm **Ghi chiết áp**. Kiểm tra từng khớp quay đúng chiều (sai thì tích **Đảo**).
8. Đo lại nhiễu: `python tools/master_monitor.py --log sau.csv` 2–3 phút (vừa xoay vừa để yên), gửi file để so với số 19/12.
9. Xong cả 8 bước mới cắm 12 V (việc 5).

### Việc 6: thử I2C tay master (chỉ USB, CHƯA cắm 12 V)

**Vì sao:** mạch 2 và tay master mới nối, chưa cấp điện lần nào. Thử bus I2C khi chỉ có USB thì nếu nối sai cũng không có 6 V/12 V nào chạm vào GPIO, và servo không có nguồn nên không giật.

**Phần Vinh làm trước (đồng hồ vạn năng, RÚT HẾT USB và 12 V):**
1. Thang đo thông mạch (kêu bíp):
   - GPIO6 của ESP32 ↔ chân **SDA** của cả hai ADS: kêu. GPIO7 ↔ **SCL** cả hai: kêu.
   - SDA ↔ SCL: **không** kêu. 3V3 ↔ GND: **không** kêu.
   - ADS #1 chân **ADDR ↔ GND**: kêu. ADS #2 chân **ADDR ↔ 3V3**: kêu.
   - Chân **VDD** của cả hai ADS ↔ **3V3** của ESP32: kêu. VDD ↔ đường 5 V / 6 V / 12 V: **không** kêu. (Quan trọng: module ADS có điện trở kéo SDA/SCL lên VDD; VDD mà nhầm sang 5–6 V là đưa 5–6 V vào GPIO6/7.)
2. Thang đo điện trở, ở đầu header 1×8 phía hộp: giữa 3V3 và từng dây J1…J5, xoay chiết áp tương ứng hết tầm thì số đi từ ~0 tới ~10 kΩ (không xoay được đủ tầm thì ít nhất phải đổi liên tục).
3. Cắm **chỉ USB** (12 V vẫn rút). Thang V DC, que đen ở GND: VDD của mỗi ADS ≈ 3,3 V; SDA và SCL lúc nghỉ ≈ 3,3 V (**không** được 5 V); dây công tắc ≈ 3,3 V khi gạt phía HÚT, ≈ 0 V khi gạt phía NHẢ.

**Phần coder (firmware, cùng commit với việc 2):**
- Thêm lệnh console **`I2C`**: quét địa chỉ 0x08–0x77 trên `Wire` (GPIO6/7), in `I2C 0x48 0x49` (hoặc `I2C NONE`). Chỉ chạy khi gõ lệnh, không tự chạy lúc khởi động. Thêm vào `?` và README.
- Nạp firmware **chỉ với USB**. Thử theo thứ tự:
  1. `I2C` → phải thấy đúng **0x48 và 0x49**. Thiếu một con thì dừng, ghi vào mục 7 cột Ghi chú (nghi: ADDR nối sai, lỏng dây, thiếu VDD).
  2. `MIMIC 1` → 50 dòng `A …`/giây. Xoay **lần lượt từng khớp master** hết tầm: ghi lại khớp nào làm đổi cột nào và số nhỏ nhất / lớn nhất (thang ±4,096 V: 3,3 V ≈ 26 400 đếm). Nếu khớp nào nhảy cột khác bảng kênh ở việc 2 → **sửa bảng kênh trong `config.h`** theo thực tế, không bắt Vinh hàn lại.
  3. Gạt công tắc: cột `sw` phải đổi ~0 ↔ ~26 400.
  4. Để master đứng yên 10 s: ghi độ nhiễu mỗi cột (số lớn nhất − nhỏ nhất). Dùng để chọn tham số lọc ở việc 5.
- Ghi kết quả (địa chỉ tìm thấy, bảng khớp → cột, tầm số, độ nhiễu) vào mục 8 nhật ký.

**Sau khi I2C đạt mới cắm 12 V:**
1. Vinh cắm 12 V; đo đầu ra XL4016 ≈ 6,0 V như cũ.
2. Chạy lại `MIMIC 1`: số vẫn đều, không có `A ERR` khi servo và bơm chạy (`U1`, rồi `U0`; gõ `S0 <góc hiện tại>` cho vai chạy nhẹ).
3. Thử mục "Xong khi" số 4 của việc 2 (đế `B 90` / `B -90` khi đang `MIMIC 1`: motor êm, về `B 0` vẫn trùng vạch).

**Xong khi:** tìm thấy 0x48 + 0x49; cả 5 chiết áp và công tắc đổi đúng cột, đủ tầm; có 12 V vẫn không `A ERR`; kết quả đã ghi vào HANDOFF.

### Việc 3: sửa 2 lỗi firmware (review 14/12)

**B1 — servo không lưu góc sau khi dừng từ stream `JS`** (`src/servo_joints.cpp:338-341`, cùng `:315`).
- Hiện tại: khi đang chạy ≥ ~45 °/s mà stream dừng, nhánh "stopping: never pass the last target" đặt `joint.angle = target`, `vel = 0` nhưng **không gọi `arrived(n)`**. Lần `ramp()` sau thoát sớm ở dòng 315 (angle == target, vel == 0) nên nhánh dòng 329-333 (có `arrived`) không bao giờ chạy → góc không ghi flash → tắt/bật lại, servo nhảy về góc cũ ở tốc độ tối đa.
- Sửa: khi kẹp về đích ở nhánh dòng 338-341 thì cũng gọi `arrived(n)` (giống nhánh 329-333). Kiểm tra nhánh không-stream (dòng 349 trở đi) không có trường hợp tương tự.
- Không đổi gì khác của profile chuyển động.

**B2 — lệnh gõ tay đọc số thập phân thành số khớp** (`src/console.cpp:132` `DB`, `:172` `SETHOME`/`SETREACH`).
- Hiện tại: `"%d %f"` đọc `DB 1.5` thành n = 1, d = 0,5 (lẽ ra là "mọi servo = 1,5"); `SETHOME 1.5` đặt home khớp 1 = 0,5°. App không bị vì luôn gửi `DB n v`.
- Sửa: số khớp chỉ được nhận khi token đầu là số nguyên thật (sau nó là khoảng trắng, không có `.`), ví dụ dùng `%d%n` rồi kiểm tra ký tự tiếp theo là `' '`. Dùng chung một hàm trợ giúp cho `DB`, `SETHOME`, `SETREACH` (và `OFF`, `LIM` cho thống nhất).

**Xong khi:**
1. `pio run` biên dịch không lỗi.
2. Console: `DB 1.5` → mọi servo deadband 1,5; `DB 1 0.5` → chỉ S1 = 0,5; `SETHOME 1.5` → báo lệnh sai, không đổi gì; `SETHOME 1 80` vẫn chạy như cũ. In `DB` để xem lại.
3. Trên tay thật: lái vai bằng tay cầm nhanh rồi thả cần, chờ 2 s, rút USB cắm lại, gõ `S0 <góc vừa dừng>` (xem bằng `P` trước khi rút) → vai không giật.

### Việc 2: firmware đọc tay master

**Mục tiêu:** ESP32 đọc 5 chiết áp + nút qua 2 × ADS1115 và gửi số đo thô lên app, **không làm khựng xung bước của đế**.

**Phần cứng** (chuẩn: `docs/context/MACH_DIEN_NOI_CHAN.md` mục 6): `Wire.begin(6, 7)` (SDA = GPIO6, SCL = GPIO7), 400 kHz. ADS #1 = 0x48 (ADDR → GND), ADS #2 = 0x49 (ADDR → 3V3). Kênh:

| Kênh | Nội dung |
|---|---|
| 0x48 A3 / A2 / A1 / A0 | chiết áp J1 / J2 / J3 / J4 |
| 0x49 A3 | chiết áp J5 |
| 0x49 A2 | công tắc hút 3 chân: ≈ 3,3 V = hút, ≈ 0 V = nhả |
| 0x49 A1 | 3V3 (tùy chọn, nếu Vinh hàn: dùng để bù trôi nguồn) |
| 0x49 A0 | trống |

**Yêu cầu:**
- Module mới `include/master_pots.h`, `src/master_pots.cpp`; gọi `update()` trong `loop()`. Số chân, địa chỉ, gain, tốc độ mẫu để ở `config.h` (mục mới "6. MASTER ARM").
- Đọc **không chặn**: máy trạng thái "bắt đầu chuyển đổi single-shot → lần `update()` sau kiểm tra xong chưa → đọc kết quả → kênh tiếp". **Tối đa 1 giao dịch I2C mỗi vòng `loop()`.** Cấm hàm đọc chặn kiểu `readADC_SingleEnded()` (chờ ~8 ms/kênh). Có thể dùng Adafruit ADS1X15 (`startADCReading` / `conversionComplete` / `getLastConversionResults`) hoặc tự ghi thanh ghi. Gain ±4,096 V, tốc độ mẫu đủ cho 6 kênh × 50 Hz (dùng 860 SPS).
- Lệnh serial mới: `MIMIC 1` bật, `MIMIC 0` tắt. Khi bật, mỗi 20 ms in một dòng `A j1 j2 j3 j4 j5 sw vref` (số đếm ADC thô, kiểu int; `sw` = kênh công tắc, `vref` = kênh 0x49 A1). Khi tắt: không in gì, không đọc I2C.
- Lỗi I2C (module không trả lời): in `A ERR 0x48` (hoặc 0x49) tối đa 1 lần/giây, thử lại tiếp. Không treo, không reset.
- Không đụng vào servo, đế, bơm trong module này. Thêm `MIMIC` vào trợ giúp `?` và bảng lệnh README.

**Xong khi:**
1. `pio run` biên dịch không lỗi.
2. Không cắm ADS: `MIMIC 1` → `A ERR …` mỗi giây, các lệnh khác vẫn chạy.
3. Cắm 1 ADS + 1 chiết áp (breadboard): xoay chiết áp thấy số chạy mượt, 50 dòng/giây (±5).
4. Đang `MIMIC 1`, cho đế chạy `B 90` / `B -90` ở 120 °/s: tiếng motor êm như khi `MIMIC 0` (không khựng, không mất bước: quay về `B 0` vẫn trùng vạch).

### Việc 4: J5 đổi sang MG90S 180°

**Mục tiêu:** J5 nhận lệnh góc như S0–S2. Tay cầm Xbox **giữ nguyên nút và cảm giác**: LB/RB vẫn là giữ để xoay, thả là dừng.

**Phần Vinh làm (phần cứng):** tháo MG90S 360°, lắp MG90S 180° vào GPIO10 (dây không đổi). Trước khi gắn horn: cho servo về 90° (`S3 90` sau khi có firmware mới), gắn horn sao cho đầu hút ở giữa hành trình.

**Firmware:**
- Bỏ xử lý riêng `kSpinServo` (`servo_joints.cpp:62, 77, 102, 136, 231, 389`, `config.h` mục 3): J5 dùng `S3`, `J`, `JS`, `H`, `REACH`, `LIM 3`, `SETHOME 3` như các khớp khác. Bỏ lệnh `R` và hằng số `kSpin*`.
- `kServoCfg[3]`: 0–180°, 500/2400 µs (MG90S), home 90°, tốc độ ~90 °/s, gia tốc ~150 °/s² (như cổ tay). Giới hạn thật đặt bằng `LIM 3` sau khi lắp.
- Sửa mục an toàn trong `CLAUDE.md` và README: bỏ câu "J5 là servo 360° chỉ nhận lệnh `R`".

**App:**
- LB/RB: giữ thì J5 đổi góc với tốc độ `pad.j5_speed` (°/s, đã có trong `settings.json` = 60), giữ LT thì chậm hơn (`PAD_SLOW["j5"]`, đổi sang °/s). Gửi qua `JS` như các khớp khác. Thay `PAD_SPIN` / lệnh `R` (`main_window.py:27, 970-992, 1937, 2010, 2386-2392`).
- Hiện lại J5 trong slider và ô giới hạn; dùng `upright.gripper`, `flip.gripper` như khớp khác.
- `autopick.py`: ghi và phát lại góc J5 (đọc góc thật, không dùng `upright`), xoay J5 trong lúc nhấc lên/di chuyển, xong trước khi hạ.
- Ngoài J5, không đổi gì khác của tay cầm.

**Xong khi:** biên dịch được; trên tay thật: `S3 0`, `S3 180` quay đúng; LB/RB xoay mượt, thả là đứng; tắt bật lại J5 không giật; `autopick` dạy 1 vật vuông với J5 xoay 45° và phát lại đúng góc.

### Việc 5: chế độ master trong app

**Mục tiêu:** tay lớn chép góc tay master 1:1 cả 5 khớp, không rung khi master đứng yên, an toàn khi bắt đầu và khi mất tín hiệu.

**Giao diện** (card mới "Tay master", chữ tiếng Việt):
- Nút **"Bắt đầu bắt chước"** / **"Dừng bắt chước"**; đèn trạng thái (xanh = đang bám, vàng = đang đi tới, đỏ = mất tín hiệu/lỗi).
- Bảng sống: 5 khớp × (số ADC thô, góc master đã đổi), trạng thái nút.
- Hiệu chỉnh: chọn khớp, **"Ghi điểm 1"**, **"Ghi điểm 2"** (cách dùng bên dưới); nút **"Lưu tư thế bắt đầu"**.

**Hiệu chỉnh 2 điểm mỗi khớp** (Vinh làm, mỗi khớp một lần): đưa khớp tay lớn tới góc A bằng slider, xoay khớp master trùng hướng, bấm Ghi điểm 1; làm lại với góc B cách A ≥ 60°, bấm Ghi điểm 2. App nội suy tuyến tính ADC → góc khớp (chiều ngược tự xử lý vì 2 điểm). Lưu vào `settings.json` khóa `"master"` (mỗi khớp: 2 cặp ADC↔góc; thêm `start_pose`, các tham số lọc). Góc lưu theo cùng hệ góc mà slider dùng, để `upright`/`flip`/`trim` hiện có vẫn áp dụng. **J1:** trước khi hiệu chỉnh và trước mỗi lần dùng, căn vạch dấu đế tay lớn + đế master rồi `Z`; góc J1 = 0 ↔ vạch dấu.

**Lọc** (hằng số ở đầu `main_window.py`): mỗi kênh trung vị 3 mẫu → làm mượt hàm mũ (mặc định 80 ms) → vùng chết có trễ (mặc định 0,5°: chỉ đổi đích khi master lệch > 0,5° so với đích đang giữ). Giới hạn tốc độ và gia tốc theo `SERVO_LIMITS` và tốc độ đế hiện có; đang hút thì nhân hệ số chậm khi hút như tay cầm. Kẹp theo `LIM`.

**Bắt đầu** ("Bắt đầu bắt chước"):
1. App gửi `MIMIC 1`, chờ dòng `A` hợp lệ (≤ 1 s, nếu không: báo lỗi, không làm gì).
2. Kiểm tra master đang ở **tư thế bắt đầu** đã lưu (mọi khớp lệch ≤ 10°). Nếu không: báo "Đưa tay master về tư thế bắt đầu", không di chuyển.
3. Tay lớn đi **chậm** (≤ 20 °/s, mọi khớp tới cùng lúc) tới đúng góc master hiện tại.
4. Sau đó bám 1:1 bằng `JS` (servo) và lệnh đế kiểu `_pad_base_step` (đích chỉ đi trước ≤ 0,15 s, không gửi đích xa).

**Công tắc hút:** mức > ~2,0 V = hút (U1), < ~1,0 V = nhả (U0), ở giữa thì giữ trạng thái cũ; chống dội 50 ms; chỉ gửi lệnh khi trạng thái đổi. **Lúc bấm "Bắt đầu" mà công tắc đang ở HÚT: không chạy, báo "Gạt công tắc về NHẢ trước".** Nếu `vref` có số hợp lý (> ~3,0 V) thì chia mọi kênh chiết áp cho `vref` trước khi đổi sang góc (bù trôi 3V3); không có thì bỏ qua.

**Mất tín hiệu / lỗi** (không có dòng `A` hợp lệ quá 300 ms, hoặc `A ERR`): ngừng gửi lệnh chuyển động (tay đứng yên tại chỗ), **tắt hút (`U0`)** (Vinh đổi 23/12; trước đây giữ hút), đèn đỏ. Muốn chạy lại phải bấm "Bắt đầu" (đi lại bước 1–4).

**Dừng:** "Dừng bắt chước", nút DỪNG trong app, hoặc nút View tay cầm đều tắt chế độ master (`MIMIC 0`), tay đứng yên, giữ hút. Khi chế độ master bật, các cần/nút di chuyển của tay cầm bị bỏ qua (chỉ View còn tác dụng); tắt master thì tay cầm hoạt động như cũ, không đổi gì.

**Xong khi:**
1. Không có tay máy: test bằng `win.on_line("A …")` giả (theo mục 6): hiệu chỉnh, bắt đầu, bám, mất tín hiệu, công tắc hút cho ra đúng lệnh.
2. Trên tay thật: master đứng yên 10 s → không servo nào nhích (nghe/nhìn); xoay từng khớp master → khớp tay lớn theo, đứng yên lệch ≤ 1° so với master (đo bằng thước đo góc hoặc vạch).
3. Rút cáp master khi đang hút vật → tay đứng yên, vật không rơi.
4. Không đổi gì của chế độ tay cầm (thử nhanh: Home, cần trái, A/B, LB/RB).

## 8. Nhật ký (mới nhất ở trên; mỗi dòng: ngày — ai — việc — commit)
- 2026-12-28 — coder — Vinh: bấm ↓ thì J5 xoay thay vì J4 thụt vào → do bấm D-pad hơi chéo (↓ + ←), code cũ ưu tiên J5. Giờ **↑ / ↓ được ưu tiên**; mỗi lần bấm chỉ chạy một khớp tới khi thả hết D-pad (`pad_axis`, `PAD_AXIS_S`). 56/56 test giả lập; chưa thử trên tay thật.
- 2026-12-28 — coder — Vinh: **D-pad ↑ / ↓ xoay riêng J4 ra xa / thụt vào**; bấm cả hai cần = về song song. Sau khi xoay J4, cần trái / X / Y / RT / độ cao giữ nguyên góc nghiêng (`pad_free`, `_hold_phi`) cho tới khi bấm cả hai cần (`_pad_parallel`), hoặc về Mặc định / An toàn / Home. J4 dừng nếu xoay tiếp làm mũi hút thấp hơn vùng làm việc. Nút độ cao giờ chạy khi thả cần. **Bỏ** chỉnh hiệu chuẩn bằng D-pad ↑/↓ (vẫn chỉnh được trong app). Nút đầu trang báo chế độ, bấm là về song song. 55/55 test giả lập; **chưa thử trên tay thật**.
- 2026-12-27 — coder — Vinh thử trên tay thật: **mọi thứ chạy mượt, tạm chốt**. Ghi trạng thái cuối ở đầu file; thêm mạch LM2596 cho bơm + van vào tài liệu nối chân và README. Không đổi code.
- 2026-12-27 — coder — Vinh: **bỏ hết phần chạy chậm khi bơm bật, chỉ J5 chậm hơn**; mọi phần khác chỉ chậm khi giữ LT. Firmware: bỏ `kCarryBaseSpeed`/`kCarryServoSpeed` và `BaseAxis::setCarry()`, thêm `kCarryJ5Speed = 0.5` (chỉ tốc độ, gia tốc giữ nguyên). App: `CARRY_J5 = 0.5` thay `CARRY_ARM`/`CARRY_BASE` (tay cầm, gắp-đặt, tay master); LT + J5 vẫn 10°/s. 51/51 test với board giả lập; **chưa thử trên tay thật**. Vinh đang tách nguồn bơm/van sang LM2596 riêng (con hiện có thiếu biến trở, phải đo OUT trước khi nối).
- 2026-12-27 — coder — Vinh: **bỏ J5 xoay từng nhịp khi hút** (thử trên tay thật: bấm gần như không xoay nữa) → app về đúng bản trước (4684bdc): J5 60°/s cả khi hút, chạy tự động dùng lại `S3`. Có thể nhịp 3° quá nhỏ để thắng ma sát / ống hơi (chưa chứng minh). J5 yếu khi bơm bật: vẫn nghi sụt áp hoặc ống hơi, **chưa đo**
- 2026-12-27 — coder — Vinh: bơm bật thì J5 đôi khi giật (Vinh nghi sụt áp nguồn chung 5,5 V, **chưa đo**) → **khi đang hút, J5 xoay từng nhịp 3° rồi nghỉ** (`J5_BEAT*`, `_pad_j5_step`), trung bình 12°/s; bấm 1 cái = đúng 3°, giữ LT = 1°. Ô "J5 khi đang hút" trong thẻ tay cầm chỉnh 3–14°/s (`pad.j5_carry_speed`). Chạy tự động lúc mang vật cũng xoay J5 theo nhịp và chờ xong mới hạ (`autopick.py`). Không hút: như cũ (60°/s). Chỉ đổi app, không cần nạp. Test giả lập đạt, chưa thử tay thật
- 2026-12-27 — coder — Vinh: **D-pad ← / → giờ xoay J5** (giữ = xoay, thả = dừng; LB/RB vẫn xoay J5 như cũ; dùng được cả khi bật tay master). Home và Vị trí an toàn trước ở D-pad ←/→ chuyển thành **giữ LB + RB rồi bấm D-pad ← / →**. Khi đang xoay J5, D-pad ↑/↓ bị khóa tới khi thả hết D-pad (tránh chỉnh nhầm góc cổ tay). Chỉ đổi app; test giả lập đạt, chưa thử tay cầm thật
- 2026-12-27 — coder — Vinh: **J5 (LB/RB) quay xong rụt về một đoạn, quay yếu** → nguyên nhân rụt (mô phỏng ramp firmware): thả nút thì app dừng góc ngay, board hãm 150°/s² nên chạy lố 5–14° rồi quay ngược về. Sửa: app tăng/giảm tốc J5 theo đường thẳng 320°/s² và gửi góc đầu bước kèm tốc độ của bước (`_pad_j5_step`); gia tốc J5 150 → **400**°/s² (`config.h` + `SERVO_LIMITS`); firmware giữ phần bù vùng chết của J5 khi dừng (`holdLead`), không trả lại nữa. Mô phỏng: rụt ≤ 0,2°, thả nút trôi thêm ~6° rồi đứng. App mới **phải đi cùng firmware mới**. Yếu cơ khí / nguồn thì phần mềm không sửa được. Chưa thử trên tay thật; test mới trong `test_pad_limits.py`
- 2026-12-27 — coder — Tay cầm: sửa 2 lỗi gây giật (`main_window.py`). (1) **Chạm giới hạn tầm với mà không phanh:** `_pad_soft_limit` tính phanh theo mm, `_pad_sync` so gia tốc theo mm/s cũ × độ/mm mới; gần thế duỗi tay độ/mm tăng nhanh nên khuỷu còn tăng tốc tới lúc đụng giới hạn, board vọt qua rồi kéo tay về phía đế, nặng nhất khi đang hút. Giờ phanh theo số độ còn lại của từng khớp, tính cả mức chậm 10 % khi hút, và so với tốc độ khớp đã gửi thật (`qd`). (2) **Cổ tay giật mỗi lần đẩy lại cần:** sau khi dừng, app còn nhớ góc cổ tay bị làm trễ (`wrist_lag_ms`) chứ không phải góc đã gửi; giờ `_pad_send_final` cập nhật luôn. Mô phỏng app thật + ramp của firmware, 448 lượt vào mọi giới hạn: board tụt sau lệnh tối đa 10,4° → 1,1° (2,2° khi nhịp máy tính không đều). Phần đầu hút nghiêng ≤ 5° lúc chạy nhanh còn lại là do "Cổ tay chờ vai/khuỷu" 90 ms. Test mới `test_pad_limits.py` (trượt trên bản cũ), 48/48 đạt. **Chưa thử trên tay thật.**
- 2026-12-27 — coder — Vinh đo đủ 9 tư thế + 6 dòng J4 → **đã áp dụng hiệu chỉnh** (app + board): vai 130,6 → 134,2 (tỉ lệ 0,980), khuỷu 45,7 → 41,2 (0,996), J4 → 55,1 (1,013); sai vị trí cổ tay 20,9 → 2,3 mm, độ cao so với thước 15,5 → 4,9 mm (còn lệch theo tầm với: xa thì thật cao hơn 6–9 mm). Độ rơ J4 ~1°. **Bỏ bảng bù cổ tay nhiều điểm:** mỗi góc gãy của bảng là một lần J4 đổi tốc độ đột ngột (tới ~1,9 °/s ở 20 mm/s, bảng mới kiểu cũ sẽ là 4,1), mà trên tư thế để dành nó không chính xác hơn hằng số (1,42 so với 1,41°). `calib_fit` giờ chỉ dùng hằng số, hoặc một đường dốc khi số đo chứng minh cần. Độ cao trong app giờ là độ cao thật: preset 84/99 → 60/75, vùng 50…220 → 26…196, điểm gắp đổi theo. Bấm D-pad ↑/↓ nhiều tư thế sẽ tạo lại bảng gãy. **Chưa lái thử trên tay thật sau khi áp dụng**
- 2026-12-27 — coder — Bảng hiệu chỉnh góc: bấm vào ô là gõ ngay (Enter sang ô kế), gõ **đúng số iPhone hiện**, app tự đổi dấu (`PHONE` trong `calib_meas.py`): ①③ máy đứng, nghiêng phải = +; ② máy nằm, đầu camera bên phải, đầu chúc xuống = + (ngược dấu `fore` lưu trong `calib_rows`)
- 2026-12-27 — coder — Vinh: lái tay cầm bị giật từ sau đợt chỉnh bằng camera, thay servo vẫn giật → **gỡ hết phần đó**: 4 file firmware (`config.h`, `servo_joints.*`, `console.cpp`) về đúng `aad786d` (bỏ dither, lệnh `TUNE`, và 2 thứ đi kèm: bỏ bù xung khi DỪNG, chặn phần bù ở `LIM`); board `DB` = 0,40 0,65 0,30 0,25; `pad.wrist_lag_ms` = 90. **Đã nạp, đọc lại đúng; chưa chạy thử trên tay thật.** Các dòng 25/12 bên dưới về `kDitherDeg` / `DB` 1,2 không còn hiệu lực. `tools/shake_cam.py` giữ lại (chỉ xem)
- 2026-12-27 — coder — Vinh: hình đo ① luôn vẽ điện thoại ở cạnh ngoài (bên trái) tay trên, vì bên trong không đo được
- 2026-12-27 — coder — Nút **"Hiệu chỉnh góc"** ở đầu app: mở thẻ và kéo trang tới đó; thêm tham số `--open calib`
- 2026-12-27 — coder — Vinh: đổi chỗ servo J4 ↔ J5, cần hiệu chỉnh lại với **nhiều hơn 4 tư thế** → thẻ "Hiệu chỉnh góc đầy đủ" thay thẻ A–D cũ (thẻ cũ chỉ sửa cổ tay). Lý do: số đo A–D ngày 27/12 cho thấy **vai/khuỷu cũng lệch**, đầu hút thật thấp hơn app tính 13–37 mm tùy tầm với (có thể góp phần làm đường lên/xuống bị xiên; chưa chứng minh). Có hình chỉ chỗ áp điện thoại, đo độ rơ J4, báo dòng cần đo lại, chặn sai dấu và khi thước không khớp. Số đo A–D cũ được nhập sẵn. Thử: 9 test mới + app thật với board giả lập có lỗi biết trước (sai vị trí cổ tay 16,6 → 1,1 mm). **Chưa chạy trên tay thật**
- 2026-12-27 — coder — Vinh: tay cầm Xbox, **nhấc vật lên thì cổ tay giật, tay thu dần về đế** (không vật thì êm). **Chưa tìm ra nguyên nhân, chưa sửa xong.** Mô phỏng app + ramp firmware: lệnh lên/xuống lúc hút và không hút gần như nhau → nghi phần cứng chịu tải (cổ tay MG90S rơ/dao động, vai/khuỷu võng, sụt nguồn khi bơm chạy). Sửa một chỗ lệch thật: lúc hút, firmware giảm gia tốc servo còn 90 % mà app không giảm (`_pad_sync` giờ nhân `carry` cả gia tốc); lợi ích trong mô phỏng nhỏ, chưa rõ. **Cần đo trên tay thật:** camera + vật, so `TUNE DITHER 2 0`, `TUNE LEAD 2 0.3`. J5 bằng LB/RB: app gửi lệnh `JS * * * …` đúng (mô phỏng) → còn phải kiểm tra trên tay thật
- 2026-12-26 — coder — Vinh báo app lỗi → rà cả chế độ master bằng **board giả lập** (app thật, thời gian thực): (1) **rút USB lúc đang bám**: `set_connected` chạm nút đã xóa → văng lỗi, app vẫn tưởng đang bám và chạy tiếp khi cắm lại → đã sửa; (2) hình tay lớn/kim đế xám không cập nhật khi đang bám → giờ theo vị trí đang ra lệnh; (3) chiết áp nhiễu lúc bấm Bắt đầu → chờ mãi, giờ báo sau 3 s (`noisy_wait_s`); (4) "Ghi chiết áp" lệch > 15° (J2–J4) so với home cũ → hỏi lại; (5) khóa ghi home / chỉnh góc / nhận diện chân / khởi động lại kết nối khi đang bám. `settings.json` (không commit): J2 home 10914 (ghi sai tư thế, các lần khác 5700–6460) → 6457,8. Test 35/35, chưa thử trên tay thật.
- 2026-12-26 — coder — Vinh: trang tay master hiện **cùng lúc 4 đồ thị J1–J4** (2 × 2) thay bảng góc, không phải bấm chọn từng dòng (thay cách làm ở dòng dưới). Thử bằng bản ghi thật phát lại, chưa thử với board.
- 2026-12-26 — coder — Vinh: **đồ thị chiết áp nằm luôn trong trang tay master của app** (`armapp/trace.py`, dùng chung với `master_pottest.py`). Bấm vào dòng J1…J4 / công tắc → đồ thị 10 s của dòng đó hiện bên dưới (xám = thô, xanh = sau lọc; trang này giờ dùng `DrivePots` = đúng bộ lọc đang lái tay lớn). Bảng góc home + Đảo giấu sau nút "Chỉnh góc home, đảo chiều". Bỏ hình tròn J5 và dòng J5 (J5 vẫn lái bằng LB/RB; `MASTER["j5"] = True` thì dòng hiện lại). Thử bằng bản ghi thật phát lại trong cửa sổ app, chưa thử với board.
- 2026-12-25 — coder — Vinh chốt: công tắc hút **không có tín hiệu (0 V) = NHẢ**, 3,3 V = HÚT. `SWITCH_FLIP = False` (bỏ đảo chiều ở dòng dưới); giữ phần sửa lỗi 0 V đọc −1/−2 bị bỏ qua. Test 34/34, chưa thử trên tay thật.
- 2026-12-25 — coder — Vinh: **đảo chiều công tắc hút** (lắp ngược): 0 V = HÚT, 3,3 V = NHẢ. `master_filter.SWITCH_FLIP = True` + `switch_counts()`, dùng chung cho app, sim, pottest, monitor. Sửa lỗi: phía 0 V hay đọc −1/−2, trước đây app bỏ qua nên trạng thái công tắc có thể kẹt. Lưu ý: đứt dây tín hiệu công tắc (0 V) giờ đọc thành HÚT. Test 34/34, chưa thử trên tay thật.
- 2026-12-25 — coder — Vinh: **khử gai J2** (đo: nhiễu cả dải +10…+50° so với home, lệch 10–25°, mỗi đợt 0,1–0,5 s). `master_mode.py` dùng `master_filter.SpikeTracker` (thông số `SPIKE_*`) thay `MasterFilter` + `NoiseGate`: giữ nhiều giả thuyết đúng/hỏng song song, bám qua đợt gai; chỉ dừng khi không chắc góc (> 4° hoặc > 0,25 s không có mẫu tốt). Chỉnh trên 1 bản ghi, chấm trên 2 bản ghi khác (nhiễu J2 thật ghép lên đường chạy sạch): lệch trung bình 4,7° → 1,1°, thời gian đứng chờ 66 % → 6 %. Sau khi dừng: servo tối đa `catch_up` 60°/s trong 1 s. Khớp nhảy hẳn > `jump_stop` 40° sau khi dừng (dây lỏng, như J4) → **dừng bắt chước**, phải bấm Bắt đầu lại; phát lại bản ghi thật bắt được các lần J4 nhảy 59–77°. Thay quyết định 23/12 (gai nào cũng dừng 0,6 s). J4: Vinh sửa xong, đọc lại 1,95 V. Test 32/32 với tay giả lập, **chưa thử trên tay thật**.
- 2026-12-25 — coder — Bảng trạng thái chiết áp trong trang tay master hiện lại J1 và đổi theo ô "Master lái đế (J1)" (trước chỉ theo hằng số lúc mở app). `settings.json` (không commit): góc home đế 109° → 0° theo Vinh (tay master để giữa = 0°). **Đang mở:** Vinh báo bật công tắc hút thì J4 xoay 90°; nghi dây công tắc vào kênh J4 (0x49 A2), chưa đo được.
- 2026-12-25 — coder — Vinh: **dùng cả J1**. `MASTER["j1"] = True`. J1 nhiễu giờ **chỉ dừng đế** (`MasterMode.base_hold`), các khớp khác vẫn bám; sạch lại 0,6 s thì đế đuổi theo tối đa `base_catch_up` 40°/s. J2/J3/J4 nhiễu vẫn dừng cả tay như quyết định 23/12. Test 29/29 (tay giả lập), **chưa thử trên tay thật**.
- 2026-12-25 — coder — **Nối tay master với tay thật** (Vinh). App: ô "Master lái đế (J1)" trong thẻ tay master, **mặc định TẮT** (`MASTER["j1"] = False`): chiết áp J1 mòn làm chốt nhiễu dừng cả tay tới 74–88 % thời gian (phát lại bản ghi thật); tắt thì đế lái bằng cần phải tay cầm, vai/khuỷu/cổ tay vẫn bám. Thay J1 xong thì bật lại. Test mới `test_master_use.py` (tay giả lập). **Chưa thử trên tay thật.** Theo dõi: J4 đứng yên mà số trôi ~7° trong 50 s, J5 trôi ~10° trong 3 phút; công tắc luôn 0 V trong cả bản ghi.
- 2026-12-25 — coder — **Tay master cắm lại vào ESP32-C3 + 2 × ADS1115 (COM4)** (Vinh). Không phải nạp lại: firmware trên board trả lời đủ 0x48, 0x49, 299 dòng `A`/6 s, bảng chân `kMasterChannels` giữ nguyên. **Chưa xoay từng khớp để xác nhận đúng dây nào là khớp nào.** Đứng yên: J3, J4 êm (≤ 0,1°), J1 rung 1,8°, J2 8,3°, J5 1,3°. `CleanPots` bỏ `strong_base`: J1 bám sát như các khớp khác trên cả hai board (lái tay lớn vẫn dùng bộ lọc cũ). Biến môi trường `MASTER_LOG=file` ghi số thô trong lúc mở tool. **Bản ghi 158 s trên ESP32 30 chân:** J1 nhiễu theo góc, 90–120° hỏng 23–35 % số mẫu, dưới 80° và trên 140° sạch → nghi chiết áp J1 mòn (chưa loại trừ dây), nên thay; J2 đôi lúc nhảy ở 85–125°; J4 chạy đủ 142°, tốt; J5 có lúc nhảy ~30° rồi đứng vài giây, chưa rõ nguyên nhân.

- 2026-12-25 — coder — Vinh: **bộ lọc trong công cụ chiết áp lọc quá tay → bám sát số thô**. `master_filter.CleanPots` giờ dùng `TrackFilter`: trung vị 3 + làm mượt tự thích ứng (đứng yên lọc mạnh, đang xoay gần như không lọc), không còn khóa số 0,6 s khi có nhiễu, chỉ báo chữ "CÓ NHIỄU". Dữ liệu giả: lệch trung bình khi xoay 4–6° → ~1°. Thông số `TRACK_*`. Dùng ở `master_pottest.py`, `master_sim.py`. **`master_mode.py` (lái tay lớn) không đổi**: vẫn lọc cũ + dừng tay khi nhiễu. Test 25/25 đạt

- 2026-12-25 — coder — Vinh: **J4 giật, J1–J3 bình thường** → đo riêng J4 bằng camera (chỉ J4 chạy, 14°): góc servo TĂNG thì trơn, GIẢM thì đi thành bậc ~2°, lặp lại mọi lần dù lệnh hai chiều như nhau → nghi rơ bánh răng / ống hơi hoặc dây kéo / servo MG90S, **chưa chứng minh được là cái nào** (đo độ rơ trực tiếp không ra số tin được). Sửa phần mềm: `kDitherDeg` S2 = 0,6 và `DB` S2 = 1,2 (lưu flash, trước 0,30; trả về: `DB 2 0.3`): sai lệch tốc độ chiều giật 134 → 80 % (8°/s), 49 → 34 % (25°/s), 50°/s không đổi (6 lần mỗi bên). Thay cho kết luận "cổ tay không được lợi" ở dòng dưới. **Đã nạp.** J5: chưa đo được (cổ xoay trắng trơn, camera bám sai) → dán băng đánh dấu rồi đo lại. **Gắp trứng thật** (kịch bản + camera, ngoài repo): lần đầu z 80/78/76/74 không hút được, z 72 (ấn ~8–9 mm dưới đỉnh) thì được; 3/3 lần ở z 72 gắp và mang được; thả vào cuộn băng keo thì trứng đổ cả 3 lần (treo nghiêng dưới giác mềm). **Xoay lớn** đế −20…60°: tới 110°/s dừng êm (≤ 0,2 mm, đứng yên sau 0,1–0,2 s); tay + đế ở 120 mm/s êm; từ 150 mm/s lệnh vượt giới hạn gia tốc firmware nên tay tới trễ ~0,5 s. Về chỗ cũ lệch ~2,3 mm. **Phát hiện chưa sửa:** đế nhận `B` 20 lần/s thì AccelStepper tăng/hãm mỗi lệnh (chỉ mới mô phỏng: lệnh 20°/s → 7–32°/s). Mở cổng COM làm board khởi động lại; góc chỉ lưu sau khi đứng yên 1 s, nên đóng cổng ngay sau khi chạy thì lần sau servo thức dậy ở góc cũ và nhảy

- 2026-12-25 — coder — Vinh: **tay bị rung khi chạy → đo bằng camera D435i, chỉnh firmware**. Công cụ mới `tools/shake_cam.py`: cửa sổ camera trực tiếp, điểm bám trên tay máy + vệt màu (xanh = mượt, đỏ = rung), đồ thị rung mm; bỏ người phía sau bằng ảnh độ sâu; lưu vào `shake_runs/` (ngoài git, có hình người). Chỉ nhìn, không gửi lệnh nên chạy cùng `arm_app.py` được. Cài: `pip install pyrealsense2 opencv-python numpy pillow`. **Nguyên nhân đo được:** đứng yên có xung không rung (0,03 mm); khi chạy CHẬM thì servo dính–trượt (vùng chết + ma sát): khuỷu ở 6°/s đứng im tới ~0,4 s rồi nhảy 3–5 mm. **Sửa:** `kDitherDeg` 0,6° cho S0/S1 (đẩy ± luân phiên mỗi xung, chỉ khi đang chạy, giảm dần 15→35°/s, đứng yên thì không có) + `DB` S0/S1 = 1,2 (lưu flash; **trước là 0,40 / 0,65**, trả về: `DB 0 0.4`, `DB 1 0.65`). Lệnh `TUNE` thử giá trị trong RAM. `X` giờ bỏ phần bù của xung cuối. **Đã nạp, đo trên tay thật** (đường thẳng IK 10 mm/s, 14 mm, một tư thế): tỉ lệ thời gian bị dính lên/xuống 29 → ~9 % (hai lần đo bản cuối: 7 và 14 %), ra/vào 28 → 15 %; rung 0,32 → 0,17 và 0,25 → 0,18 mm. Khởi động nhanh hơn: trễ 320–410 → 170–205 ms. Ở 30 mm/s (10 mẫu): độ rung ngang bản cũ (~0,1 mm), trễ khởi động 284–347 → 156–215 ms. Lái qua app thật bằng tay cầm GIẢ LẬP (LT, Y/X, đẩy cần, đế; 2 mẫu mỗi kiểu): cùng hướng, đa số kiểu trễ khởi động ít hơn (LT xuống 428 → 240 ms, dính 16 → 0 %). Phần bù của xung không vượt quá `LIM`. Đã thử và BỎ: rung xung cổ tay (không giúp), bù lệch nhịp app/firmware (mô phỏng có, tay thật không). **Chưa thử:** người lái bằng tay cầm thật, tư thế khác, có vật, chạy nhanh đường dài; đế chưa chỉnh gì; `pad.wrist_lag_ms` 90 chỉnh bằng mắt với `DB` cũ → Vinh xem lại độ song song; nhiệt độ servo S0/S1 khi chạy chậm lâu, J5

- 2026-12-25 — coder — Vinh: **bật lọc nhiễu trong công cụ chiết áp**. `master_filter.CleanPots` = `PotFilter` + `NoiseGate` (khớp nhiễu thì giữ số cũ, sạch lại mới chạy tiếp; ngưỡng rung 1,2° để rung nền của J3 không làm nó bị giữ mãi), dùng ở `master_pottest.py` (nút "Lọc nhiễu", đồ thị xám = thô, xanh = sau lọc; ĐẠT/HỎNG vẫn chấm trên số thô) và `master_sim.py`. Trên ESP32 30 chân J1 dùng lọc thường (trễ 0,12 s thay vì 0,6 s) vì để yên chỉ rung 0,3–0,5°. J3 rung ~2°, có lúc nhảy mức ~6,5° trong 9 s: lọc không chữa được. J2 kịch 3,13 V, J4 kịch 0,14 V. `master_mode.py` (lái tay lớn) không đổi.

- 2026-12-25 — coder — Vinh: **test chiết áp bằng ESP32 30 chân** (CP2102), chiết áp nối thẳng ADC1: J1 G36, J2 G39, J3 G34, J4 G35, J5 G32 (vẫn bỏ), công tắc G33 (hình `docs/context/hinh/09_mach_ESP32_30.png`). Firmware riêng `master_adc/main.cpp`, `pio run -e master_adc -t upload`: chỉ đọc, không điều khiển servo/stepper/bơm; cùng giao thức `MIMIC`/`A ...` và cùng đơn vị (26400 = 3,3 V). `armapp/master_board.py`: nhận board theo chip USB, ưu tiên ESP32 30 chân, đổi tên chân + ngưỡng hết tầm (ADC ESP32 chỉ đọc ~0,14–3,1 V). Firmware tay máy (C3) KHÔNG đổi, chưa chuyển sang board này. Build được, công cụ đã thử bằng dữ liệu giả; Đã cài driver CP210x, **đã nạp lên board thật (COM7), 50 dòng/s**. Đo 5 s đầu: J1 1,20 V rung 33 số đo (~0,4°); J3 1,44–1,61 V; J2 kịch trên 3,13 V, J4 kịch dưới 0,14 V: chưa rõ do vị trí khớp hay do dây, chờ Vinh xoay thử.

- 2026-12-25 — coder — Vinh: **nhận thêm tay cầm PS4** (DualShock 4, 054C:09CC, không có XInput), Xbox vẫn ưu tiên. `gamepad.py`: `XInputPad` + `Ds4Pad` (luồng nền đọc HID bằng ctypes, im 0,5 s = mất) → `Gamepad` chọn: Xbox cắm vào thì trong ~1 s chuyển sang Xbox; rút tay đang dùng thì luôn báo mất kết nối trước (app dừng tay, tắt hút) rồi mới sang tay kia. ✕○□△ = A B X Y, L1/R1 = LB/RB, L2/R2 = LT/RT, SHARE = View, OPTIONS = Menu. Test: `python -m unittest discover -s tools/tests` (14 đạt); đọc tay PS4 thật qua USB: 249 gói/s, cần ở tâm. Chưa thử: bấm từng nút trên tay PS4 thật, lái tay máy, Bluetooth, đổi sang Xbox thật

- 2026-12-25 — coder — Vinh: lên/xuống bằng cần trái thì **cổ tay chạy trước** vai/khuỷu (servo nhẹ phản ứng nhanh hơn servo chịu tải) → đầu hút nghiêng trong lúc chạy. App vốn gửi cả 3 cùng lúc (mô phỏng xác nhận). Sửa: `_pad_wrist_delay`: đường thẳng của cần trái (cả Y/X) gửi cổ tay theo đúng quỹ đạo nhưng trễ `pad.wrist_lag_ms` (mặc định 60 ms, ô "Cổ tay chờ vai/khuỷu" trong thẻ tay cầm, 0–300); lệnh dừng gửi tư thế thật. Các bước xoay đầu hút / gỡ duỗi thẳng không trễ. Thử mô phỏng: cổ tay trễ đúng 60 ms, đổi tốc độ mỗi lần gửi ≤ ~5 °/s. Chưa thử trên tay thật: Vinh chỉnh số ms bằng mắt

- 2026-12-25 — coder — Vinh đo xong 4 tư thế (điện thoại, ±1°): đầu hút lệch A 0, B −2, C +2, D +4° (bảng bù cổ tay hiện có). Tay trên: đo được ≈ 1,07 × góc tính (vai quay nhiều hơn lệnh ~7 %: sai vị trí, không ảnh hưởng song song vì cổ tay bù); cẳng tay lệch gần như hằng số (mặt đo không song song trục). Thẻ đo thêm **"Áp dụng: chỉnh cổ tay theo số đo đầu hút"** (trim += số đo, theo a1+a2; gộp tư thế cách nhau ≤ 4°; điểm cũ trong ±20° nhận phần bù nội suy; xóa cột đầu hút để đo lại) và **"Hoàn tác"** (`wrist_cal_prev`). Cột đầu hút đổi thành "thân đầu hút so với đứng, + = đầu dưới vào gần đế". Thử offscreen bằng số đo thật: B cổ tay −2,0°, C +3,0°, D +2,8°, A 0; hoàn tác trả đúng bảng cũ. Chưa áp dụng trên tay thật

- 2026-12-25 — coder — Thẻ **"Đo hiệu chỉnh góc"** trong app (`tools/armapp/calib_meas.py`): 4 nút Tới A/B/C/D (thấp/cao × gần/xa, đầu hút song song, cách giới hạn khớp 8°, tính lúc bấm theo giới hạn thật), hiện lệnh servo + góc mô hình (tay trên so với đứng, cẳng tay so với ngang, núm hút 0°), 3 ô nhập số đo điện thoại; "Lưu số đo" ghi `settings.json` `calib_meas` (lệnh servo, góc mô hình, số đo) để sau tính lệch + tỉ lệ từng servo. Thử offscreen: 4 tư thế tìm được, gửi `J`, lưu đúng. Chưa thử trên tay thật

- 2026-12-25 — coder — Vinh: **tay cầm Xbox mượt hơn** (IK vẫn `ik_exact`, đầu hút đúng 180° trong mô hình). Hai lỗi tìm bằng mô phỏng 50 Hz: (1) `_pad_sync` cho phép khớp tới `SYNC_VEL` × giới hạn servo (khuỷu 64 °/s) nhưng bước tay cầm chặn ở `PAD_JOINT_SPEED` 60 °/s → giữa đường bước hỏng, tay phanh về 0 rồi chạy lại; sửa: trần thêm `SYNC_STEP` × `PAD_JOINT_SPEED`. (2) Chạm giới hạn tầm với / độ cao khi đang nhanh → dừng khựng (tốc độ servo nhảy 40–60 °/s trong 1 lần gửi); sửa: `_pad_soft_limit` tìm quãng còn đi được theo x và z, giảm tốc trước (v ≤ √(2·a·d), `PAD_SOFT_ACC` 0,6, `PAD_SOFT_MARGIN` 0,3 mm), đặt trước bộ giới hạn gia tốc nên đổi hướng khi trượt dọc giới hạn cũng êm; tới giới hạn vẫn báo chữ. Kết quả mô phỏng (ra/vào, lên/xuống, chéo, Y/X, LT): thay đổi tốc độ servo mỗi lần gửi ≤ ~5 °/s (trước: tới 60), không còn dừng giữa đường, không còn rơi về `solve_ik_phi`. Chưa thử trên tay thật. Song song trên tay thật là chuyện hiệu chỉnh góc servo (bảng `wrist_cal` lệch 8–13° theo tư thế): chờ Vinh đo

- 2026-12-24 — coder — Nút **"Về điều khiển Xbox"**: trong thẻ tay master của app (tắt chế độ master) và trong các cửa sổ `master_sim.py` / `master_pins.py` / `master_pottest.py` chạy riêng (đóng cửa sổ, mở `arm_app.py --port` cùng cổng; `master_link.to_arm_app`). Thử offscreen: bấm → tắt master, `MIMIC 0`. Các cửa sổ riêng chưa bấm thử

- 2026-12-24 — coder — Vinh đổi dây lần 2: **J4 = #2 A2, công tắc = #2 A1**, vref → #2 A3 (trống), J5 vẫn #1 A0 (trống). Bảng kênh firmware, nhãn kênh app, `MACH_DIEN_NOI_CHAN.md` sửa theo. **Đã nạp**. Đo 8 s sau nạp: #2 A2 đứng ở ~0,014 V, #2 A1 ~0,36 V — chưa thấy J4 / công tắc đổi (chưa rõ lúc đó có xoay không): **chờ Vinh xác nhận**. Lần đo 20 s trước đó: J1/J2/J3 cùng nhảy một lúc (J1 +4400 số đo) khi lay tay master → nghi dây 3V3/GND chung của các chiết áp module #1 lỏng; đứng yên thì J1 êm (< 0,5°)

- 2026-12-24 — coder — Vinh chuyển dây J4 sang kênh J5 cũ: **bảng kênh firmware J4 = #2 A3 (0x49 A3), J5 = #1 A0 (trống)**; nhãn kênh trong app + `MACH_DIEN_NOI_CHAN.md` 6.2 sửa theo. **Đã nạp**. Đo thô 3 s sau nạp (không ai xoay): 0x49 A3 = 0,008 V, 0x48 A0 = 2,50 V (gần số J4 cũ), công tắc 0x49 A2 = lỗi đọc → **chưa xác nhận** J4 thật sự ở #2 A3, chờ Vinh xoay J4 để kiểm tra. Đế J1 vẫn nhiễu (714 số đo p2p / 3 s): chiết áp đế hở chân (đồng hồ báo OL khi xoay), cần thay

- 2026-12-24 — head — Vinh chốt gripper thổi v4 và bã cà phê v5 sau khi test; bỏ origami, cánh hoa v4 đang in. Đưa script + hình vào `docs/context/hinh/`

- 2026-12-23 — coder — Vinh: **bật lại đế J1 tay master** (`MASTER["j1"] = True`) để thử bước 0 tìm nguồn nhiễu đế (rút các khớp khác, so có / không 12 V). J5 vẫn tắt. Chưa thử trên tay thật

- 2026-12-23 — coder — Vinh: **mất tín hiệu / mất điện thì tắt hút**. Chế độ master: không có dòng `A` 0,3 s, kênh `-1` (tay master mất điện / rút cáp) hoặc `A ERR` → gửi `U0` một lần (nếu đang hút), ở mọi trạng thái (chờ, bám, đứng); đang bám thì vẫn dừng tay (`X`) như trước. Chế độ tay cầm: mất tay cầm khi đang hút → `U0` (chế độ master thì công tắc tay master giữ quyền hút). Mất cổng COM: app không gửi được; board khởi động lại khi cắm lại nên bơm tắt. Thử offscreen: ngừng dòng → 1 lần `U0`; `-1` → `U0`; không hút → không gửi; mất tay cầm → `U0`; test cũ đạt. Chưa thử trên tay thật

- 2026-12-23 — coder — Vinh: **tay cầm Xbox chạy cùng tay master, một trang**. Nút đầu trang "Bật / Tắt TAY MASTER": khung tay master (đèn, Bắt đầu/Dừng, công tắc, mô phỏng) hiện ở đầu cùng trang, các thẻ tay cầm / thanh trượt vẫn ở dưới (bỏ QStackedWidget). Khi master bật, tay cầm chỉ lái cái master không lái: cần phải = đế, LB/RB = J5 (mỗi cái chỉ khi `MASTER["j1"]`/`["j5"]` tắt), A/B = hút/nhả, LT = chậm, View = DỪNG (tắt master). Cần trái, Y/X, RT, D-pad, Menu bị bỏ qua (không giành vai/khuỷu/cổ tay với master). Thử offscreen: cần phải → `B`, nhả → `BX`, RB → `JS * * * d:v`, cần trái/RT/Y → 0 lệnh, View → `MIMIC 0`, `X`; test cũ đạt. Chưa thử trên tay thật

- 2026-12-23 — coder — Vinh: **tạm bỏ đế J1 tay master** (nhiễu quá, chưa biết sửa). `MASTER["j1"] = False`: chế độ master chỉ lái vai/khuỷu/cổ tay; đế tay lớn đứng yên (không gửi `B`), không xét đế khi kiểm tra home, nhiễu đế không làm tay dừng; sim ghi J1 "KHÔNG DÙNG". Bật lại: `True`. Thử offscreen: đế nhiễu + xoay → 0 lệnh `B`, 0 lần dừng; với `j1 = True` 28/28 test cũ vẫn đạt. Chưa thử trên tay thật

- 2026-12-23 — coder — **Chặn nhiễu khi bám** (Vinh: thấy nhiễu thì đứng yên chờ ổn định rồi đi tiếp). `master_filter.NoiseGate` mỗi khớp, trên số thô 0,5 s gần nhất: nhảy > 8° trong 1 mẫu, ≥ 2 gai > 2°, hoặc rung (trung vị |sai phân bậc 2|) > 0,6° → khớp đó NHIỄU; sạch liên tục 0,6 s mới hết (và bộ lọc khớp đó làm lại từ số sạch). Có khớp nhiễu: **cả tay** phanh trong giới hạn gia tốc rồi đứng yên, đèn "NHIỄU: đứng chờ" + khớp nào, lý do; hết nhiễu thì đi tiếp tới tư thế master. Thông số `noise_*` trong `MASTER`. J5 (không dùng) không chặn. Thử: bản ghi thật 23/12 → chỉ dừng ở các cú nhảy J3/J4/J5 (29–111°); 20 lần xoay đều 200°/s + đứng yên rung 0,1° → 0 lần báo nhầm; bám giả: J3 gai giữa lúc xoay J2 → đứng (≤ 0,3° sau khi phanh), hết nhiễu đi tiếp tới đích; 28/28 test cũ đạt. Chưa thử trên tay thật

- 2026-12-23 — coder — Vinh không đổi dây: **bảng kênh firmware về như cũ** (J1 = 0x48 A3 đơn, J5 0x49 A3, vref 0x49 A1). Đo vi sai đế để sẵn (mã MUX, `BaseRatio`), cách bật ghi trong `config.h` + `MACH_DIEN_NOI_CHAN.md` 6.2. **Đã nạp**; đo 3 s sau nạp: J1 rung 2 số đo (8936–8938). Lọc mạnh riêng đế trong app vẫn giữ

- 2026-12-23 — coder — **Đế J1 đo vi sai + tỉ lệ** (Vinh chọn cách 2; GND chung làm đế nhiễu). Firmware: `MasterChannel.mux` (mã MUX ADS1115) thay `channel`; J1 = 0x49 A0 − A1 (chân giữa − GND tại chiết áp, kẹp ≥ 0), số cuối dòng `A` (trước là vref) = 0x49 A1 − A3 (GND − 3V3 tại chiết áp, ≈ −26 400), số J5 = 0x49 A3 đơn (J5 đã bỏ). App/sim/monitor: `master_filter.BaseRatio` J1 := J1 × 26 400 / span (span làm mượt 0,5 s; span ngoài 20 000–30 000 = chưa hàn dây đo → để nguyên). **Đã nạp** (`robot_arm_local`), dòng `A` chạy 50/s; J1 chưa có số thật vì Vinh chưa hàn lại. Sơ đồ chân sửa ở `docs/context/MACH_DIEN_NOI_CHAN.md` 6.2. Sau khi hàn: ghi lại home J1

- 2026-12-23 — coder — Lọc mạnh hơn **riêng đế J1** (Vinh đã lọc trên mạch, đế vẫn rung): `master_filter` `BASE_MEDIAN` 9 / `BASE_SMOOTH_S` 0,3 s / `BASE_HOLD_DEG` 2° (khớp khác giữ 5 / 0,08 s / 0,5°); áp cho app, sim, monitor. Đo 15 s đứng yên: thô 2,8° max−min, trung bình từng giây trôi ~1,6° (trôi chậm → chỉ vùng giữ chặn được); lọc cũ đổi đầu ra 71 lần/14 s, lọc mới 0 lần. Đổi giá: đế trễ ~0,5 s (bước 20°: 4,6° sau 0,2 s, 14,5° sau 0,6 s), đảo chiều trễ ≤ 2°. Thử bằng bản ghi thật + 28/28 test giả

- 2026-12-23 — coder — Vinh: **bỏ J5 tay master** (chiết áp J5 gắn vào là nhiễu, kéo cả J4). `MASTER["j5"] = False` (đầu `main_window.py`): chế độ master không lái J5 (gửi `JS a b c`, J5 tay lớn giữ nguyên), không xét J5 khi kiểm tra home lúc Bắt đầu; mô phỏng ghi J5 "KHÔNG DÙNG", không vẽ kim J5 master. Bật lại: đổi thành `True`. Thử offscreen: 28/28 đạt (thêm: J5 nhiễu ngẫu nhiên → không gửi lệnh nào). Chưa thử trên tay thật

- 2026-12-23 — coder — Vinh muốn cả giao diện tay master cũ trong app: nút **Chuyển sang TAY MASTER** giờ đổi app sang trang 2 = thẻ "Tay lớn bám tay master" (đèn, Bắt đầu/Dừng, công tắc) + **nguyên `master_sim.Sim`** (mô phỏng, bảng khớp, home, Đảo, Ghi chiết áp, Đọc lại khớp) chạy trên cổng của app qua `master_link.SharedLink` (không mở cổng thứ hai; nút Test chiết áp ẩn trong app). Mất cổng khi đang bám: dừng, ở lại trang master. `settings.save_app()`: app lưu thì lấy khóa `master` mới nhất từ file (không ghi đè home sim vừa ghi). Thử offscreen + chụp cửa sổ: 27/27 trường hợp vẫn đạt, trang 2 hiện đúng, về Xbox gửi `MIMIC 0`. **Chưa thử trên tay thật**

- 2026-12-23 — coder — Việc 5: chế độ tay master trong `arm_app` (`tools/armapp/master_mode.py`, thông số `MASTER` đầu `main_window.py`). Nút **Chuyển sang TAY MASTER / Về TAY CẦM XBOX** trên đầu; thẻ **Tay master** (đèn, Bắt đầu / Dừng bắt chước, bảng 5 khớp, công tắc, Ghi chiết áp). Bắt đầu: `MIMIC 1` → chờ số đo ≤ 1 s, đợi 0,3 s cho bộ lọc → từ chối nếu công tắc ở HÚT hoặc khớp nào lệch home > 10° → đi chậm ≤ 20°/s (mọi khớp tới cùng lúc) → bám 1:1 (servo `JS a:v …` theo giới hạn tốc độ/gia tốc × 0,8, × hệ số chậm khi hút; đế lệnh `B` đi trước ≤ 0,15 s, 20 Hz; master đứng yên thì không gửi gì). Mất số đo > 300 ms hoặc `A ERR` → `X`, giữ hút, đèn đỏ, phải bấm Bắt đầu lại. Công tắc > 2 V = `U1`, < 1 V = `U0`, chống dội 50 ms, chỉ gửi khi đổi. View / DỪNG / mất cổng → tắt master (`MIMIC 0`). Khi bật master, tay cầm chỉ còn View. Dòng `A` không ghi vào nhật ký. Thử offscreen bằng dòng `A` giả: 27/27 trường hợp đạt (từ chối HÚT / lệch home, tốc độ đi tới ≤ 20°/s, đứng yên không gửi, U1/U0 đúng 1 lần, mất tín hiệu → X không U0, A ERR, View → MIMIC 0). **Chưa thử trên tay thật, chưa cắm 12 V**

- 2026-12-22 — coder — Home tay master = tư thế **chạm chặn** như ảnh Vinh chụp (vai ngả sau hết, khuỷu gập hết, cổ tay chạm chặn; chặn theo mục 15/12: J2 +68, J3 107, J4 −27 theo dấu CAD → góc nghiêng app −68 / +107 / +27). `master_sim.py`: hằng `STOP_HOME_TILTS`, nút **Góc home = tư thế chạm chặn**, hình nhìn ngang vẽ tư thế home bằng nét đứt. Vẽ thử offscreen: dáng chữ Z giống ảnh. Chưa ghi chiết áp ở tư thế này trên tay thật. Cùng ngày đo: J1/J2 đứng yên ~3 đếm (ổn sau khi Vinh sửa dây); **J3 chỉ chạy 22 250–26 400 (2,8–3,3 V)** → đầu GND chiết áp J3 không về GND (nghi hàn nhầm sang hàng A0/J4), chờ Vinh sửa dây

- 2026-12-22 — coder — Firmware tay master: ADS1115 đo 475 SPS thay 860 (`kCfgBase` DR=110, `kMasterConvUs` 2400) để giảm nhiễu; vẫn 50 dòng `A`/s (đo: 299 dòng/6 s). **Đã nạp** (`robot_arm_local`). Đứng yên 6 s: J1 3,30 V (đế đang ở đầu hành trình) rung 10 số đo; các kênh hở rung 54–65 số đo (trước 78–273). Vinh: 5 tụ 104 đã hàn theo mạch 2
- 2026-12-22 — coder — Module #1 lại trả lời ở 0x4A (Vinh đã hàn tụ, mới nối đế J1 ở A3 + công tắc). Firmware: module #1 (viết 0x48 trong `kMasterChannels`) **tự tìm ở 0x48 / 0x4A / 0x4B** (`kMasterAltAddr`, `MasterPots::findModule1`, báo `A ADDR1 0x4A`), tìm lại khi lỗi, tối đa 1 lần/s. **Đã nạp** (env `robot_arm_local`: env `robot_arm` lỗi vì gói Arduino 4.0.0 có đường dẫn > 260 ký tự, Windows chưa bật LongPaths). Board: `I2C 0x49 0x4A`, `A ADDR1 0x4A`, dòng `A` có số; J1 lúc đo ≈ 0 V
- 2026-12-22 — coder — Vinh cắm lại: board báo `SDA ok, SCL ok → I2C 0x48 0x49`, dòng `A` đọc đủ 7 kênh. **Hoàn tác việc chuyển 0x4A** (29de351, chưa từng nạp): giữ 0x48/0x49 như cũ. Bắt đầu test chiết áp từ J1 bằng `master_pottest.py`
- 2026-12-21 — coder — Vinh: bước 3 đạt, bước 4 mất. Board đo `SDA open, SCL open` = module 0x48 mất nguồn (điện trở kéo lên của module nối VDD). `master_i2ccheck`: bước 4 cả hai hở → HỎNG "module mất nguồn, đo VDD–GND"
- 2026-12-21 — coder — `master_i2ccheck.py` thành 5 bước (rút hết dây → nguồn 0x48 → SCL → SDA → 0x49), mỗi bước tự chấm ĐẠT / HỎNG / CHỜ từ câu trả lời `I2C` của board kèm nguyên nhân (0 V = chạm GND / cắm vào ADDR; 0x49 thay vì 0x48 = ADDR sai; không ai trả lời = SDA/SCL đổi chỗ). Thử bằng câu trả lời giả; trên board thật bước 1–2 đạt
- 2026-12-21 — coder — Sau khi Vinh cắt dây: board báo `SDA(GPIO6) LOW, SCL ok`, bus kẹt không gỡ được = SDA chạm GND (nghi cắm lệch 1 chân vào ADDR của 0x48). Rút hết dây khỏi ESP32: `SDA open, SCL open` → **GPIO6/7 còn tốt**. Thêm `tools/master_i2ccheck.py`: gửi `I2C` mỗi 1,5 s, hiện to SDA/SCL (hở / ok / bị kéo 0 V) + module trả lời, kèm các bước cắm lại từng dây
- 2026-12-21 — coder — Vinh hàn lại / thay tất cả chiết áp: thêm `tools/master_pottest.py` (+ nút **Test từng chiết áp** trong `master_sim.py`). Chọn khớp (tự nhảy sang khớp chưa test), 3 bước: để yên 4 s → xoay chậm hết tầm (≥ 40°) → để yên 3 s; công tắc: gạt 4 lần. Báo ĐẠT / ĐẠT (có lưu ý) / HỎNG kèm lý do (rung khi đứng yên, gai, nhảy cóc khi xoay, đứng ở 0 V/3,3 V, khớp đã đạt nhảy theo = dây chạm), đồ thị thô 10 s của khớp đang chọn, ghi `pot_tests.log` (không vào git). Logic ở `tools/armapp/pot_test.py`. Thử bằng dữ liệu giả (tốt → ĐẠT, nhiễu kiểu J4 → HỎNG, chân giữa ở 3,3 V → HỎNG, công tắc tốt/lưng chừng); **chưa thử trên tay thật**
- 2026-12-21 — coder — `master_sim.py`: bảng theo dõi từng khớp (tên to J1…J5 + công tắc, đầu vào ADS, thanh vị trí 0–3,3 V, trạng thái màu ỔN / ĐANG XOAY / NHIỄU / HẾT TẦM / LỖI + lý do), nhãn J2/J3/J4 trên hình đổi màu theo trạng thái (`tools/armapp/joint_watch.py`: tốc độ, gai, độ nhám = trung vị |sai phân bậc 2|). Thử bằng log 21/12 (J4 nhiễu → NHIỄU, J1 → ỔN) và chụp màn hình với board thật
- 2026-12-21 — coder — Đọc sai mọi khớp là do **giắc 8 chân ở đế tay master cắm ngược 180°** (dấu hiệu: đầu vào J1 đứng yên ở 0 V hoặc 3,3 V = dây công tắc; đầu vào công tắc ~1,7 V = chiết áp J1; xoay J5 thì 0x48 A2 chạy). Vinh đã cắm lại đúng sơ đồ: công tắc 3,3 V, J1 ~2,5 V ✔; bảng chân về mặc định, Đảo bỏ hết, home phải ghi lại. Nhiễu đo 21/12 (đứng yên, sau lọc): J1 ≤0,7°, J5 0°, J2 ~4°, J3 ~6°, **J4 9–48° (chân giữa lúc chạm lúc không: hàn lại / thay)**. J5 quay hết tầm điện chiết áp: lắp lại cho home ở giữa
- 2026-12-21 — coder — Vinh: mọi khớp đọc sai (đã cắm lại dây; chưa lưu bảng chân, home cũ). Đưa nhận diện chân vào ngay `master_sim.py`: nút **Đọc lại khớp** mở khung xoay lần lượt J1…J5 + công tắc (`tools/armapp/pin_finder.py`), **Lưu bảng chân** → `master.channel_map`, xóa home cũ, nhắc Ghi chiết áp. Thử bằng dữ liệu giả (J1/J5/công tắc đổi chỗ → đúng, số sau lưu đi theo bảng mới); chưa thử với Vinh xoay tay thật
- 2026-12-21 — coder — `tools/armapp/master_link.py`: cổng serial cho `master_sim.py`/`master_pins.py`, tự mở lại khi mất USB; nút **Khởi động lại kết nối** (mở lại cổng, lệnh `I2C` gỡ + quét bus, hiện kết quả, đọc lại từ đầu) và nút chuyển qua lại giữa mô phỏng ↔ nhận diện chân. Đã thử trên board thật (chỉ USB): khởi động lại → `SDA ok, SCL ok → I2C 0x48 0x49`, số đo về lại
- 2026-12-21 — coder — Vinh: xoay đế là mất kết nối. Đo lúc đứng yên sau đó: `SDA ok, SCL LOW`, `I2C bus STILL STUCK (SDA high, SCL LOW)`, `I2C NONE` (ADS vẫn có 3,3 V vì SDA kéo lên được). ADS1115 không tự kéo SCL → **SCL đang bị nối xuống GND qua dây/chiết áp đế**: lỗi đấu dây, không sửa bằng code được. Các tool giờ hiện lời giải thích khi board báo bus kẹt (`master_filter.explain_bus`). Chờ Vinh đo (xem việc 7 bước 0)
- 2026-12-21 — coder — Vinh cắm nhầm chân tay master: thêm `tools/master_pins.py` (xoay từng khớp → tự tìm đầu vào ADS, cảnh báo dây sai, lưu `settings.json` `master.channel_map`); `master_sim.py`/`master_monitor.py` dùng bảng này (`master_filter.apply_map`), không cần nạp firmware. Thử bằng dữ liệu giả (J1/J5/công tắc đổi chỗ → nhận đúng); **chưa thử trên tay thật**. Phân tích nhiễu theo vị trí/chuyển động, ghi việc 7 (danh sách Vinh làm trước)
- 2026-12-19 — coder — I2C mất kết nối giữa chừng: do tiếp xúc dây Dupont (cắm lại là hết); thêm giải cứu bus + lệnh `I2C` đo mức chân (ok/open/LOW). Nhiễu: đứng yên chỉ ~0,1°; gai lớn đơn lẻ là con chạy WH148 mất tiếp xúc (mạch 2 không tụ) → khuyên hàn tụ 100 nF ở A0–A3. Thêm `tools/armapp/master_filter.py` (trung vị 5, mượt 80 ms, giữ 0,5°), `tools/master_monitor.py` (bảng số), `tools/master_sim.py` (mô phỏng tay master chồng lên tay lớn, home = tư thế Vinh chụp, lưu `settings.json` khóa `master`). Sửa lỗi có sẵn: `settings.load()` bỏ khóa không có mặc định → mất `pick` (điểm gắp-đặt) mỗi lần mở app; giờ giữ mọi khóa
- 2026-12-19 — coder — việc 6 bước 1–2 (chỉ USB, 12 V rút, master đứng yên ở tư thế home trong ảnh Vinh gửi): lệnh `I2C` mới → `I2C 0x48 0x49` ✔; `MIMIC 1` 50,2 dòng/s, không `A ERR` ✔. Số đo 5 s (trung bình / nhiễu max−min, đếm; 3,3 V ≈ 26 400): J1 20223 / **345**, J2 25905 / 5, J3 189 / 13, J4 17412 / **579**, J5 7505 / 11, sw 26409 / 5 (= HÚT), vref ≈ 0 (không nối). Nghi vấn: **J2 sát 3,3 V và J3 sát 0 V** dù đứng ở home (cuối tầm chiết áp, hay dây giữa chạm 3V3/GND?); **J1, J4 nhiễu 4–7°** (mạch 2 không tụ; dây/tiếp xúc chiết áp?). Tay lớn lúc đó (`P`, servo off): đế 109,0 · vai 117,5 · khuỷu 119,9 · cổ tay 55,1 · J5 8,9. Chưa xoay từng khớp, chưa cắm 12 V. Firmware nạp bằng env `robot_arm_local`
- 2026-12-19 — head (Claude desktop) — Vinh báo tay master đã in, lắp, nối xong (cả công tắc, header, mạch 2). Ghi việc 6 (thử I2C chỉ USB trước 12 V, lệnh `I2C`), đổi thứ tự 6 + 2 → 3 → 4 → 5. ESP32 không cắm ở máy head nên chưa thử được gì trên phần cứng
- 2026-12-17 — head (Claude desktop) — tay master bản in: chiết áp trục 15 mm (đai ốc + đệm 3 mm, hốc Ø15), hốc viên thuốc, vấu 9 giờ, lỗ trục Ø6,05 + gân 0,8 (chọn qua mẫu thử), header 1×8 ở vách bên hộp. STL ở `D:\Robot arm\in master\`
- 2026-12-16 — coder — việc 3 (B1, B2), việc 2 (firmware `MIMIC`), việc 4 (J5 180° firmware + app); app chạy thử offscreen: LB/RB ra `JS * * * …` đúng. Chưa nạp board
- 2026-12-15 — head (Claude desktop) — mô hình chiết áp WH148 trong tay mimic vẽ lại theo datasheet (thân Ø17 × 9,2, vấu r 7,8, ren M7 × 7, đai ốc lục giác 10, trục Ø6 khía 18T dài 20, rãnh xẻ 1 × 8, 3 chân bước 5 dài tới 16,5 từ tâm); hốc chiết áp Ø17,4, rãnh chân rộng 16,5. FULL ASSEMBLE chưa Save
- 2026-12-15 — head (Claude desktop) — tay mimic v4: chặn cứng theo CAD tay lớn (tay lớn chạm J2 −128/+71, J3 ±110, J4 −29) → mimic dừng ở J2 −120/+68, J3 ±107, J4 −27; khoét 3 mm quanh chân chiết áp trên cả tầm quay; lỗ công tắc 19,3 × 13,3; rãnh dây J1 về hộp. FULL ASSEMBLE chưa Save
- 2026-12-14 — head (Claude desktop) — tay mimic v4: đế tròn Ø90 + hộp công tắc/giắc 8P, bỏ pulley và chân sao, khâu đặc, tay cầm trụ Ø18 × 30; J5 lệch +11 mm theo Z để cổ tay không chạm khâu 2; chốt chặn J4 ở −55°. Không va chạm, lắp/tháo được cả 5 khớp. FULL ASSEMBLE chưa Save
- 2026-12-14 — head (Claude desktop) — tay mimic v3 = tay lớn thu 1:2, 6 part (De, Joint 1–5), chiết áp bắt kiểu v2cd; rãnh trục song song hàng chân ở giữa hành trình (Vinh xác nhận). Tầm khớp như tay lớn: J2 −90…+70°, J3 ±90°, J4 −30…+90°. FULL ASSEMBLE chưa Save
- 2026-12-14 — head (Claude desktop) — tay mimic v2 làm lại theo cách bắt chiết áp của v2cd (gân khóa rãnh trục, rãnh vấu, ống ren làm ổ), không cắt trục; bo cạnh, vỏ tròn che chiết áp. Đã kiểm: không va chạm, 5 khớp lắp/tháo theo trục được, J2/J3 ±90°, J4 −55°…+120°. FULL ASSEMBLE chưa Save
- 2026-12-14 — head (Claude desktop) — thiết kế lại tay mimic v2 trong Fusion FULL ASSEMBLE (chưa Save): khớp đỡ 2 bên, công tắc trên đế, đế nặng. Trục chiết áp cắt còn 15,5 mm. Tầm khớp kiểm bằng hình học: J2, J3 ±90°, J4 −55°…+120°
- 2026-12-14 — head (Claude desktop) — mạch 2 theo bản Vinh vẽ (hinh/05, 06 v3: board 5×7 dọc, không tụ); dựng lại trong Fusion `hop` (chưa Save). Kênh ADS không đổi: #1 A3 J1 · A2 J2 · A1 J3 · A0 J4; #2 A3 J5 · A2 công tắc
- 2026-12-14 — head (Claude desktop) — Fusion (CHƯA Save, Vinh tự lưu): file `hop` thêm component `Mach 2 ADS1115 (tay master)` (mạch 45×55 tại x 98–143, z 60–115, cột M3 lỗ insert Ø4,4, không va chạm, cách hạ áp 1,5 mm); FULL ASSEMBLE thêm `Tay mimic (nua co)` tại z = 250 (L1 57,5 / L2 60 / đầu tay 58, 5 chiết áp WH148 ướm, công tắc, 5 khớp revolute, đế grounded, không va chạm)
- 2026-12-14 — head (Claude desktop) — đổi nút hút sang công tắc gạt 3 chân; 2 ADS trên mạch 2 trong hộp, cáp 8 sợi; sơ đồ hinh/03; J5 MG90S 180° đã mua; diode van đã xong
- 2026-12-14 — head (Claude desktop) — tay master làm nửa cỡ tay lớn
- 2026-12-14 — head (Claude desktop) — Vinh duyệt sửa B1, B2: ghi việc 3
- 2026-12-14 — head (Claude desktop) — chốt với Vinh: master là điều khiển chính, Xbox dự phòng không đổi; app tính góc; chép 1:1 cả J4; hút bằng công tắc (ban đầu là nút); J5 đổi sang 180°. Ghi việc 2, 4, 5
- 2026-12-14 — head (Claude desktop) — đưa context toàn dự án vào `docs/context/`, lập CONTEXT_INDEX (13 mâu thuẫn, 2 lỗi + 4 rủi ro code); ghi phần cứng master đã chốt (ADS1115)

- 2026-12-14 — coder — ghi: 72° tạm hoãn; master dùng chiết áp + 1 nút; danh sách câu hỏi cho head
- 2026-12-14 — coder — chốt quyết định mục 0, cổ tay app 90/150, xóa bản trình duyệt, thêm HANDOFF/CLAUDE.md
