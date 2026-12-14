# HANDOFF: robot-arm (5 trục, ESP32-C3) — tình trạng code

> File này là "bộ nhớ chung" giữa Claude Code **head** (lên kế hoạch, trao đổi với Vinh) và Claude Code **coder** (sửa code). Quy trình ở `CLAUDE.md`. Head ghi vào mục 0 và 7; coder cập nhật mục 1, 4, 5, 7, 8 sau mỗi việc.

## 0. Quyết định đã chốt (2026-12-14)

- **Bài thi:** 5 phút. Điều khiển **tay (tay cầm Xbox)**. Hướng tiếp theo: một **tay máy nhỏ "master" để tay máy này bắt chước (mimic)**.
- **Một người làm cả firmware lẫn app: Vinh.** Chỉ có **một** tay máy, dùng chung với Tuấn.
- **`settings.json`** (hiệu chỉnh của tay máy thật) giữ trong repo; **chỉ Vinh commit file này**.
- **Tốc độ đế:** giữ như hiện tại. Đang hút thì ×0,5. Chế độ chậm của tay cầm (giữ LT) vẫn giữ nguyên.
- **Cổ tay:** theo thông số mới nhất của Tuấn (90 °/s, 150 °/s²); app đã khớp theo.
- **Đế:** không encoder, không công tắc mốc. Đặt 0 bằng cách xoay đế thẳng vạch kẻ rồi `Z` (hoặc nút "Đặt 0 tại đây"). Cần xoay **đúng 1/5 vòng (72°)**: 72° = 1600 bước, số nguyên, không sai số làm tròn (khi `BSCALE` = 1).
- **Xoay đế 72°:** Vinh **chưa quyết** có cần hay bấm bằng gì. Chưa làm gì cho tới khi Vinh chốt.
- **Tay máy master (mimic):** đo góc khớp bằng **chiết áp (biến trở xoay)**, thêm **một nút bấm** để hút/nhả. Các chi tiết khác chưa chốt (xem mục 7).
- **Bản điều khiển trình duyệt** (`arm_control.html`, `arm_bridge.py`) đã xóa; chỉ dùng app Python.
- **Không cần giả lập/test** trong repo lúc này.
- **Context toàn dự án** (cơ khí, mạch, đề bài, brief báo cáo, ảnh) nằm ở `docs/context/`. Mục lục + bảng mâu thuẫn + lỗi code đã review: `docs/context/CONTEXT_INDEX.md`. Nguồn chuẩn theo chủ đề: nối chân → `MACH_DIEN_NOI_CHAN.md`; cơ khí/kế hoạch → `PROJECT_CONTEXT_ROBOT_ARM.md`; vật/khay → `DE_BAI_GAP_VAT.md`; báo cáo → `BRIEF_BAO_CAO_TINH_TOAN.md`. Chỗ context khác code: **code + mục 0 này đúng hơn**, trừ các mục ghi "CHƯA CHỐT" trong CONTEXT_INDEX mục 3 (hỏi Vinh).
- **Phần cứng tay master đã chốt trong `MACH_DIEN_NOI_CHAN.md` mục 6:** 2 × ADS1115 (0x48, 0x49) trên I2C GPIO6 (SDA) / GPIO7 (SCL) của chính ESP32 này, cáp 4 sợi. Không dùng ESP32 thứ hai, không ESP-NOW. Câu 2 ở mục 7 vì vậy đã có lời đáp về phần cứng; còn lại là đọc trong firmware hay app tính (chưa chốt).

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
| J5 xoay đầu hút (S3) | **MG90S 360° (quay liên tục)** | 10 |
| Bơm + van 3/2 | một module HW-517 | 5 |

- Board: ESP32-C3 SuperMini, serial qua USB CDC 115200.
- Nguồn: 12 V cho TMC2208; buck XL4016 5,5 V cho servo, bơm, van.
- GPIO6/7 (trước là AS5600) giờ để trống.
- Hình học (mm): H 103, L1 115, L2 120, **L4 114,5** (từ trục cổ tay đến mặt núm hút; đầu hút được làm dài thêm 11 mm). `TOOL_OFFSET` 90°.

## 3. Cấu trúc code

### Firmware (PlatformIO, Arduino) — `include/`, `src/`, `lib/arm-math/`

| File | Việc |
|---|---|
| `include/config.h` | **Mọi thông số cần chỉnh**, chia 5 mục: chân, bảng servo, J5 360°, motor đế, chậm khi đang hút. Đầu file có bảng những gì đổi được bằng lệnh console mà không cần nạp lại. |
| `servo_joints.*` | Ramp hình thang, stream `JS` có feed-forward và bù vùng chết (DB), wake từng servo cách nhau 700 ms, lưu flash khi đứng yên 1 s, limits `LIM`, pose `SETHOME`/`SETREACH`, `OFF [n]`, J5 `spin()`, `setCarry()` |
| `base_axis.*` | AccelStepper open loop; lưu góc đế vào flash sau khi đứng yên 1 s (khởi động lại vẫn nhớ); `Z`, `BSPEED`, `BSCALE`, `BFIX`; `setCarry()` |
| `console.*` | Lệnh serial |
| `suction.*` | Bơm/van |

**Lệnh serial chính:**
- Chuyển động: `B <deg>` · `S0..S2 <deg>` · `J a b c` (đồng bộ) · `JS a:v b:v c:v` (stream từ tay cầm, `v` = tốc độ deg/s)
- J5: `R <pct>` quay -100..100 %, `0` = dừng; tự dừng nếu 0,4 s không có `R` mới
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
- J5 không bao giờ nhận lệnh góc (S3, J, JS, H, REACH đều bỏ qua J5).

### App PC (Python 3.12 + PySide6) — `tools/`

| File | Việc |
|---|---|
| `tools/arm_app.py` | Chạy app (`python tools/arm_app.py`). Đóng app trước khi nạp firmware (cổng serial). |
| `armapp/main_window.py` (~2400 dòng) | Toàn bộ UI, xử lý tay cầm (`_pad_tick` 50 Hz), đường đi thẳng đứng, preset độ cao, RT hạ nhanh, đọc phản hồi board (`RE`) |
| `armapp/kinematics.py` | Hình học, `chain`, `tool_dir` (= a1+a2+a3+90; 180 = chúi thẳng xuống), `ik_exact`, `solve_ik`, `workspace`, `default_pose`. `L4` đọc lúc chạy (là setting). |
| `armapp/autopick.py` | Dạy và chạy lại gắp-đặt 5 vật (`tru`, `vuong`, `luc`, `tam`, `trung`) |
| `armapp/gamepad.py`, `link.py`, `views.py`, `theme.py`, `settings.py` | Tay cầm Xbox, serial, hình mô phỏng, giao diện, cài đặt |
| `settings.json` (gốc repo) | **Cài đặt + hiệu chỉnh của tay máy thật** (từ `ec83e8d`; trước đó ở `%APPDATA%\robot-arm\settings.json`) |

**Hiệu chỉnh trong app:**
- `upright` là góc servo khi tay dựng đứng (từ SETHOME).
- `trim` + `wrist_cal` là bù cổ tay theo tư thế (chỉnh bằng D-pad ↑/↓).
- `flip` đảo chiều.
- `safe_pose`.

**Tay cầm Xbox:**

| Nút | Việc |
|---|---|
| Cần trái | Ra/vào, lên/xuống; đầu hút luôn song song mặt đất |
| Cần phải ↔ | Xoay đế |
| RT | Hạ 18 mm thật nhanh, vẫn song song |
| LB / RB | Giữ để xoay J5, thả là dừng |
| LT (giữ) | Chế độ chậm; ra/vào sẽ tự nhấc `hop_mm` |
| A / B | Hút / nhả |
| Y / X (giữ) | Đi thẳng lên / xuống, mượt |
| D-pad ↑ / ↓ | Hiệu chỉnh đầu hút thẳng đứng |
| D-pad ← | Home; sau đó vẩy cần trái xuống là về vị trí an toàn |
| D-pad → | Về vị trí an toàn |
| Menu | Tư thế Mặc định |
| View | DỪNG tất cả |
| Bấm cần trái / phải | Độ cao preset 1 / 2 |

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
   - Firmware: đế ×0,5 (`kCarryBaseSpeed`), servo ×0,9 (`kCarryServoSpeed`).
   - App: cùng hệ số (`CARRY_BASE`, `CARRY_ARM` trong `main_window.py`) cho tay cầm, Y/X, gắp-đặt.
   - Giả lập: đế 40,5 → ~20 °/s, đầu hút 20,2 → 17,7 mm/s.
9. **Tuan (`ec83e8d`):**
   - Settings chuyển vào repo.
   - Hàng nút J5 trong app; J5 bị ẩn khỏi slider và limits.
   - Firmware cổ tay: speed 120 → 90, accel 300 → 150.
   - Platform đổi sang pioarduino.
10. **Sau khi chốt quyết định (mục 0):**
   - App `SERVO_LIMITS["wrist"]` 120/300 → 90/150, khớp `config.h`.
   - Xóa `tools/arm_control.html`, `tools/arm_bridge.py`, task VS Code "Arm control", các comment nhắc tới chúng.
   - Thêm `HANDOFF.md` và `CLAUDE.md` (quy trình head ↔ coder).

## 5. Việc còn mở và rủi ro

- **Hệ số "chậm khi hút" bị lặp** ở 2 nơi (`config.h` và `main_window.py`). Đổi một bên phải đổi bên kia.
- **`settings.json`:** Tuấn chạy app cũng ghi vào file này. Nếu máy Tuấn sửa nó thì Tuấn đừng commit; `git checkout settings.json` trước khi pull.
- **72° chính xác** chỉ đúng khi `BSCALE` = 1. Nếu ai đó đã chạy `BFIX`/`BSCALE`, kiểm tra bằng lệnh `BSCALE` (phải in 22.22 steps/deg).
- **Đế open loop:** mất bước (kẹt, sụt 12 V) thì board không biết. Sửa bằng cách xoay về vạch 0 rồi `Z`.
- **Servo cổ tay mới:** chưa làm bước ①② hiệu chỉnh trong ô đổi servo (`upright.wrist` vẫn 47,3).
- **Phần cứng chưa xong từ trước:**
  - Dây van và diode bảo vệ.
  - Vai/khuỷu có rơ khoảng 5°. Hướng xử lý: tăng `DB` cho S0/S1, siết cơ khí.
- **Tài liệu cũ:** `schematics/` vẫn vẽ AS5600.
- **Chưa có test trong repo** (đã chốt: chưa cần).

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
| 2 | Tay máy master để mimic: chiết áp + 1 nút hút/nhả | cần head chốt với Vinh | Xem câu hỏi bên dưới. Phần cứng: 2 × ADS1115 trên GPIO6/7 (xem mục 0) |
| 3 | Sửa lỗi review 14/12 (`CONTEXT_INDEX.md` mục 4: B1 không lưu góc sau stream `JS`; B2 `DB`/`SETHOME` đọc `1.5` thành n=1) | **chờ Vinh duyệt**, chưa làm | Coder không làm tới khi head ghi lại thành việc đủ chi tiết |

**Câu hỏi head cần chốt với Vinh cho việc 2 (tay master):**

1. Master có mấy khớp đo? Đế, vai, khuỷu, cổ tay (4 chiết áp)? Hay bỏ cổ tay và để app tự giữ đầu hút song song mặt đất như khi dùng tay cầm?
2. Chiết áp đọc bằng gì: một board riêng (ESP32/Arduino) gửi số lên PC qua USB, hay cắm thẳng vào ESP32-C3 của tay máy? Trên ESP32-C3, ADC chỉ có ở GPIO0-4; GPIO0, 1, 3 đã dùng cho servo, nên chỉ còn GPIO2 và GPIO4, không đủ cho 4 chiết áp. Vì vậy **board riêng → PC → app** có vẻ hợp lý nhất. Cần xác nhận.
3. Kiểu bắt chước: **theo góc khớp** (khớp master = khớp tay máy, master phải cùng tỷ lệ hình học) hay **theo vị trí đầu** (đổi sang x/z rồi giải IK)?
4. Hiệu chỉnh: mỗi chiết áp cần 2 điểm (giá trị ADC ↔ góc). Làm bằng nút "ghi điểm" trong app?
5. An toàn: khi vừa bật master mà góc lệch xa tay máy, tay máy sẽ đi từ từ tới, hay đứng chờ cho tới khi master được xoay về khớp góc? Có nút tạm dừng bắt chước không?
6. Lọc nhiễu và tốc độ: chiết áp rung số. Cần lọc + giới hạn tốc độ (vẫn giữ chậm khi đang hút: đế ×0,5, servo ×0,9).
7. Nút hút/nhả: bấm một lần là đổi trạng thái, hay giữ để hút, thả để nhả?
8. Tay cầm Xbox vẫn dùng song song không? Nếu có thì ai ưu tiên khi cả hai cùng điều khiển?
9. J5 (xoay đầu hút, servo 360°): master có điều khiển không? Nếu có thì bằng gì?
10. Hạn chót: master cần chạy được trước buổi thi 5 phút, hay đó là bước sau?

## 8. Nhật ký (mới nhất ở trên; mỗi dòng: ngày — ai — việc — commit)

- 2026-12-14 — head (Claude desktop) — đưa context toàn dự án vào `docs/context/`, lập CONTEXT_INDEX (13 mâu thuẫn, 2 lỗi + 4 rủi ro code); ghi phần cứng master đã chốt (ADS1115)

- 2026-12-14 — coder — ghi: 72° tạm hoãn; master dùng chiết áp + 1 nút; danh sách câu hỏi cho head
- 2026-12-14 — coder — chốt quyết định mục 0, cổ tay app 90/150, xóa bản trình duyệt, thêm HANDOFF/CLAUDE.md
