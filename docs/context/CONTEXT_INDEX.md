# CONTEXT_INDEX: mục lục mọi nguồn thông tin của dự án tay máy

> Head agent (Claude Code desktop, thư mục `D:\Robot arm`) lập ngày 14/12/2026.
> Mỗi dòng: file · ai viết · nội dung chính · ngày. Khi có file mới, thêm dòng ở đây trước khi làm tiếp.
> Bảng mâu thuẫn ở cuối file: **chưa chốt** thì mọi agent phải hỏi Hai (Vinh), không tự chọn.

## 1. File trong `D:\Robot arm` (máy này)

| File | Ai viết | Nội dung chính | Ngày |
|---|---|---|---|
| `Tổng/PROJECT_CONTEXT_ROBOT_ARM.md` | Claude claude.ai (tổng hợp) | Toàn dự án: cơ khí, kích thước, mô-men, đầu hút, điện (cũ hơn file mạch), tay chủ bản ESP-NOW, gripper mới, kế hoạch đến 23/12, phân công | 14/12 sáng |
| `Tổng/robot_arm_context.zip` → `PROJECT_CONTEXT_ROBOT_ARM.md` | như trên | **Giống hệt** file ở trên | 14/12 |
| `Tổng/robot_arm_context.zip` → `BRIEF_BAO_CAO_TINH_TOAN.md` | Claude claude.ai | Brief cho bạn viết báo cáo: số liệu, công thức mô-men, giác hút, động học, chống lật, đai; các chỗ [HỎI HAI] | 14/12 |
| `Tổng/robot_arm_context.zip` → `PROMPT_CLAUDE_CODE.txt` | Claude claude.ai | Prompt khởi động Claude Code: đọc hết, CONTEXT_INDEX, bảng mâu thuẫn, CLAUDE.md; việc 1 = firmware **ESP-NOW** (đã cũ) | 14/12 sáng |
| `Tổng/robot_arm_context.zip` → `images/01…28` | Hai + Claude | 28 ảnh: tay thật, CAD, đầu hút, test hút, mạch đục lỗ, linh kiện, sơ đồ v4 **cũ** | 14/12 |
| `sơ đồ nối dây/MACH_DIEN_NOI_CHAN.md` | Claude claude.ai (agent mạch) | **Nguồn chuẩn về nối chân.** Bảng chân ESP32, net nguồn, quy tắc an toàn, tay chủ **2 × ADS1115 trên GPIO6/7** (đã chốt, bỏ ESP-NOW) | 14/12 chiều |
| `sơ đồ nối dây/MACH_DIEN_context.zip` → `MACH_DIEN_NOI_CHAN.md` | như trên | **Giống hệt** file ở trên | 14/12 |
| `sơ đồ nối dây/MACH_DIEN_context.zip` → `PROMPT_CLAUDE_CODE.md` | Claude claude.ai | Prompt khởi động: bảng nguồn chuẩn theo chủ đề, `docs/TRANG_THAI.md` 16 mục, đề xuất firmware 1 ESP32 | 14/12 chiều |
| `…/hinh/01_so_do_noi_chan.png` | agent mạch | Sơ đồ nối chân hiện tại (6,0 V, không cầu chì, J5 = G10, EN = GND) | 14/12 |
| `…/hinh/02_tuong_lai_tay_master_ADS1115.png` | agent mạch | Tay master 5 chiết áp + nút qua 2 × ADS1115 (0x48, 0x49), cáp 4 sợi; có công tắc hành trình J1 **tùy chọn ở G8** | 14/12 |
| `…/hinh/05_so_do_gop_v3.webp` | Vinh tự vẽ | **Sơ đồ gộp hiện hành**: hộp điều khiển với mạch 1 (ESP32) + mạch 2 (2 × ADS1115), tay chủ ngoài hộp, giắc JST 8P ở đế tay chủ. Thay cho 03, 04 | 14/12 |
| `…/hinh/06_mach2_tren_sau_v3.webp` | Vinh tự vẽ | **Mạch 2 hiện hành**: board 5×7 đặt dọc 18 cột × 24 hàng, mặt trên + mặt hàn; không tụ, không điện trở; 4 dây sang mạch 1 ở cột 17 hàng 0–3; cáp 8 sợi hàn ở hàng 19 cột 8–15 | 14/12 |
| `…/hinh/src/fusion_mach2.py` | head | Script Fusion dựng mạch 2 trong `hop` theo hình 06 v3 (xoay 180°, cáp hàng 19 ra khe vách phải) | 14/12 |
| `…/hinh/src/fusion_mimic_v4.py` | head | Script Fusion tay mimic v4: bản 1:2 gọn của tay lớn (đế tròn Ø90 + hộp công tắc lỗ 19,3 × 13,3 + cửa JST 8P, khâu đặc, tay cầm Ø18 × 30); 6 part De, Joint 1–5; chiết áp bắt kiểu v2cd; chốt chặn cứng sớm ~3° so với tay lớn (J2 −120/+68, J3 ±107, J4 −27); chừa 3 mm quanh chân chiết áp trên cả tầm quay; hàm check / sweep / assembly / limits | 15/12 |
| `…/hinh/07_gripper_thoi_v4.png`, `src/fusion_blow_gripper_v4.py` | head | **Gripper thổi v4 (chốt)**: hình ngoài + mặt cắt, script dựng 1 khối PETG. Script gọi thêm `_blow_v3`, `_petal_v3`, `_petal_tpu`, `_petal`, `_star`, `fusion_fillet_lib`, `_jamming_v5` (thư viện hàm, không phải bản dùng) | 24/12 |
| `…/hinh/08_gripper_ca_phe_v5.png`, `src/fusion_jamming_v5.py` | head | **Gripper bã cà phê v5 (chốt)**: lõi + vỏ ngoài, snap chồng snap; gọi thêm `fusion_jamming.py` | 24/12 |
| `Đề bài/DE_BAI_GAP_VAT.md` | Claude claude.ai | Đề bài: 5 vật, 2 khay, 2 mức (2 mm / 1 mm mỗi bên), tọa độ lỗ (tham số), độ cao, góc xoay cho phép | 14/12 |

## 2. Repo GitHub `justmangoou/robot-arm` (nhánh `main`, commit mới nhất `54258c4`, 14/12)

| File | Ai viết | Nội dung chính |
|---|---|---|
| `CLAUDE.md` | Vinh + Claude Code | Quy trình 2 vai: **head** (không sửa code) ↔ **coder**; bộ nhớ chung là `HANDOFF.md` |
| `HANDOFF.md` | Claude Code coder | Quyết định mục 0, phần cứng, cấu trúc code, lệnh serial, nút tay cầm, việc mở, 10 câu hỏi về tay master (mục 7) |
| `README.md` | coder | Chân, nguồn (**12 V 15 A, buck 5,5 V**), lệnh serial (tiếng Anh) |
| `include/`, `src/`, `lib/arm-math/` | Tuấn + Vinh/Claude | Firmware PlatformIO: servo ramp + stream `JS`, đế open-loop nhớ góc trong flash, J5 servo **360°** lệnh `R`, bơm `U1/U0` |
| `tools/armapp/*` | Vinh/Claude | App PC PySide6: tay cầm Xbox → IK → lệnh serial 50 Hz; dạy-và-phát-lại gắp đặt (`autopick.py`) |
| `settings.json` | app (Vinh) | Hiệu chỉnh tay thật: upright, trim cổ tay, L4 = 114,5, 1 điểm gắp/đặt mẫu cho trụ |
| `schematics/wiring.png`, `schematics/board/*` | KiCad 28/11 | **Cũ**: AS5600, cầu chì 10 A, 5,5 V, EN = GPIO10, J5 = GPIO4 |

## 3. Mâu thuẫn (CHƯA CHỐT: hỏi Hai/Vinh)

| # | Vấn đề | Nguồn A nói | Nguồn B nói | Head đề xuất |
|---|---|---|---|---|
| M1 | Servo J5 | Context, đề bài: MG90S thường, xoay đúng góc θ5 (±3,9° tam giác) | Repo: **MG90S 360°** quay liên tục, chỉ lệnh tốc độ `R`, không biết góc | **ĐÃ CHỐT 14/12: đổi sang MG90S 180°** (HANDOFF việc 4) |
| M2 | Tay master đọc ở đâu | PROJECT_CONTEXT: ESP32 thứ 2 + ESP-NOW | MACH_DIEN (mới nhất): 2 × ADS1115 trên GPIO6/7; HANDOFF: board riêng → PC → app | **ĐÃ CHỐT 14/12: ADS1115 trên GPIO6/7, ESP32 gửi số đo, app tính** (HANDOFF việc 2, 5) |
| M3 | Cách điều khiển chính khi thi | Context: tay chủ chính, Xbox dự phòng | HANDOFF: Xbox chính, master là bước tiếp theo | **ĐÃ CHỐT 14/12: master chính, Xbox dự phòng, không đổi Xbox** |
| M4 | Điện áp servo | Context, MACH_DIEN: XL4016 = 6,0 V | Repo README, KiCad: 5,5 V | Đo thực tế rồi ghi 1 số |
| M5 | Nguồn, cầu chì | 12 V 10 A, không cầu chì | README/KiCad: 12 V 15 A, cầu chì 10 A | Đọc nhãn nguồn |
| M6 | Gốc J1 khi bật | Context: vị trí lúc bật = 0 (căn vạch dấu) | Firmware: **nhớ góc trong flash**, bật lại đi tiếp từ góc cũ; `Z` đặt 0 | Với master 1:1: căn vạch dấu + `Z` mỗi lần bật |
| M7 | Diode | MACH_DIEN: diode bơm đã hàn | HANDOFF: "dây van và diode bảo vệ" chưa xong; KiCad có diode cho cả van | **ĐÃ XONG 14/12: diode đủ cả (Vinh)** |
| M8 | Tụ C2 | 1000 µF 16 V | KiCad: 2200 µF | Nhỏ, ghi đúng cái đang hàn |
| M9 | Công cụ nạp | Prompt: arduino-cli | Repo: PlatformIO (pioarduino). Máy này chưa có cả hai | Dùng PlatformIO như repo |
| M10 | Công tắc hành trình J1 | Context/MACH_DIEN: không homing | Hình 02: công tắc tùy chọn ở **G8** (chân strapping + LED) | Bỏ, hoặc chọn chân khác |
| M11 | Servo MG90S đã cháy | Context: chưa rõ đã thay | HANDOFF: cổ tay đã thay con mới | **14/12: đã mua MG90S 180° cho J5** |
| M12 | L4 (trục J4 → miệng giác) | Context ≈ 115; **Vinh 14/12: adapter thay nhanh làm gripper dài thêm 12 mm** → 103,5 + 12 = 115,5 | App/settings: 114,5 (“dài thêm 11 mm”) | Đo lại trên tay thật rồi sửa ô L4 trong app; mỗi gripper một L4 riêng (chỉ ảnh hưởng chế độ Xbox/autopick và tính mô-men J4, không ảnh hưởng chép góc 1:1) |
| M13 | Tuấn | Context: nhóm 3 người, bạn thứ 3 code tiếp | HANDOFF: "tay máy dùng chung với Tuấn" (chủ repo) | Hỏi Tuấn là ai |
| M14 | Sơ đồ gộp (agent claude.ai, ảnh Vinh gửi 14/12) | Van thường thông, cần MOSFET riêng; ADS trong đế master, cáp 4 sợi, nút + 10 kΩ | Đã chốt: van song song bơm trên 1 MOSFET; **ADS trong hộp (mạch 2), cáp 8 sợi**, công tắc 3 chân | **ĐÃ CHỐT 14/12** theo cột bên phải; sơ đồ đúng: `hinh/03_mach_tay_master_v2.png` |

## 4. Lỗi code đã xác nhận (review 14/12, chưa sửa)

| # | Chỗ | Lỗi | Hậu quả |
|---|---|---|---|
| B1 | `src/servo_joints.cpp:338-341` | Dừng trong chế độ stream `JS` không gọi `arrived()` → góc không lưu flash | Bật lại, servo nhảy về góc cũ ở tốc độ tối đa |
| B2 | `src/console.cpp:132` (và `SETHOME` ~172) | `DB 1.5` bị hiểu là servo 1, giá trị 0,5 | Chỉ khi gõ tay; app không bị |
| R1 | `servo_joints.cpp` lưu NVS | Ghi flash làm khựng `stepper.run()` vài–vài chục ms | Đế khựng, có thể mất bước |
| R2 | `main_window.py:1878` | Nút jog gửi `B ±175`, chờ lệnh dừng khi nhả | App treo/rút USB → đế chạy tới giới hạn |
| R3 | `link.py:47` | Không có `write_timeout`, gửi trên luồng giao diện | Board treo → app treo, cả nút DỪNG |
| R4 | GPIO20/21 = UART0 | Lúc reset DIR nhấp nháy, STEP lơ lửng, TMC luôn bật | Đế có thể giật khi reset; nên thêm điện trở kéo xuống STEP |
