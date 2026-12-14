# ROBOT ARM: CONTEXT TOÀN BỘ DỰ ÁN (bàn giao cho Claude Code)

> Cập nhật: 14/12/2026. Tổng hợp từ các buổi làm việc với Claude (claude.ai) từ 10/2026 đến nay, kèm câu trả lời của Hai cho các câu hỏi rà soát cùng ngày.
> Chỗ đánh dấu **[KIỂM TRA LẠI]** là thông tin có thể đã cũ, hoặc hai nguồn nói khác nhau: hỏi Hai trước khi dựa vào.
> **Đọc kèm `DE_BAI_GAP_VAT.md`**: chi tiết 5 vật, 2 khay, 2 mức độ, tọa độ lỗ, góc xoay cho phép.
> Thông tin về code tay cầm XBOX đã chạy sẽ do một agent khác bổ sung sau.

---

## 0. Về người làm và cách làm việc

- **Hai (Vinh)**, trưởng nhóm. Mạnh **thiết kế 3D (Fusion 360 student), cơ khí, in 3D (Bambu Lab P1S)**. **Còn yếu code và điện tử**: giải thích ngắn gọn, dễ hiểu, dùng ví dụ trên chính phần cứng của dự án.
- Trả lời **tiếng Việt**. Thuật ngữ kỹ thuật giữ tiếng Anh khi cần. Máy tính của Hai cài Windows tiếng Anh, nên khi hướng dẫn từng bước thì ghi tên menu, nút bấm bằng tiếng Anh.
- Thích câu trả lời **ngắn, thực dụng, có bảng, có số cụ thể** (kích thước, tọa độ, giá trị copy được ngay). Code không chèn bình luận lan man.
- **Slide thuyết trình**:
  - Hai gửi slide mẫu (bố cục, màu nền) trước; thiết kế bám theo mẫu đó.
  - Mỗi phần mở bằng **1 câu hỏi, đứng riêng 1 slide, chữ to**; slide sau giải thích ngắn gọn.
  - Template đang dùng: font Barlow SemiCondensed Bold + Work Sans, màu navy #3A5F7D.
- **Quy tắc khi sửa file Fusion** (Hai đã chốt):
  1. Ưu tiên **thêm component mới**, không sửa sketch/body có sẵn trừ khi Hai yêu cầu rõ.
  2. **Không tự Save**: Hai tự kiểm tra rồi tự lưu.
  3. Kiểm tra bằng dữ liệu thật trong file (thể tích, va chạm, tọa độ), không đoán.
- Kết quả là phép chia thì ghi dạng **phân số** (kèm số thập phân).

---

## 1. Đề bài và mục tiêu

- Môn **Cơ cấu chấp hành trong robot**, dự án 13 tuần, làm theo nhóm.
- **Đề của thầy:**
  - Tay gắp với tới **20 cm**, vật **50 g**.
  - Đưa vật từ **A sang B**, **xoay đúng chiều để thả lọt lỗ**.
  - Không bắt buộc tự động; tự động thì **được cộng điểm**.
- **Đề chi tiết (12/2026)**, xem đầy đủ trong `DE_BAI_GAP_VAT.md`:
  - Chuyển **5 vật** (trụ Ø25, vuông 25, lục giác 25, tam giác cạnh 30, đều cao 50; trứng Ø49,21 × 71,43). Đi từ **khay thấp (cao 15 mm)** sang **khay cao (cao 30 mm)**.
  - Khay 210 × 50 mm, cố định, không được đổi. Khay thi **do thầy phát**, nên tọa độ lỗ phải là tham số, đo lại trên khay thật.
  - **Hai mức ở khay cao:** thường (mọi nhóm phải qua) lỗ rộng hơn vật **2 mm mỗi bên**; khó **1 mm mỗi bên**. Ổ trứng 1 mm/bên ở cả hai mức.
  - **Nhóm nhắm CẢ mức khó.** Ở mức khó, tam giác chỉ được lệch góc ±3,9°, vuông ±4,8°, lệch vị trí khoảng ±1 mm.
- **Hạn chót: demo cuối kỳ khoảng 23/12/2026** (tính từ 14/12 là còn khoảng 9 ngày).
- **Thầy chấm:**
  - Demo trực tiếp.
  - Báo cáo: **quan trọng nhất là giải thích được các tính toán cơ học, vật lý.**
  - Slide: Hai trình bày theo hướng của mình, **demo tất cả các gripper đã làm**.
  - **Không cần trình bày code.**
- **Chiến lược gripper:** **giác hút là chính cho cả 5 vật**, kể cả trứng (hút đỉnh trứng). Các gripper khác (jamming, origami, bạch tuộc) **chỉ để demo**; chỉ dùng vào bài khi thật sự bí.
- Ngân sách ban đầu **1,5 triệu VND**. Linh kiện mua ở lkcg.vn / Linh Kiện Cầu Giấy. In bằng **PETG**.
- Hai định trình diễn trực tiếp giác hút nâng 55 g, 300 g, 600 g.

---

## 2. Kết cấu cơ khí (tình trạng hiện tại)

### 2.1 Bậc tự do và động cơ

| Khớp | Chức năng | Động cơ | Ghi chú |
|---|---|---|---|
| J1 | Xoay đế | NEMA 17 (17HS3401S, 28 N·cm) + đai GT2 | Tỉ số 1 : 5 (puly 20T → 100T) |
| J2 | Vai | **Servo 20 kg (kiểu DS3218)** | Thay MG996R vì MG996R rung, giật khi có tải |
| J3 | Khuỷu | MG996R | |
| J4 | Cổ tay (gập) | MG90S | Giữ giác thẳng đứng |
| J5 | Xoay giác (end effector) | MG90S | Định hướng vật để thả lọt lỗ |

→ Tay **5 bậc tự do**: 4 khớp định vị/định hướng + 1 khớp xoay đầu.

### 2.2 Kích thước (đo từ bản vẽ 2D và file Fusion)

- **H = 103 mm**: từ mặt bàn đến trục vai J2. (Có tài liệu cũ ghi 112 mm.) **[KIỂM TRA LẠI]**
- **L1 = 115 mm**: J2 → J3. Hai đo thực tế; bản cũ ghi 120 mm, đã sửa.
- **L2 = 120 mm**: J3 → J4.
- **L4**: từ trục J4 đến miệng giác.
  - Bản đầu hút cũ: **≈ 103,5 mm**.
  - Sau khi thêm adapter multiboard + snap: **≈ 115 mm**.
- Tầm với L1 + L2 = 235 mm. Vùng chết ở tâm chỉ bán kính L2 − L1 = 5 mm.
- Trục J5 trong Fusion: **Y = 342 mm, Z ≈ 0,1 mm**, hướng theo trục X. Mặt horn J5 ở X ≈ 64,05 mm.

### 2.3 Động học ngược (closed-form)

Đặt r là khoảng cách ngang tới cổ tay, z là độ cao cổ tay so với trục vai.

```
θ1 = atan2(y, x)
D  = (r² + z² − L1² − L2²) / (2·L1·L2)
θ3 = atan2(−√(1 − D²), D)
θ2 = atan2(z, r) − atan2(L2·sin θ3, L1 + L2·cos θ3)
θ4 = −90° − θ2 − θ3          (giữ giác thẳng đứng)
θ5 = góc vật cần xoay
```

Với tay chủ (master–slave) thì **không cần IK**: chép thẳng góc từng khớp.

### 2.4 Khối lượng (Hai cân 12/2026)

| Phần | Khối lượng |
|---|---|
| Đế + khâu J1 (cố định) | 460 g |
| Cả cánh tay từ horn servo 20 kg trở lên | 181 g |
| Từ J3 trở lên (bỏ khâu 2 + MG996R) | 93 g |
| Từ J4 trở lên | 46 g |
| Đầu hút | 9 g |
| Khâu J2 + MG996R (cân riêng) | 89 g |
| Khâu J3 + MG90S | 46 g |
| Khâu J4 + MG90S | 36 g |

Kiểm tra chéo: 89 + 46 + 36 + 9 = 180 ≈ 181 g. Các lần cân lệch nhau dưới 1 g, số liệu tin được.

### 2.5 Mô-men (tay duỗi ngang, vật 50 g)

Quy ước: P3 = 89 g đặt tại J3; P4 = 46 g đặt tại J4; P5 = 36 g (cổ tay + servo J5); Pv = 59 g (đầu hút 9 g + vật 50 g). Dồn trọng lượng về khớp có servo, nên kết quả hơi dư, nghiêng về an toàn.

| Khớp | Công thức | Mô-men cần | Động cơ | % sức | Vật tối đa ở tầm xa nhất |
|---|---|---|---|---|---|
| J2 | P3·L1 + (P4+P5+Pv)·(L1+L2) | 4,3 kg·cm | 20 kg·cm | 22% (MG996R cũ: 39%) | ≈ 720 g |
| J3 | (P4+P5+Pv)·L2 | 1,7 kg·cm | 11 kg·cm | 15% | ≈ 830 g |
| J4 | P5·4,5 + Pv·L4 (giác nằm ngang) | 0,8–0,85 kg·cm | 2,2 kg·cm | 35–38% | ≈ 190 g |
| J5 | quay quanh trục đứng | ≈ 0 | MG90S | ≈ 0% | |
| J1 | tăng tốc 10,5 rad/s² | ≈ 1 kg·cm | 14,3 kg·cm (qua đai) | 7% | |

### 2.6 Chống lật đế

- Đế có **5 chân rời** (component "CHAN ROI x4"), đầu chân cách tâm **R ≈ 129 mm**.
- Hướng yếu nhất là tay chĩa vào **giữa 2 chân**: cạnh lật cách tâm R·cos36° ≈ 104 mm.
- Tay duỗi hết với vật 50 g: mô-men giữ 4,8 kg·cm, mô-men lật 1,9 kg·cm, **hệ số an toàn ≈ 2,5**.
- **Giới hạn khi tay duỗi hết cỡ:** khoảng **270 g** (chĩa giữa 2 chân) hoặc **480 g** (chĩa thẳng 1 chân).
- → Demo 300 g / 600 g thì **phải** đặt vật gần đế (12–15 cm), chĩa thẳng 1 chân, đi chậm, kẹp hoặc đè đế.

### 2.7 Khớp đế J1

- **Đai GT2 dài 280 mm**, bản 6 mm. Puly 20T trên NEMA 17, puly 100T là bàn xoay. Khoảng cách tâm ≈ 75,7 mm.
- Độ phân giải đầu ra:
  - Full step 1,8° → đế quay 0,36° mỗi bước (200 × 5 = 1000 bước mỗi vòng đế).
  - Microstep 1/8 → 8000 bước mỗi vòng đế (0,045°/bước).
- **2 ổ bi ép đai** (3×9×5) ép đai từ hai phía: tăng lực căng và góc ôm trên puly 20T, chống trượt răng.
- **Ổ bi lớn 607ZZ (7×19×6) ở giữa:** định tâm, chịu lực kéo ngang của đai.
- **6 ổ bi 3×9×5 trục ngang quanh vành:** bàn xoay lăn trên đó, chịu trọng lượng và mô-men lật (≈ 0,42 N·m).
- Vít trục xuyên ổ bi lớn, khóa bằng đai ốc. Đai ốc mang nam châm cho AS5600.
- **Vì sao chọn đai, không chọn hộp số** (theo video How To Mechatronics, YouTube 3/2025, so sánh bộ truyền in 3D):

  | Bộ truyền | Mô-men | Hiệu suất | Độ rơ ban đầu | Độ rơ sau thử bền |
  |---|---|---|---|---|
  | Cycloid | 180 N·cm | 66% | 60′ | 180′+ |
  | Hành tinh | 350 N·cm | 90–95% | 30′ | 60′ |
  | **Đai GT2** | **360 N·cm** | **95%** | **25′** | **35′** |

  Thêm vào đó: đai nhẹ nhất, rẻ nhất, mòn thì căng lại được; động cơ đặt lệch nên tâm trục đế còn trống cho cảm biến.
- **AS5600** (encoder từ 12 bit, I2C 0x36):
  - Thiết kế khe nam châm 2 mm; bản in lỗi nên khe thành 4,4 mm (khuyến nghị 0,5–3 mm).
  - Hai có tự làm dụng cụ vặn nam châm từ dưới đế.
  - **Tháng 12/2026 Hai đã BỎ AS5600 khỏi J1.** Trên slide cũ còn nhắc AS5600, cần sửa.
- **Về gốc (homing) J1, không có cảm biến:** trước khi bật nguồn, Hai **xoay đế tay lớn và đế tay chủ sao cho vạch dấu của hai đế trùng nhau**. Firmware coi vị trí lúc khởi động là gốc. Điều khiển bằng tay nên chỉ cần vậy.
  - Rủi ro: stepper chạy vòng hở, nếu bị trượt bước thì hai tay lệch nhau và không tự sửa được. Cần giới hạn gia tốc và tốc độ J1, và có cách đặt lại gốc trong lúc chạy (ví dụ giữ nút 3 giây).

### 2.8 Đầu tay: giác hút và ngàm thay nhanh

**Giác:** **SP-15-2** (2 tầng xếp nếp, Ø15 mm, diện tích A = 1,77 cm²).
- Chọn 2 tầng vì nhún được vài mm, bù sai số độ cao khi điều khiển bằng tay, mà vẫn đủ vững khi xoay.
- 1 tầng không nhún. 3 tầng quá mềm, vật lắc khi xoay.

**Lịch sử đầu hút:**
- **Bản 1:** kênh Ø1,8 mm, đầu nối 90°, in 2 nửa dán keo → hút yếu.
- **Bản 2:** nới kênh lên Ø3,7–4 mm, vẫn 2 nửa dán keo → vẫn yếu.
- Phân tích vật lý: lỗ nhỏ chỉ làm sụt 11 Pa trên 40 000 Pa (0,03%), không phải nguyên nhân. **Mối keo rò khí, tương đương một lỗ Ø0,7 mm, làm mất khoảng 85% lực hút.**
- **Bản 3 (đang dùng)**, component "Dau hut J5 luon ong":
  - In **liền khối**. Ống silicone 3×5 mm luồn xuyên thân, uốn R10, cắm thẳng vào cổ giác.
  - Kín khí, hút mạnh.
- **Bài học:** kín khí quan trọng hơn kích thước lỗ; chi tiết dẫn khí phải in liền khối.

**Ngàm thay nhanh multiboard (làm 11–12/12/2026, trong file FULL ASSEMBLE):**
- **Horn J5 (MG90s_Horn:2)** đã chuyển sang component **Joint 4**, vẫn có khớp xoay "Revolute 8" với servo MG90s:3.
- **"Adapter multiboard J5"**: component mới, khóa cứng với horn (as-built joint "Rigid adapter-horn J5"):
  - Mặt bích Ø30, dày 5 mm, X từ 64,05 đến 69,05 mm.
  - Mặt sau: hốc ôm horn Ø12,4, sâu 1,3 mm; lỗ Ø4 ở tâm để luồn tô vít.
  - **2 lỗ vít Ø2,4 ở ±6,0 mm** (cách nhau 12 mm), mặt trước khoét **lõm Ø6, sâu 1,6 mm** cho đầu vít M2 chìm.
  - Mặt trước gắn **vòng connector multiboard** (bát giác, file "connector"), đúng tâm trục J5.
  - In: úp mặt bích xuống bàn in.
- **"Platform snap dau hut"**: component con nằm trong đầu hút:
  - Gồm **Blank Snap Standard** (multiboard) và **chốt tròn Ø15,04, cao 2 mm** nhô từ mặt đuôi snap.
  - Chốt cắm vào hốc Ø15,24, sâu 2,1 mm ở mặt sau đầu hút (hốc horn cũ). Hai **dán keo**: đầu hút cũ giữ nguyên, không in lại.
  - Snap ép khoảng 0,1–0,2 mm vào gờ khóa của vòng connector: đó là độ ép để bấm "tách".
  - In: úp đầu snap xuống bàn in, không cần support.
- **Cách dùng:** mỗi gripper mới chỉ cần gắn 1 miếng snap ở đuôi, rồi bấm vào adapter.

### 2.9 Hộp điều khiển

- Hộp in 3D đặt sau tay máy, chứa toàn bộ phần điện không gắn trên tay.
- File Fusion riêng "**hop**" (project Robot arm), trong FULL ASSEMBLE là occurrence "hop:1".
- Có model của nguồn tổ ong, hạ áp, PCB, MOSFET, bơm, van, kèm các vùng chiếm chỗ của dây (trong suốt, không được chồng nhau).
- Cổng bơm và van lòi ra ngoài hộp. Có vách ≥ 2 mm ngăn riêng nguồn tổ ong.

### 2.10 Quy ước in 3D của Hai (P1S)

- **Lắp ép chặt**: chốt vuông test thực tế, **0,03 mm mỗi bên** là vừa. 0,10–0,20 mm/bên đều quá lỏng.
- Một ghi chú khác ghi khe hở lắp ghép 0,15 mm. **[KIỂM TRA LẠI: tùy loại lắp]**
- **Insert đồng (heat-set) M3: lỗ Ø4,4 mm** (Hai chốt 14/12/2026; bỏ mọi số cũ Ø4,2 / Ø4,5). Sâu lỗ ≥ chiều dài insert + 1 mm.
- Insert M2×4×3,5: lỗ Ø3,2 (chưa test lại).
- Thiết kế để **không cần support**: slicer của Hai bật support khi góc nhỏ hơn 30°, nên vát 45° thay cho mặt chìa ngang.
- PETG: sấy nhựa trước khi in; độ dày thành là bội số của độ rộng đường in (0,42 mm với đầu phun 0,4).
- Tính bền: dùng cơ tính đã giảm cho nhựa in FDM, không dùng số mặc định của nhựa ép phun trong Fusion.

---

## 3. Điện tử

### 3.1 Linh kiện chính

- **Vi điều khiển: ESP32-C3 SuperMini.** Đã thay cho STM32 Blue Pill. Logic 3,3 V, nạp code qua USB-C.
- **ESP32 lấy nguồn 5 V qua USB-C từ máy tính.** Không dùng mạch hạ áp 5 V.
- **Nguồn tổ ong 12 V 10 A.**
- **XL4016** chỉnh ra **6,0 V** cho servo, bơm, van. Phải đo lại khi có tải.
- **TMC2208** lái NEMA 17:
  - VM nhận 12 V, có tụ C1 100 µF/35 V sát chân.
  - VIO nhận 3,3 V; MS1, MS2 nối GND.
  - **EN nối thẳng GND** (driver luôn bật, không dùng chân GPIO).
- **Module MOSFET HW-517** ("Module Công Tắc MOSFET Kép 15A"): 2 con D4184 song song trên cùng một đầu ra, kích được bằng 3,3 V.
  - Đặt ngoài mạch đục lỗ. Tín hiệu PWM từ GPIO 5, có nối GND chung.
  - Đóng cắt phía dây âm: tải nối **OUT+ / OUT−**, không nối dây âm của tải thẳng xuống GND.
- **Bơm màng mini 370, 6 V:** khoảng 0,4–0,55 A, chân không tối đa khoảng −40 đến −56 kPa.
- **Van điện từ 3/2, 6 V DC** (thay van 3,7 V cũ).
  - Có ghi chú cũ nói van này thường mở nên không dùng chung công tắc với bơm được. **Hai đã giải quyết xong (14/12):** **1 MOSFET chung cho bơm và van, bật là hút, tắt là nhả**, chạy bình thường.
- **Mạch đục lỗ 5×7 cm (24×18 lỗ):** chân linh kiện đưa ra các hàng header song song để cắm dây nối, giảm hàn.
  - Có cọc vít 12 V và 6 V, 6 chân GND.
  - Servo cắm ở góc trên trái, dây GND ở bên trái.
  - ESP32 ở góc dưới phải, cổng USB-C quay xuống.
- **Tụ C2 1000 µF** trên đường 6 V của servo.

### 3.2 Bảng chân ESP32-C3 (mới nhất) [KIỂM TRA LẠI trên mạch thật]

| GPIO | Chức năng |
|---|---|
| 0 | Servo J2 (20 kg) |
| 1 | Servo J3 (MG996R) |
| 3 | Servo J4 (MG90S) |
| **10** | Servo J5 (MG90S). **GPIO 4 đã CHÁY** nên J5 chuyển sang GPIO 10 |
| 20 | TMC2208 STEP |
| 21 | TMC2208 DIR |
| 5 | MOSFET HW-517 (bơm + van chung): HIGH = hút, LOW = nhả |
| 6, 7 | Trống (trước dùng cho AS5600, đã bỏ) |
| 2, 8, 9 | Tránh dùng (chân strapping lúc khởi động, LED) |

### 3.3 Bảo vệ và sự cố

- **2 con MG90S đã cháy** khi chuyển từ pin sang nguồn tổ ong. Dùng pin thì chạy bình thường.
- Nghi phạm, xếp theo khả năng:
  1. Đường 6 V bị quá áp (MG90S chịu tối đa 6 V).
  2. Servo bị kẹt cơ khí lâu (nguồn tổ ong cấp đủ dòng kẹt cho tới khi cháy).
  3. Bật nguồn 12 V trước khi ESP32 chạy, dây tín hiệu servo bị lơ lửng.
  4. Thiếu GND chung.
  5. Xung ngược từ bơm, van khi chưa có diode.
- **Quy trình bật an toàn:**
  1. Rút servo, đo đường +6V phải ra 5,8–6,0 V.
  2. Kiểm tra GND chung.
  3. **Cắm USB cho ESP32 chạy trước**, rồi mới bật 12 V.
  4. Code đưa servo về góc an toàn ngay khi khởi động, có **giới hạn min/max cho từng khớp**.
- **Diode 1N5819** (hoặc 1N4007) song song với bơm và với van, vạch trắng quay về phía +. Hai đã được khuyên mua; **chưa rõ đã lắp chưa**.
- **Cầu chì:** Claude khuyên dùng cầu chì ống 5×20 mm **T5A** (loại chậm) ngay sau cọc V+ của nguồn tổ ong. Ghi chú 12/2026 của Hai: "**không dùng cầu chì**". **[KIỂM TRA LẠI]**

### 3.4 Đường khí (đã chốt: van nằm giữa bơm và giác)

```
Giác SP-15-2 → (ống silicone 3×5, luồn trong đầu hút, dọc tay) → Van 3/2: cổng A
Van cổng P → cổng HÚT của bơm (núm bên hông bơm 370)
Van cổng R → để hở ra khí trời (nhả vật tức thì)
Bơm cổng XẢ (núm giữa) → để hở
```

- Tìm cổng van bằng cách **thổi thử** lúc có điện và lúc không có điện: cổng nào thông ở cả hai trạng thái là A.
- Đặt bơm và van **ở đế hoặc trong hộp**, không gắn lên tay cho nhẹ.
- **Không** để bơm chạy liên tục rồi chỉ đóng cắt van: bơm hút vào chỗ kín sẽ nóng và hỏng màng.

### 3.5 File sơ đồ đã có (Hai cần chép vào thư mục dự án)

- `So_do_noi_mach_v4.png`: sơ đồ nguyên lý mới nhất. Có cầu chì, MOSFET, diode; ESP32 cấp nguồn qua USB. Lưu ý: bản này còn **J5 ở GPIO 4** và AS5600, **cần cập nhật**.
- `So_do_di_day_mach_duc_lo_ESP32C3.png`: bố trí trên mạch đục lỗ.
- Bản cũ hơn: `1_so_do_noi_mach_v3.png`, `2_board_5x7_di_day_v3.png`, `So_do_mach_canh_tay_robot_v3.pdf`.

---

## 4. Điều khiển và phần mềm

### 4.1 Đã làm

- Đã test các linh kiện riêng lẻ: XL4016, bơm, các servo, AS5600 (đọc được ở 0x36).
- **Đã điều khiển cả tay bằng tay cầm XBOX**: kết cấu chạy khá ổn.
- Mẹo code ESP32-C3 (Arduino core 3.x) đã dùng:
  - `ledcAttach(pin, 50, 14)` + `ledcWrite()` để phát xung servo, không cần thư viện.
  - Độ rộng xung: 500–2400 µs cho MG90S, 500–2500 µs cho DS3218 và MG996R.
  - Chuyển động mượt bằng biên dạng cosin `(1 − cos(π·i/n)) / 2`; khi nhiều servo cùng chạy, cho tất cả về đích cùng lúc.
  - `Preferences` để lưu góc vào bộ nhớ không mất khi tắt nguồn.

### 4.2 Kế hoạch: điều khiển bằng TAY CHỦ (master–slave mimic)

**Phần cứng tay chủ:**
- Một tay nhỏ in 3D, **cùng tỉ lệ** với tay lớn (L1 : L2 ≈ 115 : 120), không cần cùng kích thước.
- **5 chiết áp WH148 B10K tuyến tính** (mua 7 con, 3.000đ/con). Phải là **B10K**, không phải A10K.
  - Cổ ren M7 bắt vào khâu này bằng đai ốc.
  - Trục 6 mm có khía cắm ép vào lỗ ở khâu kế tiếp, dung sai **0,03 mm mỗi bên**.
- **Một ESP32-C3 SuperMini riêng** cho tay chủ, vì ESP32 trên tay lớn đã hết chân ADC.
  - **5 chiết áp vào GPIO 0, 1, 2, 3, 4.** Đây là ADC1, đọc được cả khi ESP-NOW đang phát. **Không dùng GPIO 5** (ADC2, bị khóa khi có sóng).
  - Mỗi chiết áp: 2 chân ngoài vào 3V3 và GND, chân giữa vào GPIO. Hàn tụ **100 nF** giữa chân giữa và GND để lọc nhiễu.
- Nút bật/tắt hút: GPIO 10 hoặc chân khác, dùng `INPUT_PULLUP`.
- Nguồn tay chủ: cáp USB-C từ máy tính hoặc pin dự phòng.
- **Mua thêm:** ESP32-C3 SuperMini, nút nhấn, tụ 104, mạch đục lỗ nhỏ và header, dây mềm nhiều sợi. Thay 2 con MG90S đã cháy (lấy thêm 1 con dự phòng). Diode 1N5819 cho bơm và van.

**Luồng điều khiển (đã vẽ thành sơ đồ khối trong slide):**

```
Tay chủ (5 biến trở + nút)
  → ESP32 tay chủ: đọc ADC, lấy trung bình hoặc lọc, đổi sang góc
  → gửi qua ESP-NOW, khoảng 50 lần mỗi giây
  → ESP32 tay lớn
      → giới hạn tốc độ, giới hạn góc từng khớp
      → J1: tính số bước → TMC2208 → NEMA 17 → đai 1:5
            (vòng hở, vì đã bỏ AS5600; gốc là vạch dấu lúc bật nguồn)
      → J2–J5: PWM → servo (vòng kín nằm sẵn trong servo)
      → Bơm, van: GPIO → MOSFET (bật/tắt, vòng hở)
```

**Quyết định về độ chính xác (14/12):** Hai chọn **chỉ dùng tay chủ chép góc 1:1**, không thêm chế độ tinh chỉnh, không dùng XBOX chỉnh tinh, không tự động đoạn cuối. Hai sẽ tập điều khiển cho quen.
- Cần biết: run tay 1° ở J1 làm đầu giác lệch khoảng 3,5 mm ở tầm 20 cm, trong khi mức khó chỉ cho ±1 mm.
- Vì vậy firmware **phải lọc nhiễu ADC thật tốt**: lấy trung bình nhiều lần đọc, thêm vùng chết nhỏ, giới hạn tốc độ. Nếu không, tay lớn sẽ rung theo nhiễu.
- Nếu tập mà vẫn không đạt mức khó thì đề xuất lại phương án tinh chỉnh với Hai, đừng tự thêm.

**Hiệu chuẩn từng khớp:**
1. Ghi giá trị ADC ở 2 góc đã biết (ví dụ 0° và 90°).
2. Nội suy tuyến tính để đổi ADC sang góc servo.
3. Khớp nào quay ngược chiều thì đảo dấu.
4. Lưu hệ số vào `Preferences`.

**Ý tưởng cộng điểm "tự động":** ghi lại quỹ đạo lúc điều khiển bằng tay chủ, rồi phát lại (teach & replay). Đã bỏ khỏi slide nhưng có thể làm sau. Thiết kế cũ có 3 nút Ghi / Phát / Về gốc.

---

## 5. HƯỚNG ĐI TIẾP THEO: các gripper mới (đều bấm vào ngàm multiboard)

Nguyên tắc chung:
- Mỗi gripper gắn **1 miếng Blank Snap Standard** ở đuôi, bấm vào adapter J5.
- Dùng **chung bơm 370 và van 3/2**. Mỗi gripper có một đầu nối ống ở đuôi.
- Khối lượng gripper nên dưới khoảng **60 g**, để servo J4 (MG90S, đang dùng khoảng 35–38%) còn dư sức.
- Lưu ý chống lật đế (mục 2.6) khi vật nặng.

### 5.1 Jamming gripper (ưu tiên 1, Hai đã quyết làm)

- **Nguyên lý:** một túi màng đàn hồi chứa hạt. Hạt đang lỏng thì túi mềm, ôm theo hình vật. Hút chân không thì hạt ép chặt vào nhau, túi cứng lại và kẹp vật. Tham khảo: Brown et al., *Universal robotic gripper based on the jamming of granular material*, PNAS 2010.
- **Màng:** Hai đang tìm vật liệu **thật dai và đủ to**. Ứng viên: bóng đấm (punch balloon) cao su latex, bóng bay loại dày, găng cao su nitrile dày, màng silicone đổ khuôn.
- **Hạt:** bột cà phê xay (cách làm kinh điển), hạt nhựa nhỏ, cát mịn. Đổ khoảng 1/2 đến 2/3 thể tích túi.
- **BẮT BUỘC có lưới lọc** (vải, bông, lưới inox mịn) ở cổng hút, nếu không hạt sẽ bị hút vào làm hỏng bơm.
- **Thân in 3D:** cổ tròn kẹp miệng túi (vòng siết hoặc dây rút), đầu nối ống, snap multiboard ở đuôi.
- **Thao tác gắp:** ấn túi trùm lên vật (J2, J3 đẩy xuống), bật hút, nhấc lên. Vật nên nhỏ hơn khoảng 75% đường kính túi.
- **Rất hợp với quả trứng và vật không có mặt phẳng**: đó là điểm yếu của giác hút.

### 5.2 Origami "magic ball" gripper (ưu tiên 2)

- **Nguyên lý:** khung gấp origami (họa tiết magic ball / waterbomb) đặt trong túi màng kín. Hút chân không thì túi xẹp, kéo khung co lại, ôm trùm vật. Tham khảo: Li, Stampfli, Rus, Wood, *A Vacuum-driven Origami "Magic-ball" Soft Gripper*, ICRA 2019 (MIT CSAIL và Harvard).
- **Tự làm:**
  - Khung in **TPU 95A** (in phẳng rồi gấp, hoặc in thành từng tấm có bản lề mỏng) hoặc cắt từ tấm nhựa mỏng.
  - Túi bằng bóng cao su hoặc màng mỏng hàn kín.
  - Đế in 3D có đầu nối ống và snap.
- **Kích thước gợi ý:** đường kính khung khoảng 50–70 mm cho vật 15–30 mm. **[Cần nghiên cứu, thử vài kích thước]**
- **Ưu điểm:** gắp được vật mềm, vật dễ vỡ, nhiều hình dạng; trình diễn rất ấn tượng.

### 5.3 Bạch tuộc: xúc tu cuộn, KHÔNG có giác hút (làm nếu đủ thời gian)

- **Ý tưởng:** một xúc tu mềm **cuộn quanh vật** để giữ, không có giác hút trên thân.
- **Các hướng có thể làm:**
  1. **Xúc tu chạy bằng chân không:** in TPU, có nếp xếp hoặc khoang rỗng ở một phía, phía còn lại là một dải không giãn. Hút chân không thì nếp xẹp, xúc tu cuộn về phía dải. Dùng luôn bơm sẵn có, không thêm động cơ.
  2. **Xúc tu kéo cáp** (kiểu SpiRobs, xúc tu xoắn ốc logarit in 3D, có công bố năm 2024–2025): cuộn rất đẹp nhưng **cần thêm 1 động cơ kéo cáp** ở đầu tay. Tăng tải J4 và thêm dây điện.
- Nghiêng về hướng 1, để dùng chung hệ chân không và giữ đầu tay nhẹ. **[Cần nghiên cứu]**

### 5.4 Các loại khác đã được gợi ý (để tham khảo)

- Ngón Fin Ray (TPU) kéo bằng ống xếp chân không.
- Ngón tay đổi độ cứng (layer jamming).
- Đệm xốp hút chân không cho bề mặt gồ ghề.
- Dàn nhiều giác tự bịt.
- Gripper Bernoulli (thổi khí, cần lưu lượng lớn; bơm 6 V có lẽ không đủ).

---

## 6. Kế hoạch đến demo 23/12 (theo thứ tự ưu tiên)

**BẮT BUỘC xong** (Hai chốt 14/12): tay chủ + firmware, gripper jamming, báo cáo + slide.
**Nếu còn thời gian:** origami magic ball, rồi xúc tu bạch tuộc, rồi chế độ tự động.

1. **An toàn phần cứng trước khi chạy cả hệ:**
   - Thay 2 con MG90S đã cháy, lấy thêm 1 con dự phòng.
   - Đo đường 6 V (5,8–6,0 V) với servo đã rút.
   - Lắp diode 1N5819 song song với bơm và với van.
2. **Firmware tay lớn (ESP32-C3, Arduino core 3.x):**
   - Nhận góc từ tay chủ qua ESP-NOW. Giữ chế độ tay cầm XBOX làm dự phòng (thông tin code XBOX: agent khác bổ sung).
   - Giới hạn góc min/max và tốc độ cho từng khớp.
   - Stepper J1 có gia tốc; gốc là vị trí lúc bật nguồn (căn vạch dấu).
   - Hút và nhả qua GPIO 5.
   - **Trình tự khởi động an toàn:** chưa nhận được gói tin từ tay chủ thì servo không chạy. Khi bắt đầu nhận, tay lớn đi **chậm** về tư thế tay chủ, không giật một phát.
   - **Mất tín hiệu quá khoảng 300 ms:** giữ nguyên vị trí và **vẫn giữ hút**, để vật không rơi.
3. **Thiết kế, in, lắp tay chủ** (Fusion, chiết áp WH148 B10K), và firmware tay chủ (đọc ADC, lọc, hiệu chuẩn 2 điểm, nút hút, gửi ESP-NOW).
4. **Tập điều khiển trên khay thật, cả 2 mức.** Ghi lại số lần lọt và lỗi gặp phải. Đây là số liệu đưa vào báo cáo.
5. **Gripper jamming** (mục 5.1) có snap multiboard. Thử gắp trứng và vài vật lạ để demo.
6. **Báo cáo + slide** (xem mục 8; bạn làm báo cáo dùng file `BRIEF_BAO_CAO_TINH_TOAN.md`).
7. (Tùy chọn) Origami magic ball, rồi xúc tu bạch tuộc.
8. (Tùy chọn, cộng điểm) Chế độ tự động: ghi và phát lại quỹ đạo, hoặc IK tới 5 lỗ.
9. Cập nhật sơ đồ mạch (J5 ở GPIO 10, EN nối GND, bỏ AS5600, 1 MOSFET cho bơm + van) và bảng linh kiện (BOM).

## 7. Tài nguyên và file

- **Thư mục dự án trên máy Hai:** `E:\claude folder\Robot arm\`.
- **Fusion 360**, project "Robot arm":
  - **FULL ASSEMBLE**: bản lắp ráp chính.
  - "connector": vòng multiboard. "Blank Snap Standard": miếng snap. "hop": hộp điều khiển.
- **Component chính trong FULL ASSEMBLE:**
  - Các khâu: `joint 1:1` (bàn xoay), `De:1` (đế, ổ bi, 5 chân rời, NEMA17, puly 20T, AS5600), `Joint2:1`, `joint3:1`, `Joint 4:1` (cổ tay, servo J5, horn J5), `DAI GT2`.
  - Đầu tay: `Adapter multiboard J5:1`, `Dau hut J5 luon ong:1` (chứa giác SP-15-2, mô phỏng ống silicone, `Platform snap dau hut`).
  - `hop:1`.
- **Khớp:** Revolute 4 (J2), Revolute 6 (J3), Revolute 8 (J5). As-built: "Rigid adapter-horn J5", "Rigid platform-adapter (snap)", "Rigid dau hut-platform" (thực tế DÁN KEO bằng chốt Ø15,04, không có vít).
- **Kinh nghiệm dùng API Fusion (MCP):**
  - Chọn hình học theo bán kính, tâm, diện tích; không chọn theo chỉ số.
  - Tạo as-built joint ở **root** với `createForAssemblyContext`. AsBuiltJoint không có `healthState`.
  - Body mới: dựng bằng `TemporaryBRepManager` rồi đưa vào bằng `baseFeatures`.
  - Dời occurrence xong thì `design.snapshots.add()`.
  - **Đặt `rotationValue` của khớp qua API từng làm Fusion treo**, nên tránh.
- **Báo cáo, tài liệu đã làm** (trong claude.ai; Hai cần tải về để Claude Code đọc được):
  - `Bao_cao_tien_do_canh_tay_robot.pptx` (bản đầy đủ, 41 slide).
  - `Bao_cao_tom_tat_canh_tay_robot.pptx` (13 slide).
  - `Bao_cao_thu_nghiem_dau_hut.docx`.
  - `Khoi_luong_va_tai_khop_canh_tay_robot.pdf`.
  - `BOM_canh_tay_robot.xlsx`: **bản cũ, thời còn dùng Arduino và DRV8825**, cần cập nhật theo linh kiện hiện tại.
  - Các file sơ đồ ở mục 3.5.
- **Nơi mua linh kiện:** lkcg.vn / Linh Kiện Cầu Giấy. Ốc vít, insert: MISUMI Việt Nam, Accu.

---

## 8. Nhóm và phân công

- **Nhóm 3 người.**
- **Hai:** làm phần lớn dự án (cơ khí, CAD, lắp ráp, phần lớn code), **là người điều khiển chính lúc demo**.
- **Bạn thứ 2:** chỉ viết báo cáo và tính toán lý thuyết. Bạn ấy dùng AI riêng, nên có file `BRIEF_BAO_CAO_TINH_TOAN.md` để đưa cho AI đó.
- **Bạn thứ 3:** code để hoàn thiện. Vì vậy repo phải có README tiếng Việt rõ ràng (cách cài, cách nạp, sơ đồ chân), code chia module dễ đọc, commit có mô tả.
- **Công cụ của Claude Code:**
  - Chạy trên **máy có cắm ESP32**, nên biên dịch và nạp được (dùng arduino-cli, hoặc PlatformIO nếu Hai đồng ý).
  - **Có Fusion MCP**: sửa được file Fusion, theo quy tắc ở mục 0.
  - **Dùng git.**

### 8.1 Các tính toán BẮT BUỘC trong báo cáo

1. **Mô-men từng khớp và chọn động cơ** (mục 2.4, 2.5).
2. **Giác hút và chân không:** F = ΔP·A, hệ số an toàn, phân tích rò khí qua mối keo (mục 2.8).
3. **Động học và độ chính xác:** động học thuận và ngược; sai số đầu tay so với khe 1–2 mm (mục 2.3; `DE_BAI_GAP_VAT.md` mục 5).
4. **Chống lật và truyền động đai** (mục 2.6, 2.7).
5. **Kết quả test thực tế: cả cơ cấu nhấc được tối đa 400 g.**
   - Lắp lên tay thì giới hạn là 400 g, do giới hạn lật đế, servo và tư thế tay.
   - Báo cáo nên so sánh con số đo được với các giới hạn tính toán: lật đế khoảng 270 g (chĩa giữa 2 chân) đến 480 g (chĩa thẳng 1 chân) ở tầm xa nhất; servo vai khoảng 720 g.
   - **[KIỂM TRA LẠI]** 400 g đo ở tư thế nào, tầm bao xa.

---

## 9. Rủi ro và việc Hai có thể chưa nghĩ tới (để Claude Code nhắc)

- **Nguồn khi demo:**
  - ESP32 tay lớn lấy nguồn qua USB laptop; tay chủ cũng cần USB hoặc pin dự phòng.
  - Mang theo **laptop đã sạc, 2 cáp USB-C, ổ cắm kéo dài** cho nguồn tổ ong 220 V.
- **Nút dừng khẩn cấp:** nên có một công tắc ngắt 12 V dễ với tay. Hiện tại build không có cầu chì.
- **Servo giật lúc bật nguồn:** luôn cắm USB cho ESP32 chạy trước, rồi mới bật 12 V. Firmware phải tự xử lý trường hợp ngược lại.
- **Ống khí bị xoắn khi J5 xoay:** kiểm tra ống silicone khi J5 quay hết hành trình.
- **Tam giác:** vòng tròn nội tiếp mặt trên chỉ Ø17,3 so với giác Ø15. Phải hút gần đúng trọng tâm. Có thể vẽ dấu trọng tâm lên mặt vật để canh.
- **Vật in 3D có thể rò khí qua mặt trên** (đường in, lỗ nhỏ). Nên in mặt trên đặc (nhiều lớp top layers) và test hút từng vật trước.
- **Đồ dự phòng mang theo:** MG90S, giác SP-15-2, ống silicone, vít M2, keo, tua vít, đồng hồ vạn năng.
- **Thời gian:** còn 9 ngày. Mỗi ngày nên chốt một việc chạy được, đừng mở song song quá nhiều.

---

## 10. Hình ảnh tham khảo (thư mục `images/` cạnh file này)

Ảnh thật và ảnh CAD từ các buổi làm việc với Hai. Khi cần, mở ảnh bằng công cụ đọc ảnh để xem trực tiếp, đừng đoán.

| File | Nội dung | Dùng khi |
|---|---|---|
| `01_thuc_te_tay_may_lap_rap.png` | Ảnh thật tay máy đã lắp: đế 5 chân, bàn xoay, servo, ống silicone chạy dọc tay, đầu hút bản 3 | Hiểu kết cấu thật, đi dây, đi ống |
| `02_ban_ve_2D_L1_115.png` | Bản vẽ 2D 3 hình chiếu, L1 = 115, L2 = 120, H | Kích thước động học |
| `03_3D_tong_the_nhin_tu_tren.png`, `04_3D_tong_the_iso.png` | Render 3D toàn tay (bản trước ngàm multiboard) | Tổng quan |
| `05_de_ban_xoay_o_bi.png` | Đế nhìn từ trên: ổ bi lớn ở tâm, 6 ổ bi đỡ quanh vành, 2 ổ bi ép đai, puly 20T | Khớp J1 |
| `06_mat_cat_khop_de_nam_cham_AS5600.png` | Mặt cắt khớp đế: vít trục, ổ bi, nam châm cách AS5600 2 mm (bản in lỗi 4,4 mm). AS5600 hiện đã bỏ | Khớp J1, báo cáo |
| `07_puly_GT2_o_bi_ep_dai.png` | Puly 20T trên NEMA 17 với 2 ổ bi ép đai (idler) | Truyền động đai |
| `08_cong_thuc_puly_GT2_Fusion.png` | Công thức tham số puly GT2/HTD trong Fusion | Vẽ puly |
| `09_so_sanh_dai_hop_so_HowToMechatronics.png` | Bảng so sánh Cycloid / Hành tinh / Đai (nguồn: How To Mechatronics, YouTube) | Báo cáo: vì sao chọn đai |
| `10_…`, `11_dau_hut_v1_3D_*.png` | Đầu hút bản 1: ống cắm vuông góc giác để J5 xoay không xoắn ống | Lịch sử thiết kế |
| `12_dau_hut_v1_mat_cat_ong_vuong_goc.png` | Mặt cắt bản 1–2: in 2 nửa dán keo → rò khí | Báo cáo: phân tích rò |
| `13_dau_hut_v3_mat_cat_luon_ong.png` | Mặt cắt bản 3: ống luồn xuyên thân, in liền khối, kín khí | Đầu hút đang dùng |
| `14_giac_SP-15-2_kich_thuoc.png` | Kích thước giác SP-15-2 (Ø15 miệng, Ø12 cổ, cao 15) | Thiết kế gripper, tính F = ΔP·A |
| `15_horn_MG90S_kich_thuoc.png` | Kích thước horn MG90S và vít | Adapter J5, gắn horn |
| `16`–`18_test_hut_*.png`, `19_test_hut_can_vat.jpg` | Ảnh thật thử bơm + giác nhấc vật, cân vật | Báo cáo thử nghiệm |
| `20_mach_duc_lo_mat_truoc.png`, `21_mach_duc_lo_mat_sau.png` | Ảnh thật mạch đục lỗ 5×7 cm: ESP32 góc dưới phải, header servo góc trên trái (GND bên trái) | Đối chiếu đi dây |
| `22_XL4016_thuc_te.png` | Mạch hạ áp XL4016 thật | Đo, chỉnh 6,0 V |
| `23_module_MOSFET_HW517.png` | Module MOSFET kép D4184 đang dùng (VIN±, OUT±, PWM) | Nối bơm + van |
| `24_chiet_ap_WH148.png` | Chiết áp đơn WH148 (mua B10K) | Thiết kế tay chủ: cổ ren M7, trục 6 mm có khía |
| `25_snap_multiboard_platform.png` | Snap multiboard + chốt dán vào đầu hút | Ngàm thay nhanh |
| `26_servo_20kg.png` | Servo 20 kg (J2) và phụ kiện horn | J2 |
| `27_so_do_nguyen_ly_v4_CU_J5_GPIO4.png` | Sơ đồ nguyên lý v4. **CŨ:** còn J5 ở GPIO 4, AS5600, EN qua GPIO 10, cầu chì. Chân đúng xem mục 3.2 | Chỉ tham khảo bố cục |
| `28_so_do_di_day_mach_duc_lo.png` | Bố trí dây trên mạch đục lỗ (cần cập nhật J5 → GPIO 10) | Đi dây |
