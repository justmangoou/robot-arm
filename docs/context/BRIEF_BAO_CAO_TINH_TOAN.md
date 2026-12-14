# BRIEF CHO PHẦN BÁO CÁO: TÍNH TOÁN CƠ HỌC VÀ VẬT LÝ, TAY MÁY GẮP VẬT

> Dành cho thành viên viết báo cáo và AI hỗ trợ. Cập nhật 14/12/2026.
> Số liệu lấy từ file CAD Fusion 360, cân và đo thực tế của nhóm, và các tính toán đã làm.
> Chỗ ghi **[HỎI HAI]** là số chưa chắc: hỏi lại Hai (trưởng nhóm) trước khi dùng.
> Đơn vị: mm, g, kg·cm, N·m. g = 9,81 m/s².

---

## 1. Bối cảnh

- Môn **Cơ cấu chấp hành trong robot**. Demo cuối kỳ khoảng **23/12/2026**.
- **Đề:** dùng tay máy chuyển **5 vật** từ khay thấp (cao 15) sang khay cao (cao 30), xoay đúng hướng để thả lọt lỗ cùng hình.
  - Mức thường: lỗ rộng hơn vật **2 mm mỗi bên**. Mức khó: **1 mm mỗi bên**. Nhóm nhắm cả mức khó.
  - Đề gốc của thầy: với tới 20 cm, vật 50 g; tự động thì được cộng điểm.
- **Thầy chấm nặng phần giải thích tính toán cơ học, vật lý trong báo cáo.** Không cần trình bày code.
- Tay máy **5 bậc tự do**, điều khiển bằng **tay chủ** (tay nhỏ có chiết áp, tay lớn chép góc 1:1).
- Đầu gắp chính là **giác hút chân không**. Ngoài ra có thêm các gripper để demo: jamming, origami magic ball, có thể có xúc tu bạch tuộc.

### 1.1 Năm vật (nhựa in 3D, đặt đứng)

| Vật | Kích thước | Cao |
|---|---|---|
| Trụ tròn | Ø25 | 50 |
| Lăng trụ vuông | 25 × 25 | 50 |
| Lăng trụ lục giác đều | 25 giữa 2 cạnh song song (cạnh 14,43) | 50 |
| Lăng trụ tam giác đều | cạnh 30 (chiều cao tam giác 26; vòng tròn nội tiếp Ø17,3) | 50 |
| Quả trứng | elip tròn xoay Ø49,21 × 71,43 (thể tích 1/2 trứng 62 × 90 = 90,57 cm³) | 71,43 |

Khối lượng từng vật: **[HỎI HAI, cân thực tế]**. Đề gốc lấy 50 g làm chuẩn.

---

## 2. Cấu tạo và thông số tay máy

### 2.1 Khớp và động cơ

| Khớp | Chức năng | Động cơ | Mô-men định mức dùng để tính |
|---|---|---|---|
| J1 | Xoay đế | Động cơ bước NEMA 17 (17HS3401S) + đai GT2 tỉ số 1 : 5 | 28 N·cm ở trục động cơ → **≈ 14,3 kg·cm ở đế** (×5, chưa trừ hiệu suất) |
| J2 | Vai | Servo 20 kg (kiểu DS3218) | **20 kg·cm** |
| J3 | Khuỷu | Servo MG996R | **11 kg·cm** |
| J4 | Cổ tay (gập) | Servo MG90S | **2,2 kg·cm** |
| J5 | Xoay giác | Servo MG90S | 2,2 kg·cm |

Servo chạy ở 6,0 V. Mô-men ghi trên là mô-men kẹt (stall) theo nhà sản xuất; báo cáo nên ghi rõ điều này. **[HỎI HAI: datasheet servo 20 kg chính xác]**

### 2.2 Kích thước

- **H = 103 mm:** mặt bàn → trục vai J2 **[HỎI HAI: có tài liệu ghi 112]**.
- **L1 = 115 mm:** J2 → J3 (đo thực tế).
- **L2 = 120 mm:** J3 → J4.
- **L4 ≈ 115 mm:** trục J4 → miệng giác, đã gồm adapter thay nhanh. (Bản đầu hút cũ: 103,5 mm.)
- Tầm với L1 + L2 = 235 mm, lớn hơn yêu cầu 200 mm của đề.

### 2.3 Khối lượng đo thực tế

| Phần | g |
|---|---|
| Đế + khâu J1 (đứng yên với bàn) | 460 |
| Toàn cánh tay từ horn servo vai trở lên | 181 |
| Khâu 1 + servo MG996R (J3) | 89 |
| Khâu 2 + servo MG90S (J4) | 46 |
| Khâu cổ tay + servo MG90S (J5) | 36 |
| Đầu hút (giác + thân in) | 9 |

Kiểm tra: 89 + 46 + 36 + 9 = 180 ≈ 181 g.

---

## 3. CÁC TÍNH TOÁN BẮT BUỘC (đã có kết quả sơ bộ: AI cần trình bày lại đầy đủ, có hình, có giải thích)

### 3.1 Mô-men từng khớp và chọn động cơ

- **Trường hợp xấu nhất:** tay duỗi ngang hết tầm, mang vật 50 g.
- **Mô hình đơn giản:** dồn trọng lượng mỗi cụm về khớp có servo (cách này cho kết quả hơi dư, nghiêng về an toàn):
  - P3 = 89 g tại J3
  - P4 = 46 g tại J4
  - P5 = 36 g (cổ tay)
  - Pv = 59 g (đầu hút 9 g + vật 50 g)
- **Công thức:**
  - M2 = P3·L1 + (P4 + P5 + Pv)·(L1 + L2) = 0,089·11,5 + 0,141·23,5 ≈ **4,3 kg·cm**
  - M3 = (P4 + P5 + Pv)·L2 = 0,141·12 ≈ **1,7 kg·cm**
  - M4 (giác nằm ngang, trường hợp xấu nhất) = P5·4,5 + Pv·L4 ≈ **0,8–0,85 kg·cm**
  - M5 ≈ 0 (chỉ quay quanh trục đứng, thắng ma sát)
  - J1: mô-men quán tính I = Σm·r², gia tốc giả định 10,5 rad/s² → **≈ 1 kg·cm**

| Khớp | Cần | Có | % dùng | Vật tối đa ở tầm xa nhất |
|---|---|---|---|---|
| J2 | 4,3 | 20 | 22% (MG996R cũ: 39% → bị rung, phải thay) | ≈ 720 g |
| J3 | 1,7 | 11 | 15% | ≈ 830 g |
| J4 | 0,8 | 2,2 | ~37% | ≈ 190 g |
| J1 | ~1 | 14,3 | 7% | |

- **Lý do thay MG996R ở vai bằng servo 20 kg:** dùng khoảng 39% sức kẹt, gần ngưỡng servo rẻ bắt đầu rung, giật, nóng. Servo 20 kg chỉ còn 22%.
- **Gợi ý làm kỹ hơn:**
  - Mô hình trọng tâm phân bố (lấy trọng tâm từng khâu trong Fusion) thay cho mô hình dồn về khớp.
  - Thêm mô-men động khi tăng tốc. **[HỎI HAI: lấy trọng tâm, tensor quán tính trong Fusion]**

### 3.2 Giác hút và chân không

- **Giác SP-15-2:** 2 tầng xếp nếp, Ø15 → diện tích **A = π·0,75² ≈ 1,77 cm²**.
- **Lực giữ:** F = ΔP·A. ΔP là chênh áp giữa khí quyển (≈ 101 kPa) và áp trong giác.
  - Tối đa lý thuyết (chân không tuyệt đối): F ≈ 101 000 × 1,77×10⁻⁴ ≈ 17,9 N ≈ **1,8 kg**.
  - Bơm màng mini 370, 6 V: theo nhà sản xuất khoảng −40 đến −56 kPa.
- **ΔP cần để giữ vật:**
  - 55 g đứng yên: **3,1 kPa**.
  - 55 g khi tay lắc (tính gia tốc thêm khoảng 1 g): **6,1 kPa**.
- **Test thực tế:**
  - **Cả cơ cấu lắp trên tay nhấc được tối đa 400 g.** **[HỎI HAI: tư thế, tầm xa khi test]**
- **Hệ số an toàn** n = F_giữ / (m·g):
  - 55 g → khoảng 12
  - 300 g → khoảng 2,2
  - 600 g → khoảng 1,1 (chỉ đi chậm)
- **Phân tích lỗi đầu hút (bài học hay cho báo cáo):**
  - Hai bản đầu hút đầu tiên in 2 nửa rồi dán keo thì hút yếu.
  - Tính dòng khí qua lỗ (orifice): kênh dẫn Ø2 mm chỉ làm sụt khoảng 11 Pa trên 40 000 Pa (0,03%). Khúc cua 90° chỉ khoảng 0,8 Pa. **Kích thước lỗ không phải nguyên nhân.**
  - Mối keo rò khí, tương đương một lỗ Ø0,7 mm, làm mất khoảng 85% lực hút.
  - Bản 3 in liền khối, ống luồn xuyên thân → kín khí.
  - **Kết luận: độ kín khí quan trọng hơn kích thước lỗ.**
- **Van 3/2:** có điện thì giác nối với bơm (hút); mất điện thì giác thông khí trời → nhả vật ngay.
- **Vì sao chọn giác 2 tầng:**
  - 1 tầng không nhún, hạ lệch là hút hụt.
  - 3 tầng quá mềm, vật lắc khi xoay.
  - 2 tầng nhún được vài mm, bù sai số độ cao khi điều khiển tay.

### 3.3 Động học và độ chính xác

- **Động học thuận:** tọa độ đầu giác theo θ1…θ5, với L1, L2, L4, H.
- **Động học ngược** (closed-form; r là khoảng cách ngang tới cổ tay, z là độ cao cổ tay so với vai):

  ```
  θ1 = atan2(y, x)
  D  = (r² + z² − L1² − L2²) / (2·L1·L2)
  θ3 = atan2(−√(1−D²), D)
  θ2 = atan2(z, r) − atan2(L2·sin θ3, L1 + L2·cos θ3)
  θ4 = −90° − θ2 − θ3   (giữ giác thẳng đứng)
  ```

- **Vùng làm việc:** vành khăn bán kính từ L2 − L1 = 5 mm đến 235 mm (theo r, z). Có thể vẽ hình.
- **Độ phân giải J1:** đai 1 : 5.
  - Full step 1,8° → đế 0,36°/bước → ≈ 1,3 mm ở bán kính 200.
  - Microstep 1/8 → 0,045°/bước (≈ 0,16 mm).
- **Sai số cho phép theo đề** (giả sử tâm đặt đúng tuyệt đối):

  | Vật | Góc xoay sai tối đa, mức thường | Mức khó |
  |---|---|---|
  | Vuông | ±10,1° | ±4,8° |
  | Lục giác | gần như không giới hạn | ±9,3° |
  | Tam giác | ±8,0° | **±3,9°** (khó nhất) |
  | Trụ, trứng | không giới hạn | không giới hạn |

  Sai lệch vị trí cho phép: khoảng ±2 mm ở mức thường, ±1 mm ở mức khó. Vị trí và góc **ăn chung một khe hở**.
- **Ngân sách sai số** nên phân tích:
  - Độ rơ của đai và servo; vùng chết servo khoảng 1°.
  - Run tay người điều khiển: 1° ở J1 → khoảng 3,5 mm ở tầm 200 mm.
  - Nhiễu ADC của chiết áp tay chủ.
  - Sai số in của khay (lỗ in FDM thường hẹp đi 0,1–0,2 mm).
  - Vật đung đưa trên giác 2 tầng.
- Chi tiết khay và lỗ: xem `DE_BAI_GAP_VAT.md` nếu có.

### 3.4 Chống lật đế và truyền động đai

**Chống lật:**
- Đế có 5 chân, đầu chân cách tâm **R ≈ 129 mm**.
- Hướng yếu nhất là tay chĩa vào **giữa 2 chân**: cạnh lật cách tâm R·cos36° ≈ **104 mm**.
- Tay duỗi hết, vật 50 g:
  - Mô-men giữ (đế 460 g ở tâm) ≈ 4,8 kg·cm.
  - Mô-men lật ≈ 1,9 kg·cm.
  - → **Hệ số an toàn ≈ 2,5**.
- **Vật tối đa trước khi lật** (tay duỗi hết): khoảng **270 g** (chĩa giữa 2 chân) đến **480 g** (chĩa thẳng 1 chân).
  - Vật cách tâm 15 cm: khoảng 1 kg. Vật nằm trong đa giác đỡ: không thể lật.
  - → Dùng để giải thích kết quả test 400 g.

**Truyền động đai GT2:**
- Bước răng 2 mm. Puly 20T → 100T, **i = 5**. Đai kín 280 mm. Khoảng cách tâm ≈ 75,7 mm.
- 2 ổ bi ép đai: tăng lực căng và góc ôm trên puly nhỏ, chống trượt răng.
- **Ổ bi:**
  - 1 ổ 607ZZ (7×19×6) ở tâm: định tâm, chịu lực kéo ngang của đai.
  - 6 ổ 3×9×5 trục ngang quanh vành: đỡ bàn xoay, chịu mô-men lật ≈ 0,42 N·m.
- **Vì sao đai mà không dùng hộp số** (số liệu từ video How To Mechatronics, YouTube 2025, so sánh bộ truyền in 3D):

  | | Mô-men | Hiệu suất | Rơ ban đầu | Rơ sau thử bền |
  |---|---|---|---|---|
  | Cycloid | 180 N·cm | 66% | 60′ | 180′+ |
  | Hành tinh | 350 N·cm | 90–95% | 30′ | 60′ |
  | Đai | 360 N·cm | 95% | 25′ | 35′ |

  Ví dụ quy đổi: rơ 60′ (1°) → đầu tay lệch ≈ 4,1 mm ở 235 mm; rơ 25′ → ≈ 1,7 mm.

### 3.5 Kết quả test và so sánh với tính toán

| Test | Kết quả |
|---|---|
| Cả cơ cấu trên tay | **400 g tối đa** |
| Đầu hút bản 1, 2 (dán keo) | Yếu |
| Đầu hút bản 3 (liền khối) | Kín khí |

Đề xuất trình bày: bảng "tính toán dự đoán ↔ đo thực tế", giải thích chênh lệch (giới hạn lật, servo, tư thế, rò khí).

---

## 4. Phần có thể thêm (gripper demo)

- **Jamming:** túi màng chứa hạt (bột cà phê). Hút chân không thì hạt ép chặt, túi cứng lại, kẹp vật. Lực giữ đến từ ma sát và việc túi ôm theo hình (Brown et al., PNAS 2010).
- **Origami magic ball:** khung gấp trong túi kín; hút chân không thì túi co lại, ôm vật (Li et al., ICRA 2019).
- **Xúc tu bạch tuộc** (cuộn quanh vật, không có giác): nếu nhóm làm kịp.

**[HỎI HAI]** kích thước, vật liệu, kết quả test của từng gripper.

---

## 5. Gợi ý bố cục báo cáo

1. Đề bài và yêu cầu.
2. Phương án thiết kế: tay khớp nối 5 bậc tự do, giác hút; vì sao chọn.
3. Tính mô-men và chọn động cơ.
4. Truyền động đai và cụm ổ bi đế.
5. Giác hút chân không: nguyên lý, lực giữ, phân tích rò khí, các phiên bản đầu hút.
6. Động học thuận/ngược và độ chính xác so với đề.
7. Ổn định chống lật.
8. Thử nghiệm và so sánh với tính toán (400 g, …).
9. Gripper mở rộng (jamming, …).
10. Kết luận và bài học.

---

## 6. PROMPT GỢI Ý CHO AI CỦA BẠN VIẾT BÁO CÁO

```
Tôi viết báo cáo môn Cơ cấu chấp hành trong robot cho dự án tay máy gắp vật. File BRIEF_BAO_CAO_TINH_TOAN.md (đính kèm) chứa toàn bộ số liệu và các tính toán sơ bộ.

Yêu cầu:
1. Đọc hết file. Liệt kê các chỗ [HỎI HAI] thành danh sách câu hỏi để tôi hỏi trưởng nhóm.
2. Lần lượt trình bày lại từng tính toán ở mục 3: nêu giả thiết, vẽ sơ đồ lực (mô tả bằng lời hoặc vẽ được thì vẽ), công thức, thay số từng bước, kết quả, nhận xét. Kiểm tra lại mọi phép tính; số nào lệch so với file thì báo tôi.
3. Viết bằng tiếng Việt, văn phong báo cáo kỹ thuật. Kết quả phép chia ghi dạng phân số kèm số thập phân.
4. Làm từng mục một, chờ tôi duyệt rồi mới sang mục tiếp theo.
```
