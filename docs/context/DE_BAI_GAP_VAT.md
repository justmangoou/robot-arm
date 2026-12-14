# ĐỀ BÀI GẮP VẬT (bàn giao cho Claude Code)

> Cập nhật: 14/12/2026. Tổng hợp từ các buổi thiết kế khay và vật với Claude (claude.ai), dữ liệu đo trực tiếp trong file Fusion "Vật".
> Đọc kèm `PROJECT_CONTEXT_ROBOT_ARM.md` (cấu tạo tay máy, điện tử, điều khiển). File này CHỈ nói về đề bài: vật, khay, độ khó.
> Đơn vị: mm.

---

## 1. Đề bài (phần quan trọng nhất)

- Có **5 vật** nằm sẵn trong **KHAY THẤP** (cao 15). Đây là **điểm xuất phát**.
- Nhiệm vụ: dùng tay máy 5 bậc tự do có **giác hút chân không**, gắp từng vật và **thả lọt vào đúng lỗ cùng hình** trên **KHAY CAO** (cao 30). Đây là **đích**.
- Vật phải được **xoay đúng hướng** (bằng khớp J5) thì mới lọt lỗ.
- Hiện tại điều khiển **bằng tay** (tay chủ master–slave). Người điều khiển tự canh góc xoay. Tự động là phần cộng điểm, chưa bắt buộc.
- Tầm với, vị trí đặt khay so với đế robot: do đề quy định, **đã chắc chắn với tới**. Không cần bàn.
- Luật chấm điểm, thời gian: **ngoài phạm vi file này** (có agent khác lo).

### 1.1 Hai mức độ (CHỈ áp dụng cho khay cao, tức khay đích)

| Mức | Lỗ rộng hơn vật | Ý nghĩa |
|---|---|---|
| **Thường**: mọi nhóm đều phải qua | **2 mm mỗi bên** (tổng 4 mm) | Sai số thả cho phép ~±2 mm |
| **Khó** | **1 mm mỗi bên** (tổng 2 mm) | Sai số thả cho phép ~±1 mm, góc xoay phải chính xác hơn nhiều |

- **Ổ trứng ở cả 2 mức đều là 1 mm mỗi bên.**
- Khay thấp không có mức độ: nó chỉ là chỗ lấy vật ra.
- "Offset" trong file này luôn là **khe hở mỗi bên** giữa vật và thành lỗ, đo vuông góc với thành.

---

## 2. Năm vật (nhựa in 3D, đặt ĐỨNG thẳng)

| Vật | Tiết diện | Cao | Mặt trên để hút |
|---|---|---|---|
| Trụ tròn | Ø25 | 50 | Phẳng, tròn Ø25 |
| Lăng trụ vuông | 25 × 25 | 50 | Phẳng, vuông 25 |
| Lăng trụ lục giác đều | cạnh 14.43; 25 giữa 2 cạnh song song; 28.87 giữa 2 đỉnh | 50 | Phẳng |
| Lăng trụ tam giác đều | cạnh 30 (file: 30.02); chiều cao tam giác 26 | 50 | Phẳng; vòng tròn nội tiếp chỉ Ø17.3 |
| Quả trứng | elip tròn xoay **Ø49.21 × 71.43**, hai đầu giống nhau | 71.43 | Cong, bán kính cong ở đỉnh ~17 |

**Quả trứng:**
- Có **thể tích bằng 1/2** quả trứng gốc 62 × 90. Gốc 181.14 cm³, trứng đề bài **90.57 cm³**.
- Mỗi chiều = gốc × ∛(1/2) ≈ 0.7937.
- KHÔNG phải "giảm một nửa kích thước": cách đó chỉ còn 1/8 thể tích (Ø31 × 45). Đã từng nhầm ở điểm này.
- Trứng đặt đứng, trục dài thẳng đứng.

**Lưu ý khi hút** (giác SP-15-2, Ø15):
- **Tam giác:** vòng tròn nội tiếp mặt trên chỉ Ø17.3. Giác phải đặt gần đúng **trọng tâm** (lệch tối đa ~1 mm), nếu không mép giác thò ra ngoài, hở khí.
- **Trứng:** không có mặt phẳng. Hút đúng đỉnh trứng; giác 2 tầng xếp nếp sẽ ôm theo mặt cong.

**Đối xứng khi xoay** (góc cần xoay tối đa):
- Trụ, trứng: xoay góc nào cũng được.
- Vuông: lặp lại mỗi 90°.
- Lục giác: lặp lại mỗi 60°.
- Tam giác: lặp lại mỗi 120°.

---

## 3. Hai khay

### 3.1 Thông số cố định (đề bài)

- **Khay 210 × 50.** Kích thước này **KHÔNG được thay đổi.**
- Khay thấp cao **15**, khay cao cao **30**.
- Đáy dưới các lỗ lăng trụ dày **5**. Vậy lỗ sâu 10 ở khay thấp, sâu 25 ở khay cao.
- 5 lỗ xếp một hàng dọc chiều dài khay, thứ tự: **Trụ → Vuông → Lục giác → Tam giác → Trứng.**
- Hướng lỗ:
  - Vuông: cạnh song song với cạnh khay.
  - Lục giác: 2 đỉnh nằm theo chiều dài khay.
  - Tam giác: 1 cạnh song song chiều dài khay, đỉnh chĩa ngang sang 1 bên.
- Các vật cách nhau **khoảng 15** theo đề.

### 3.2 Khay thực tế: phải LINH HOẠT

- Khay thi **do thầy phát**; cũng có thể được mang khay nhóm tự in.
- → **Không hard-code** toạ độ lỗ. Mọi kích thước, toạ độ khay, toạ độ lỗ phải là **tham số / file cấu hình**, đo lại trên khay thật trước khi chạy.
- Số liệu dưới đây là của bản nhóm tự thiết kế trong Fusion, dùng làm **mặc định tham khảo**.

### 3.3 Bản nhóm tự thiết kế (file Fusion "Vật")

**Khoảng cách:** vì trứng to (Ø49.21) mà khay chỉ dài 210, các vật cách nhau **11.6** thay vì 15. Sai khác nhỏ.

**Toạ độ tâm vật** (gốc là góc khay phía lỗ trụ; X dọc chiều dài; Y theo chiều rộng, tính từ cạnh khay phía đáy tam giác). Dùng chung cho cả 3 khay:

| Vật | X | Y |
|---|---|---|
| Trụ | 17.50 | 25.00 |
| Vuông | 54.13 | 25.00 |
| Lục giác | 92.69 | 25.00 |
| Tam giác | 133.76 | 20.67 (trọng tâm; lệch 4.33 về phía cạnh đáy) |
| Trứng | 185.00 | 25.00 |

**Kích thước lỗ**

| Lỗ | Khay cao, mức thường (2 mm/bên) | Khay cao, mức khó (1 mm/bên) | Khay thấp (1 mm/bên) |
|---|---|---|---|
| Trụ | Ø29 | Ø27 | Ø27 |
| Vuông | 29 × 29 | 27 × 27 | 27 × 27 |
| Lục giác (giữa 2 cạnh song song) | 29 | 27 | 27 |
| Tam giác (cạnh) | ~36.9 | ~33.5 | ~33.5 |
| Ổ trứng | 1 mm/bên | 1 mm/bên | 1 mm/bên |

**Ổ trứng** không phải lỗ trụ, mà là **lòng chảo ôm theo hình trứng** (elip tròn xoay to hơn trứng 1 mm mỗi bên):

| | Khay cao 30 | Khay thấp 15 |
|---|---|---|
| Miệng ổ | Ø42 | Ø36.5 |
| Sàn dưới đáy trứng | 14.3 (ổ được "đẩy lên" để miệng ổ vừa khay rộng 50) | 4 |
| Trứng ngập | ~15.7 | ~11 |

**Component trong file Fusion "Vật":**
- Vật: `trụ 1`, `Vt 2` (vuông), `vat 3` (tam giác), `vat 4` (lục giác), `trứng` (feature Scale1 = 0.793700526).
- Khay: `Khay thap 15`, `Khay cao 30` (mức khó, 1 mm), `Khay cao 30 offset 2mm` (mức thường; ổ trứng 1 mm).

---

## 4. Độ cao cần biết (tính từ mặt bàn đặt khay; theo bản nhóm tự in, khay thầy có thể khác)

| | Ở khay thấp (lấy ra) | Ở khay cao (thả vào) |
|---|---|---|
| Mặt trên 4 vật lăng trụ | 55 (5 + 50) | 55 |
| Đỉnh trứng | ~75.4 | ~85.7 |

**Nhấc ra:**
- Vật lăng trụ phải nhấc thẳng đứng **> 10** mới thoát lỗ khay thấp.
- Trứng phải nhấc **> 11**.

**Di chuyển ngang qua khay cao:**
- Đáy vật phải cao hơn mặt khay (30) cộng thêm biên an toàn.
- Vật lăng trụ: mặt hút **> ~85**.
- Trứng: đỉnh trứng **> ~101**.

**Thả vào:** hạ thẳng đứng phần cuối, KHÔNG kéo ngang khi vật đã chạm miệng lỗ.

---

## 5. Vì sao mức 1 mm là KHÓ (số liệu để lập kế hoạch)

Sai số cho phép = khe hở. Mỗi vật được phép **lệch vị trí** và **lệch góc xoay**. Hai loại sai số này **ăn chung một khe hở**: lệch vị trí càng nhiều thì góc xoay được phép càng nhỏ, và ngược lại.

**Góc xoay sai tối đa vẫn lọt** (giả sử tâm đặt đúng tuyệt đối; tính hình học, chưa trừ sai số in):

| Vật | Mức thường (2 mm/bên) | Mức khó (1 mm/bên) |
|---|---|---|
| Trụ | không giới hạn | không giới hạn |
| Vuông | ±10.1° | **±4.8°** |
| Lục giác | gần như không giới hạn (lỗ nội tiếp Ø29 > đường chéo 28.87, dư 0.07 mm) | **±9.3°** |
| Tam giác | ±8.0° | **±3.9°** ← khó nhất |
| Trứng | không giới hạn (tròn xoay) | không giới hạn |

**Sai lệch vị trí tối đa** (khi góc đúng): khoảng ±2 mm ở mức thường, **±1 mm** ở mức khó.

**Các yếu tố làm khe hở thực tế nhỏ hơn số trên:**
- **Sai số in:** lỗ in FDM thường hẹp đi 0.1–0.2 mm. Khay thầy phát có thể có sai số khác.
- **Mặt vật** có thể có ba-via ở lớp đầu (elephant foot).
- **Vật đung đưa trên giác:** giác 2 tầng nhún được nên vật có thể lắc khi di chuyển. Phải đợi vật đứng yên trước khi hạ.
- **Độ rơ** của servo MG90S ở J4 và J5, và của đai GT2 ở J1.
- **Độ phân giải điều khiển:** J1 = 0.36°/bước (full step), tức ~1.3 mm ở bán kính 200. Phải dùng microstep. Servo thường có vùng chết ~1°.
- **Lỗi xoay của tam giác** là khó nhất ở mức khó: ±3.9° ứng với lệch đỉnh ~1.2 mm.

**Hệ quả khi lập kế hoạch và viết code:**
- Mức khó cần: chuyển động chậm gần đích, hạ thẳng đứng, chỉnh tinh góc J5 (bước nhỏ), giảm rung (biên dạng tốc độ mượt), và có thể có chế độ "tinh chỉnh" (giảm tỉ lệ tay chủ → tay lớn khi gần lỗ).
- Mức thường là mục tiêu **bắt buộc phải qua ổn định**, ưu tiên trước. Mức khó là mục tiêu nâng cao.
