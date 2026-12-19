# CLAUDE.md — robot-arm

Tay máy 5 trục: firmware ESP32-C3 (PlatformIO, `include/`, `src/`, `lib/arm-math/`) + app PC Python/PySide6 (`tools/`). Người làm: Vinh (firmware và app). Tay máy dùng chung với Tuấn.

## Hai vai Claude Code, một bộ nhớ chung

- **Head:** trao đổi với Vinh, chốt quyết định, chia việc. Không sửa code.
- **Coder:** sửa code theo việc head đã ghi.
- **Bộ nhớ chung là `HANDOFF.md`** (trong git). Không dựa vào trí nhớ của cuộc chat.

### Mở phiên mới (cả hai vai)

1. `git pull`.
2. Đọc `HANDOFF.md`: mục 0 (quyết định), 7 (việc cần làm), 8 (nhật ký).

### Head, sau khi chốt với Vinh

- Ghi quyết định vào mục 0, việc vào mục 7 (mô tả đủ để coder làm mà không cần hỏi lại: mục tiêu, giới hạn, cách biết là xong).
- Commit + push `HANDOFF.md` (message `plan: ...`).

### Coder, sau mỗi việc

- Cập nhật trạng thái ở mục 7, thêm 1 dòng vào mục 8, sửa mục 1/3/4/5 nếu có thay đổi.
- Commit code **cùng** `HANDOFF.md` trong một commit, rồi push.
- Gặp chỗ chưa rõ: ghi câu hỏi vào cột "Ghi chú" ở mục 7, trạng thái `cần head/Vinh trả lời`, rồi dừng việc đó.

## Quy tắc

- Trả lời Vinh bằng tiếng Việt. Comment code tiếng Anh; chữ trong app tiếng Việt.
- Commit message **không** có dòng `Co-Authored-By`.
- Không commit `settings.json` trừ khi Vinh bảo (đó là hiệu chỉnh của tay máy thật).
- Thông số tinh chỉnh ở `include/config.h` hoặc hằng số đầu `tools/armapp/main_window.py`. Hệ số "chậm khi hút" và giới hạn tốc độ servo có ở cả hai nơi: đổi thì đổi cả hai.
- An toàn firmware: servo không có xung tới lệnh đầu tiên, đánh thức lần lượt; J5 là servo 180° thường (S3), nhận lệnh góc như các khớp khác; khi điều khiển bằng tay cầm, đầu hút luôn song song mặt đất.
- Đóng app trước khi nạp firmware (`pio run -t upload`). Nói rõ cái gì đã thử trên tay máy thật, cái gì chưa.
- Windows: sửa file C++ bằng Edit hoặc script Python trong file riêng (heredoc Git Bash làm hỏng `\r\n` và chữ tiếng Việt).
