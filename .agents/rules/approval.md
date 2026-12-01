# Quy định phê duyệt thay đổi mã nguồn & Tương tác phần cứng

- Trước khi thực hiện sửa đổi mã nguồn hoặc ghi tệp tin, Agent phải trình bày rõ giải pháp và nội dung thay đổi (dưới dạng diff/preview).
- Không tự ý sửa mã nguồn nếu chưa có sự đồng ý hoặc xác nhận từ người dùng.
- **QUY ĐỊNH BẢO VỆ PHẦN CỨNG**: Tuyệt đối không tự ý tương tác với mạch phần cứng (C2000, cổng COM, UART, JTAG, DSLite, nạp flash, reset mạch hoặc chạy kịch bản gửi/nhận dữ liệu với phần cứng) nếu không có sự cho phép hoặc yêu cầu rõ ràng từ người dùng.
