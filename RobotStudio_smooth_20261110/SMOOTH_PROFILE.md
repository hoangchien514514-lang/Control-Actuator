# Bản thử chuyển động êm hơn

Bản này được tách riêng từ source `DATN_TRUONGXUANDU` bạn vừa gửi. Bản gốc không bị sửa.

## Thay đổi trong bản thử

- `MoveJ` tính thời gian quỹ đạo theo cả giới hạn tốc độ và gia tốc đang đặt trong `config/motor_config.json`. Smoothstep bậc 5 được lấy mẫu mỗi 20 ms như trước; quỹ đạo ngắn không còn bị lập thời gian chỉ theo trần tốc độ rồi để vòng điều khiển phần cứng phải kìm gia tốc thêm.
- Chế độ mặc định của bản sao đặt thành CSP để thử điều khiển vị trí theo quỹ đạo. Có thể đổi lại trong Setting; mode được áp dụng khi kết nối robot lần kế tiếp.
- Giữ nguyên protocol CAN, CAN ID, giới hạn tốc độ/gia tốc, `loc_kp`, Kp/Kd và các thông số cấu hình khác, ngoại trừ mode mặc định và profile motor ID1/ID7 theo mapping người dùng đã cung cấp.
- Không thêm mô-men bù MIT: chưa có dữ liệu khối lượng, tâm khối lượng và tải để tính mô-men trọng lực an toàn.
- JOG nhấn giữ từng khớp ở tab Move tạm chuyển riêng khớp đang nhấn sang speed mode, phát `spd_ref` có ramp từ giao diện; khi nhả nút, gửi tốc độ 0, xác nhận STOP rồi khôi phục mode đang chọn trong Setting (MIT/CSP/PP). Program, JOG bước, Teaching và các lệnh vị trí khác không bị chuyển sang speed mode. Không đổi CAN ID, protocol hoặc giới hạn tốc độ/gia tốc/dòng.

## Mapping motor

- J1 / ID1: RS00
- J2 / ID2: RS00
- J3 / ID3: RS00
- J4 / ID4: EL05
- J5 / ID5: EL05
- J6 / ID6: EL05
- GX / ID7: EL05

Giá trị `zero_deg` và `direction` được giữ từ config của source đầu vào; chúng chưa được hiệu chuẩn lại theo mapping motor mới. Cần xác nhận/calibrate các giá trị này trước khi chạy robot thật.

## Giới hạn của bản thử

Đây là thay đổi quỹ đạo đặt, không phải kiểm chứng độ mượt cơ khí. Vòng gửi lệnh phần cứng hiện chạy khoảng 20 Hz qua adapter nối tiếp; tải, ma sát, độ rơ, gá lắp và tuning driver vẫn ảnh hưởng lớn. Không chạy motor hoặc gửi CAN trong quá trình tạo bản này.
