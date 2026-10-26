# JetBot SLAM và điều hướng

## Đã hoàn thành
- Mô phỏng Webots: dựng và lưu bản đồ.
- Nav2: đi đến đích và tránh vật cản.
- YOLO: nhận diện từ camera.
- JetBot thật: đã SSH và đọc dữ liệu LiDAR.

## Chưa xác nhận trên robot thật
- Nguồn odometry.
- Bản đồ SLAM phòng thật.
- Nav2 và YOLO chạy tích hợp trên thiết bị thật.

## Đọc trước
Xem tài liệu PDF trong thư mục docs.

## Phân biệt dữ liệu
- maps/simulation: bản đồ Webots.
- maps/classroom: chỉ chứa bản đồ phòng thật.

## Lệnh chạy
Ghi các lệnh đã chạy thành công tại đây.
Mỗi lệnh cần ghi rõ chạy trên laptop hay trong SSH JetBot.

## Lưu ý
Không chạy node né vật cản độc lập cùng Nav2
nếu cả hai cùng gửi lệnh điều khiển motor.
