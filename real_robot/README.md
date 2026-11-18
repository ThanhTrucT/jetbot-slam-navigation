# JetBot thật

Ghi lại cấu hình và lệnh **đã chạy được** trên JetBot thật. Chỉ ghi điều đã kiểm chứng; mục chưa làm để `Chưa kiểm tra`.

> Không ghi IP, tên/mật khẩu WiFi, mật khẩu SSH hay khóa riêng vào repo. Dùng `<IP_JETBOT>`, `<USER>` thay thế.

## 1. Phần cứng

| Thành phần | Thông tin | Cách kiểm tra |
|---|---|---|
| Model JetBot | Chưa kiểm tra | Nhãn trên thân/hộp |
| Bo Jetson | Chưa kiểm tra | `cat /proc/device-tree/model` |
| RAM | Chưa kiểm tra | `free -h` |
| JetPack / L4T | Chưa kiểm tra | `cat /etc/nv_tegra_release` |
| Ubuntu | Chưa kiểm tra | `lsb_release -a` |
| ROS trên Jetson | Chưa kiểm tra | `printenv ROS_DISTRO` |
| LiDAR | Chưa kiểm tra | Nhãn LiDAR, `ls /dev/ttyUSB*` |
| Camera | Chưa kiểm tra | `ls /dev/video*` |
| Bo điều khiển động cơ | Chưa kiểm tra | Tài liệu JetBot |
| Encoder bánh xe | Chưa kiểm tra (có / không) | Tài liệu JetBot, xem dây nối động cơ |
| Bán kính bánh, khoảng cách hai bánh | Chưa kiểm tra | Đo bằng thước; mô phỏng dùng 0.0299 m và 0.11165 m |
| Vị trí lắp LiDAR so với tâm robot | Chưa kiểm tra | Đo x, y, z; mô phỏng dùng z = 0.1125 m |

Lệnh lấy nhanh phần lớn thông tin (chạy trên Jetson qua SSH):

```bash
cat /proc/device-tree/model; echo; cat /etc/nv_tegra_release; lsb_release -a; free -h; ls /dev/ttyUSB* /dev/video*; printenv ROS_DISTRO
```

## 2. Kết nối SSH

```bash
ssh <USER>@<IP_JETBOT>
```

## 3. LiDAR

Gói driver đã dùng: `Chưa kiểm tra` (ví dụ `rplidar_ros` hoặc `sllidar_ros2`).

```bash
# Lệnh đã chạy được để phát /scan — dán đúng lệnh nhóm đã dùng
```

Kiểm tra:

```bash
ros2 topic hz /scan
```

| Kết quả | Giá trị |
|---|---|
| Tần số `/scan` | Chưa kiểm tra |
| Ảnh RViz | `docs/images/lidar_that_rviz.png` |

## 4. Động cơ

```bash
# Cách gửi lệnh chạy/dừng động cơ đã thử (thư viện jetbot Python hoặc node ROS)
```

## 5. Camera

```bash
# Lệnh mở camera / phát topic ảnh
```

## 6. Phân chia chạy trên Jetson và laptop

| Thành phần | Chạy ở đâu |
|---|---|
| Driver LiDAR, camera, động cơ | Jetson |
| SLAM, Nav2, RViz | Chưa quyết định |
| YOLO | Chưa quyết định |

## 7. Việc còn lại

- [ ] Xác định nguồn odometry thật (encoder hoặc LiDAR odometry).
- [ ] Driver động cơ nhận `/cmd_vel`, có watchdog dừng khi mất lệnh.
- [ ] TF `base_link → scan` đo theo robot thật.
- [ ] Dựng và lưu bản đồ phòng học thật vào `maps/`.
- [ ] Chạy AMCL + Nav2 trên bản đồ thật.
- [ ] Chạy YOLO trên camera thật, đo FPS.
