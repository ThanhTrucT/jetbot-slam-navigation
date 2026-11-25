# JetBot thật

Ghi lại cấu hình và lệnh **đã chạy được** trên JetBot thật. Chỉ ghi điều đã kiểm chứng; mục chưa làm để `Chưa kiểm tra`.

> Không ghi IP, tên/mật khẩu WiFi, mật khẩu SSH hay khóa riêng vào repo. Dùng `<IP_JETBOT>`, `<USER>` thay thế.

## 1. Phần cứng

| Thành phần | Thông tin | Cách kiểm tra |
|---|---|---|
| Bộ robot | Waveshare JetBot AI Kit: khung kim loại, 2 bánh dẫn động vi sai + bánh đỡ đa hướng, quạt 4010 | [Wiki Waveshare](https://www.waveshare.com/wiki/JetBot_AI_Kit) |
| Bo mở rộng | PCA9685 (PWM) → TB6612FNG (cầu H kép) điều khiển 2 động cơ DC; INA219 đo pin; OLED 0.91" 128×32 | Wiki Waveshare + `i2cdetect` |
| Nguồn | 3 pin 18650 nối tiếp (tối đa 12.6 V), bảo vệ S-8254AA + AO4407A, hạ áp APW7313 ra 5 V cho Jetson; sạc bằng bộ sạc 12.6 V qua bo mở rộng | Wiki Waveshare |
| WiFi/Bluetooth | Realtek `0bda:c822` (kit gốc ghi Intel AC8265) | `lsusb` |
| Bo Jetson | NVIDIA Jetson Nano Developer Kit | `cat /proc/device-tree/model` |
| RAM | 4 GB (khả dụng ~3 GB), swap 4 GB | `free -h` |
| JetPack / L4T | JetPack 4.5 / L4T R32.5.0 | `cat /etc/nv_tegra_release` |
| Ubuntu | 18.04.5 LTS (Bionic) | `lsb_release -a` |
| ROS trên Jetson | ROS 1 Melodic; chưa có ROS 2 | `printenv ROS_DISTRO` |
| LiDAR | SLAMTEC RPLIDAR C1 (nhãn `C1M1-R2`; driver cũ in `A4M1`, model ID 0x41), firmware 1.02, hardware rev 18, baudrate 460800; bộ chuyển CP2102N (`10c4:ea60`) tại `/dev/ttyUSB0` | `lsusb`, `ls -l /dev/serial/by-id/` |
| Tay cầm | USB gamepad DragonRise (`0079:0126`) | `lsusb` |
| Docker | 19.03.6, có runtime `nvidia`; có sẵn container `jetbot_jupyter` và `jetbot_display` (image `jetbot/jetbot:*-0.4.3-32.5.0`) | `sudo docker version`, `sudo docker ps -a` |
| Tải khi chạy LiDAR | RAM ~0.93/3.96 GB, swap 0; CPU 10–30 %; GPU 0 %; CPU/GPU ~30 °C (bỏ qua `PMIC@100C`, giá trị cố định không thật) | `tegrastats --interval 1000` |
| Workspace ROS 1 | `~/catkin_ws` | `ls ~/catkin_ws/src` |
| Camera | IMX219-160 (theo kit): CSI, cảm biến Sony IMX219 (8 MP), góc nhìn 160°, cổng CSI thứ nhất, `/dev/video0` | `cat /sys/class/video4linux/video0/name` → `vi-output, imx219 7-0010` |
| Bo điều khiển động cơ | PCA9685 tại I2C `0x60` (kèm địa chỉ all-call `0x70`); model bo cụ thể chưa đối chiếu tem | `sudo i2cdetect -y -r 1` |
| Đo pin | INA219 tại I2C `0x41` | `sudo i2cdetect -y -r 1` |
| Màn hình | OLED SSD1306 tại I2C `0x3c` | `sudo i2cdetect -y -r 1` |
| Encoder bánh xe | Không có; odometry lấy từ LiDAR (`rf2o_laser_odometry`) | Tài liệu JetBot, xem dây nối động cơ |
| Bán kính bánh, khoảng cách hai bánh | Chưa kiểm tra | Đo bằng thước; mô phỏng dùng 0.0299 m và 0.11165 m |
| Lưu trữ | Thẻ nhớ 58 GB, còn trống 32 GB | `df -h /` |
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

Model: **RPLIDAR C1**. Driver ROS 2: `sllidar_ros2` (launch `sllidar_c1_launch.py`, baudrate 460800). Driver đã chạy được trên JetBot: **`rplidar_ros` (ROS 1 Melodic)** trong `~/catkin_ws`. Bản driver này in tên model là `A4M1` vì tính từ mã model 0x41; nhãn thiết bị ghi `C1M1-R2`, tức RPLIDAR C1.

Cổng: `/dev/ttyUSB0`. Đường dẫn ổn định, không đổi khi cắm lại (dùng trong cấu hình):

```text
/dev/serial/by-id/usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_<SERIAL>-if00-port0
```

Thay `<SERIAL>` bằng số in ra từ `ls -l /dev/serial/by-id/`. User phải thuộc nhóm `dialout` để đọc cổng (`groups`; nếu thiếu: `sudo usermod -aG dialout $USER` rồi đăng nhập lại).

```bash
source /opt/ros/melodic/setup.bash
source ~/catkin_ws/devel/setup.bash
roslaunch rplidar_ros rplidar_c1_compat.launch
```

File launch nhóm tự tạo: [`rplidar_c1_compat.launch`](rplidar_c1_compat.launch) (đặt vào `~/catkin_ws/src/rplidar_ros/launch/`). Tham số: cổng `/dev/ttyUSB0`, baudrate 460800, `frame_id` = `laser`, `scan_frequency` = 10 Hz, `angle_compensate` = false. Gói `rplidar_ros` là bản mới nhất clone từ GitHub của SLAMTEC (commit `3cd94fe`).

Lưu ý TF: frame của LiDAR thật là `laser`, trong mô phỏng là `scan`. Khi chạy SLAM/Nav2 trên robot thật, TF tĩnh phải là `base_link → laser`.

Kiểm tra:

```bash
rostopic list          # đã thấy /scan
rostopic hz /scan
rostopic echo -n 1 /scan | grep -E 'frame_id|angle_increment|range_min|range_max'
```

| Kết quả | Giá trị |
|---|---|
| Topic `/scan` | Có (ROS 1 Melodic) |
| Tần số `/scan` | Chưa kiểm tra |
| Ảnh RViz | `docs/images/lidar_that_rviz.png` |

### Dựng bản đồ phòng thật (hector_slam, ROS 1)

JetBot không có encoder nên dùng `hector_mapping` (chỉ so khớp các lần quét LiDAR). File: [`hector_mapping_c1.launch`](hector_mapping_c1.launch). Hướng dẫn chi tiết từng bước (chuẩn bị phòng, kiểm tra, lộ trình, tiêu chí đạt): [`HUONG_DAN_QUET_BAN_DO.md`](HUONG_DAN_QUET_BAN_DO.md).

Cài một lần:

```bash
sudo apt install ros-melodic-hector-mapping ros-melodic-hector-trajectory-server ros-melodic-map-server
```

**Trước khi quét**

1. Kiểm tra hướng LiDAR: đặt hộp phẳng cách 0.5 m thẳng phía trước robot; trên `/scan` hộp phải ở x ≈ +0.5, y ≈ 0. Nếu nằm phía sau, chạy launch với `laser_yaw:=3.14159`.
2. Đo vị trí LiDAR so với tâm trục hai bánh, truyền vào `laser_x`, `laser_y`, `laser_z`.
3. Dọn phòng: xếp ghế sát bàn, quét lúc phòng vắng, tránh cửa kính.

**Quét**

```bash
# Terminal 1 (Jetson)
roslaunch ~/jetbot-slam-navigation/real_robot/hector_mapping_c1.launch
```

- Xem trực tiếp: từ WSL trên laptop `ssh -X <USER>@<IP_JETBOT>`, rồi `rviz` (thêm `Map` topic `/map`, `LaserScan` `/scan`, `Path` `/trajectory`, Fixed Frame `map`). WSLg hiển thị cửa sổ RViz trên Windows.
- Lái robot bằng tay cầm (notebook `teleoperation` trong Jupyter `http://<IP_JETBOT>:8888`) hoặc **đẩy tay chậm, giữ LiDAR nằm ngang**. hector không cần odometry nên đẩy tay vẫn dựng được bản đồ.
- Tiến khoảng 0.1 m/s, quay dưới 0.3 rad/s; không quay tại chỗ nhiều vòng.
- Đi men theo tường, qua các lối giữa bàn, cuối cùng **quay về điểm xuất phát**.
- Nếu `/scan` trên RViz lệch khỏi tường trên `/map`: dừng vài giây. Lệch nhiều thì tắt launch, quét lại.

**Lưu** (khi tường đen liền mạch bao quanh phòng, sàn trắng kín, không có tường nhân đôi):

```bash
# Terminal 2 (Jetson)
mkdir -p ~/maps
rosrun map_server map_saver -f ~/maps/phong_A_that
```

**Xuất ảnh cho báo cáo** (laptop, sau khi chép `phong_A_that.pgm` và `.yaml` về `maps/`):

```bash
scp <USER>@<IP_JETBOT>:~/maps/phong_A_that.* maps/
python3 tools/map_to_png.py maps/phong_A_that.yaml -o docs/images/ban_do_that.png --title "Phòng học thật"
```

Script in kích thước vùng đã quét và diện tích trống. Đo chiều dài, chiều rộng phòng bằng thước dây rồi so với kích thước trên bản đồ để ghi sai số (%) vào báo cáo.

| Kết quả | Giá trị |
|---|---|
| Lần thử đầu | Chỉ có vùng quanh điểm xuất phát, thiếu tường, lệch khi quay |
| Lái từng bước (`cs532_slam/guided_mapping.sh`) | Phủ ~9 × 11.9 m nhưng trôi góc, tường nhân đôi |
| Dựng tự động v6.1 (`cs532_slam/auto_mapping_v6_1.py`) | **Đạt:** `maps/phong_that_v6_1.*`, khung bao 8.35 × 8.25 m, tường một nét |
| Kích thước phòng: đo thước / trên bản đồ | Chưa kiểm tra (cuối kỳ) |

Mã nhóm đã chạy trên robot (động cơ, launch hector với LiDAR yaw = π, dựng bản đồ tự động): xem [`cs532_slam/`](cs532_slam/).

## 4. Động cơ

Đã có node ROS 1 nhận `/cmd_vel`: [`cs532_slam/motor/ros_cmd_vel_bridge_v3.py`](cs532_slam/motor/ros_cmd_vel_bridge_v3.py) (giới hạn 0.08 m/s, 0.5 rad/s; tự dừng sau 0.25 s mất lệnh). Thử nhanh không qua ROS bằng thư viện `jetbot` trong container `jetbot_jupyter` (Jupyter tại `http://<IP_JETBOT>:8888`, notebook `basic_motion`) hoặc:

```python
from jetbot import Robot
import time
robot = Robot()
robot.left(0.3); time.sleep(0.5); robot.stop()
```

Kết quả: robot đi thẳng và quay được qua `/cmd_vel` ở tốc độ thấp; chưa đo quan hệ lệnh ↔ tốc độ thật.

## 5. Camera

Camera CSI IMX219 không đọc trực tiếp bằng OpenCV `VideoCapture(0)`; phải dùng GStreamer `nvarguscamerasrc`. Lệnh thử nhanh (lưu một ảnh):

```bash
gst-launch-1.0 nvarguscamerasrc num-buffers=1 ! 'video/x-raw(memory:NVMM),width=1280,height=720' ! nvjpegenc ! filesink location=test.jpg
```

Log `imx219 8-0010: probe ... failed` lúc khởi động là bình thường: đó là cổng CSI thứ hai đang để trống.

## 6. Phân chia chạy trên Jetson và laptop

Jetson Nano chỉ hỗ trợ tới Ubuntu 18.04 nên không cài trực tiếp ROS 2 Humble. Phương án dự kiến: chạy ROS 2 Humble trong Docker trên Jetson cho driver, SLAM/Nav2/RViz chạy trên laptop. Ultralytics cần Python ≥ 3.8 (Ubuntu 18.04 có Python 3.6), nên YOLO cũng chạy trong container hoặc trên laptop.

| Thành phần | Chạy ở đâu |
|---|---|
| Driver LiDAR, camera, động cơ | Jetson |
| SLAM, Nav2, RViz | Chưa quyết định |
| YOLO | Chưa quyết định |

## 7. Việc còn lại

- [x] Nguồn odometry thật: LiDAR (không có encoder); dựng bản đồ bằng hector_slam, sau này dùng rf2o cho Nav2.
- [x] Driver động cơ nhận `/cmd_vel`, có watchdog dừng khi mất lệnh.
- [x] Hướng LiDAR: lắp ngược, TF `base_link → laser` có yaw = π. Còn đo `laser_x`.
- [x] Dựng và lưu bản đồ phòng thật vào `maps/` (v6.1). Còn: khép kín toàn phòng, đo sai số.
- [ ] Chạy AMCL + Nav2 trên bản đồ thật.
- [ ] Chạy YOLO trên camera thật, đo FPS.
