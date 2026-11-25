# JetBot — SLAM, điều hướng và nhận diện vật thể

Đồ án môn **Thị giác máy tính trong tương tác người–máy**: xây dựng bản đồ và điều hướng tự động cho JetBot bằng **LiDAR 2D và camera**.

Người dùng quan sát bản đồ, chọn đích trên RViz, để robot tìm đường và tránh vật cản; đồng thời xem kết quả nhận diện từ camera. Repository tập hợp source mô phỏng và tài nguyên để tiếp tục triển khai trên JetBot thật trong phòng học.

> **Trạng thái giữa kỳ:** nhóm đã chạy toàn bộ pipeline trong Webots (SLAM, AMCL + Nav2, YOLO). Trên JetBot thật (ROS 1 Melodic): đã chạy LiDAR RPLIDAR C1, điều khiển động cơ qua `/cmd_vel`, robot tự di chuyển để dựng và lưu bản đồ phòng bằng `hector_slam` ([`maps/phong_that_v6_1.*`](maps/)). Nav2, YOLO trên robot thật và bản đồ khép kín toàn phòng học thuộc giai đoạn cuối kỳ.
>
> Phiên bản dùng cho báo cáo giữa kỳ được gắn tag [`giua-ky`](https://github.com/ThanhTrucT/jetbot-slam-navigation/tree/giua-ky).

| Tài liệu | Liên kết |
|---|---|
| Báo cáo giữa kỳ (PDF) | [`docs/bao_cao_giua_ky.pdf`](docs/bao_cao_giua_ky.pdf) |
| JetBot thật | [`real_robot/`](real_robot/) |
| Dữ liệu rosbag (LiDAR thật) | [Google Drive](https://drive.google.com/drive/folders/1ydMcQn2c-S_P7l3YghwFz-qa039wypeu) |
| Video demo | [Google Drive](https://drive.google.com/drive/folders/1g5tZQ-I6Wn311RvZIjquIVtFrjLsLBY1) |
| Ảnh minh chứng | [`docs/images/`](docs/images/) |

<p align="center">
  <img src="docs/images/jetbot_that.jpg" alt="JetBot thật với RPLIDAR C1" width="320">
  <img src="docs/images/ban_do_that.png" alt="Bản đồ phòng thật dựng bằng hector_slam" width="320">
  <br>
  <em>JetBot thật (RPLIDAR C1, Jetson Nano, camera CSI) và bản đồ phòng thật do robot tự dựng</em>
</p>

## Mục lục

1. [Mục tiêu và tiến độ](#1-mục-tiêu-và-tiến-độ)
2. [Kiến trúc](#2-kiến-trúc)
3. [Cấu trúc source](#3-cấu-trúc-source)
4. [Chuẩn bị môi trường](#4-chuẩn-bị-môi-trường)
5. [Mở mô phỏng](#5-mở-mô-phỏng)
6. [Dựng bản đồ](#6-dựng-bản-đồ)
7. [Đi đến đích bằng Nav2](#7-đi-đến-đích-bằng-nav2)
8. [Nhận diện YOLO](#8-nhận-diện-yolo)
9. [Né vật cản độc lập](#9-né-vật-cản-độc-lập)
10. [Chuyển sang robot thật](#10-chuyển-sang-robot-thật)
11. [Xử lý lỗi](#11-xử-lý-lỗi)
12. [Kiểm thử và bàn giao](#12-kiểm-thử-và-bàn-giao)
13. [Thành viên và tham khảo](#13-thành-viên-và-tham-khảo)

## 1. Mục tiêu và tiến độ

### Mục tiêu

- Dựng bản đồ khu vực hoạt động bằng LiDAR và SLAM.
- Định vị robot trên bản đồ đã lưu.
- Nhận đích từ RViz, tìm đường, tránh vật cản và dừng tại đích.
- Nhận diện một số vật thể qua camera trong khi robot di chuyển.
- Chuyển hệ thống sang JetBot thật và kiểm thử trong lớp.

| Hạng mục | Tiến độ |
|---|---|
| Webots kết nối ROS 2 | Đã chạy trong môi trường của nhóm |
| SLAM và lưu bản đồ mô phỏng | Đã có `jetbot_room_pose_test.yaml/.pgm` |
| Nav2 đi đến đích | Đã thử thành công trong Webots |
| Né vật cản | Đã thử trong mô phỏng; cần mở rộng tình huống kiểm thử |
| YOLO đọc ảnh ROS 2 | Đã triển khai và thử |
| SSH và đọc LiDAR thật | Đã chạy RPLIDAR C1 (`real_robot/rplidar_c1_compat.launch`) |
| Động cơ robot thật | Node `/cmd_vel` có giới hạn tốc độ và tự dừng ([`real_robot/cs532_slam/motor/`](real_robot/cs532_slam/motor/)) |
| Odometry đo chuyển động thật | Không có encoder; hiện dùng so khớp scan của `hector_slam`, cuối kỳ dùng `rf2o` |
| Bản đồ phòng thật | Đã lưu `maps/phong_that_v6_1.*` (dựng tự động, chưa khép kín toàn phòng) |
| Nav2 + YOLO trên thiết bị thật | Chưa nghiệm thu |
| Gắn nhãn vật thể lên bản đồ | Chưa triển khai |

**Lưu ý:** xem được điểm quét LiDAR chưa đồng nghĩa đã có bản đồ SLAM. YOLO và LiDAR hiện chạy song song; code nhận diện chưa ghép từng vật thể với điểm LiDAR, chưa xuất khoảng cách vật thể và chưa tạo bản đồ ngữ nghĩa.

## 2. Kiến trúc

```mermaid
flowchart TD
    L[LiDAR /scan] --> S[SLAM Toolbox]
    O[Odometry và TF] --> S
    S --> M[Bản đồ YAML + PGM]
    M --> A[AMCL định vị]
    L --> A
    O --> A
    A --> N[Nav2]
    L --> N
    G[Người dùng chọn đích trên RViz] --> N
    N --> V[Lệnh /cmd_vel]
    V --> D[Driver bánh xe]
    C[Camera] --> Y[YOLO]
    Y --> R[Ảnh có nhãn và JSON]
```

SLAM mapping và AMCL là hai chế độ khác nhau. Khi dùng bản đồ đã lưu, dừng mapping rồi chạy AMCL; không để cả hai cùng phát `map → odom`.

| Giao diện | Vai trò |
|---|---|
| `/scan` | `sensor_msgs/msg/LaserScan` |
| `/odom` | `nav_msgs/msg/Odometry` |
| `/cmd_vel` | `geometry_msgs/msg/Twist`, đầu vào driver |
| `/map` | `nav_msgs/msg/OccupancyGrid` |
| `/JetBot/camera/image_color` | Ảnh camera Webots |
| `/JetBot/camera/camera_info` | Thông tin camera Webots |
| `/jetbot/detections/image` | Ảnh đã vẽ nhãn |
| `/jetbot/detections/json` | JSON trong `std_msgs/msg/String` |
| `/clock` | Thời gian mô phỏng |

Chuỗi TF: `map → odom → base_link → scan`.

### Giới hạn của odometry mô phỏng

Driver hiện tại lấy vị trí và hướng từ **Webots Supervisor**, quy về hệ tọa độ ban đầu rồi phát `/odom` và `odom → base_link`. Đây là dữ liệu tham chiếu chỉ có trong mô phỏng, dùng để thử SLAM/Nav2.

**Không thể mang nguyên driver này lên robot thật.** Kết quả mô phỏng không chứng minh odometry thật đã hoạt động. Phải thay bằng nguồn đo phù hợp: encoder, visual odometry, LiDAR odometry hoặc giải pháp kết hợp đã kiểm chứng.

## 3. Cấu trúc source

```text
.
├── README.md
├── requirements.txt          # thư viện Python cho YOLO
├── compat/                   # bản vá chọn IP Windows cho WSL2 (nếu dùng)
├── docs/
│   ├── bao_cao_giua_ky.pdf
│   ├── images/               # ảnh RViz, Webots, YOLO, LiDAR thật
│   └── report/               # mã nguồn LaTeX của báo cáo
├── real_robot/               # JetBot thật: launch LiDAR, hướng dẫn quét
│   └── cs532_slam/           # mã ROS 1 trên robot: động cơ, hector_slam, dựng bản đồ tự động
├── config/
│   ├── jetbot_nav2.yaml
│   └── jetbot_nav2.rviz
├── maps/
│   ├── jetbot_room_pose_test.yaml
│   ├── jetbot_room_pose_test.pgm
│   └── phong_that_v6_1.yaml/.pgm   # bản đồ phòng thật
├── models/
│   └── yolov8n.pt
├── src/
│   └── jetbot_slam/
│       ├── package.xml
│       ├── setup.py
│       ├── setup.cfg
│       ├── LICENSE
│       ├── jetbot_slam/
│       │   ├── __init__.py
│       │   └── jetbot_driver.py
│       ├── launch/
│       │   ├── simulation.launch.py
│       │   └── mapping.launch.py
│       ├── config/
│       ├── resource/
│       ├── maps/
│       ├── test/
│       └── worlds/
└── tools/
    ├── jetbot_obstacle_avoidance_ros.py
    ├── jetbot_yolo_ros.py
    └── prepare_jetbot_nav2.py
```

| File/thư mục | Chức năng |
|---|---|
| `simulation.launch.py` | Mở Webots, controller và TF thân–LiDAR |
| `mapping.launch.py` | Mở SLAM Toolbox và RViz mapping |
| `resource/jetbot_webots.urdf` | Cấu hình plugin Webots; không phải mô hình phần cứng đầy đủ dùng ngay trên robot thật |
| `config/jetbot_nav2.yaml` | Tham số AMCL, planner, controller, costmap và Nav2 |
| `tools/prepare_jetbot_nav2.py` | Tạo cấu hình mô phỏng; không cần chạy lại nếu đã có cấu hình bàn giao |
| `maps/jetbot_room_pose_test.*` | Bản đồ mô phỏng sử dụng trong hướng dẫn |
| `src/jetbot_slam/maps/` | Bản đồ cũ đi kèm package (`jetbot_room`), **không** phải bản dùng trong hướng dẫn |
| `jetbot_slam/jetbot_driver.py` | Plugin Webots: nhận `/cmd_vel`, điều khiển hai bánh, phát `/odom` và TF `odom → base_link` từ **pose Supervisor của Webots** |
| `tools/jetbot_yolo_ros.py` | Node YOLO đọc ảnh camera, phát ảnh có nhãn và JSON |
| `tools/jetbot_obstacle_avoidance_ros.py` | Né vật cản phản xạ theo LiDAR, không cần bản đồ |
| `requirements.txt` | Phiên bản thư viện Python đã chạy được cho YOLO |
| `compat/` | Bản vá kết nối WSL2–Webots (xem mục 5) |
| `real_robot/` | Lệnh và cấu hình đã chạy trên JetBot thật |

Không đưa `build/`, `install/`, `log/`, `__pycache__/`, môi trường Python, file `.bak`, mật khẩu hoặc khóa SSH vào repo.

## 4. Chuẩn bị môi trường

### Môi trường đã dùng

| Thành phần | Môi trường của nhóm |
|---|---|
| Hệ điều hành | Windows + Ubuntu 22.04 trong WSL 2 |
| ROS | ROS 2 Humble |
| Webots | R2025a trên Windows |
| SLAM | SLAM Toolbox |
| Điều hướng | Nav2 và AMCL |
| Nhận diện | YOLOv8n qua Ultralytics; code hiện chạy CPU |
| Giao diện | RViz 2 và cửa sổ ảnh YOLO |

Đây không phải bảng tương thích Jetson. Ubuntu/JetPack/ROS trên thiết bị thật phải kiểm tra riêng.

### 4.1. Tải source

```bash
git clone https://github.com/ThanhTrucT/jetbot-slam-navigation.git ~/jetbot_slam_ws
cd ~/jetbot_slam_ws
```

Muốn lấy đúng phiên bản dùng trong báo cáo giữa kỳ: `git checkout giua-ky`.

Nếu workspace này đã tồn tại, không clone đè; dùng đường dẫn khác và sửa các lệnh tương ứng. Repo Private yêu cầu tài khoản có quyền truy cập.

Các lệnh Bash bên dưới chạy trong Ubuntu/WSL. Từ PowerShell vào Ubuntu bằng:

```powershell
wsl -d Ubuntu-22.04
```

### 4.2. Phụ thuộc

Điều kiện: Ubuntu 22.04 đã cài ROS 2 Humble và nguồn gói ROS chính thức.

```bash
sudo apt update
sudo apt install \
  python3-colcon-common-extensions \
  python3-venv python3-pip python3-yaml \
  ros-humble-webots-ros2 \
  ros-humble-slam-toolbox \
  ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-teleop-twist-keyboard \
  ros-humble-rviz2 ros-humble-cv-bridge
```

Webots là ứng dụng riêng. Nhóm dùng bản Windows tại `C:\Program Files\Webots`; thay đường dẫn nếu máy cài nơi khác.

### 4.3. Build

```bash
source /opt/ros/humble/setup.bash
cd ~/jetbot_slam_ws
colcon build --symlink-install --packages-select jetbot_slam
source install/setup.bash
ros2 pkg prefix jetbot_slam
```

Lệnh cuối phải trả về thư mục cài package trong workspace.

**Mỗi terminal ROS mới** cần nạp môi trường:

```bash
source /opt/ros/humble/setup.bash
source ~/jetbot_slam_ws/install/setup.bash
```

## 5. Mở mô phỏng

### Terminal 1 — giữ mở trong suốt demo

```bash
source /opt/ros/humble/setup.bash
source ~/jetbot_slam_ws/install/setup.bash
export WEBOTS_HOME="/mnt/c/Program Files/Webots"
ros2 launch jetbot_slam simulation.launch.py
```

Chỉ mở một phiên. Driver hiện tại yêu cầu JetBot có `supervisor TRUE` và controller `<extern>` trong world.

### Terminal 2 — kiểm tra

```bash
source /opt/ros/humble/setup.bash
source ~/jetbot_slam_ws/install/setup.bash
ros2 node list
ros2 topic list
ros2 topic hz /scan
```

Nhấn `Ctrl+C` thoát lệnh đo tần số, sau đó:

```bash
ros2 topic echo /odom --once
ros2 topic info /JetBot/camera/image_color
```

**Đạt:** controller kết nối; Webots đang chạy; có scan, odom và camera. Mở mô phỏng chưa làm robot tự chạy — cần một nguồn lệnh điều khiển.

### Lưu ý WSL của máy ban đầu

Máy ban đầu từng bị driver chọn nhầm IP Windows. Bản vá nằm trong thư mục `compat/` của repo.

Nếu gặp lỗi kết nối, nạp bản vá trước khi launch:

```bash
export PYTHONPATH="$HOME/jetbot_slam_ws/compat${PYTHONPATH:+:$PYTHONPATH}"
```

Trên máy mới, nếu báo `Cannot connect to Webots instance`:

1. Kiểm tra Webots đang đợi external controller ở cổng 1234.
2. Chạy `ip route show default` trong WSL, đối chiếu gateway với IP driver chọn.
3. Kiểm tra kết nối tới cổng 1234 và rule firewall dành riêng cho Webots/WSL.
4. Ghi lại cách sửa theo phiên bản driver đang dùng; không hardcode IP máy người khác.

Không tự chép đè thư viện hệ thống hoặc tắt toàn bộ firewall. Cần xử lý điểm này trước khi xác nhận repo chạy lại đầy đủ trên máy mới.

## 6. Dựng bản đồ

Có thể bỏ qua nếu dùng bản đồ bàn giao và world chưa thay đổi.

### 6.1. Mở SLAM ở terminal mới

Giữ Webots chạy:

```bash
source /opt/ros/humble/setup.bash
source ~/jetbot_slam_ws/install/setup.bash
ros2 launch jetbot_slam mapping.launch.py
```

### 6.2. Điều khiển quét phòng

Ở terminal khác:

```bash
source /opt/ros/humble/setup.bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard \
  --ros-args \
  -p speed:=0.05 -p turn:=0.30 \
  -p repeat_rate:=10.0 -p key_timeout:=0.5
```

Bấm vào **terminal teleop** trước khi nhấn phím.

| Phím | Chức năng |
|---|---|
| `i` | Tiến |
| `,` | Lùi |
| `j` | Quay trái |
| `l` | Quay phải |
| `k` | Dừng |

Đi chậm qua các vùng trống, quay lại vùng xuất phát để kiểm tra độ khớp. Nếu tường đôi hoặc bản đồ méo, kiểm tra TF, scan và odometry trước khi đi tiếp.

### 6.3. Lưu bản đồ mới

Dừng robot bằng `k`, giữ SLAM chạy. Mở terminal mới:

```bash
source /opt/ros/humble/setup.bash
mkdir -p ~/jetbot_slam_ws/maps
ros2 run nav2_map_server map_saver_cli \
  -f "$HOME/jetbot_slam_ws/maps/jetbot_room_new" \
  --ros-args \
  -p use_sim_time:=true \
  -p map_subscribe_transient_local:=true \
  -p save_map_timeout:=20.0
```

Giữ cả `jetbot_room_new.yaml` và `.pgm`; trường `image` trong YAML phải trỏ đúng ảnh. Đặt tên mới để giữ bản đồ bàn giao. Muốn dùng bản mới, thay đường dẫn `map:=...` ở mục 7.

YAML/PGM đủ cho luồng định vị trên bản đồ; muốn tiếp tục phiên SLAM với pose graph cũ cần lưu thêm bằng chức năng serialize của SLAM Toolbox.

## 7. Đi đến đích bằng Nav2

### 7.1. Chuyển chế độ

- Giữ Webots và driver chạy.
- Dừng launch mapping bằng `Ctrl+C` ở terminal của nó.
- Dừng teleop và node né phản xạ.
- Không để nguồn điều khiển độc lập tranh lệnh motor với Nav2.

### 7.2. Mở Nav2

```bash
source /opt/ros/humble/setup.bash
source ~/jetbot_slam_ws/install/setup.bash
ros2 launch nav2_bringup bringup_launch.py \
  map:=$HOME/jetbot_slam_ws/maps/jetbot_room_pose_test.yaml \
  params_file:=$HOME/jetbot_slam_ws/config/jetbot_nav2.yaml \
  use_sim_time:=True \
  slam:=False \
  use_composition:=False \
  autostart:=True
```

Dùng `True/False` trong lệnh launch như trên: môi trường nhóm từng gặp lỗi `name 'false' is not defined` ở biểu thức Python khi dùng chữ thường.

### 7.3. Mở RViz

```bash
source /opt/ros/humble/setup.bash
rviz2 -d ~/jetbot_slam_ws/config/jetbot_nav2.rviz \
  --ros-args -p use_sim_time:=true
```

### 7.4. Khai báo vị trí và chọn đích

1. Chọn **Fixed Frame = map**.
2. Xác định robot đang ở đâu trong world so với mốc trên bản đồ.
3. Chọn **2D Pose Estimate**: nhấn tại vị trí hiện tại, giữ chuột kéo theo hướng đầu robot rồi thả.
4. Kiểm tra scan khớp tường/vật cản. `Localization: active` không tự chứng minh vị trí đã đúng.
5. Chọn **Nav2 Goal**: nhấn tại vùng trống, kéo hướng mong muốn ở đích rồi thả.
6. Theo dõi đường đi và robot trong Webots.
7. `Feedback: reached` nghĩa là Nav2 đánh giá đã đến trong dung sai cấu hình. Chọn lại **Nav2 Goal** để gửi đích tiếp theo.

Thử đích gần trước, không chọn trong vật cản hoặc sát tường. Nav2 không tự chọn mục tiêu mới hay tự khám phá hết phòng trong cấu hình hiện tại.

## 8. Nhận diện YOLO

YOLO có thể chạy cùng Nav2 hoặc điều khiển tay vì node này **không gửi lệnh động cơ**.

### 8.1. Môi trường laptop Ubuntu 22.04 x86_64

Ưu tiên dùng lại môi trường YOLO đã chạy được. Nếu tạo mới:

```bash
python3 -m venv --system-site-packages ~/jetbot_yolo_env
source ~/jetbot_yolo_env/bin/activate
python -m pip install --upgrade pip
python -m pip install -r ~/jetbot_slam_ws/requirements.txt
source /opt/ros/humble/setup.bash
python -c "import rclpy, cv2, cv_bridge; from ultralytics import YOLO; print('OK')"
```

`requirements.txt` ghi phiên bản đã chạy được trên máy của nhóm. Nếu lỗi ABI, kiểm tra NumPy/OpenCV/cv_bridge trong môi trường riêng này.

**Không dùng nguyên bộ cài PyTorch desktop cho Jetson.** Jetson cần thư viện tương thích kiến trúc ARM và JetPack.

### 8.2. Chạy nhận diện

Kiểm tra có `models/yolov8n.pt` rồi chạy:

```bash
source /opt/ros/humble/setup.bash
source ~/jetbot_slam_ws/install/setup.bash
source ~/jetbot_yolo_env/bin/activate
python ~/jetbot_slam_ws/tools/jetbot_yolo_ros.py \
  --ros-args \
  -p use_sim_time:=true \
  -p image_topic:=/JetBot/camera/image_color \
  -p model_path:=$HOME/jetbot_slam_ws/models/yolov8n.pt \
  -p show_window:=true
```

Chạy qua SSH không có GUI thì đổi `show_window:=false`; vẫn nhận kết quả qua topic.

### 8.3. Đầu ra và giới hạn

- `/jetbot/detections/image`: ảnh có bounding box và nhãn.
- `/jetbot/detections/json`: lớp, độ tin cậy, box theo pixel, thời gian ảnh và thời gian xử lý.
- Một worker suy luận, ưu tiên ảnh mới nhất để tránh hàng đợi dài.
- Code đang đặt `device='cpu'` trong `infer_frame`; chưa có tham số ROS chọn GPU.
- Phím `q`/`Esc` chỉ dừng nhận diện, **không dừng robot**.

Các lớp lọc trong `TARGET_CLASSES`:

```text
person, chair, dining table, laptop, tv,
book, clock, backpack, bottle, potted plant
```

Model COCO hiện tại không có lớp riêng cho bảng, cửa ra vào, cửa sổ hoặc hộp gỗ. Muốn nhận các lớp đó cần model thích hợp và chỉnh bộ lọc. `dining table` không bảo đảm nhận mọi bàn học. Phải đánh giá trên ảnh/video phòng thật trước khi báo cáo độ chính xác.

## 9. Né vật cản độc lập

Chế độ phản xạ theo LiDAR: đi khi thoáng và quay khi gặp vật cản. Không dùng bản đồ, không nhận đích, không bảo đảm quét hết phòng.

Chỉ chạy khi Nav2 và teleop đã dừng:

```bash
source /opt/ros/humble/setup.bash
source ~/jetbot_slam_ws/install/setup.bash
python3 ~/jetbot_slam_ws/tools/jetbot_obstacle_avoidance_ros.py \
  --ros-args -p use_sim_time:=true
```

| Thông số mặc định | Giá trị |
|---|---|
| Tốc độ tiến | 0.04 m/s |
| Tốc độ quay | 0.30 rad/s |
| Bắt đầu né | 0.50 m |
| Phía trước đủ thoáng để đi tiếp | 0.65 m |
| Vật cản quá gần | 0.18 m |
| Giới hạn thời gian quay | 12 s |

Hướng scan phải khớp thân robot. Vùng không có khoảng cách hợp lệ không tự được coi là trống; robot có thể dừng để kiểm tra.

## 10. Chuyển sang robot thật

### Thông tin cần bổ sung

- Model Jetson, JetPack, Ubuntu và ROS.
- LiDAR, cổng kết nối và lệnh driver đã chạy được.
- Camera và topic ảnh thật.
- Bo điều khiển motor/API.
- Encoder, IMU và nguồn odometry.
- Máy nào chạy SLAM, Nav2, YOLO.
- Bản đồ phòng thật đã lưu hay mới có điểm quét.

### Những phần phải thay

| Mô phỏng | Robot thật |
|---|---|
| API Webots `getDevice`, `setVelocity` | Driver/API bo motor |
| Odometry từ Supervisor | Nguồn đo chuyển động thật |
| LiDAR trong world | Driver LiDAR thật phát LaserScan |
| Topic camera Webots | Topic ảnh thật |
| TF LiDAR z = 0.1125 m | Vị trí/hướng lắp đo thực tế |
| `use_sim_time=true` | `use_sim_time=false` |
| Bản đồ `jetbot_room_pose_test` | Bản đồ SLAM phòng thật |
| Kích thước/tốc độ mô phỏng | Footprint, tốc độ, gia tốc và khoảng dừng thật |

### Thứ tự triển khai

1. Giữ SSH và driver LiDAR đang chạy được.
2. Kiểm tra ROS/JetPack. Nếu đang dùng ROS 1, lập phương án tương thích trước khi nối với ROS 2.
3. Kiểm tra camera và TF thân–LiDAR/camera.
4. Driver motor nhận `/cmd_vel` đúng đơn vị, có watchdog dừng khi mất lệnh.
5. Xác minh `/odom` và `odom → base_link` phản ánh chuyển động thật.
6. SLAM nhận scan, odom, TF thật; điều khiển chậm để dựng bản đồ phòng.
7. Lưu bản đồ và chỉnh Nav2 theo kích thước/khả năng robot.
8. Dừng mapping, mở AMCL/Nav2; khai báo initial pose và thử đích gần.
9. Mở YOLO đọc camera thật, kiểm tra độ trễ và tải máy.
10. Chạy thử tích hợp trong lớp, ghi video và lỗi còn tồn tại.

Kiểm tra odometry trong môi trường ROS đang nhận dữ liệu thật:

```bash
ros2 topic list -t
ros2 topic info /odom --verbose
ros2 topic echo /odom --once
ros2 topic hz /odom
ros2 run tf2_ros tf2_echo odom base_link
```

Thay `/odom` nếu tên topic khác. Có topic chưa đủ; phải biết nguồn dữ liệu. Tích phân lệnh chạy bánh có thể báo robot di chuyển ngay cả khi bánh trượt hoặc bị kẹt.

Chi tiết phần cứng và các bước đã làm trên JetBot thật: xem thư mục [`real_robot/`](real_robot/).

### Phần chưa hoàn thiện

- Odometry từ LiDAR (`rf2o`) và môi trường ROS 2 trên robot chưa có.
- Bản đồ thật mới phủ các lối đi robot qua; chưa khép kín toàn phòng, chưa đo sai số.
- Nav2 và YOLO trên robot thật chưa nghiệm thu.
- Chưa hiệu chỉnh/ghép camera–LiDAR để lấy khoảng cách từng vật thể.
- Chưa có bản đồ ngữ nghĩa.
- Chưa có số liệu tổng hợp về tỷ lệ đến đích, sai số và độ chính xác nhận diện.
- Chưa kiểm thử đầy đủ hiệu năng YOLO trên Jetson.

## 11. Xử lý lỗi

| Hiện tượng | Cách kiểm tra |
|---|---|
| Package không tìm thấy | Build và source đúng `install/setup.bash` |
| Không kết nối Webots | External controller, IP, cổng 1234 và firewall WSL |
| Node `/JetBot` hoặc `/jetbot_driver` trùng | Dừng đúng phiên launch cũ trước khi mở lại |
| `name 'false' is not defined` | Dùng `True/False` trong lệnh launch Nav2 |
| Thiếu frame `map`, AMCL yêu cầu pose | Map server, scan, odom và `2D Pose Estimate` |
| Mở Webots nhưng không chạy | Cần nguồn lệnh: teleop, né phản xạ hoặc Nav2 |
| `reached` rồi dừng | Bình thường; chọn lại `Nav2 Goal` để gửi đích mới |
| Nhấn `i` không tác dụng | Focus terminal teleop; kiểm tra Play và `/cmd_vel` |
| Bản đồ méo/tường đôi | Kiểm tra odometry, TF, thời gian và scan |
| `Missing model` | Kiểm tra file `.pt` và `model_path` |
| `WAIT_CAMERA` | Topic ảnh, publisher và Webots đang chạy |
| Không nhận bảng/cửa | Kiểm tra các lớp model hỗ trợ |
| Né độc lập `BLOCKED` | Kiểm tra scan, vật cản và không gian quay trước khi khởi động lại |

Nhiều publisher `/cmd_vel` có thể thuộc chuỗi lệnh nội bộ Nav2. Cần xác định nguồn; điều cần tránh là nhiều **chế độ độc lập** tranh lệnh motor.

## 12. Kiểm thử và bàn giao

### Checklist demo

- [ ] Một phiên mô phỏng/driver mong muốn.
- [ ] Scan, ảnh, odometry và TF cập nhật.
- [ ] Bản đồ đúng môi trường; scan khớp bản đồ.
- [ ] Chỉ một chế độ điều khiển motor hoạt động.
- [ ] Robot đến được các đích thử.
- [ ] Có lối thì né; hết lối thì dừng/báo thất bại.
- [ ] YOLO xuất ảnh/JSON và không gây trễ điều khiển đáng kể.
- [ ] Đã kiểm tra cách dừng và tình huống mất dữ liệu/lệnh.

| Bài thử | Kết quả cần ghi |
|---|---|
| Ít nhất 3 đích | Thành công/thất bại, thời gian, sai số cuối |
| Vật cản mới | Đường đi, khoảng hở, có va chạm không |
| Đường bị chặn | Robot xử lý hoặc báo lỗi thế nào |
| Nhận diện thật | Ảnh đúng/sai, lớp và thời gian xử lý |
| Mất lệnh/cảm biến | Cơ chế dừng có hoạt động không |

Chưa có báo cáo số liệu tổng hợp kèm bản source này; bổ sung sau mỗi đợt thử.

### Khi cập nhật repo

- Giữ đường dẫn được launch/config tham chiếu hoặc cập nhật cả nơi tham chiếu.
- Ghi lệnh chạy và thay đổi trong README/commit.
- Lưu đủ YAML và ảnh bản đồ; phân biệt mô phỏng và phòng thật.
- Không commit output build, môi trường Python hoặc thông tin đăng nhập.
- Với thay đổi lớn, tạo branch để thành viên phụ trách kiểm tra trước khi nhập vào bản chung.

## 13. Thành viên và tham khảo

Môn học: **CS532.R11 — Thị giác máy tính trong tương tác người–máy**, Khoa Khoa học Máy tính, Trường ĐH Công nghệ Thông tin – ĐHQG-HCM. Giảng viên hướng dẫn: **Nguyễn Ngọc Thừa**.

| MSSV | Thành viên | Đầu mối phụ trách |
|---|---|---|
| 24521725 | Đoàn Nguyễn Minh Thư | Phần cứng, kết nối, cảm biến và thử JetBot thật |
| 24520261 | Nguyễn Đức Danh | SLAM, odometry, TF và bản đồ |
| 24521871 | Trần Thanh Trúc | Điều hướng, tránh vật cản, Nav2 và tích hợp mô phỏng |
| 24521755 | Nguyễn Thị Như Thúy | Camera, YOLO và đánh giá nhận diện |

### Tài liệu tham khảo

README được đối chiếu với source bàn giao và tham khảo cách tổ chức tài liệu của các dự án chính thức:

- [NVIDIA JetBot](https://github.com/NVIDIA-AI-IOT/jetbot)
- [JetBot Getting Started](https://github.com/NVIDIA-AI-IOT/jetbot/blob/master/docs/getting_started.md)
- [Cyberbotics Webots ROS 2](https://github.com/cyberbotics/webots_ros2)
- [ROS 2 Humble trên Ubuntu](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html)
- [SLAM Toolbox — Humble](https://github.com/SteveMacenski/slam_toolbox/tree/humble)
- [Navigation2 — Humble](https://github.com/ros-navigation/navigation2/tree/humble)
- [Ultralytics Quickstart](https://docs.ultralytics.com/quickstart/)
- [NVIDIA PyTorch cho Jetson](https://docs.nvidia.com/deeplearning/frameworks/install-pytorch-jetson-platform/index.html)

### Giấy phép

Package `src/jetbot_slam` đi kèm LICENSE Apache-2.0. Giữ nguyên thông tin tác giả và giấy phép của phần kế thừa. Không mặc định giấy phép này bao phủ mọi model/thư viện; kiểm tra điều khoản từng thành phần trước khi phân phối.
