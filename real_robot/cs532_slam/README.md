# cs532_slam — mã chạy trên JetBot thật (ROS 1 Melodic)

Thư mục này là bản chép từ `~/cs532_slam` trên JetBot. Các script dùng đường dẫn tuyệt đối `/home/jetbot/cs532_slam/...`, nên khi dùng lại phải đặt thư mục ở đúng chỗ đó.

Kết quả chính: bản đồ [`maps/phong_that_v6_1.*`](../../maps/) (báo cáo mục 5.1, Hình b).

## File

| File | Chức năng |
|---|---|
| `start_mapping.sh` | Hỏi chiều cao LiDAR (cm) rồi chạy `launch/hector_waveshare.launch` |
| `launch/hector_waveshare.launch` | Driver RPLIDAR C1 + TF `base_link → laser` (yaw = π, LiDAR lắp ngược) + `hector_mapping` (3 mức đa phân giải trong bản v3) |
| `motor/ros_cmd_vel_bridge_v3.py` | Node ROS nhận `/cmd_vel`, giới hạn 0.08 m/s và 0.5 rad/s, chỉ đi thẳng hoặc quay tại chỗ, phải gõ `ARM-V3` để bật |
| `motor/motor_worker_v3.py` | Tiến trình Python 3 điều khiển động cơ qua thư viện `jetbot`; tự dừng nếu 0.25 s không có lệnh |
| `auto_mapping_v6_pilot.py` | Lớp điều khiển dùng chung: đọc `/scan` và `/slam_out_pose`, kiểm tra khoảng trống, đi thẳng có dừng sớm |
| `auto_mapping_v6_1.py` | Dựng bản đồ tự động: đi thẳng khi phía trước trống > 0.95 m, quay từng nấc ≤ 12° về phía thoáng, tự lưu bản đồ mỗi 10 bước |
| `guided_mapping.sh` + `floor_*.py` | Lái từng bước bằng phím F/L/R (bản trước v6, bị trôi góc) |
| `check_front_in_base.py` | Kiểm tra hướng phía trước của LiDAR trong hệ `base_link` |
| `compare_maps.py` | So sánh hai bản đồ `.pgm` |
| `replay/hector_offline.launch`, `replay/env.sh` | Dựng lại bản đồ từ rosbag (`use_sim_time`), không cần robot |

## Chạy dựng bản đồ tự động

Mỗi lệnh một cửa sổ SSH, sau khi `source /opt/ros/melodic/setup.bash` và `source ~/catkin_ws/devel/setup.bash`.

```bash
# 1. SLAM
bash ~/cs532_slam/start_mapping.sh
# 2. Động cơ (gõ ARM-V3 khi được hỏi)
python ~/cs532_slam/motor/ros_cmd_vel_bridge_v3.py
# 3. Tự dựng bản đồ (gõ AUTO-V61 khi được hỏi; Ctrl+C để dừng)
python ~/cs532_slam/auto_mapping_v6_1.py
```

Bản đồ được lưu vào `~/cs532_slam/maps/auto_mapping_v6_1_<thời gian>_step_XXX` và `..._final`.

**An toàn:** sàn trống, có người đứng cạnh sẵn sàng nhấc robot hoặc tắt nguồn.
