# Bản vá kết nối WSL2 – Webots

Trên máy ban đầu của nhóm, driver `webots_ros2` trong WSL2 chọn nhầm địa chỉ IP của Windows nên báo `Cannot connect to Webots instance`. Nhóm đã dùng một bản vá Python đặt trong thư mục này và nạp trước khi launch:

```bash
export PYTHONPATH="$HOME/jetbot_slam_ws/compat${PYTHONPATH:+:$PYTHONPATH}"
ros2 launch jetbot_slam simulation.launch.py
```

## Cần bổ sung

Chép các file bản vá từ `~/jetbot_slam_ws/compat/` trên máy đã chạy được vào đây, rồi ghi lại:

| Mục | Nội dung |
|---|---|
| File trong thư mục | Chưa bổ sung |
| Bản vá thay đổi gì | Chưa bổ sung |
| Phiên bản `webots_ros2` đã thử | Chưa bổ sung (`apt show ros-humble-webots-ros2 \| grep Version`) |

Bản vá không được chứa IP cố định của một máy cụ thể. Nếu máy mới kết nối được mà không cần bản vá thì không nạp `PYTHONPATH` ở trên.
