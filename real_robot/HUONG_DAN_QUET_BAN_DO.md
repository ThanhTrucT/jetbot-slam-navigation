# Hướng dẫn quét bản đồ phòng thật bằng JetBot + RPLIDAR C1

Làm lần lượt từ trên xuống. Mỗi bước có **"Đạt khi"**: chưa đạt thì không làm bước sau.

Cần 2 người: **A** cầm laptop (gõ lệnh, xem RViz), **B** lo robot và phòng.
Thời gian: khoảng 60–90 phút cho lần đầu.

> Không ghi IP, mật khẩu vào repo hay báo cáo. Bên dưới dùng `<IP_JETBOT>`.

---

## Phần 0. Chuẩn bị đồ dùng

- [ ] JetBot pin đầy (OLED hiển thị trên 11 V). Pin yếu thì robot đi giật, LiDAR quay không đều.
- [ ] Laptop có WSL (Ubuntu), cùng mạng WiFi với JetBot.
- [ ] Đầu thu USB của tay cầm **cắm vào laptop** (không cắm vào JetBot), vì Jupyter đọc tay cầm qua trình duyệt.
- [ ] Thước dây ≥ 5 m, băng dính giấy, một hộp carton phẳng, điện thoại để chụp và quay.

---

## Phần 1. Chép file lên JetBot (một lần)

Trên laptop, trong WSL, đứng ở thư mục repo:

```bash
scp real_robot/hector_mapping_c1.launch jetbot@<IP_JETBOT>:~/
scp real_robot/rplidar_c1_compat.launch jetbot@<IP_JETBOT>:~/catkin_ws/src/rplidar_ros/launch/
```

SSH vào JetBot và cài gói (JetBot cần có Internet):

```bash
ssh -X jetbot@<IP_JETBOT>
sudo apt update
sudo apt install ros-melodic-hector-mapping ros-melodic-hector-trajectory-server ros-melodic-map-server
mkdir -p ~/maps ~/bags
```

**Đạt khi:** lệnh `rospack find hector_mapping` (sau khi `source /opt/ros/melodic/setup.bash`) in ra đường dẫn.

---

## Phần 2. Chuẩn bị phòng

1. Xếp **ghế đẩy sát vào gầm bàn**, cất balo, túi dưới sàn. LiDAR nằm thấp nên chỉ thấy chân bàn ghế; càng ít chân rời càng dễ so khớp.
2. Mở hết cửa tủ thì đóng lại; **kéo rèm** nếu có cửa kính (kính làm tia xuyên qua hoặc phản xạ sai).
3. Mời mọi người ra ngoài. Chỉ A và B ở trong phòng, **đứng yên ở một góc** khi robot chạy.
4. Chọn **điểm xuất phát**: giữa phòng, cách tường ≥ 1 m, mũi robot hướng về bức tường dài nhất. Dán băng dính đánh dấu vị trí và hướng (vẽ mũi tên). Điểm này sẽ dùng lại khi chạy Nav2.
5. Chụp 1–2 ảnh toàn cảnh phòng từ góc (không chụp mặt người) để đối chiếu trong báo cáo.

---

## Phần 3. Đo kích thước (làm trước khi quét)

| Cần đo | Cách đo | Ghi vào |
|---|---|---|
| Chiều dài, chiều rộng phòng | Thước dây **sát sàn, ngang độ cao LiDAR**, từ tường tới tường | Báo cáo mục 5.1 |
| Chiều cao tâm LiDAR so với sàn | Thước | `laser_z` (trừ đi bán kính bánh) |
| LiDAR lệch tới/lui so với **tâm trục hai bánh** | Thước, dương nếu LiDAR ở phía trước | `laser_x` |
| Đường kính bánh, khoảng cách hai bánh | Thước kẹp hoặc thước | Báo cáo bảng JetBot |

Ví dụ LiDAR cao 14 cm so với sàn, bánh bán kính 3 cm, lệch tới 2 cm thì `laser_x:=0.02 laser_z:=0.11`.

---

## Phần 4. Bật hệ thống và kiểm tra (chưa di chuyển robot)

Mở **3 cửa sổ WSL** trên laptop, cửa sổ nào cũng `ssh -X jetbot@<IP_JETBOT>` rồi:

```bash
source /opt/ros/melodic/setup.bash
source ~/catkin_ws/devel/setup.bash
```

**Cửa sổ 1 — chạy dựng bản đồ** (tắt mọi driver/script LiDAR đang chạy trước, nếu không cổng bị chiếm):

```bash
roslaunch ~/hector_mapping_c1.launch laser_x:=0.02 laser_z:=0.11
```

Đạt khi: log có `RPLIDAR S/N`, `Health status: 0` và không có dòng đỏ liên tục.

**Cửa sổ 2 — kiểm tra số liệu**:

```bash
rostopic hz /scan
```

Đạt khi: khoảng 10 Hz, ổn định (Ctrl+C để dừng). Ghi lại số này vào báo cáo.

```bash
rostopic echo -n 1 /scan | grep -E 'angle_increment|range_min|range_max'
rosrun tf tf_echo map base_link
```

Đạt khi: `tf_echo` in ra Translation gần `[0, 0, 0]`.

**Cửa sổ 3 — RViz**:

```bash
rviz
```

Cửa sổ RViz hiện trên Windows (nhờ WSLg). Cấu hình:

1. `Global Options → Fixed Frame` = `map`.
2. `Add → By topic`: `/map` (Map), `/scan` (LaserScan, chỉnh `Size` = 0.03, màu đỏ), `/trajectory` (Path).
3. `Add → TF` để thấy trục robot.
4. `File → Save Config As` → `~/quet.rviz` để lần sau mở bằng `rviz -d ~/quet.rviz`.

RViz qua mạng có thể chậm 1–2 giây; không sao.

### Kiểm tra hướng LiDAR (bắt buộc)

B đặt hộp carton **thẳng trước mũi robot, cách 0,5 m**.

- Đạt khi: trên RViz, cụm điểm đỏ của hộp nằm **phía trước trục X màu đỏ** của `base_link`, cách khoảng 0,5 m.
- Nếu hộp hiện **phía sau**: Ctrl+C cửa sổ 1, chạy lại có thêm `laser_yaw:=3.14159`.
- Nếu hộp hiện **bên trái/phải**: thử `laser_yaw:=1.5708` hoặc `laser_yaw:=-1.5708`.

Ghi lại giá trị `laser_yaw` đúng. Cất hộp đi.

### Kiểm tra robot không tự che

Robot đứng ở điểm xuất phát (trống ≥ 1 m xung quanh). Đạt khi: **không có điểm đỏ nào sát quanh robot** (trong vòng 20 cm).

---

## Phần 5. Ghi rosbag (để dựng lại bản đồ mà không cần robot)

Cửa sổ 2:

```bash
cd ~/bags
rosbag record -O phong_A /scan /tf /tf_static
```

Để chạy suốt quá trình quét. Nếu bản đồ hỏng do tham số, có thể dựng lại từ file này (Phần 9) thay vì quét lại.

---

## Phần 6. Xóa bản đồ cũ và bắt đầu quét

Đặt robot đúng dấu băng dính. Mở cửa sổ WSL thứ 4 (SSH như trên) và xóa bản đồ để bắt đầu sạch:

```bash
rostopic pub -1 /syscommand std_msgs/String "data: 'reset'"
```

**Đứng yên 5 giây** cho bản đồ đầu tiên ổn định.

### Cách lái

Mở trình duyệt trên laptop: `http://<IP_JETBOT>:8888` (mật khẩu Jupyter mặc định `jetbot`).
Mở `Notebooks/teleoperation/teleoperation.ipynb`, chạy các ô **phần tay cầm và motor** (bỏ qua phần camera). Bấm một nút trên tay cầm để trình duyệt nhận.

**Gạt cần thật nhẹ.** Mục tiêu:

| | Tối đa |
|---|---|
| Đi thẳng | khoảng 0,1 m/s (đi 1 m mất ~10 giây) |
| Quay | khoảng 1/4 vòng mất ≥ 5 giây |

Không có tay cầm: đẩy robot bằng tay **thật chậm**, cúi thấp sau robot, giữ robot không nghiêng. Chân người sẽ hiện trên bản đồ một chút nhưng thường bị xóa khi robot đi qua.

### Lộ trình

```
   ┌────────────────────────────┐
   │  ←───────────────────────  │
   │ │                       ↑ │
   │ │   (dãy bàn)           │ │
   │ │ ──→ lối giữa ──→      │ │
   │ ↓                       │ │
   │  ───────────────────────→  │
   │            ★ xuất phát      │
   └────────────────────────────┘
```

1. Từ ★ đi thẳng về phía bức tường dài, dừng cách tường ~0,7 m.
2. Quay 90° **từng nấc 45°, mỗi nấc dừng 2 giây**.
3. Đi **song song tường, cách tường 0,5–0,8 m**, hết một vòng quanh phòng. Mỗi góc phòng: quay từng nấc như bước 2.
4. Đi thêm qua **các lối giữa dãy bàn**.
5. **Quay về đúng ★**, quay đúng hướng ban đầu, đứng yên 5 giây.

### Theo dõi trên RViz khi quét (người A)

| Thấy gì | Làm gì |
|---|---|
| Điểm đỏ `/scan` **trùng** đường đen trên bản đồ | Tốt, đi tiếp |
| Điểm đỏ **lệch** khỏi tường đen, nhưng ít | Dừng robot 3–5 giây cho khớp lại |
| Tường bị **nhân đôi**, bản đồ xoay lệch | Hỏng: dừng, đưa robot về ★, chạy lệnh `reset` ở trên, quét lại (chậm hơn) |
| Đường `/trajectory` nhảy cóc | Hỏng như trên |

---

## Phần 7. Kiểm tra bản đồ trước khi lưu

Đạt khi **đủ cả 4**:

- [ ] Tường đen **liền mạch** bao quanh phòng, đúng hình dạng phòng.
- [ ] Sàn trắng phủ kín các lối robot đi qua.
- [ ] Không có bức tường nào bị **nhân đôi** hoặc lệch góc.
- [ ] Khi về ★, robot trên RViz nằm đúng chỗ xuất phát (đường `/trajectory` khép kín).

Đo kiểm trên RViz: chọn công cụ **Measure** trên thanh công cụ, bấm vào hai bức tường đối diện, đọc khoảng cách ở thanh trạng thái dưới cùng. So với số đo thước dây ở Phần 3.

---

## Phần 8. Lưu bản đồ, chụp hình

Theo thứ tự, **trước khi tắt** cửa sổ 1:

1. **Chụp màn hình RViz** (Win+Shift+S) có bản đồ + `/scan` đỏ + đường `/trajectory`. Lưu `ban_do_that_rviz.png`.
2. Lưu bản đồ (cửa sổ 4):

   ```bash
   rosrun map_server map_saver -f ~/maps/phong_A_that
   ```

   Đạt khi: có `phong_A_that.pgm` và `phong_A_that.yaml` trong `~/maps`.
3. Cửa sổ 2: Ctrl+C dừng `rosbag record`.
4. Tắt cửa sổ 1 (Ctrl+C).

Chép về laptop (WSL, trong thư mục repo):

```bash
scp jetbot@<IP_JETBOT>:~/maps/phong_A_that.* maps/
python3 tools/map_to_png.py maps/phong_A_that.yaml -o docs/images/ban_do_that.png --title "Phòng học thật"
```

Script in ra kích thước vùng đã quét và diện tích trống; ghi lại.

### Video demo

Quay **cùng lúc**: điện thoại quay robot chạy trong phòng, laptop quay màn hình RViz (Win+Alt+R hoặc OBS). Khi dựng video, ghép hai cảnh cạnh nhau. Không đưa video vào repo, chỉ để link.

---

## Phần 9. Nếu bản đồ chưa đạt

| Hiện tượng | Nguyên nhân thường gặp | Cách sửa |
|---|---|---|
| Chỉ có vùng quanh điểm xuất phát | Robot chưa đi, hoặc TF sai | Kiểm tra `tf_echo map base_link` thay đổi khi robot đi |
| Tường nhân đôi, lệch khi quay | Quay nhanh | Quay từng nấc 45°, dừng 2 giây |
| Tia trắng dài xuyên ra ngoài | Cửa, kính, khe chân bàn | Đóng cửa, kéo rèm, che bằng tấm bìa |
| Chấm đen rải rác giữa phòng | Người đi lại, chân ghế | Mời người ra ngoài, xếp ghế |
| Vòng điểm sát robot | LiDAR chạm thân robot | Lắp lại LiDAR, hoặc tăng `laser_min_dist` |

Dựng lại từ rosbag (không cần robot, chạy trên JetBot):

```bash
# Cửa sổ 1
roslaunch ~/hector_mapping_c1.launch use_driver:=false use_sim_time:=true laser_x:=0.02 laser_z:=0.11
# Cửa sổ 2
rosbag play --clock ~/bags/phong_A.bag
# Khi phát xong, cửa sổ 3
rosrun map_server map_saver -f ~/maps/phong_A_that_v2
```

---

## Phần 10. Gửi lại cho nhóm

- [ ] `phong_A_that.pgm`, `phong_A_that.yaml`
- [ ] `ban_do_that.png` (từ script), `ban_do_that_rviz.png` (chụp RViz)
- [ ] Ảnh toàn cảnh phòng
- [ ] Số liệu: tần số `/scan`, `laser_x`, `laser_z`, `laser_yaw` đã dùng, kích thước phòng đo bằng thước và trên bản đồ
- [ ] File `phong_A.bag` (để riêng, không đưa vào repo)
- [ ] Link video
