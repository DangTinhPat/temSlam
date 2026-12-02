# LiDAR 2D 360° + wheel/IMU

- [replay.py](replay.py) dựng bản đồ và quỹ đạo từ `lidar.log`. Đây là lệnh chính để bắt đầu.
- [localization.py](localization.py) định vị robot trên bản đồ đã dựng.
- [tests/](tests/) chứa kiểm thử khớp scan, đóng vòng và định vị.

## Dựng bản đồ bằng CPU

Cài [môi trường Python cho SLAM 2D](../README.md#dựng-bản-đồ-2d-bằng-cpu). Từ gốc repo, đặt `session` thành thư mục chứa `lidar.log`, rồi chạy:

```bash
python -m obser.lidar_2d.replay "$session/lidar.log" "$session/lidar_map"
```

Có thể chạy lệnh trên từ log đã thu mà không mở giao diện. Kết quả gồm ảnh `map.png`, bản đồ ROS `map.pgm` và `map.yaml`, lưới `occupancy.npz`, quỹ đạo CSV và `metrics.json`.

## Thu dữ liệu trong MuJoCo

Lệnh thu mặc định chạy tuyến quanh phòng khách bmap1. Dùng đường dẫn `SESSION` cho lệnh phát lại.

```bash
python3 simulation/demo/live/headless.py --lidar-2d --speed-factor 3
```

MuJoCo mô phỏng 360 tia mỗi lượt, cách nhau 1°, ở 10 Hz theo thời gian mô phỏng. Mặt quét nằm ngang, cao 23 cm so với tâm trục bánh để cắt qua phần thân dưới của sofa bmap1, với dải đo 5 cm đến 8 m. Runner ghi LiDAR và pose wheel/IMU để dựng map. `live_capture.jsonl` ghi pose tham chiếu của MuJoCo để đối chiếu riêng.

Mỗi khoảng cách đo hợp lệ mặc định được cộng nhiễu Gauss độc lập, trung bình 0 và độ lệch chuẩn 1 cm. Đặt `RB1_SIM_ARGS="--lidar-noise-std-m 0"` trước lệnh thu để chạy đối chứng lý tưởng, hoặc truyền độ lệch chuẩn khác theo mét. Dòng `LIDAR2D_CONFIG` trong `lidar.log` ghi mức nhiễu và seed của phiên.

LiDAR và ToF dùng chung lõi SLAM phẳng. Odometry cung cấp dự đoán, ICP point-to-line khớp scan, và pose graph hiệu chỉnh các lượt quay lại. LiDAR 360° có thể khớp cả lượt quay lại với hướng ngược. Thêm `--gui` vào lệnh thu để xem robot trong MuJoCo. Để quét cả ba phòng, truyền `--route simulation/demo/mapping/native/bmap1_tof_three_rooms_route.json`.

Mỗi dòng `LIDAR2D` trong `lidar.log` gồm thời điểm (s), pose odometry `x y yaw` (m, rad), tầm tối đa (m) và 360 khoảng cách (m), bắt đầu từ hướng tiến và tăng ngược chiều kim đồng hồ. Giá trị `-1` là tia hết tầm, `0` là tia quá gần hoặc không hợp lệ.

## Navigation trên bản đồ đã quét

Giữ `lidar.log`, `scan_route.json` và `live_capture.jsonl` cạnh thư mục `lidar_map` trong phiên mô phỏng. Bộ định vị ghép scan LiDAR hiện tại với bản đồ cố định trước khi A* và DWA điều khiển robot.

```bash
simulation/demo/navigation/run_map2.sh --lidar-2d --map "$session/lidar_map"
```

Xem [hướng dẫn navigation và các lớp RViz](../../simulation/demo/navigation/README.md#navigation-trên-bản-đồ-lidar-360).
