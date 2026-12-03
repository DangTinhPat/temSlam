# ToF-only SLAM

Robot đo khoảng cách bằng ToF 8×8. Encoder và IMU cung cấp odometry ban đầu. PC chiếu tia ToF, khớp các lượt quét trên mặt phẳng và tối ưu pose graph khi tìm được lượt quay lại phù hợp.

```text
ToF + encoder + IMU → adapter trên SBC → TOFMAP qua TCP
→ PC ghi log và tính odometry → ToF-only SLAM → bản đồ và quỹ đạo
```

## Các file chính

| File hoặc thư mục | Khi nào dùng |
| --- | --- |
| [replay.py](replay.py) | Dựng bản đồ và quỹ đạo từ một phiên đã ghi. |
| [transport.py](transport.py) | Nhận dữ liệu từ robot trên PC. Cũng có chế độ gửi bằng Python. |
| [live_rviz.py](live_rviz.py) | Xuất bản đồ và quỹ đạo sang RViz. |
| [native/](native/) | Bộ gửi C++ trên SBC, mapper C++ và mã hiệu chuẩn dùng khi build. |
| [geometry.py](geometry.py), [contours.py](contours.py), [surface.py](surface.py) | Hiệu chuẩn ToF, trích viền và dựng mesh. |
| [tests/](tests/) | Kiểm thử từng phần của pipeline. |

## Xem ToF và TF trực tiếp từ RB1

Luồng live dùng UART `SENS` và ToF `F2`. RV ghi thời điểm nhận UART theo đồng hồ đơn điệu rồi chuyển tiếp cả hai nguồn qua TCP `8766`. Laptop ghép thời gian, lọc khoảng cách, tính odom bằng native mapper và phát `/odom`, `/tf`, `/tf_static`, `/tof_2d/points` và `/tof_2d/map`. Lưới live dùng odometry bánh và IMU trong hệ `odom`.

Trên RV, đặt `rv_sensor_relay.py` và `rb1_hcr1_probe.py` từ repo robot communication trong cùng thư mục. Dịch vụ VL53L8CX cần đang phát ở `127.0.0.1:9001`. Chạy relay bằng tài khoản có quyền đọc `/dev/ttyS2`.

```bash
sudo python3 /home/pico/data_bus/rv_sensor_relay.py --bind 10.10.61.244
```

Trên laptop, build `rb_tof_mapper` theo hướng dẫn bên dưới. Trong môi trường ROS 2, chạy node với thông số gá ToF và trục bánh của robot. Lệnh dưới dùng hình học CAD gần đúng cho tư thế chân cố định.

```bash
export ROS_DOMAIN_ID=47
python3 -m obser.tof_only.rv_live_rviz --host 10.10.61.244 \
  --mapper build/tof_only/rb_tof_mapper \
  --calibration simulation/scenarios/bmap1_demo_fixed_camera.xml \
  --radius .035 --track .2401998 --axle-x -.0092608 --axle-z -.0422856
```

Mở RViz trong cùng ROS domain bằng `rviz2 -d obser/tof_only/tof_live.rviz`. Cấu hình này đặt Fixed Frame thành `odom` và có sẵn các lớp TF, điểm ToF và bản đồ 2D.

## 1. Chuẩn bị robot và SBC

- Gắn ToF cố định và đọc đủ 64 ô. Đo vị trí, góc gá và xác định trường nhìn của cảm biến để cấu hình trên PC.
- Lấy quãng đường tích lũy của hai bánh, pitch, roll và yaw tích lũy từ gyro. Ghép chúng theo thời điểm ToF đo. Nếu giữ tư thế chân cố định khi quét, có thể dùng tọa độ tâm trục bánh tương ứng với tư thế đã đo.
- Kết nối SBC với cùng mạng LAN của PC. Bộ cân bằng và điều khiển bánh vẫn chạy trên robot.

Bộ gửi nhận các dòng đã đóng gói. Cần nối driver ToF và dữ liệu encoder/IMU của robot thật với định dạng dưới đây.

### Gói dữ liệu đầu vào

Mỗi dòng kết thúc bằng newline và chứa đủ 64 khoảng cách.

```text
TOFMAP t valid left right gyro_yaw pitch roll axle_x axle_z wheel_radius track head_yaw d0 ... d63
```

| Trường | Đơn vị và quy ước |
| --- | --- |
| `t` | Thời điểm đo ToF theo đồng hồ đơn điệu của SBC, tính bằng giây. Mỗi mẫu mới phải có timestamp lớn hơn mẫu trước. |
| `valid` | `1` khi tư thế và odometry hợp lệ, `0` khi mẫu không dùng được. |
| `left`, `right` | Quãng đường tích lũy của hai bánh, tính bằng mét. |
| `gyro_yaw`, `pitch`, `roll` | Góc yaw tích lũy liên tục từ gyro đã bù bias và góc nghiêng thân, tính bằng radian. |
| `axle_x`, `axle_z`, `wheel_radius`, `track` | Tọa độ tâm trục bánh trong hệ thân, bán kính bánh và khoảng cách hai bánh, tính bằng mét. |
| `head_yaw` | Đặt bằng `0` khi gá ToF cố định. |
| `d0` … `d63` | Khoảng cách theo tia, tính bằng mét, từ hàng trên xuống hàng dưới, mỗi hàng từ trái sang phải khi nhìn theo hướng cảm biến. Gửi `0` cho ô lỗi. |

## 2. Mở phiên nhận trên PC

Chạy các lệnh PC từ gốc repo trong [môi trường Python cho SLAM 2D](../README.md#dựng-bản-đồ-2d-bằng-cpu). Để thu dữ liệu robot thật, có thể build riêng mapper bằng CMake, một trình biên dịch C++17 và PyYAML:

```bash
python -m pip install PyYAML
cmake -S obser/tof_only -B build/tof_only -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE="$(command -v python)"
cmake --build build/tof_only --target rb_tof_mapper -j
```

Nếu chỉ phát lại một phiên đã thu đủ hai file log, có thể đi thẳng tới [bước dựng bản đồ](#4-dựng-và-xem-bản-đồ). Phần xem trực tiếp cần ROS 2 có `rclpy` và RViz.

Tạo `tof_robot.xml` với một thẻ `camera` tên `tof_camera`. Đặt `pos` theo mét, `xyaxes` gồm hướng phải và hướng lên của cảm biến trong hệ thân, và `fovy` theo độ. Tham khảo cấu trúc trong [scene mô phỏng](../../simulation/scenarios/bmap1_demo_fixed_camera.xml#L58) và dùng thông số của gá thật. Pipeline hiện sinh 64 hướng tia từ trường nhìn theo mô hình lưới 8×8.

Đặt `PC_IP` thành địa chỉ LAN của PC và chọn một thư mục phiên mới.

```bash
session=datasets/raw/tof-real-001
python3 -m obser.tof_only.transport receive "$session" \
  --bind "$PC_IP" --calibration tof_robot.xml --mapper build/tof_only/rb_tof_mapper
```

## 3. Gửi dữ liệu từ SBC

Chép [send.cpp](native/send.cpp) lên SBC Linux và build một lần bằng trình biên dịch C++17. Bộ gửi dùng thư viện chuẩn và socket Linux.

```bash
g++ -O2 -std=c++17 send.cpp -o rb_tof_send
```

Sau khi PC in `Listening on`, chạy lệnh sau trên SBC để thử với log đã có. Khi thu trực tiếp, đưa stdout của adapter driver vào stdin của cùng lệnh gửi.

```bash
./rb_tof_send "$PC_IP" < sensors.log
```

Nếu SBC dùng Python, có thể gửi bằng `python3 transport.py send "$PC_IP" < sensors.log`. Khi build từ repo trên Linux, target CMake `rb_tof_send` cũng tạo binary trong thư mục `bin/` của firmware build.

Cả hai đầu mặc định dùng TCP `8765`. Nếu đổi cổng, đặt cùng `--port` ở hai đầu. Mỗi kết nối tạo một phiên và giữ lại các frame đã nhận nếu gián đoạn. Dùng thư mục phiên mới khi kết nối lại. Lượt đầu có thể lái tay chậm một vòng, rồi kết thúc luồng gửi để PC hoàn tất phiên.

## 4. Dựng và xem bản đồ

Sau khi kết thúc truyền, chạy trên PC. `--10hz` giữ tối đa một frame trong mỗi khoảng 100 ms. `--two-rows` dùng hai hàng kề nhau để tạo lưới 2D.

```bash
python3 -m obser.tof_only.replay "$session" "$session/map_final" --10hz --two-rows
python3 -m obser.tof_only.live_rviz "$session" --result "$session/map_final"
```

Để xem trong lúc robot đang gửi, chạy `python3 -m obser.tof_only.live_rviz "$session"` trong một terminal riêng sau khi hai file log đã xuất hiện. Trong RViz đặt **Fixed Frame** là `map`, thêm lớp **Map** với topic `/tof_2d/map` và lớp **Marker** với topic `/tof_2d/path`.

| File | Nội dung |
| --- | --- |
| `sensors.log` | Frame ToF nhận từ SBC với timestamp gốc. |
| `odometry.jsonl` | Pose `x, y, yaw`, độ nghiêng, hình học trục, cờ trượt và covariance. |
| `tof_geometry.xml` | Bản sao hiệu chuẩn của phiên, được replay, RViz, trích viền và dựng mesh có dữ liệu tia tự nạp. |
| `map_final/occupancy.npz` | Lưới 5 cm với ô chưa rõ `-1`, ô trống `0` và vật cản `100`. |
| `map_final/loop.csv`, `loop.ply`, `metrics.json` | Quỹ đạo và point cloud sau tối ưu, cùng số scan, số cạnh đóng vòng và trạng thái hội tụ. |

Nếu replay báo thiếu dữ liệu đồng bộ, kiểm tra `sensors.log`, các dòng `valid` trong `odometry.jsonl` và `mapper.stderr`. Bộ replay cần ít nhất 20 mẫu hợp lệ sau khi lọc theo tần số.

## Mô phỏng bmap1

Để thu lượt mới, tuyến `bmap1_tof_explore_route.json` quét quanh phòng chính và vòng trong quanh sofa. Lệnh đầu in đường dẫn `SESSION` để dùng làm `session` cho lệnh phát lại.

```bash
python3 simulation/demo/live/headless.py --tof-only --speed-factor 3 --route simulation/demo/mapping/native/bmap1_tof_explore_route.json
python3 -m obser.tof_only.replay "$session" "$session/tof_explore_10hz" --10hz
```

Luồng thu ToF chạy từ đầu đến cuối trước khi tối ưu pose graph. `--10hz` giữ một mẫu theo mỗi ô thời gian 100 ms nếu có mẫu. Dùng cùng tùy chọn khi trích viền từ quỹ đạo này.

Thêm `--two-rows` vào lệnh phát lại để thử map 2D. Mỗi cột gộp hàng 2 và 3 từ trên xuống sau khi hiệu chỉnh pitch/roll và lọc cao độ 10–45 cm. Hai điểm cách nhau không quá 5 cm theo bán kính ngang được lấy trung bình tọa độ. Khi chênh lệch lớn hơn, bản thử giữ điểm gần hơn. Lưới `occupancy.npz` dùng ô 5 cm và lưu ba giá trị `-1` chưa rõ, `0` trống, `100` vật cản.

Tuyến `bmap1_tof_corner_revisit_route.json` cho robot nhìn góc đông nam theo cùng ba hướng ở lượt đi và lượt về. Khi xem bằng `live_rviz.py`, bản xem ban đầu dùng odom. Bộ xử lý chạy pose graph nền với dữ liệu đã thu và thay đồng thời bản đồ lẫn quỹ đạo khi có kết quả hội tụ. Mỗi lần giải cách nhau ít nhất 6 giây thực.

Để thử tinh chỉnh bản đồ 2D sau khi đóng vòng, dùng `--refine-walls`. Bộ tinh chỉnh tìm các đoạn tường thẳng dài có đủ quan sát, dùng chúng để hiệu chỉnh nhẹ pose và giữ ràng buộc đóng vòng. Bản đồ 5 cm được dựng lại từ các điểm ToF với pose đã sửa. `wall_refinement_lines` trong `metrics.json` bằng 0 nếu lượt quét thiếu hình học phù hợp hoặc bước tinh chỉnh bị loại.

```bash
python3 -m obser.tof_only.replay "$session" "$session/tof_2d_refined" --10hz --two-rows --refine-walls
python3 -m obser.tof_only.live_rviz "$session" --result "$session/tof_2d_refined"
```

Để quét cả ba phòng, dùng `simulation/demo/mapping/native/bmap1_tof_three_rooms_route.json`. Scene riêng `simulation/scenarios/bmap1_tof_three_rooms.xml` mở hai cửa bên. Tuyến đi qua cả hai cửa và dùng `look_yaw_deg` tại các điểm cần quay thân về phía góc tường, cửa hoặc sofa. Khi phát lại bản ghi ba phòng, truyền `--10hz --scene simulation/scenarios/bmap1_tof_three_rooms.xml`.

Tuyến `simulation/demo/mapping/native/bmap1_tof_living_room_dense_route.json` quét riêng phòng khách với hai cửa đóng. Tuyến dài khoảng 35 m, có 28 điểm và bổ sung các lượt quan sát gần sofa cùng một lượt qua phía trong phòng.

Phát lại tuyến bmap1 đã ghi bằng `sensors.log` và `odometry.jsonl`. Bản thử chiếu các tia ToF đã hiệu chuẩn, giữ điểm cao 10–95 cm, rồi căn chỉnh các nhóm điểm liên tiếp trên mặt phẳng XY. Pose graph dùng odom và chỉ thêm cạnh đóng vòng khi hai lượt quan sát đủ gần, khớp hai chiều và có đủ ràng buộc hình học. `live_capture.jsonl`, nếu có, chỉ dùng để chấm kết quả sau khi đã khóa các cạnh.

```bash
python3 -m obser.tof_only.replay "$session" "$session/tof_only_trial"
python3 -m pytest -q obser/tof_only/tests
```

Thư mục đầu ra mới chứa point cloud và quỹ đạo cho ba cấu hình gồm odom thuần, ghép scan cục bộ và pose graph có đóng vòng. `comparison.png` và `metrics.json` so với MuJoCo khi bản ghi có pose tham chiếu. Phép thử hiện dùng gá ToF cố định và hình học sàn phẳng của bmap1, chạy ngoại tuyến với NumPy, SciPy và Matplotlib.

## Trích viền và dựng mesh

Để trích viền từ các mẫu ToF và pose đã đóng vòng, chạy lệnh sau.

```bash
python3 -m obser.tof_only.contours "$session" "$session/tof_only_trial/loop.csv" "$session/tof_only_trial/contours.csv"
```

Các công cụ ưu tiên `--scene` nếu bạn truyền rõ, rồi đến hiệu chuẩn trong phiên hoặc scene ghi trong tuyến quét. Dùng cùng tùy chọn `--10hz` như lúc tạo quỹ đạo.

CSV liệt kê các cặp đầu mút XY theo mét. Mặc định, bộ trích viền dùng mẫu ở cao độ 10–65 cm, nối khe tối đa 16 cm và giữ khe mở nếu có tia đi xuyên từ ít nhất ba khung. Có thể chỉnh bằng `--height` và `--max-gap`. Cầu nối RViz đọc `contours.csv` khi khởi động và xuất Marker trên `/scan3d/contours`.

Để dựng bề mặt 3D trực tiếp từ point cloud đã đóng vòng, dùng SciPy và Trimesh:

```bash
python3 -m obser.tof_only.surface "$session/tof_only_trial/loop.ply" "$session/tof_only_trial/tof_surface.stl"
bash simulation/demo/viewer/run_clay_rviz.sh "$session/tof_only_trial/tof_surface.stl"
```

Bộ dựng mặt tam giác hóa các cụm điểm có hướng bề mặt gần nhau và giới hạn độ dài cạnh bằng `--max-edge` (mặc định 0,18 m). STL biểu diễn các vùng có điểm hỗ trợ và có thể hở ở phần quét thưa.

Để ghép theo mảng mặt và kiểm tra khe bằng các tia ToF, dùng cùng quỹ đạo đã tạo `loop.ply`:

```bash
python3 -m obser.tof_only.surface "$out/loop.ply" "$out/tof_surface_patches.stl" --session "$session" --trajectory "$out/loop.csv" --10hz
```

`out` là thư mục đầu ra của lần phát lại. Bỏ `--10hz` nếu quỹ đạo dùng chế độ 5 Hz. Tia xuyên qua vùng thiếu điểm trên một mảng có thể loại tam giác nếu được quan sát ở ít nhất ba khung. Bề mặt cong hoặc phần còn lại vẫn dùng phép ghép điểm cục bộ.

Để xem riêng phần có dữ liệu đo, đặt đầu ra chính là `tof_surface_observed.stl` và thêm `--interpolated "$out/tof_surface_interpolated.stl"`. Bộ dựng mặt kiểm bốn vị trí trong mỗi tam giác. Một tam giác thuộc lớp có đo khi cả bốn vị trí đều có điểm ToF đo trực tiếp trong vòng 4 cm, nằm cách mặt phẳng tam giác tối đa 2,5 cm, với tổng cộng ít nhất ba khung cung cấp bằng chứng.

Khi có bản ghi ToF, bộ dựng mặt hướng pháp tuyến về phía cảm biến đã đo. Với mesh mở, có thể chạy `run_clay_rviz.sh --two-sided "$out/tof_surface_observed.stl"` để xoay xem được cả hai phía. Chế độ này tạo bản hiển thị tạm từ cùng hình học.

Thêm `--smooth` để làm mịn đầu ra chính trong khi ghim cạnh sắc và ranh giới lỗ. Khi tách lớp, các tam giác có thay đổi được kiểm tra lại bằng điểm ToF. Có thể thêm `--min-component-area .001` để lọc các mảnh rời có diện tích dưới 10 cm².

`--fill 1.5` tăng giới hạn cạnh riêng cho phần vá trên mảng từ 18 lên 27 cm ở cấu hình mặc định. Phần nối thêm chỉ được xuất sang lớp nội suy và vẫn qua kiểm tra tia ToF. Cần truyền `--interpolated` khi dùng trọng số trên 1.
