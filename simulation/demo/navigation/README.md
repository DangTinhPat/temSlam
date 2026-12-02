# Navigation trên map2

Chạy từ môi trường ROS 2 của dự án có Python, SciPy và MuJoCo.

```bash
simulation/demo/navigation/run_map2.sh
```

RViz mở cùng robot MuJoCo trong scene bmap1 ba phòng. Đợi robot đứng cân bằng, sau đó dùng **2D Goal Pose** để chọn vị trí và hướng đích. **Publish Point** hủy hành trình. **2D Pose Estimate** xác nhận pose tại vị trí robot đang đứng. Pose demo lấy từ MuJoCo trong hệ tọa độ `map`.

Trong Displays, **Global costmap** hiển thị khoảng đệm chặn 25 cm và dải chi phí giảm dần bên ngoài. **Local costmap** chỉ tô phần thay đổi do ToF mới xác nhận. Bật **Local costmap - inspect values** để xem toàn bộ cửa sổ 3 m. A* dùng dải chi phí để ưu tiên đi xa vật cản hơn. DWA lấy mẫu cặp vận tốc tiến và quay theo giới hạn gia tốc, mô phỏng và kiểm tra cả đoạn phanh với lưới tĩnh và ToF. Lớp **Local DWA prediction** hiển thị cung dự đoán màu tím với chấm ở đầu cung, tối đa khoảng 12 cm ở tốc độ hiện tại. Khi quay tại chỗ, mũi tên tím chỉ hướng dự đoán. Đường cam là kế hoạch toàn cục và vệt xanh là quỹ đạo đã đi. Khi điểm ToF chắn hướng tiến, robot kiểm tra hai phía để tìm đường vòng nối lại tuyến A*. Lớp **Local detour** màu hồng hiển thị đường vòng đã chọn, và DWA bám nó bằng cung dự đoán màu tím. Ở cửa hẹp, robot giữ đích và chờ khi cả hai phía đều thiếu khoảng trống. Thêm `--controller p` để đối chiếu với bộ bám đường P.

Bản đồ gốc nằm ở `datasets/maps/map2/`. Lưới dùng ô 5 cm và giữ ô chưa biết ở trạng thái bị chặn khi lập đường.

Hai NPC đi ngang qua lối ra ở phía trong hai phòng nhỏ, vuông góc với hướng đi qua cửa. Lớp **Door NPCs - MuJoCo** hiển thị vị trí mô phỏng của cả hai. Costmap local chỉ nhận các điểm ToF, kể cả khi tắt lớp hiển thị NPC. Thêm `--no-npcs` vào lệnh chạy để thử cùng bản đồ với hai cửa trống.

## Navigation trên bản đồ LiDAR 360°

Chọn thư mục `lidar_map` trong phiên đã quét. Giữ `lidar.log`, `scan_route.json` và `live_capture.jsonl` của phiên để nạp các điểm tường đã tối ưu và căn phần hiển thị MuJoCo.

```bash
simulation/demo/navigation/run_map2.sh --lidar-2d --map "$session/lidar_map"
```

Encoder và IMU cung cấp dự đoán pose. ICP khớp LiDAR trực tiếp với các điểm mốc của bản đồ cố định. Pose MuJoCo phục vụ đo sai số và kiểm tra va chạm. Dùng **2D Pose Estimate** để đưa ra pose khởi tạo mới rồi chờ LiDAR xác nhận. Sau khi robot sẵn sàng, **2D Goal Pose** đặt đích cho A* và DWA. **LiDAR scan** hiển thị 360 tia trực tiếp, còn **Local costmap – confirmed LiDAR** hiển thị vật cản mới được xác nhận qua hai lượt quét. Demo giữ nhiễu đo LiDAR 1 cm mặc định.

Costmap toàn cục và cục bộ của bản LiDAR dùng chi phí giảm dần từ mỗi vật cản đến hết bán kính inflation 35 cm. RViz tô đỏ đậm sát vật cản và nhạt dần ra ngoài. Bộ kiểm tra va chạm dùng riêng bán kính chặn 25 cm.

Với LiDAR, DWA đặt giới hạn 0,32 m/s ở vùng thoáng, giảm dần về 0,16 m/s khi hành lang hẹp và giới hạn quay ở 0,60 rad/s. DWA nhìn trước tối đa 78 cm dọc đường A*, mô phỏng cả đoạn tăng tốc và dự đoán đến 3 giây trước khi kiểm tra đoạn phanh. Điểm vật cản trong tầm dừng được xét ngay ở scan đầu, còn các điểm xa được xác nhận qua hai scan. Nếu LiDAR xác nhận đoạn nối lại đường A* thông suốt trong 0,30 giây, DWA bỏ đường vòng và bám lại đường chính. Khi robot đã lệch khỏi đường cũ và không còn nối được tới waypoint tiếp theo, A* tính lại từ pose LiDAR hiện tại.

Trong RViz, **DWA candidate trajectories** hiển thị các cung DWA đang thử. Tia xanh là ứng viên qua bước kiểm tra theo mẫu, còn tia xám đã bị loại hoặc robot đang chờ. **Local DWA prediction** tô tím cung được chọn sau khi kiểm tra cả các đoạn giữa mẫu. Hai lớp cập nhật ở 20 Hz và bắt đầu hiển thị ngay khi DWA lập được quỹ đạo sau thao tác **2D Goal Pose**.
