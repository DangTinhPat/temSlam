# Navigation trên map2

Chạy từ môi trường ROS 2 của dự án có Python, SciPy và MuJoCo.

```bash
simulation/demo/navigation/run_map2.sh
```

RViz mở cùng robot MuJoCo trong scene bmap1 ba phòng. Đợi robot đứng cân bằng, sau đó dùng **2D Goal Pose** để chọn vị trí và hướng đích. **Publish Point** hủy hành trình. **2D Pose Estimate** xác nhận pose tại vị trí robot đang đứng. Pose demo lấy từ MuJoCo trong hệ tọa độ `map`.

Trong Displays, **Global costmap** hiển thị khoảng đệm chặn 25 cm và dải chi phí giảm dần bên ngoài. **Local costmap** chỉ tô phần thay đổi do ToF mới xác nhận. Bật **Local costmap - inspect values** để xem toàn bộ cửa sổ 3 m. A* dùng dải chi phí để ưu tiên đi xa vật cản hơn. DWA lấy mẫu cặp vận tốc tiến và quay theo giới hạn gia tốc, mô phỏng và kiểm tra cả đoạn phanh với lưới tĩnh và ToF. Lớp **Local DWA prediction** hiển thị cung dự đoán màu tím với chấm ở đầu cung, tối đa khoảng 12 cm ở tốc độ hiện tại. Khi quay tại chỗ, mũi tên tím chỉ hướng dự đoán. Đường cam là kế hoạch toàn cục và vệt xanh là quỹ đạo đã đi. Khi điểm ToF chắn hướng tiến, robot kiểm tra hai phía để tìm đường vòng nối lại tuyến A*. Lớp **Local detour** màu hồng hiển thị đường vòng đã chọn, và DWA bám nó bằng cung dự đoán màu tím. Ở cửa hẹp, robot giữ đích và chờ khi cả hai phía đều thiếu khoảng trống. Thêm `--controller p` để đối chiếu với bộ bám đường P.

Bản đồ gốc nằm ở `datasets/maps/map2/`. Lưới dùng ô 5 cm và giữ ô chưa biết ở trạng thái bị chặn khi lập đường.

Hai NPC đi ngang qua lối ra ở phía trong hai phòng nhỏ, vuông góc với hướng đi qua cửa. Lớp **Door NPCs - MuJoCo** hiển thị vị trí mô phỏng của cả hai. Costmap local chỉ nhận các điểm ToF, kể cả khi tắt lớp hiển thị NPC. Thêm `--no-npcs` vào lệnh chạy để thử cùng bản đồ với hai cửa trống.
