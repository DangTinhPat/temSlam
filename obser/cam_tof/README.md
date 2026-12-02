# RGB + ToF

- [fusion.py](fusion.py) là điểm vào của khối hợp nhất RGB và ToF. Worker mô phỏng gọi khối này để tạo ảnh độ sâu cho cuVSLAM.
- [depth_support.py](depth_support.py) kiểm tra độ sâu theo các vùng đo ToF.
- [deltar/](deltar/) chứa mã mô hình DELTAR và hướng dẫn tải trọng số.

Xem [luồng RGB-D và lệnh chạy demo](../README.md#rgb--tof-với-cuvslam).
