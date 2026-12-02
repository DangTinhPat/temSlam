# temSlam · demoSlam

Demo mô phỏng RB quét bmap1 bằng RGB + ToF, ToF 8×8 hoặc LiDAR 2D 360°.

| Nhóm | Vai trò |
| --- | --- |
| [obser/](obser/README.md) | Ba phương pháp SLAM, lệnh thu và phát lại, đầu ra và kiểm chứng |
| [vslam/](vslam/) | Adapter cuVSLAM RGB-D, căn hệ map và chẩn đoán pose |
| [simulation/](simulation/) | MuJoCo, scene, tuyến demo, thu cảm biến, tích hợp TSDF và trình xem |
| [firmware/](firmware/) | Bộ điều khiển cân bằng và di chuyển RB |
| `model/`, `cad/`, `tools/` | Mô hình robot và công cụ hỗ trợ |
| `datasets/` | Các phiên quét, log và mesh lưu ở máy chạy |

Xem [kiến trúc RGB-D](simulation/demo/architecture.html) và [hướng dẫn navigation bằng RViz](simulation/demo/navigation/README.md).
