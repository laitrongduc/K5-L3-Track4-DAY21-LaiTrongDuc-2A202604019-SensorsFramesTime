# Tự đánh giá (Reflection)

## Dùng AI

| Công cụ | Dùng cho việc gì | Chỗ AI gợi ý sai và cách bạn phát hiện |
|---|---|---|
| Antigravity (Gemini 4 Neon) | Hỗ trợ triển khai 21 TODO trong `starter/`, kiểm tra test từng CP và tổng hợp số liệu từ `results/` vào báo cáo | Chưa ghi nhận gợi ý sai trực tiếp làm hỏng code, nhưng vẫn tự kiểm chứng toàn bộ bằng cách: chạy `pytest` cô lập từng CP, kiểm tra `inv_T` với monkeypatch chặn `np.linalg.inv`, đối chiếu các con số trong `cp1_sensors.json`, `cp4_extrinsics.json`, `cp5_time.json`, `cp5_deskew.json` và xem trực quan 4 biểu đồ PNG |

Nếu không dùng AI, ghi "không dùng" trong bảng. Mô tả một kết quả bạn tự kiểm chứng và cách kiểm tra: đã tự kiểm chứng việc tách lệch xoay `θ` và lệch tịnh tiến `d` trên `fig_cp4_du_vs_Z.png` và dấu của `du = a + b/Z`: `d = -0.0519 m` (LiDAR dịch sang phải `-y_B`, tức `+x_C`) làm tâm cọc trong `{C}` dịch sang trái nên `u_LiDAR < u_cam` ở cọc gần (`b < 0`), khớp với đồ thị dốc xuống về phía `1/Z` lớn và `rms_after_px = 0.036 px`.

## Việc tốn nhiều thời gian nhất

Kiểm tra kỹ quy ước dấu và thứ tự nhân ma trận giữa các hệ `{L}`, `{B}`, `{W}`, `{C}` ở CP3–CP5 (đặc biệt là biến đổi ngược `{W} → {B}` tại `t_cam` và `t_0` trong `project_center_at_camera_time` và `deskew_scan`), cùng việc đối chiếu từng số đo trong `results/` với biểu đồ PNG để đảm bảo không nhầm dấu hoặc nhầm đơn vị `ms`/`s`, `cm`/`m`.

## Một điều bạn sẽ kiểm tra ngay khi làm với robot thật

Kiểm tra đồng bộ thời gian phần cứng/PTP giữa camera, LiDAR và odometry (đo thực tế `τ` và jitter thay vì tin `scan_stamp` của driver) trước khi chạy hiệu chuẩn extrinsics trên robot thật.
