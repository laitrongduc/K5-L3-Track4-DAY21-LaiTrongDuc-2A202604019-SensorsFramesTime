# Báo cáo Lab Day 21: Cảm biến, hệ toạ độ và thời gian

## 1. Dự đoán

Điền mục này **trước** khi viết mã, và không sửa lại sau đó. Bạn sẽ đối chiếu dự đoán với kết quả ở mục 6.

| # | Câu hỏi | Dự đoán và lý do |
|---|---|---|
| 1 | Robot đứng yên mà điểm LiDAR vẫn lệch khỏi cọc trong ảnh. Nguyên nhân là gì? | Do sai số lắp đặt hình học (extrinsics `T_B_L` khai báo bị lệch góc xoay hoặc lệch vị trí ngang so với lắp thật trên robot). |
| 2 | Khi robot chạy, điểm LiDAR lệch thêm theo hướng chạy. Nguyên nhân là gì? | Do độ trễ đồng bộ thời gian (`τ`) giữa timestamp LiDAR và camera; trong lúc trễ robot đã di chuyển thêm nên điểm LiDAR chiếu bị lệch theo hướng chuyển động. |
| 3 | Loại lệch nào thay đổi theo khoảng cách tới vật, và thay đổi thế nào? | Lệch tịnh tiến ngang `d` thay đổi theo khoảng cách: giảm tỉ lệ nghịch với độ sâu (`Δu ≈ f·d/Z`, cọc càng gần lệch càng nhiều); còn lệch xoay `θ` gần như không đổi theo khoảng cách. |
| 4 | Loại lệch nào thay đổi theo vận tốc, và thay đổi thế nào? | Lệch do trễ thời gian `τ` thay đổi tỉ lệ thuận với vận tốc (`Δx ≈ v·τ`), chạy nhanh gấp đôi thì lệch gấp đôi. |
| 5 | Đoạn nào (S0 đứng yên, S1 chạy 1,5 m/s, S2 chạy 0,75 m/s, S3 quay 90°/s) đo độ lệch thời gian rõ nhất? | Đoạn S3 quay tại chỗ 90°/s đo rõ nhất vì tốc độ góc lớn làm mọi cọc đều dịch góc nhanh trên ảnh (`Δu` lớn), tiếp đến là S1 (1,5 m/s), S2 (0,75 m/s), còn S0 đứng yên không đo được. |
| 6 | Khi mất GNSS 30 s, nguồn nào đáng tin nhất: IMU, encoder hay giữ nguyên mẫu GNSS cuối? | Encoder đáng tin nhất vì sai số chỉ tăng tuyến tính theo quãng đường (do sai số hệ số bánh xe), trong khi IMU tích phân hai lần bị trôi bậc hai theo `t²` do bias gia tốc, còn giữ mẫu GNSS cuối sai đúng bằng cả quãng đường đi được. |

## 2. Cảm biến (CP1)

Lấy số từ `results/cp1_sensors.json`:

| Luồng | Tần số đo được (Hz) | Khoảng mất mẫu (thời điểm, độ dài) | Độ cũ p95 của mẫu khi có ảnh (ms) |
|---|---|---|---|
| camera | 29.99 | [4.541 s, 0.067 s], [5.506 s, 0.068 s] (2 khoảng mất khung) | — |
| LiDAR | 10.00 | không có | 99.79 |
| odom | 100.00 | không có | 9.86 |
| GNSS | 10.00 | [11.950 s, 3.100 s] (1 khoảng mất tín hiệu 3.1 s) | 2052.34 |

Sai số vị trí sau 30 s mất GNSS (m): IMU 31.65, encoder 0.66, giữ mẫu GNSS cuối 45.00.

Vì sao sai số vị trí của IMU tăng theo t²: Vì tích phân hai lần gia tốc có sai số thiên vị không đổi `b_a` tạo ra sai số vận tốc `Δv(t) = b_a·t` và sai số vị trí `Δp(t) = ½·b_a·t²` (trong `fig_cp1_drift.png`, đường IMU cong bậc hai lên 31.65 m ở 30 s).

## 3. Bảng chẩn đoán (CP4, CP5)

| Triệu chứng | Nguyên nhân | Phép thử để phân biệt | Số đo trên log của bạn | Cách sửa | Sửa ở đâu |
|---|---|---|---|---|---|
| Đứng yên: lệch 6.92 px (RMS trên S0) | Sai số lắp đặt hình học của LiDAR (`T_B_L` lệch góc xoay `θ` và tịnh tiến ngang `d`) | Fit `du = a + b/Z` trên S0 (`fig_cp4_du_vs_Z.png`): cọc xa #6 (`Z = 34.70 m`) lệch `8.51 px`, cọc gần #1 (`Z = 5.69 m`) lệch `3.08 px` — phần hằng `a = 9.56 px` chứng tỏ có lệch xoay, độ dốc `b = -36.87 px·m` theo `1/Z` chứng tỏ có lệch ngang âm | θ = 0.687°, d = -5.19 cm; RMS tái chiếu trước/sau khi sửa: 6.92 / 0.036 px | Áp dụng `T_B_L_mới = make_T(rot_z(θ) @ R_cũ, t_cũ + (0, d, 0))` | Tệp hiệu chuẩn `calib_corrected.json` (tham số `T_B_L`); kiểm tra lại bằng S0 sau va chạm |
| Khi chạy: lệch 0.19 m ở 1.5 m/s | Độ lệch đồng bộ timestamp LiDAR `τ` (`scan_stamp` trễ hơn thời điểm bắt đầu vòng quét thật) và lỗi ghép `t_recv` thay vì `t_meas` | So độ dịch dọc `x_W` giữa S1 (1.500 m/s) và S2 (0.750 m/s) tại `τ = 0`: `0.1915 m / 0.0968 m = 1.98` (tỉ lệ 2:1 theo vận tốc); so đường cost `fig_cp5_cost.png`: S0 phẳng (`0.84–0.96 px`), S3 quay 90°/s tụ nhọn từ `210.69 px` về `1.17 px` tại `127.25 ms` | τ = 127.25 ms; độ dịch ở S1/S2 = 0.1915 / 0.0968 m (tỉ số 1.98; sau sửa còn 0.0006 / 0.0006 m) | Sửa driver gắn đúng `scan_stamp` (trừ `τ`), camera dùng `t_meas`, đồng thời nội suy pose tại `t_point = scan_stamp - τ + t_rel` và deskew trong pipeline | Driver gắn timestamp cảm biến (`τ`, `t_meas`) + bước nội suy pose & deskew trong `timing.py` |

Hình dẫn chứng: `results/fig_cp4_du_vs_Z.png`, `results/fig_cp5_cost.png`.

## 4. Đo được và không đo được

1. Vì sao từ dữ liệu này chỉ xác định được ᶜT_L, mà không tách được lỗi của ᴮT_L với lỗi của ᴮT_C? Vì toàn bộ phép đo so sánh trực tiếp tâm cọc LiDAR chiếu lên ảnh camera, tức chỉ quan sát được biến đổi tương đối `ᶜT_L = (ᴮT_C)⁻¹ · ᴮT_L`. Nếu cả `ᴮT_L` và `ᴮT_C` cùng quay hoặc cùng tịnh tiến một lượng như nhau trong `{B}`, tích `ᶜT_L` không đổi nên ảnh tái chiếu giống hệt nhau; không có ràng buộc ngoài (như mốc gắn cố định vào `{B}` hoặc đo hình học thân xe) thì không tách được hai sai số này.
2. Vì sao đường cost theo τ phẳng ở S0, đáy thoải ở S2 và đáy nhọn ở S3? Dẫn đường `curves.S0`–`curves.S3` trong `results/cp5_time.json` và hình cost. Ở S0 robot đứng yên nên pose `{W} ← {B}` không đổi theo thời gian, mọi giá trị `τ` đều cho cùng kết quả chiếu nên `curves.S0` nằm ngang phẳng trong `[0.837, 0.957] px`. Ở S2 robot chạy thẳng chậm `0.75 m/s` nên sai số `Δτ` chỉ dịch vị trí theo phương dọc trục nhìn, làm góc nhìn tới các cọc thay đổi rất ít: `curves.S2` chỉ biến thiên nhẹ trong `[1.231, 1.868] px`, đáy rất thoải. Ở S1 chạy `1.5 m/s` biến thiên rõ hơn (`[1.057, 16.605] px`), còn ở S3 robot quay tại chỗ `90°/s` làm phương chiếu ngang thay đổi trực tiếp theo `ω·Δτ`: trên `fig_cp5_cost.png`, `curves.S3` vọt lên `299.891 px` ở `-50 ms` và tạo đáy chữ V rất nhọn xuống `1.819 px` quanh `127.25 ms`.
3. Nếu chỉ có log đứng yên thì tìm được gì, không tìm được gì? Muốn hiệu chuẩn lại sau va chạm thì log cần có những đoạn chuyển động nào? Log đứng yên (S0) chỉ tìm được extrinsics `θ, d` của `ᶜT_L`, hoàn toàn không đo được `τ` vì robot không dịch chuyển. Sau va chạm vật lý, cần quay lại một đoạn đứng yên nhìn thấy nhiều cọc ở các khoảng cách gần–xa khác nhau để hiệu chuẩn lại extrinsics (`θ, d`), và thêm đoạn quay tại chỗ (như S3) hoặc kết hợp chạy thẳng nhiều tốc độ (S1/S2) để kiểm tra lại `τ` nếu có thay đổi phần cứng hoặc driver.
4. Trong `results/cp5_time.json`, τ theo calib ban đầu (`tau_initial_calib_ms`) là 124.75 ms. Chênh lệch ban đầu trừ đã sửa (`tau_delta_initial_minus_corrected_ms`) là -2.50 ms. Giải thích kết quả: Khi dùng calib ban đầu chưa sửa (còn sai `θ = 0.687°` và `d = -5.19 cm`), cực tiểu cost bị kéo lệch `2.50 ms` vì thuật toán vô tình điều chỉnh `τ` để bù một phần cho sai số góc xoay `θ` trong khi robot quay ở S3 (`ω·Δτ ≈ -θ`), dẫn đến ước lượng `τ` bị nhiễu chéo bởi sai số hình học.

## 5. Bốn lỗi cài sẵn

| Lỗi | Triệu chứng (thông báo của test trước khi sửa) | Nguyên nhân | Cách sửa |
|---|---|---|---|
| B1 `camera.normalize` | `test_normalize_b1` báo `AssertionError: normalize sai với ảnh 1280×720: kiểm lại cx, cy lấy từ đâu trong K` (nhận `[0.45, -0.3]` thay vì `[0.1, 0.05]`) | Hoán vị `K[1, 2]` (cy) vào công thức `u - cx` và `K[0, 2]` (cx) vào công thức `v - cy` | Đổi thành `x = (uv[:, 0] - K[0, 2]) / K[0, 0]` và `y = (uv[:, 1] - K[1, 2]) / K[1, 1]` |
| B2 `frames.chain` | `test_chain_order_b2` báo `AssertionError: chain(A, B) phải bằng A @ B: phép bên phải (B) được áp dụng trước` (nhận cột tịnh tiến `(1, 2)` thay vì `(-1, 0)`) | Vòng lặp nhân ngược thứ tự `out = T @ out`, biến `chain(A, B)` thành `B @ A` | Sửa thành `out = out @ np.asarray(T, float)` để giữ đúng thứ tự `A @ B @ C` |
| B3 `frames.R_B_from_C` | `test_R_B_from_C_slide29_b3` báo `AssertionError: (1; 0,5; 10) trong {C} = (10; −1; −0,5) trong {B}` (nhận `[10, 1, -0.5]` thay vì `[10, -1, -0.5]`) | Hàng thứ hai thiếu dấu âm (`[1.0, 0.0, 0.0]` thay vì `[-1.0, 0.0, 0.0]`), làm `y_B = +x_C` và `det(R) = -1` | Đổi hàng thứ hai thành `[-1.0, 0.0, 0.0]` để đúng quy ước `y_B = -x_C` và `det(R) = +1` |
| B4 `timing.camera_time` | `test_camera_time_b4` báo `AssertionError: ghép theo thời điểm đo, không theo lúc nhận` (nhận `[1.03, 2.03]` thay vì `[1.0, 2.0]`) | Trả về `cam["t_recv"]` (trễ hơn 30 ms do truyền nhận) thay vì thời điểm phơi sáng thật `cam["t_meas"]` | Đổi sang `return cam["t_meas"]` |

## 6. Đối chiếu dự đoán

1. Đứng yên vẫn lệch: **Đúng**. Dự đoán do sai số lắp đặt extrinsics `T_B_L`; kết quả trên S0 cho thấy `θ = 0.687°` và `d = -5.19 cm` (RMS giảm từ `6.92 px` xuống `0.036 px` sau hiệu chuẩn).
2. Khi chạy lệch thêm theo hướng chạy: **Đúng**. Dự đoán do độ trễ đồng bộ thời gian `τ`; đo được `τ = 127.25 ms`, gây dịch `0.1915 m` ở S1 khi chưa bù (`τ = 0`).
3. Lệch thay đổi theo khoảng cách: **Đúng**. `fig_cp4_du_vs_Z.png` xác nhận phần tịnh tiến `d = -4.61 cm` (fit thô) tỷ lệ với `1/Z` (làm cọc #1 ở `5.69 m` giảm `du` xuống `3.08 px`), trong khi phần xoay `θ` tạo thành phần hằng `a = 9.56 px` không đổi theo `Z`.
4. Lệch thay đổi theo vận tốc: **Đúng**. Độ dịch ở S1 (`1.500 m/s`) là `0.1915 m`, ở S2 (`0.750 m/s`) là `0.0968 m`, tỉ số `1.98` xấp xỉ đúng 2:1 theo vận tốc.
5. Đoạn đo `τ` rõ nhất: **Đúng**. Trên `fig_cp5_cost.png`, S3 quay `90°/s` tạo đáy cực tiểu sắc nét nhất (từ `299.89 px` xuống `1.82 px`), nhạy hơn hẳn S1 (`16.60 px`), S2 (`1.87 px`) và S0 (phẳng `~0.9 px`).
6. Mất GNSS 30 s: **Đúng**. Sai số thực đo là encoder `0.66 m` < IMU `31.65 m` < giữ GNSS cuối `45.00 m`.

## 7. Deskew

RMS khoảng cách từ điểm tường tới đường thẳng, trước/sau deskew: 0.1424 / 0.0166 m (`results/cp5_deskew.json`).

Deskew sửa được gì, không sửa được gì: Deskew đưa từng điểm trong cùng một vòng quét LiDAR (kéo dài `100 ms`) từ thời điểm đo riêng `t0 + t_rel` về cùng một gốc thời gian `t0` thông qua odometry, nên sửa được hiện tượng cong/méo hình học của vật thể (như tường trong `fig_cp5_deskew.png` thẳng lại từ `14.2 cm` xuống `1.7 cm`). Tuy nhiên, deskew không sửa được sai số extrinsics (`θ, d`) và cũng không tự tìm hay tự sửa độ trễ timestamp `τ` giữa các cảm biến nếu giá trị `t0 = scan_stamp - τ` đầu vào bị sai.

## 8. Giới hạn

Log mô phỏng này khác robot thật ở những điểm nào, và các khác biệt đó ảnh hưởng thế nào tới kết luận của bạn?
- Mục tiêu là các cọc trụ và tường đứng yên, đã được phân đoạn nhãn sẵn; ngoài thực tế có người đi bộ chuyển động, che khuất động và sai số detector/clustering làm nhiễu residual.
- Odometry được coi như pose chuẩn với nhiễu rất nhỏ (`2 mm`, `0.03°`) và không trôi; trên robot thật bánh xe trượt khi quay nhanh sẽ làm deskew và ước lượng `τ` kém chính xác hơn.
- Camera mô phỏng không có méo ống kính (`dist = 0`), không có rolling shutter và không có jitter/rớt gói lớn ở LiDAR hay `τ` biến thiên theo tải CPU; do đó sai số tái chiếu sau hiệu chuẩn trên robot thật khó đạt mức `0.036 px` như trong mô phỏng.
