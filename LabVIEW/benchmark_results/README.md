# So sánh LM gốc và hàm dùng cho LabVIEW

Với cùng số điểm khởi tạo từ trường, hai hàm cho cùng 5 DOF ở từng mẫu. Hai bên đều gọi `localize_sample` trong [script gốc](../../Optimization/localize_5dof_lm.py). Đo trực tiếp trong Python 3.14.3, NumPy 2.4.4, SciPy 1.18.1 và pandas 3.0.6. Thời gian truyền giữa LabVIEW và Python, vẽ đồ thị, đọc ghi CSV, khởi động và lập lưới ban đầu nằm ngoài phạm vi đo.

## Kết quả

| Cách gọi | LM trung bình (ms) | P95 LM (ms) | Hàm Python trung bình (ms) | RMSE 3D (mm) | RMSE góc trục (°) |
|---|---:|---:|---:|---:|---:|
| Gốc, khởi tạo bằng pose thật | 5,36 | 12,04 | 5,50 | 4,561 | 5,782 |
| Gốc, field 1 | 7,05 | 17,62 | 7,85 | 17,265 | 7,856 |
| solve_lm, field 1 | 6,89 | 15,16 | 7,80 | 17,265 | 7,856 |
| Gốc, field 4 | 35,81 | 76,16 | 36,83 | 17,265 | 7,856 |
| solve_lm, field 4 | 35,02 | 77,10 | 36,15 | 17,265 | 7,856 |

Tất cả cấu hình hội tụ 200/200 mẫu. Với `field`, ID 2 và 105 lệch khoảng 193,61 và 134,59 mm. Hai mẫu chiếm 93,3% tổng bình phương sai số vị trí. Giữ nguyên cả hai khi tính RMSE. Bộ dữ liệu Random 171226 cũng được khai báo trong cấu hình hiệu chuẩn. Cần bộ đo khác để kiểm tra độ chính xác ngoài tập hiệu chuẩn.

## Cách đọc phép đo

- Bốn lượt trên cùng 200 mẫu, đổi thứ tự gọi theo ID và đảo thứ tự ở lượt kế tiếp. Mỗi hàm được gọi thử trước khi đo. Giới hạn 150 lần đánh giá hàm cho mỗi điểm khởi tạo. Kiểm tra từng cặp kết quả gồm 5 DOF, trạng thái, số lần chạy LM, số lần đánh giá hàm và phần dư từ trường.
- `mean_lm_ms` và `p95_lm_ms` tính trên thời gian LM của các mẫu hội tụ, cộng toàn bộ lần thử trong một mẫu. `mean_python_ms` đo thời gian mỗi lệnh gọi sau khi chuẩn bị dữ liệu. Hàm gốc nhận từ trường đã hiệu chỉnh sẵn, còn `solve_lm` nhận danh sách số, kiểm tra và hiệu chỉnh trong từng lần gọi. Cả hai gồm chọn điểm đầu khi dùng field.
- Sau khi trừ thời gian LM và chọn điểm đầu, phần xử lý khác của `solve_lm` cao hơn khoảng 0,13 ms/mẫu. Chênh lệch thời gian trung bình giữa hai cách gọi dưới 2%, nhỏ so với biến động giữa các lượt.
- [Tổng hợp](summary.csv) gồm năm cấu hình. [Từng lượt](rounds.csv) cho biết độ dao động thời gian. [Từng mẫu](by_sample.csv) lưu thời gian trung vị của bốn lượt cho từng ID, sai số và số lần đánh giá hàm.

Từ thư mục Git, chạy lại với tên thư mục kết quả mới bằng `python -B LabVIEW/benchmark_lm.py --out LabVIEW/benchmark_lan_2`. Để đo thời gian thực tế của VI, xem [mục 5.2 trong hướng dẫn](../Huong_dan_Offline_LM.md).
