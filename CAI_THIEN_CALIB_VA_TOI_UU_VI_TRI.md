# Cải thiện thuật toán calib và định vị nam châm bằng mảng Hall 4 × 4

**Việc cần làm trước là đưa tọa độ nam châm và cảm biến về cùng hệ, rồi kiểm tra xem dữ liệu UART có còn mang từ trường của pose trước hay không.** Với cấu hình hiệu chuẩn mặc định, từ trường mô phỏng nhỏ hơn nhiều so với biến thiên của số đo. Chỉnh solver lúc này khó cho biết hình học hay vị trí ước lượng đã tốt hơn bao nhiêu.

## 1. Kết quả kiểm tra trên dữ liệu hiện có

Tôi chạy lại calib trong bộ nhớ với 186 mẫu của `Random_data_061226_2.csv`, ghép với pose cùng tên theo `sample_id`, dùng `Hall_sensor_TCP_positions_20261207_214349.csv` và quy ước đầu cực nam mặc định. Kết quả khớp với CSV đang lưu. [Cấu hình calib](Calibration/calibrate_metrics.py#L44) · [CSV pose](Data/Coordinates/Random_points_coordinates_061226_2.csv) · [CSV sensor](Data/Sensors/Hall_sensor_TCP_positions_20261207_214349.csv) · [Kết quả calib](Calibration/calibrated_moment.csv)

| Kiểm tra | Kết quả |
| --- | --- |
| Tọa độ Z của tâm nam châm theo cách xử lý hiện tại | −14,1 đến +18,5 mm |
| Tọa độ Z của mặt phẳng cảm biến trong CSV mặc định | −849,13 mm |
| Khoảng cách giữa tâm nam châm và từng cảm biến theo hai CSV | 835 đến 880 mm |
| Độ lớn trường lưỡng cực dự đoán, với moment đã fit là 1,6223 A·m² | 0,24 đến 0,34 µT |
| Độ lệch chuẩn của số đo qua các pose, tính riêng từng kênh | 15,0 đến 65,2 µT |
| RMSE của mô hình calib trên dữ liệu fit | 35,27 µT |
| RMSE khi dự đoán bằng giá trị trung bình của từng kênh trên cùng dữ liệu | 35,17 µT |

RMSE ở đây tính trên cùng 186 mẫu và 48 kênh, nên chỉ dùng để chẩn đoán. Phép so sánh cho thấy mô hình hiện tại gần như chưa giải thích được biến thiên theo pose. Khoảng cách trên là kết quả ghép tọa độ trong phần mềm. Cần đối chiếu với khoảng cách đo trên gá để xác định nguyên nhân cụ thể. [Hướng dẫn thiết lập gá và vùng đo](Robot/Robot_ABB_GUIDE.md#L30) · [Mô hình và cách tính RMSE](Calibration/calibrate_metrics.py#L469)

## 2. Ưu tiên 1 — Sửa đầu vào trước khi fit lại

1. **Thống nhất hệ tọa độ ABB và mảng Hall.** Đối chiếu `WorkObject`, robot base, TCP, đầu cực nam và điểm dùng để đo tọa độ cảm biến. `Hall_sensor_array_coor.py` tạo cả tọa độ hình học của mảng và tọa độ đã trừ tool offset. Trong khi đó, Grid dùng offset `[-27, 0, 93.5] mm`, còn Random, Helix và Lissajous hiện dùng `[-3, 0, 98.5] mm`. Xác nhận cấu hình ứng với từng buổi thu cũ từ log hoặc ghi chú. Dùng ít nhất ba mốc không thẳng hàng để xác định phép biến đổi cứng giữa hai hệ, rồi đo thêm một mốc để kiểm tra. Sau khi đưa mọi tọa độ về cùng hệ, chuyển đầu cực nam sang tâm bằng `p_center = p_south + 0.010 * u`, với vị trí tính bằng m và `u` là vector đơn vị từ nam sang bắc. Khi đổi hệ cho `u`, chỉ áp dụng phép quay. [Xuất tọa độ mảng](Robot/Hall_sensor_array_coor.py#L164) · [Quy ước tool offset](Robot/Quy%20tr%C3%ACnh%20ch%E1%BA%A1y%20thu%20robot.md#L43) · [Đổi đầu cực sang tâm](Calibration/calibrate_metrics.py#L46)
2. **Kiểm tra ID và dấu trục bằng phép đo đơn giản.** CSV vị trí mặc định chỉ có `x_mm,y_mm,z_mm`, và loader gán đầu vào cảm biến theo thứ tự dòng. Thêm `sensor_id` từ 1 đến 16 và ghép rõ ràng với 48 kênh UART. Dùng vài pose có hướng cực đã biết và tín hiệu đủ mạnh để xác nhận sensor nào nằm ở từng góc, thứ tự các kênh, phép đổi trục `(X, −Y, −Z)` và chiều `mx,my,mz`. Với các lượt thu mới, ghép bắt buộc theo `(run_id, sample_id)` và lưu pose robot phản hồi nếu controller cung cấp. CSV Random hiện lưu vị trí đầu tool đã ra lệnh. [Loader calib](Calibration/calibrate_metrics.py#L269) · [Ghi pose Random](Robot/robot_ABB_random.py#L368) · [Định dạng kênh UART](Robot/uart_frame_utils.py#L8)
3. **Đo độ trễ của firmware trước khi dùng số trung bình.** `Scan16()` trừ offset có sẵn rồi chạy EMA với `alpha = 0,025`. Trạng thái EMA được giữ qua các lệnh `CAPTURE`, mỗi lệnh quét đúng 5 lần. Nếu trường bước sang mức mới và giữ nguyên, lần quét thứ 5 chỉ đi được khoảng 11,9% bước thay đổi. Trung bình cả 5 lần chỉ đi được khoảng 7,3%, giả sử trạng thái ban đầu đã ổn định ở mức cũ. Chờ cơ khí trước `CAPTURE` không làm EMA tiến thêm vì chương trình chỉ gọi `Scan16()` trong cửa sổ thu. Thử đo lặp hai pose A → B → A và lưu từng frame để kiểm tra. Với calib tĩnh, ưu tiên chế độ xuất số đo chưa qua EMA rồi tính trung bình các frame hợp lệ tại từng pose. Ghi phiên bản firmware để xác định dữ liệu cũ có dùng EMA hay không. [Cấu hình và hàm lọc](Firmware/Core/Src/main.c#L303) · [Vòng quét khi CAPTURE](Firmware/Core/Src/main.c#L538) · [Trung bình trên PC](Robot/uart_frame_utils.py#L183)
4. **Gắn cờ mẫu lỗi và đo nhiễu tại pose cố định.** `Scan16()` giữ giá trị cũ khi quét lỗi, nhưng `Send_UART()` hiện chỉ gửi các giá trị Bx, By, Bz. Truyền `err_mask` tới PC để loại hoặc bỏ qua đúng kênh lỗi. Thu lặp nhiều lần tại vài pose cố định, đo thêm nền khi đưa nam châm ra xa và lưu trạng thái bù offset của firmware. Từ các lượt lặp, ước lượng độ lệch chuẩn của số đo trung bình cho từng kênh. `std_measured_*` trong báo cáo hiện tại được tính qua các pose khác nhau, nên bao gồm cả biến thiên của tín hiệu. [Xử lý quét lỗi](Firmware/Core/Src/main.c#L321) · [Dữ liệu gửi qua UART](Firmware/Core/Src/main.c#L411) · [Cách tính `std_measured_*`](Calibration/calibrate_metrics.py#L479)

Chỉ fit lại khi đã kiểm tra khoảng cách thực tại các mốc, xác nhận dấu và ID kênh tại các pose chuẩn, đồng thời thấy số đo lặp đủ ổn định tại cùng pose khi thay đổi pose trước đó. Sau đó vẽ `B đo` và `B dự đoán` theo `sample_id` cho vài kênh có tín hiệu rõ để kiểm tra hình dạng và độ lớn của tín hiệu trước khi bật thêm tham số.

## 3. Ưu tiên 2 — Hiệu chuẩn theo từng mức

Giữ `least_squares(method="trf")` với bounds làm mốc ban đầu. Script hiện fit cùng lúc 9 tham số cho mỗi cảm biến và 1 moment chung, tổng cộng 145 tham số khi dùng đủ 16 cảm biến. Moment và toàn bộ gain có thể bù trừ theo một hệ số chung. Nới bounds hoặc chỉ đổi điều kiện dừng sẽ không giải quyết được sự phụ thuộc này. [Tham số và solver hiện tại](Calibration/calibrate_metrics.py#L387)

| Mức | Cấu hình chạy | Điều kiện nâng lên mức tiếp theo |
| --- | --- | --- |
| A. Hình học cố định | Dùng lưới 4 × 4, bước 30 mm, theo hệ đã đo. Cố định moment từ phép đo độc lập nếu có. Có thể dùng giá trị danh định cho lần chạy đầu và đánh dấu nguồn giá trị. Ước lượng offset còn dư và gain từng trục nếu dữ liệu đủ kích thích. | Mô hình bám được tín hiệu theo pose và giảm RMSE trên lượt validation so với mốc từng kênh chỉ dự đoán một giá trị trung bình lấy từ tập fit. |
| B. Hình học cả mảng | Dùng phép quay và tịnh tiến chung của mảng quanh kết quả đo mốc, giữ bước lưới và độ phẳng. Ràng buộc độ dịch/góc theo sai số đo gá. Cho phép fit moment khi thang gain đã được neo bằng phép đo riêng hoặc ràng buộc chuẩn hóa gain rõ ràng. | Cải thiện ổn định qua các lượt validation. Hình học ước lượng phù hợp với các mốc đo độc lập. |
| C. Sai lệch từng sensor | Thêm sai lệch vị trí riêng theo dung sai đo được, ưu tiên ràng buộc trục Z của mảng phẳng. Nếu đã fit tư thế chung của mảng, khống chế phần sai lệch riêng để chúng không lặp lại chuyển động chung. Chỉ thử quay trục hoặc ghép chéo khi residual theo hướng vẫn có cấu trúc. | Hạ sai số định vị trên nhiều lượt validation và các tham số ổn định khi đổi tập fit hoặc điểm khởi tạo. |

- **Thu đủ kích thích cho từng tham số.** Bố trí điểm ở tâm, cạnh và góc vùng làm việc, ở nhiều độ cao. Lặp cùng vị trí với vài hướng nam châm khác nhau để phân biệt lỗi hình học với lỗi gain hoặc trục. Trong lượt Random mặc định, `mx` chỉ nằm từ −1,00 đến −0,89, nên cần thêm dữ liệu nếu muốn đánh giá hướng ngoài dải này. Dùng lượt riêng làm validation/test khi hệ tọa độ, gá và cấu hình đo đã được đối chiếu. [Dữ liệu hướng trong lượt Random mặc định](Data/Coordinates/Random_points_coordinates_061226_2.csv)
- **Cân residual theo nhiễu.** Bắt đầu với `r = (B_pred − B_meas) / sigma_sensor_axis`, trong đó `sigma` đến từ phép đo lặp và có ngưỡng sàn theo độ phân giải hoặc nhiễu đo. Giữ `soft_l1` cho residual từ trường. Nếu prior biểu diễn dung sai cơ khí theo mô hình Gaussian, để phần prior chịu phạt bình phương riêng. Hiện `soft_l1` tác động lên cả residual trường và prior, với một thang trường chung `0,02 mT`. [Residual và loss hiện tại](Calibration/calibrate_metrics.py#L412)
- **Báo cáo khả năng nhận dạng.** Lưu tham số chạm bounds, residual theo sensor/trục/độ cao và các giá trị kỳ dị của Jacobian phần dữ liệu sau khi chuẩn hóa thang tham số. Nếu các giá trị kỳ dị nhỏ hoặc nghiệm đổi nhiều khi đổi lượt fit, giữ cố định nhóm tham số yếu hoặc bổ sung pose giúp quan sát nhóm đó. Chỉ thử mô hình nam châm hình trụ hữu hạn nếu sau khi kiểm tra hình học, residual vẫn tăng có hệ thống ở vùng gần nam châm. [Mô hình lưỡng cực hiện tại](Calibration/calibrate_metrics.py#L332)

## 4. Ưu tiên 3 — Xây và cải thiện thuật toán định vị

`Optimization/calculate_dipole_field.py` hiện nhận pose đã biết để tạo CSV từ trường lý tưởng. Phần cần bổ sung là bài toán ngược, nhận số đo UART để tìm tâm nam châm, hướng moment nếu cần và mức tin cậy của nghiệm. Triển khai theo thứ tự **XYZ khi biết hướng → XYZ và hướng chưa biết → bám quỹ đạo**. Mỗi bước cho phép đo riêng sai số đến từ mô hình trường, khả năng xác định hướng và xử lý theo thời gian. [Mô hình thuận hiện tại](Optimization/calculate_dipole_field.py#L126)

### 4.1 Mô hình đo và dữ liệu đầu vào

- **Dùng cùng hàm dự đoán cho calib và định vị.** Nạp đồng bộ `sensor_id`, vị trí và trục cảm biến, gain, offset, moment, quy ước đầu cực và danh sách sensor đã calib. Tính `B_pred` trong hệ trục và đơn vị của các kênh UART đã chuyển sang mT. Kiểm tra phiên bản bù offset ở firmware để tránh áp dụng lại cùng một hiệu chỉnh. Giữ các tham số calib cố định khi giải từng mẫu. [Dự đoán kênh đo trong calib](Calibration/calibrate_metrics.py#L345) · [Thông số cảm biến đã fit](Calibration/calibrated_sensor_parameters.csv) · [Bù offset trong firmware](Firmware/Core/Src/main.c#L345)
- **Dùng trọng số và mask theo chất lượng kênh.** Chuẩn hóa residual `r_i = (B_pred_i − B_meas_i) / sigma_i`, với `sigma_i` ước lượng từ phép đo lặp. Mask các kênh lỗi hoặc bão hòa mà hệ thu phát hiện, rồi tính chi phí robust trên phần còn lại. Trong cùng một mẫu, dùng cùng mask để chấm mọi ứng viên. Kiểm tra khả năng quan sát của tổ hợp kênh còn lại vì một cụm cảm biến tập trung ở một góc có thể vẫn cho nghiệm XYZ kém xác định.

### 4.2 Khởi tạo và tối ưu nghiệm

| Chế độ | Điểm cần cải thiện | Cách triển khai |
| --- | --- | --- |
| XYZ khi có hướng | Hạn chế nghiệm cục bộ và nghiệm ngoài vùng làm việc | Với hướng đã biết, chấm điểm lưới XYZ thưa trong hệ mảng. Giữ vài ứng viên tốt ở các vùng khác nhau rồi tinh chỉnh bằng TRF có bounds. Đặt giới hạn phía hoạt động của mảng và khoảng cách tối thiểu theo vùng đo đã xác nhận. Khi đánh giá trên ABB, chế độ này dùng hướng tham chiếu để kiểm tra riêng sai số XYZ. |
| XYZ + hướng moment | Khởi tạo đồng thời vị trí và hướng mà không cần hướng tham chiếu | Tại mỗi điểm lưới, mô hình lưỡng cực tuyến tính theo ba thành phần moment. Giải least squares có trọng số cho vector moment để lấy hướng khởi tạo. Chuẩn hóa hướng rồi chấm lại bằng độ lớn moment đã calib. Từ vài ứng viên tốt, tinh chỉnh XYZ và hai bậc tự do của hướng, giữ độ lớn moment cố định. Bỏ ứng viên có moment khởi tạo gần 0 hoặc hệ tuyến tính suy hạng. |
| Tốc độ chạy | Giảm số lần tính mô hình trong mỗi mẫu | Tính sẵn ma trận trường tại các điểm lưới theo hình học mảng. Đo số lần gọi mô hình và thời gian trước khi bổ sung Jacobian giải tích. Nếu viết Jacobian, đối chiếu với sai phân hữu hạn tại nhiều pose trong vùng làm việc. |

Chế độ tự tìm hướng trả về `p_center` và vector đơn vị `u` theo chiều moment. Mô hình lưỡng cực không quan sát được góc quay quanh chính trục moment. Nếu CSV lưu đầu cực nam, đổi nghiệm bằng `p_south = p_center − 0.010 * u` ở đơn vị m rồi mới tính sai số. Trong lượt test chế độ này, chỉ đọc hướng ABB để tính sai số sau khi giải. [Quy ước tâm và hướng](Calibration/calibrate_metrics.py#L46) · [Hàm trường lưỡng cực](Calibration/calibrate_metrics.py#L332)

### 4.3 Kiểm tra nghiệm, bám quỹ đạo và tìm lại khi mất dấu

1. **Chấp nhận nghiệm dựa trên nhiều tín hiệu.** Lưu residual chuẩn hóa, số kênh hợp lệ, tham số chạm biên và Jacobian sau khi chuẩn hóa thang vị trí và góc. Nếu hai ứng viên cách xa nhau nhưng có chi phí gần bằng nhau, đánh dấu nghiệm mơ hồ. Dùng dữ liệu validation để chọn ngưỡng residual, độ nhạy và chênh lệch chi phí. Lưu kết quả theo vùng gần/xa mặt mảng, tâm/rìa để xác định nơi hệ đo thiếu thông tin.
2. **Bám quỹ đạo có điều kiện.** Dùng nghiệm tin cậy trước đó làm điểm khởi tạo cho mẫu kế tiếp và giải lại theo số đo mới. Khi residual vượt ngưỡng, mất nhiều kênh hoặc nghiệm nhảy xa so với chuyển động khả dĩ, chạy lại bước tìm kiếm thô. Khi vẫn không có nghiệm đạt chuẩn, đánh dấu mất dấu và ghi rõ trạng thái nếu giao diện còn hiển thị vị trí lần cuối.
3. **Đo độ trễ trước khi thêm bộ lọc theo thời gian.** Lưu thời gian đầu/cuối cửa sổ đo và pose ABB phản hồi có timestamp để so sánh cùng thời điểm. Bắt đầu với tối ưu từng mẫu và khởi tạo từ nghiệm trước. Sau đó thử bộ lọc vận tốc như EKF nếu sai số do nhiễu ngẫu nhiên còn đáng kể, rồi đo cả mức giảm rung và độ trễ khi đổi hướng. Các script ABB hiện lưu một giá trị trung bình sau khi chờ từng pose, phù hợp để kiểm tra định vị tĩnh trước. [Vòng đo và ghi dữ liệu Random](Robot/robot_ABB_random.py#L336) · [Cửa sổ trung bình UART](Robot/uart_frame_utils.py#L183)

### 4.4 Thí nghiệm cho thuật toán định vị

| Thí nghiệm | Cần đo |
| --- | --- |
| Mô phỏng XYZ và hướng đã biết, lần lượt thêm nhiễu và mất kênh | Kiểm tra dấu, đơn vị và quy đổi tâm/đầu cực bằng dữ liệu sạch. Sau đó đo tỷ lệ tìm đúng nghiệm từ nhiều điểm khởi tạo và xem sai số thay đổi thế nào khi mất kênh. |
| Định vị tĩnh trên lượt robot giữ riêng | So sánh XYZ biết hướng, XYZ + hướng chưa biết và các biến thể của solver trên cùng mẫu. Ghi median, P95 sai số 3D, RMSE theo trục và tỷ lệ mẫu đạt chuẩn theo độ cao, vị trí tâm/rìa và hướng. Với chế độ tự tìm hướng, ghi thêm sai số góc `acos(clamp(u_est · u_ref, −1, 1))` quy đổi sang độ. |
| Bám một quỹ đạo có dữ liệu và pose tham chiếu theo thời gian | Đo sai số 3D, độ trễ từ lúc thu đến lúc xuất nghiệm, tỷ lệ mất dấu và thời gian tìm lại. Kiểm tra riêng đoạn đổi hướng, ra rìa và có kênh gián đoạn. |

So sánh từng thay đổi bằng cùng bộ dữ liệu và cùng ngưỡng đánh giá. Chạy lần lượt mốc ban đầu, thêm trọng số theo nhiễu, thêm khởi tạo nhiều điểm, rồi mới thêm bám theo thời gian. Báo sai số trên các mẫu đã trả nghiệm cùng tỷ lệ trả nghiệm trên toàn bộ lượt test để thấy chi phí của việc từ chối nghiệm yếu.

## 5. Thứ tự chạy và tiêu chí đánh giá

| Lượt | Việc cần làm | Kết quả cần ghi lại |
| --- | --- | --- |
| 1 | Đối chiếu mốc tọa độ, kiểm tra ID và dấu trục, chạy A → B → A, đo nền và nhiễu | Phép biến đổi giữa hai hệ, sai số tại mốc kiểm tra, log từng frame, cấu hình bù offset và phiên bản firmware |
| 2 | Fit lần lượt mức A → B → C khi có đủ dữ liệu. Dùng chung các lượt validation để so sánh các mức | RMSE từ trường theo sensor/trục, theo độ cao, độ ổn định của moment và vị trí cảm biến, số tham số chạm bounds |
| 3 | Kiểm tra định vị tĩnh bằng dữ liệu mô phỏng, sau đó chạy XYZ biết hướng và XYZ + hướng chưa biết trên lượt đo độc lập | Sai số vị trí theo mm, sai số hướng theo độ, tỷ lệ trả nghiệm và thời gian xử lý mỗi mẫu |
| 4 | Thử bám quỹ đạo khi có dữ liệu theo thời gian và pose tham chiếu tương ứng | Sai số theo quỹ đạo, độ trễ đầu cuối, tỷ lệ mất dấu và thời gian tìm lại |

Sai số vị trí 3D là `1000 * ||p_est − p_ref||₂` khi hai vị trí cùng dùng đơn vị m, cùng hệ và cùng điểm quy chiếu trên nam châm. Báo thêm sai số theo vùng gần/xa mặt mảng và khu vực tâm/cạnh. Chốt mô hình trên validation rồi chạy tập test cuối riêng. Nếu chỉ có tọa độ ABB đã ra lệnh, ghi rõ báo cáo đang đo độ lệch so với pose lệnh. Chọn ngưỡng sai số theo yêu cầu ứng dụng sau khi xác nhận độ lặp của robot và gá.
