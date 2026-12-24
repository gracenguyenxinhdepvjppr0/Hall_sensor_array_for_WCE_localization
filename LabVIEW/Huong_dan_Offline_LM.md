# Offline_LM.vi · Định vị 5 DOF và đo thời gian hội tụ

**Bắt đầu ở [hướng dẫn While Loop, một nút Start/End và 3D Scatter Graph](Offline_LM_While_3D.md)** để làm giao diện mới. Bản này khởi tạo bằng ground truth, cập nhật từng mẫu và tính RMSE trong lúc chạy. Chỉ dùng lại mục 2 và 3 bên dưới để thử Python và đọc CSV. Phần For Loop và hai XY Graph bên dưới thuộc thiết kế cũ.

Dùng [lm.py](lm.py) làm module cho Python Node. Hàm `solve_lm_gt` khởi tạo bằng tọa độ và hướng thật như cấu hình mặc định của [localize_5dof_lm.py](../Optimization/localize_5dof_lm.py). Hàm `solve_lm` dùng từ trường để khởi tạo. Cả hai dùng mô hình `current` và chỉ nhận số hoặc mảng số. LabVIEW đảm nhiệm chọn file, đọc và chuyển CSV thành số, vòng lặp, đồng hồ ngoài, các nút, đèn, đồ thị và lưu kết quả.

## Đối chiếu đúng cấu hình mặc định của script gốc

Các mục 1–8 phía dưới mô tả chế độ `field`. Để đo hội tụ từ pose thật, dùng lại sơ đồ đó với các thay đổi sau.

1. Đọc Coordinates như mục 3.1 **trước For Loop**, giữ đủ 9 cột `sample_id, x, y, z, pitch, yaw, mx, my, mz`. Tọa độ đầu vào là mét. Rẽ một nhánh mảng đầy đủ tới Node C để chấm điểm ở mục 7.
2. Bên ngoài vòng, nối Coordinates vào **Index Array**, bỏ trống chỉ số hàng và đặt chỉ số cột bằng 0 để lấy mảng ID. Đưa cả mảng ID và bảng Coordinates vào vòng với **Disable Indexing**. Chỉ Hall bật **Enable Indexing**.
3. Bên trong vòng, lấy phần tử 0 của hàng Hall bằng **Index Array**. Nối số này vào **element** của **Search 1D Array** và mảng ID vào **1D array**. Dùng **Greater Or Equal?** so kết quả với 0. Nếu âm, báo thiếu ID rồi dừng. Nếu hợp lệ, lấy kết quả tìm làm chỉ số hàng của **Index Array** trên Coordinates, để trống chỉ số cột. Đầu ra là một hàng 1D DBL có 9 số.
4. Đổi tên hàm Node A thành **`solve_lm_gt`**. Giữ chân 1 Hall, 2 Calibration, 3 Moment và 5 Max nfev = 150. Thay dây Starts ở **chân 4** bằng hàng Coordinates vừa chọn. Đặt cụm tìm ID ngoài khung đo thời gian gọi Node. Mảng trả về vẫn có 14 số.
5. Kiểm tra Row[8] = 0 ms và Row[11] = 1. Mỗi mẫu được cấp sẵn một pose nên không cần tìm điểm đầu hay thử nhiều lần khởi tạo. Node B và C giữ nguyên kiểu dây. Nếu mục 7 bật tính RMSE, dùng lại bảng Coordinates đã đọc ở bước 1.

**Kết quả kiểm tra** · Trên 200 mẫu Random 171226, hai cách gọi khớp từng giá trị 5 DOF. RMSE 3D là 4,561 mm và RMSE góc trục là 5,782°. Phép đo đánh giá LM khi biết trước pose ban đầu. Xem [bảng so sánh](benchmark_ground_truth/summary.csv), [từng lượt](benchmark_ground_truth/rounds.csv) và [từng mẫu](benchmark_ground_truth/by_sample.csv). Chạy lại bằng `python -B LabVIEW/benchmark_lm.py --gt-only --rounds 6 --out LabVIEW/gt_lan_2` từ Git, chọn tên thư mục mới.

## Sơ đồ cơ bản dùng từ trường để khởi tạo

**Cách học nhanh** · Dựng từng phần rồi bấm Run thử. Mốc đầu chỉ có ba block Python. Mốc tiếp theo chạy **một** hàng Hall. Sau khi đọc được kết quả 5 DOF, hãy lắp bộ định thời và chạy hết file. Bước cuối mới đưa Coordinates vào tính RMSE.

## 1. Tạo Front Panel

Trong Project Explorer, nhấp phải **My Computer → New → VI**. Bấm **Ctrl+S** lưu thành `Offline_LM.vi` trong thư mục dự án LabVIEW của bạn. Trên máy đang có thư mục `Hall_sensor_array\GUI`. File Python ở `Hall_sensor_array\Git\LabVIEW\lm.py`. Giữ nguyên vị trí file Python để nó tìm được thư mục Optimization.

**Ctrl+E** chuyển giữa Front Panel và Block Diagram. **Ctrl+Space** mở Quick Drop để tìm tên block. **Ctrl+H** hiện Context Help. Rê chuột tới chân block để đọc đúng tên. Control nhận dữ liệu do bạn nhập. Indicator hiển thị dữ liệu tính được. Chỉ cần tạo các Control trước, các Indicator có thể tạo sau bằng cách nhấp phải vào dây kết quả → **Create → Indicator**.

| Vùng | Control hoặc Indicator | Cách đặt |
|---|---|---|
| Trên cùng | Hall CSV, Calibration CSV, Moment CSV, Coordinates CSV, Module path | 5 File Path Control |
| Thiết lập | Starts = 4, Max nfev = 150 | Numeric Control → nhấp phải → Representation → I32 |
| Bên trái | ID, X, Y, Z, Pitch, Yaw, RMSE trường | Numeric Indicator, lần lượt theo mẫu, mm, độ, µT |
| Bên phải | Hội tụ?, LM (ms), Chọn điểm đầu (ms), Gọi Node (ms), Số lần LM, nfev | Round LED và Numeric Indicator |
| Ở giữa | Thời gian LM theo mẫu | Waveform Chart để xem khi đang chạy, XY Graph nếu cần trục sample_id sau khi xử lý |
| Bên dưới | Số mẫu, Số hội tụ, Tỉ lệ %, LM trung bình, LM P95, LM tổng, RMSE 3D, RMSE góc trục | Numeric Indicator |
| Đánh giá | Tính RMSE?, Dừng sau mẫu, error out | Boolean, Stop Button và Error Out Indicator |

Ban đầu dùng nút Run hình mũi tên của LabVIEW. Sau khi nạp các đường dẫn và tham số, chọn **Edit → Make Current Values Default** rồi lưu VI. Dùng file thật của dự án dưới đây để kiểm tra.

| Ô chọn | File | Kết quả mong đợi sau khi xử lý tiêu đề |
|---|---|---|
| Hall CSV | [Random_data_171226.csv](../Data/Magnetic/Random_data_171226.csv) | 200 × 49 DBL |
| Calibration CSV | [calibrated_sensor_parameters.csv](../Calibration/calibrated_sensor_parameters.csv) | 16 × 11 DBL |
| Moment CSV | [calibrated_moment.csv](../Calibration/calibrated_moment.csv) | 1 số DBL bằng 0,5034685641 A·m² |
| Coordinates CSV | [Random_points_coordinates_171226.csv](../Data/Coordinates/Random_points_coordinates_171226.csv) | 200 × 9 DBL, chỉ đọc ở bước 7 |

## 2. Kiểm tra phiên Python trước

1. Tại Block Diagram đặt **Open Python Session**, **Python Node** và **Close Python Session**. Dùng đúng Python 64 bit chứa NumPy, SciPy, pandas và Matplotlib, vì script gốc import các thư viện này. Trên máy đã thử Python 3.14.3 ở `C:\Users\Admin\AppData\Local\Python\pythoncore-3.14-64\python.exe`.
2. **Python version** trên Open → Create → Constant → nhập String `3.14`. Trên máy này, nối Path đầy đủ `C:\Users\Admin\AppData\Local\Python\pythoncore-3.14-64\python.exe` vào **Python path**. Khi thử, đường dẫn dừng ở thư mục cho lỗi 1672. Bản dùng tệp thực thi và đường dẫn tuyệt đối tới module đã chạy xong với mã 0 trong LabVIEW.
3. Nối **session out** của Open → **session in** của Node và **session out** của Node → **session in** của Close. Làm tương tự cho dây vàng đen **error out → error in**. Đầu **error out** của Close → Create → Indicator.
4. Nối Path `Module path` vào **module path** của Node rồi chọn [lm.py](lm.py). Nhấp phải **function name → Create → Constant**, gõ `test_node`, không thêm ngoặc.
5. Tạo mẫu kiểu trả về bằng **Initialize Array**. Chân **element** nối Numeric Constant màu cam DBL `0`. Chân **dimension size** nối I32 `1`. Chỉ dùng một chân kích thước nên đây là mảng 1D. Nối đầu ra vào **return type** bên trái Python Node.
6. Nhấp phải **return value** đối diện → Create → Indicator. Hàm thử có 0 đối số, để các hàng **input parameter** trống. Chạy thử. Kết quả phải là `[1, 2, 3]`. Kéo rộng mép phải indicator để thấy cả ba ô.

**Phân biệt hai chân** · `return type` chỉ cho biết kiểu mà LabVIEW sẽ nhận. Mảng mẫu dài một phần tử vẫn có thể nhận kết quả dài 14 phần tử. Đối số thứ nhất nằm ở hàng ngay dưới `return type`.

## 3. Đọc CSV bằng block LabVIEW

### 3.1. Đọc Hall thành mảng 2D

1. Đặt **Read from Text File**. Nối `Hall CSV` vào **file**. Nhấp phải block và bỏ chọn **Read Lines**. Chân **count** → Create → Constant → nhập `-1`. Để **refnum out** trống, đầu **text** là một chuỗi chứa tất cả các dòng.
2. Đặt **Spreadsheet String To Array**. Nối **text** vào **spreadsheet string**. Chân **delimiter** nối String Constant chỉ chứa một dấu phẩy. Chân **format string** nối `%s`. Để tạo **array type**, dùng Initialize Array với **element** là String Constant rỗng và kéo dài block để có hai chân kích thước, mỗi chân nối I32 `1`. Bạn thu được mảng chuỗi 2D.
3. Đặt **Delete From Array**, nối mảng trên vào. Đặt **index (row) = 0**, **length = 1**, bỏ trống index (column). Lấy đầu **array w/ subset deleted**. Đầu **deleted portion** chính là dòng tiêu đề, có thể nối ra indicator để kiểm tra.
4. Đặt **Fract/Exp String To Number**. Nối mảng chuỗi đã bỏ tiêu đề vào **string**, nối **False Constant** vào **use system decimal point** để đọc dấu chấm, nối DBL `NaN` vào **default** để ô lỗi không biến thành số 0. Đầu **number** là Hall 2D DBL. Rẽ một nhánh vào **Array Size → Create → Indicator**.
5. Kiểm tra kích thước `[200, 49]`. Cột 0 là ID, cột 1–16 là Bx, 17–32 là By, 33–48 là Bz, đơn vị mT. Hàng đầu bắt đầu bằng `1, -0.4122, -0.526, -0.1218`. Nếu có 201 hàng, bạn chưa bỏ header.

### 3.2. Đọc Calibration

Sao chép cụm đọc Hall, thay Path. Chèn hai **Search and Replace String** nối tiếp ngay sau Read from Text File, trước Spreadsheet String To Array. Ở cả hai block, **replace all? = True**, dùng tìm chuỗi thường.

| Block | search string | replace string |
|---|---|---|
| 1 | `,True,` | `,1,` |
| 2 | `,False,` | `,0,` |

Kết quả cần là **16 × 11**. Cột 0 là số cảm biến, 1 là cờ đã hiệu chuẩn, 2–4 là XYZ mm, 5–7 là offset Bx/By/Bz theo mT và 8–10 là gain gốc. Mẫu đầu có XYZ gần `[65.9073, 735.2976, -44.7233]`. Nếu offset ghi uT, phải chia **riêng ba cột offset** cho 1000 trước khi truyền. Các file hiện tại đã là mT.

Hàm sử dụng đúng phép hiệu chỉnh `(B − offset) / gain`, lấy vị trí từ Calibration và dùng quy ước trục của script hiện tại. Không đảo dấu, chia gain hoặc dịch Z thêm lần nữa trong VI.

### 3.3. Đọc Moment

Sao chép phần đọc Hall tới hết **Delete From Array**. Sau đó đặt **Index Array**, nối **row = 0**, **column = 0** để lấy chuỗi số đầu tiên. Nối chuỗi qua **Fract/Exp String To Number** như trên. Đầu ra phải là **một số DBL**. File này còn các ô chữ như `optimized`, chỉ lấy ô đầu tiên sau header.

Nối dây lỗi từ ba **Read from Text File** lần lượt Hall → Calibration → Moment → Open Python Session. Các dây số đi tới Python Node như bước tiếp theo. Kiểm tra đúng tên và thứ tự cột trước khi thay bộ CSV. Phần đọc bằng LabVIEW ở đây dành cho cấu trúc CSV hiện tại.

## 4. Chạy một mẫu rồi chuyển thành For Loop

### 4.1. Chạy một mẫu

Giữ session, module và dây lỗi ở bước 2. Đổi **function name** thành `solve_lm`. Kéo mép dưới Python Node đến khi có **5 input parameter** dưới hàng return type. Để thử, nối Hall 2D vào **Index Array**, nối chỉ số hàng `0`, bỏ trống chỉ số cột để được một mảng 1D dài 49.

| Chân của Python Node A | Dây cần nối |
|---|---|
| return type | Initialize Array 1D DBL như bước thử |
| input parameter 1 · hall_row | Hàng Hall 1D DBL có 49 số, giữ cả ID |
| input parameter 2 · calibration | Toàn bộ mảng 2D DBL 16 × 11 |
| input parameter 3 · moment | Một số DBL tính ở mục 3.3 |
| input parameter 4 · starts | Numeric Control I32 bằng 4 |
| input parameter 5 · max_nfev | Numeric Control I32 bằng 150 |
| return value | Mảng 1D DBL gồm 14 số, đặt tên Row |

Bấm Run. Bảy số đầu của Row với ID 1 phải gần `[1, 66.925, 744.187, -6.561, -3.530, -173.082, 1]`. Thời gian thay đổi theo tải máy. Nếu sai, kiểm tra đơn vị và dây trước khi lắp vòng lặp.

### 4.2. Chạy từng hàng

1. Xóa **Index Array** chỉ dùng để lấy hàng 0 ở đầu vào A. Đặt **For Loop** bao quanh A. Giữ các block đọc CSV, Open và Close ở ngoài.
2. Kéo dây Hall 2D qua cạnh trái vòng lặp vào input 1. Nhấp phải ô vuông trên viền gọi là tunnel → **Enable Indexing**. Bên trong còn một hàng 1D. Để trống chân **N** của vòng lặp. Nếu muốn chạy thử 10 mẫu, tạm nối hằng 10 vào N.
3. Dây Calibration đi qua viền → **Disable Indexing**. Đây là bước dễ nhầm nhất. A phải nhận trọn 16 × 11 ở mọi vòng. Dây Moment, Starts, Max nfev, Module path và mẫu kiểu mảng đi qua tunnel thường, giữ nguyên giá trị. **Disable Indexing** cho mẫu kiểu mảng nếu bạn đặt Initialize Array ở ngoài.
4. Nhấp phải viền For Loop → **Add Shift Register** hai lần. Cặp trên cho session, cặp dưới cho error. Nối Open.session out vào đầu ngoài bên trái cặp trên, bên trong từ trái vào A.session in, từ A.session out tới thanh bên phải. Làm tương tự với error. Bên phải vòng lặp, nối hai dây này tới Close khi đang thử. Bước 6 sẽ chèn thêm Node B.
5. Nối **return value** của A xuyên qua viền phải → nhấp phải tunnel → **Tunnel Mode → Indexing**. Mỗi vòng có 14 số, bên ngoài là mảng **Results 2D DBL, N × 14**. Không chọn Concatenating. Nhấp phải dây ngoài → Create → Indicator.
6. Đặt **Index Array** ở bên trong vòng, rẽ từ Row để tạo các số trên Front Panel. Mỗi Index Array nối một chỉ số I32 theo bảng dưới. Có thể kéo cao một block Index Array để lấy nhiều giá trị liên tiếp. Chỉ số 6 nối **Equal?** với `1` rồi nối tới đèn `Hội tụ?`.
7. Bật **Conditional Terminal** trên menu nhấp phải viền For Loop. Đặt nút **Dừng sau mẫu** trong vòng, nối qua **OR** với `error out → Unbundle By Name → status`, đưa kết quả vào **Stop if True**. Đặt nút kiểu **Latch When Released**. Mẫu đang tính sẽ kết thúc trước khi dừng. Không bật chạy song song giữa các vòng.
8. Nếu có lỗi, xem **error out** và bỏ qua xuất file. Tách trường hợp lỗi truyền dữ liệu khỏi trường hợp thuật toán chạy hợp lệ nhưng không hội tụ.

```text
Hall 2D ────────► [ ] ┌── For Loop ──────────────────────────┐
                       │ Hall 1D → solve_lm → Row ─┬─► [ ] ─┼──► Results 2D
Calibration 2D ─►  □  │                            └─► Index Array → đèn và số
Open.session ───►  ▷  │ session in    session out ────────▷  │──► B → Close
Open.error ─────►  ▷  │ error in        error out ────────▷  │──► B → Close
                       └─────────────────────────────────────┘
```

| Index trong Row | Nội dung | Nối tới |
|---:|---|---|
| 0 | sample_id | ID |
| 1, 2, 3 | X, Y, Z (mm) | Ba Numeric Indicator |
| 4, 5 | Pitch, Yaw (°) | Hai Numeric Indicator |
| 6 | success bằng 1 hoặc 0 | Equal? → Round LED |
| **7** | **LM của mẫu hội tụ (ms)** | Numeric Indicator và Waveform Chart |
| 8 | Chọn điểm khởi tạo (ms) | Seed ms |
| 9 | Tổng thời gian các lần giải LM của mẫu, kể cả khi thất bại | LM đã chạy (ms) |
| 10 | RMSE từ trường (µT) | Field RMSE |
| 11 | Số lần bắt đầu LM thực tế | LM runs |
| 12 | Tổng số lần đánh giá hàm do bộ giải báo cáo | nfev |
| 13 | Trạng thái LM | LM status |

## 5. Lắp đồng hồ đo thời gian

### 5.1. Thời gian hội tụ của thuật toán

Đặt một **Numeric Indicator** tên `LM hội tụ (ms)` và **Waveform Chart** tên `LM theo mẫu (ms)`. Trong For Loop, nối Row vào Index Array với index 7 rồi rẽ nhánh tới cả hai terminal. Đặt hiển thị ba số lẻ. Giá trị đã là mili giây. Trục ngang Chart là thứ tự vòng. Để bắt đầu phiên mới với đồ thị trống, tạo **Property Node → History Data** của Chart, chuyển sang Write, nối hằng mảng rỗng và cho dây lỗi đi qua trước For Loop.

- Script đã dùng `perf_counter()` bao quanh từng lần gọi `least_squares`. Chỉ số 7 biểu thị tổng thời gian các lần chạy LM của một mẫu khi bộ giải chọn được nghiệm hội tụ. Nếu thất bại, chỉ số 7 và 5 DOF trả NaN, còn chỉ số 9 vẫn ghi thời gian đã tiêu tốn.
- Chọn **Starts = 1** nếu bạn cần đo một lần giải LM. Với **Starts = 4**, thuật toán thử tối đa bốn điểm đầu rồi chọn nghiệm. Thời gian hiển thị cộng các lần thử, kể cả lần thử thất bại. Bộ đo này không ghi thời điểm nghiệm đầu tiên xuất hiện.
- `Max nfev = 150` là giới hạn số lần đánh giá hàm **mỗi lần bắt đầu**. Đơn vị của nó là số lần. nfev cũng khác số vòng lặp của LabVIEW.
- Thời gian chọn điểm đầu nằm ở cột 8. Việc lập lưới tìm điểm đầu được lưu lại theo thông số hiệu chuẩn và moment để dùng lại. Chi phí thiết lập xuất hiện trong thời gian gọi Node lần đầu, ngoài cột 7 và 8.

### 5.2. Đồng hồ LabVIEW đo toàn bộ lệnh gọi Node

Đặt **Flat Sequence Structure** trong For Loop, bao lấy A. Dùng **Add Frame Before** và **Add Frame After** để tạo ba khung. Để các indicator, chart và khối ghi file ngoài ba khung. Đặt hai block **High Resolution Relative Seconds.vi**. Nếu Quick Drop không hiện, dùng **Select a VI…** và mở `C:\Program Files\National Instruments\LabVIEW 2026\vi.lib\Utility\High Resolution Relative Seconds.vi`.

```text
┌─────────── Frame 0 ───────────┬──────── Frame 1 ────────┬──────────── Frame 2 ───────────┐
│ High Resolution Relative      │ Python Node A           │ High Resolution Relative       │
│ Seconds → t0 ─────────────────┼─────────────────────────┼─► Subtract.y                   │
│                               │ solve_lm → Row          │ Seconds → t1 → Subtract.x       │
└───────────────────────────────┴─────────────────────────┴─────────────────────────────────┘
                                                     (t1 − t0) × 1000 → Gọi Node (ms)
```

Nối `t1` vào chân **x** phía trên của **Subtract** và `t0` vào chân **y** phía dưới. Đầu ra → **Multiply** với DBL `1000` → **Gọi Node (ms)**. Dây session, error và các đầu vào đi vào A như trước. Rẽ Row ra khỏi Frame 1 để xử lý sau sequence.

Bộ đo ngoài bao gồm truyền dữ liệu, chọn điểm đầu, giải LM và trả kết quả. Lần đầu có thể chậm vì tải module. Giữ **Highlight Execution** tắt khi đo. Không dùng Wait (ms) để đo thời gian. Để đo cả đợt, có thể lặp lại ba khung bên ngoài với toàn bộ For Loop ở khung giữa. Bảo đảm dữ liệu đọc file và session đã sẵn sàng trước khi bấm giờ bằng cách dẫn dây error từ Open đi qua khung 0 của sequence ngoài.

## 6. Thống kê thời gian ngay cả khi không có Coordinates

Sau vòng lặp, chèn **Python Node B** giữa thanh ghi bên phải và Close. Nối tuần tự hai dây session và error. Rẽ nhánh từ cùng Module path sang B. Đặt tên hàm `timing_lm`.

- **return type** nhận mảng mẫu 1D DBL như A.
- **input parameter 1** nhận Results 2D DBL từ tunnel phải. B chỉ có một đối số.
- **return value** đi tới Index Array. Các chỉ số như sau.

| Index | Ý nghĩa |
|---:|---|
| 0, 1, 2 | Tổng số mẫu đã xử lý, số hội tụ, tỉ lệ % |
| **3, 4** | **Thời gian LM trung bình và P95 (ms) trên mẫu hội tụ** |
| 5, 6 | Tổng và giá trị lớn nhất (ms) trên mẫu hội tụ |
| 7 | Thời gian chọn điểm đầu trung bình của tất cả mẫu (ms) |
| 8 | Tổng thời gian LM mọi mẫu, gồm cả thất bại (ms) |

P95 là phân vị 95, tức khoảng 95% số mẫu hội tụ có thời gian LM không vượt quá giá trị này. Nếu không có mẫu hội tụ, trung bình, P95 và lớn nhất là NaN. Bộ đếm và tổng thời gian hội tụ bằng 0.

## 7. Tùy chọn so sánh và tính RMSE

Đặt **Case Structure** giữa Node B và Close. Nối nút `Tính RMSE?` vào dấu hỏi. Cho cả session và error đi qua hai case.

**False** · Nối xuyên hai dây vào và ra. Hai tunnel kết quả nhận mảng DBL 1D rỗng và 2D rỗng. Nếu đang hiển thị từng số RMSE, xuất NaN khi tắt để tránh hiển thị nhầm 0.

**True** · Đọc Coordinates theo mục 3.1 trong case này. Dây lỗi đi từ B qua Read from Text File rồi tới **Python Node C**. Nối session từ B vào C. Chọn cùng module, tên hàm `score_lm`.

| Chân | Cách nối |
|---|---|
| input parameter 1 | Results 2D DBL, cùng dây mà B nhận |
| input parameter 2 | Coordinates 2D DBL, 9 cột ID, x, y, z, pitch, yaw, mx, my, mz |
| return type | Bundle gồm hai phần tử theo thứ tự mảng DBL 1D và mảng DBL 2D. Tạo hai mảng mẫu bằng Initialize Array, với 1 và 2 chân kích thước |
| return value | Unbundle → đầu trên RMSE 1D, đầu dưới Detail 2D |
| session out, error out | Qua tunnel case tới Close Python Session và cuối cùng tới error out |

Tạo **Index Array** cho RMSE. Các index 0–6 lần lượt là RMSE X, Y, Z (mm), pitch, yaw (°), **vị trí 3D (mm)** và góc trục (°). Hàm chỉ tính trên mẫu hội tụ, ghép theo sample_id và xử lý góc qua ±180°. Khi thử một phần, các ID tham chiếu dư được bỏ qua. ID thiếu hoặc trùng sẽ báo lỗi.

Bảng **Detail** có 13 cột. Cột 0 là ID, 1–5 là X, Y, Z, pitch, yaw tham chiếu, 6–10 là chênh lệch ước lượng trừ tham chiếu, 11 là khoảng cách 3D (mm), 12 là góc giữa hai trục (°). Các tọa độ đầu vào x,y,z dùng **mét**, hàm chuyển sang mm. Nếu có mx,my,mz thì ưu tiên dùng vector hướng. File 6 cột chỉ có ID, XYZ (m), pitch và yaw (°) cũng dùng được.

### Vẽ đồ thị và xem lại từng mẫu

- **Đồ thị X** · Rẽ nhánh Results vào hai Index Array, để trống index hàng, nối index cột lần lượt 0 và 1 để được hai mảng 1D ID và X. Dùng Index Array tương tự với cột 1 của Detail để lấy X tham chiếu. Đặt hai **Bundle**, đầu trên của cả hai nối ID, đầu dưới lần lượt nối X ước lượng và X tham chiếu. Nối hai cluster → **Build Array → XY Graph**. Lặp lại với cột 2, 3, 4, 5 cho Y, Z, pitch, yaw.
- **Thời gian và sai số** · Vẽ hai XY Graph riêng dùng ID cùng cột 7 của Results và ID cùng cột 11 của Detail. Nhờ vậy dễ thấy mẫu đã hội tụ nhưng sai vị trí lớn.
- **Xem lại sau khi chạy** · Đặt While Loop sau bước tính, nối Results và Detail vào qua tunnel thường. Trong While Loop đặt Numeric Control I32 `Mẫu` từ 1 tới N, dùng **Subtract** trừ 1 và nối vào index hàng của hai Index Array, bỏ trống cột. Mỗi hàng 1D được tách tiếp bằng Index Array theo bảng chỉ số. Đặt nút `Đóng` vào chân Stop và Wait (ms) = 50 chỉ trong vòng xem lại. Giá trị Mẫu là số thứ tự dòng. Luôn hiển thị ID từ cột 0 nếu file có ID không liên tiếp. Cho vòng xem lại chạy sau Close bằng dây error để phiên Python đã được đóng.
- **Lưu CSV** · Tạo từng **Write Delimited Spreadsheet.vi** bản DBL cho Results và Detail. Nối vào 2D data, delimiter là dấu phẩy, format `%.;%.12g`, transpose? = False, append to file? = False. Chọn tên file mới và chỉ ghi khi không lỗi. Mỗi file xuất là bảng số không header theo thứ tự cột trong hướng dẫn.

## 8. Tự đối chiếu với script

Đã chạy thử bằng Python, gọi cùng hàm LM với `--initialization field`, `max_nfev = 150` và bộ Random 171226. Thời gian dưới đây là một lần đo trên máy, có thể dao động theo tải. Thời gian ở bảng là thời gian nội bộ của LM. Chưa đo phần truyền dữ liệu thực tế trong LabVIEW.

| Starts | Hội tụ | LM trung bình | P95 | Tổng LM | RMSE 3D |
|---:|---:|---:|---:|---:|---:|
| 1 | 200/200 | 4,845 ms | 7,960 ms | 969,053 ms | 17,265 mm |
| 4 | 200/200 | 22,417 ms | 30,052 ms | 4.483,421 ms | 17,265 mm |

Hai cấu hình gần nhau về RMSE với bộ này. Muốn đối chiếu đúng cấu hình field mặc định của script, dùng Starts = 4. Tệp kết quả cũ trong Optimization có thể dùng `initialization=ground-truth`, tức được đưa đáp án ban đầu. Không so trực tiếp thời gian hay độ chính xác hai chế độ. Bộ Random này cũng là bộ được cấu hình để hiệu chuẩn trong [calibrate_metrics.py](../Calibration/calibrate_metrics.py). Cần một tập độc lập khi đánh giá khả năng định vị trên dữ liệu mới.

**Kiểm tra đèn và sai số** · ID 1 có sai số 3D xấp xỉ 2,10 mm. ID 2 sai khoảng 193,61 mm và ID 105 sai khoảng 134,59 mm mặc dù đều hội tụ. Trung vị sai số trên 200 mẫu khoảng 1,93 mm. Đèn báo trạng thái dừng thành công của LM, độ chính xác xem ở Detail.

### Lỗi hay gặp

| Hiện tượng | Cách kiểm tra |
|---|---|
| Lỗi Open Python Session | Kiểm tra phiên bản 64 bit và đường dẫn. Thử lại test_node trước khi đọc CSV. |
| Python Node báo 1671 | Mở rộng source trong error out, xem dòng cuối traceback. Kiểm tra số input parameter là 0, 5, 1, 2 theo từng hàm và đúng bộ thư viện. |
| Calibration chỉ còn 11 số | Đặt Disable Indexing tại tunnel Calibration. |
| Chạy 1 hoặc 16 vòng | Kiểm tra có mảng kiểu 1 phần tử hoặc Calibration cũng đang bật indexing hay không. |
| Results thành mảng 1D | Chọn Indexing ở tunnel ra của Row, tắt Concatenating. |
| Thời gian gần 0 hoặc âm | Đặt t0, A, t1 vào ba frame riêng, kiểm tra t1 vào chân x, t0 vào chân y và chỉ nhân 1000 một lần. |

Có thể chạy các kiểm thử của phần tính toán trong PowerShell tại thư mục Git bằng `python -B -m unittest -v LabVIEW.test_lm_nodes`.

### Tài liệu NI theo tên block

- [Python Node](https://www.ni.com/docs/en-US/bundle/labview-api-ref/page/functions/python-node.html) và [Open Python Session](https://www.ni.com/docs/en-US/bundle/labview-api-ref/page/functions/open-python-session.html).
- [Read from Text File](https://www.ni.com/docs/en-US/bundle/labview-api-ref/page/functions/read-from-text-file.html) và [Fract/Exp String To Number](https://www.ni.com/docs/en-US/bundle/labview-api-ref/page/functions/fract-exp-string-to-number.html).
- [Indexing tại vòng lặp](https://www.ni.com/docs/en-US/bundle/labview/page/processing-individual-elements-in-an-array-or-a-collection-with-a-loop.html) và [đo thời gian bằng Flat Sequence](https://knowledge.ni.com/KnowledgeArticleDetails?id=kA00Z000000P839SAC&l=en-US).
- [Vẽ XY Graph nhiều đường](https://knowledge.ni.com/KnowledgeArticleDetails?id=kA03q000000YGwYCAW&l=en-US).
