# Offline LM trong LabVIEW · Định vị 5 DOF, một nút Start/End và đồ thị 3D

Mục tiêu là **một vòng While điều khiển cả VI**. Bấm Run của LabVIEW một lần để nạp dữ liệu. Bấm **Start** để xem từng mẫu. Cùng nút đó đổi thành **End** để kết thúc lượt và giữ hình. Bấm **Start** lần nữa để chạy lại từ mẫu đầu. Hết file thì VI tự trở về trạng thái chờ. Bấm **X** trên Front Panel để thoát vòng While và đóng phiên Python.

Đây là thử nghiệm offline theo [localize_5dof_lm.py](../Optimization/localize_5dof_lm.py) với pose thật làm khởi tạo cho **từng mẫu**. Đồ thị so sánh XYZ ước lượng với XYZ thật. Pitch và yaw hiển thị ở hai ô số. Phép thử này đánh giá LM khi biết trước điểm đầu.

## Bố trí Block Diagram

```text
Đọc 5 CSV → Open Python Session → test_node
                                      │
       ┌────────────────────────── While Loop ──────────────────────────┐
       │                                                               │
       │  Event Structure ── Go? ─▶ Case Structure                      │
       │  ┌ Value Change           ┌ True  → chọn 1 hàng Hall và GT     │
       │  ├ Timeout                │         → A → ghi hàng → cắt bảng  │
       │  └ Panel Close?           │         → B → C → đồ thị 3D        │
       │         │                 └ False → giữ bảng, giữ hình         │
       │         │                                                      │
       │         └─ Quit? ──────────────── OR lỗi ──▶ Stop if True       │
       │  Cập nhật Running, k, Results, session, error cho vòng kế      │
       └──────────────────────────────────┬────────────────────────────┘
                                          └─▶ Close Python Session → error out
```

Ba Python Node A, B, C chỉ tính toán. LabVIEW đọc file, chọn hàng, điều khiển nút, đo thời gian gọi Node và vẽ. **End không nối vào chấm đỏ của While**. Nếu nối như vậy bạn sẽ phải bấm Run lại cho mỗi lượt.

## 1. Tạo Front Panel

1. Trong Project Explorer nhấp phải **My Computer → New → VI**. Lưu thành `Offline_LM_3D.vi`. Nếu đã làm bản cũ, lưu một bản sao trước, giữ phần đọc file và các Python Node. Bỏ vòng For duyệt Hall và vòng xem lại riêng của bản cũ trong bản sao.
2. **Ctrl+E** đổi giữa hai cửa sổ. **Ctrl+Space** mở Quick Drop để gõ tên block tiếng Anh. **Ctrl+H** bật Context Help. Khi nối, đưa chuột đến chân block để đọc tên, bấm một lần ở chân nguồn rồi một lần ở chân đích.
3. Đặt 6 **File Path Control** (5 CSV và 1 module Python) và một **Numeric Control** tên `Max nfev`. Nhấp phải Numeric → **Representation → I32**, nhập `150`.
4. Nhấp phải vùng trống trên Front Panel → **Boolean → Push Button**. Đặt label `Start/End`. Nhấp phải nút → **Mechanical Action → Switch When Released**. Đặt mặc định **False**. Chọn **Visible Items → Boolean Text**. Trong **Properties**, dùng hai chuỗi cho hai trạng thái nếu kiểu nút có hỗ trợ, False hiện **Start**, True hiện **End**. Nếu không thấy tùy chọn này, đặt chữ cố định **Start / End** và quan sát đèn bên cạnh. Không chọn Latch vì cuối file VI cần ghi False vào nút.
5. Đặt **Round LED** tên `Đang chạy` và một **Numeric Indicator** tên `Đã xử lý`. Các ô X, Y, Z, Pitch, Yaw, LM ms và RMSE tạo sau bằng cách nhấp phải dây cần xem → **Create → Indicator**.
6. Vào **Graph → 3D Graph** trên Controls Palette, chọn **3D Scatter Graph** (biểu tượng Scatter). Đặt tên `Vị trí XYZ (mm)`. Dùng kiểu Scatter để mỗi mẫu Random hiện thành một điểm. Hai mẫu Random liên tiếp có thể nằm rất xa nhau.

Gợi ý bố cục Front Panel

```text
 Hall CSV     Sensor XYZ CSV     Calibration CSV     Moment CSV     Coordinates CSV     Module path
 [ Start ]    ● Đang chạy         Đã xử lý 0 / 200                 Max nfev 150
 ┌────────────────────────────────────────┐    ID        Hội tụ?
 │  ○ Ground truth          ● LM          │    X mm      Y mm       Z mm
 │                                        │    Pitch °   Yaw °
 │           3D Scatter Graph             │    LM ms     Gọi Node ms
 │                                        │    TB ms     P95 ms
 └────────────────────────────────────────┘    RMSE 3D mm    RMSE trục °
 error out
```

**Phím tắt** · Ctrl+H Context Help, Ctrl+Space Quick Drop, Ctrl+E đổi cửa sổ.

## 2. Kiểm tra phiên Python trước

1. Tại Block Diagram đặt **Open Python Session**, **Python Node** và **Close Python Session**. Dùng đúng Python 64 bit chứa NumPy, SciPy, pandas và Matplotlib, vì script gốc import các thư viện này. Trên máy đã thử Python 3.14.3 ở `C:\Users\Admin\AppData\Local\Python\pythoncore-3.14-64\python.exe`.
2. **Python version** trên Open → Create → Constant → nhập String `3.14`. Trên máy này, nối Path đầy đủ `C:\Users\Admin\AppData\Local\Python\pythoncore-3.14-64\python.exe` vào **Python path**. Khi thử, đường dẫn dừng ở thư mục cho lỗi 1672. Bản dùng tệp thực thi và đường dẫn tuyệt đối tới module đã chạy xong với mã 0 trong LabVIEW.
3. Nối **session out** của Open → **session in** của Node và **session out** của Node → **session in** của Close. Làm tương tự cho dây vàng đen **error out → error in**. Đầu **error out** của Close → Create → Indicator.
4. Nối Path `Module path` vào **module path** của Node rồi chọn [lm.py](lm.py) (`C:\Users\Admin\OneDrive\Documents\Hall_sensor_array\Git\LabVIEW\lm.py`). Giữ nguyên vị trí file để nó tìm được thư mục Optimization. Nhấp phải **function name → Create → Constant**, gõ `test_node`, không thêm ngoặc.
5. Tạo mẫu kiểu trả về bằng **Initialize Array**. Chân **element** nối Numeric Constant màu cam DBL `0`. Chân **dimension size** nối I32 `1`. Chỉ dùng một chân kích thước nên đây là mảng 1D. Nối đầu ra vào **return type** bên trái Python Node.
6. Nhấp phải **return value** đối diện → Create → Indicator. Hàm thử có 0 đối số, để các hàng **input parameter** trống. Chạy thử. Kết quả phải là `[1, 2, 3]`. Kéo rộng mép phải indicator để thấy cả ba ô.

**Phân biệt hai chân** · `return type` chỉ cho biết kiểu mà LabVIEW sẽ nhận. Mảng mẫu dài một phần tử vẫn có thể nhận kết quả dài 14 phần tử. Đối số thứ nhất nằm ở hàng ngay dưới `return type`.

## 3. Đọc dữ liệu trước vòng While

Chọn các đường dẫn trước khi bấm Run. Đổi file hoặc Max nfev thì bấm X dừng VI rồi nạp lại. Một lượt Start mới dùng lại cùng bộ dữ liệu trong bộ nhớ.

| Control | File trong dự án | Đầu ra cần có |
|---|---|---|
| Hall CSV | [Random_data_171226.csv](../Data/Magnetic/Random_data_171226.csv) | 200 hàng × 49 cột DBL |
| Coordinates CSV (pose thật của viên nang) | [Random_points_coordinates_171226.csv](../Data/Coordinates/Random_points_coordinates_171226.csv) | 200 × 9 DBL. Chọn hàng theo sample_id cho tham số 4 của solve_lm_gt. XYZ tính bằng mét |
| Sensor XYZ CSV (tọa độ mảng Hall) | [Hall_sensor_positions_20261217_145817.csv](../Data/Sensors/Hall_sensor_positions_20261217_145817.csv) | 16 × 3 DBL. Ba cột x_mm, y_mm, z_mm. Hàng đầu là cảm biến 1, hàng cuối là cảm biến 16. Nối cả bảng vào tham số 6 của solve_lm_gt |
| Calibration CSV (hệ số hiệu chuẩn Hall) | [calibrated_sensor_parameters.csv](../Calibration/calibrated_sensor_parameters.csv) | 16 × 11 DBL. Đổi True/False thành 1/0 rồi nối cả bảng vào tham số 2. Hàm dùng mã cảm biến, cờ hiệu chuẩn, offset và gain từ bảng này |
| Moment CSV | [calibrated_moment.csv](../Calibration/calibrated_moment.csv) | Số DBL duy nhất 0,5034685641 |
| Module path | [lm.py](lm.py) | Path tới chính file .py |

Nếu Front Panel đang ghi `Calibration metrics file path`, đổi nhãn thành `Hệ số hiệu chuẩn Hall`. Thêm một File Path Control tên `Tọa độ mảng Hall (mm)` để chọn Sensor XYZ CSV. Tọa độ này phải cùng hệ trục với pose thật của viên nang. Mỗi hàng XYZ ứng với đúng cảm biến của các kênh từ trường theo thứ tự 1–16.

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

Hàm sử dụng đúng phép hiệu chỉnh `(B − offset) / gain` và dùng quy ước trục của script hiện tại. Vị trí cảm biến của `solve_lm_gt` lấy từ Sensor XYZ CSV (mục 3.4). Không đảo dấu, chia gain hoặc dịch Z thêm lần nữa trong VI.

### 3.3. Đọc Moment

Sao chép phần đọc Hall tới hết **Delete From Array**. Sau đó đặt **Index Array**, nối **row = 0**, **column = 0** để lấy chuỗi số đầu tiên. Nối chuỗi qua **Fract/Exp String To Number** như trên. Đầu ra phải là **một số DBL**. File này còn các ô chữ như `optimized`, chỉ lấy ô đầu tiên sau header.

### 3.4. Đọc Sensor XYZ và Coordinates

Sao chép cụm đọc Hall cho Sensor XYZ CSV và Coordinates. Với Sensor XYZ, bỏ dòng tiêu đề, lấy cả ba cột, giữ đơn vị mm và kiểm tra **Array Size = [16, 3]**. File ví dụ có hàng đầu `[66.16, 735.44, -46.43]`. Với Coordinates, giữ cả cột ID. Chỉ Moment lấy ô đầu tiên sau tiêu đề.

### 3.5. Kiểm tra và chuẩn bị

1. Nối **Hall → Array Size → Index Array** với index `0` để lấy số hàng `N`. Index `1` cho số cột. Kiểm tra kích thước và điều kiện `N > 0`. Đưa **Coordinates → Index Array**, bỏ trống **row**, nối **column = 0**. Đặt tên dây kết quả `IDs_GT`. Đây là mảng 1D chứa toàn bộ ID.
2. Nối dây lỗi qua năm block **Read from Text File** → **Open Python Session** → **Python Node** `test_node` (đã dựng ở mục 2). Giữ Node này trước While để nạp module một lần.
3. Tạo sẵn hai mẫu kiểu bằng **Initialize Array**. Mẫu thứ nhất dùng **element = 0.0 DBL**, một **dimension size = 1**. Mẫu thứ hai kéo mép dưới ra hai chân kích thước, mỗi chân bằng 1. Gọi chúng là `D1` và `D2`. Mảng mẫu dùng để khai báo kiểu, kích thước kết quả Python sẽ thay đổi được.
4. Dùng **Case Structure** bao quanh riêng While để chỉ vào vòng khi dữ liệu hợp lệ và `error.status = False`. Nhánh bỏ qua nối thẳng session và error đến phần đóng phiên, báo sai kích thước bằng chỉ báo hoặc **One Button Dialog** nếu cần. Điều này tránh đợi bấm Start khi việc đọc file đã lỗi. Để **Close Python Session** sau Case này và nối dây lỗi ra indicator.

## 4. Tạo bộ nhớ của While

Trong Block Diagram, đặt **While Loop** đủ rộng. Nhấp phải cạnh trái → **Add Shift Register**. Mỗi lần thêm sẽ có hai ô đối diện nhau. Ô trái cho giá trị cũ, ô phải nhận giá trị mới cho lượt tiếp theo. Tạo **5 cặp**.

| Tên để ghi chú | Nối từ ngoài vào ô trái | Nối bên trong vào ô phải |
|---|---|---|
| Running | False Constant | Running mới |
| k | I32 0 | k mới, số hàng đã ghi |
| Results | Initialize Array, element DBL 0.0, kích thước trên N và dưới 14 | Bảng sau khi ghi |
| session | session out của test_node | session sau các Node |
| error | error out của test_node | error sau các Node và Plot Helper |

Hall, Sensor XYZ, Coordinates, IDs_GT, Calibration, Moment, N, Max nfev, Module path, D1 và D2 đi qua cạnh trái bằng dây thường. Với các mảng, **Disable Indexing**. Sensor XYZ đi nguyên bảng 16 × 3 vào mỗi lần gọi Node A. Dùng **k** để chọn hàng Hall.

## 5. Nối một nút Start/End

Trong While, đặt **Event Structure** bên trái và **Case Structure** bên phải. Để hai khung cạnh nhau. Mọi việc tính toán nằm trong Case bên phải, nhờ vậy mỗi lần xử lý xong một mẫu VI có thể nhận nút End.

1. Đặt **Select** trước Event Structure. Nối `Running` từ thanh ghi trái vào chân `s`, nối I32 **20** vào `t`, I32 **-1** vào `f`. Nối đầu ra vào chân đồng hồ **Timeout (ms)** trên góc trái Event Structure. Khi chờ, -1 cho phép VI ngủ đến lúc có sự kiện. Khi chạy, mỗi lần chờ 20 ms sẽ xử lý tiếp một hàng. Thời gian thực mỗi lượt còn có thời gian tính và vẽ.
2. Giữ event **Timeout**. Nhấp phải viền → **Add Event Case…** hai lần, chọn control **Start/End → Value Change** và **This VI → Panel Close?**. Chọn đúng tên có dấu hỏi.
3. Tạo hai dây đi xuyên cạnh phải Event Structure. Đặt nhãn dây `Go?` và `Quit?`. Lần đầu kéo dây qua viền sẽ tạo ô vuông gọi là tunnel. Đổi qua hai event còn lại và nối vào đúng hai ô đó.

| Event | Dây Go? | Dây Quit? | Làm thêm |
|---|---|---|---|
| Start/End → Value Change | `NewVal` ở khung bên trái | False | Đưa terminal nút vào event này. Dùng NewVal để biết người dùng vừa chọn gì |
| Timeout | `Running` từ thanh ghi trái | False | Chỉ xử lý một mẫu mỗi lần |
| This VI → Panel Close? | False | True | Nối True vào `Discard?` ở cạnh phải bên trong event |

4. Nối **Go?** vào dấu **?** của Case Structure. Ở **False**, nối thẳng k, Results, session và error từ trái sang phải. Để terminal đồ thị và các ô kết quả **bên trong True** để chúng giữ nguyên khi End. Ở **True**, lắp theo mục 6–8.
5. **Thử riêng nút trước** nếu chưa quen Event Structure. Tạm nối Go? vào thanh ghi Running bên phải và đèn, Quit? vào chấm đỏ While. Nối xuyên các thanh ghi còn lại. Bấm Run → Start → End → Start → X. Đèn phải lần lượt sáng, tắt, sáng rồi VI dừng. Đổi lại dây Running và Stop theo mục 9 khi ghép phần tính.

## 6. Case True · Chọn đúng một hàng và giải LM

### 6.1. Chọn hàng

1. Đặt **Select** trong True. `s = Running` cũ, `t = k` cũ, `f = I32 0`. Đầu ra gọi là `r`. Khi vừa bấm Start, Running cũ bằng False nên r trở về 0 dù lượt trước dừng ở đâu.
2. **Index Array** thứ nhất nhận Hall 2D. Nối `row = r`, bỏ trống `column` để lấy cả hàng `HallRow[49]`. **Index Array** thứ hai nhận HallRow, nối `index = 0` để lấy sample_id.
3. **Search 1D Array** nhận `IDs_GT` ở chân 1D array và `sample_id` ở chân element. Kết quả là chỉ số hàng `j`, bắt đầu từ 0. Kiểm tra **Greater Or Equal?** với 0 trước khi dùng j. Nếu j = -1, bỏ qua các Node, nối xuyên bảng, k và session, báo lỗi thiếu ID rồi dừng VI. Có thể tạo error cluster bằng **Bundle By Name** trên dây error, đặt `status=True`, `code=5001`, `source=Không tìm thấy sample_id trong Coordinates`.
4. Khi j hợp lệ, **Index Array** thứ ba nhận Coordinates, `row = j`, bỏ trống `column` để lấy `GTRow[9]`. Giữ XYZ theo **mét** cho Node A. Không dùng số ID làm chỉ số hàng.

### 6.2. Node A và thời gian

Đặt **Python Node**, kéo cạnh dưới để có 6 hàng tham số bên dưới hàng return type. Nối session và error từ thanh ghi, Module path vào module path, String Constant `solve_lm_gt` vào function name và **D1** vào return type.

| Hàng input parameter | Dây |
|---:|---|
| 1 | HallRow, 1D DBL 49 số |
| 2 | Calibration, 2D DBL 16 × 11 |
| 3 | Moment, DBL |
| 4 | GTRow, 1D DBL 9 số |
| 5 | Max nfev, I32 150 |
| 6 | Sensor XYZ, 2D DBL 16 × 3 theo mm, dùng cho mọi mẫu |

Gọi đầu **return value** là `Row`. Dùng **Index Array** lấy các phần tử dưới đây. Có thể nhân bản Index Array rồi thay hằng số ở chân index.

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

Nếu muốn đo cả chi phí gọi Python, đặt **Flat Sequence Structure** 3 frame chỉ bao quanh A. Frame 0 dùng **High Resolution Relative Seconds.vi** lấy t0, frame 1 chạy A, frame 2 đọc t1. **Subtract** với x=t1, y=t0 → **Multiply** với 1000 → `Gọi Node ms`. Đặt phần chọn hàng trước frame 0 và đồ thị sau frame 2. Chỉ số Row[7] đo riêng thuật toán, không cộng 20 ms chờ, RMSE hay đồ thị.

### 6.3. Ghi kết quả

1. Rẽ **error out** của A vào **Unbundle By Name → status**. Nếu có lỗi hoặc **Array Size** của Row khác 14, giữ nguyên bảng và k, báo lỗi rồi thoát. Một hàng đủ 14 số với Row[6] = 0 vẫn là mẫu đã xử lý.
2. Đặt **Replace Array Subset**. Nối Results từ thanh ghi trái vào array, r vào **index (row)**, bỏ trống **index (column)**, nối Row vào **new element/subarray**. Đầu ra `Results mới` vẫn có N × 14 ô. Nối nó ra tunnel hướng tới thanh ghi bên phải.
3. Nối `r → Increment` để lấy **k mới**. Rẽ nhánh tới ô Đã xử lý và tunnel ra. Mẫu đầu ghi hàng 0 nên k mới là 1.
4. Đặt **Array Subset** vào nhánh rẽ của Results mới. Đặt **index row = 0**, **length row = k mới**, **index column = 0**, **length column = 14**. Gọi đầu ra là **Used**. Sau ba mẫu, Array Size của Used phải là `[3,14]`. Cả hai Node tiếp theo và đồ thị chỉ nhận các hàng này. Khi chạy lại, phần cuối còn sót từ lượt cũ sẽ nằm ngoài Used.

## 7. Case True · Thời gian và RMSE trong lúc chạy

Nối tiếp **cả hai dây** session và error theo thứ tự A → B → C. Rẽ nhánh từ **cùng Module path** tới B và C.

| Python Node | return type | input parameter 1 | input parameter 2 |
|---|---|---|---|
| B · `timing_lm` | D1 | Used | Không thêm hàng thứ hai |
| C · `score_lm` | **Bundle** có hai đầu vào, D1 ở trên và D2 ở dưới | Used | Toàn bộ bảng Coordinates 2D DBL, XYZ vẫn là mét |

1. Từ return value của B dùng **Index Array** theo bảng ngay dưới danh sách này.
2. Từ return value của C dùng **Unbundle**. Đầu trên là **RMSE** 1D. Dùng **Index Array** lấy index 5 → `RMSE 3D (mm)`, 6 → `RMSE góc trục (°)`. Chỉ số 0–4 là RMSE X, Y, Z, Pitch, Yaw.
3. Đầu dưới là **Detail** 2D có k mới hàng và 13 cột. Cột 0 là ID, 1–3 là XYZ thật **đã đổi ra mm và sắp theo ID của Used**, 4–5 là hai góc thật, 6–10 là 5 sai số, 11 là khoảng cách 3D và 12 là sai số góc trục. Điều này cho phép vẽ ngay cả khi file Coordinates có thứ tự hàng khác Hall.
4. Đưa session của C ra tunnel trả về thanh ghi. Dùng error của C để kiểm tra trước khi vẽ, nếu có lỗi bỏ qua đồ thị và chuyển tiếp lỗi. Ô số và đồ thị giữ giá trị vừa tính khi bấm End vì các terminal này chỉ nằm trong nhánh cập nhật.

| Index | Ý nghĩa |
|---:|---|
| 0, 1, 2 | Tổng số mẫu đã xử lý, số hội tụ, tỉ lệ % |
| **3, 4** | **Thời gian LM trung bình và P95 (ms) trên mẫu hội tụ** |
| 5, 6 | Tổng và giá trị lớn nhất (ms) trên mẫu hội tụ |
| 7 | Thời gian chọn điểm đầu trung bình của tất cả mẫu (ms) |
| 8 | Tổng thời gian LM mọi mẫu, gồm cả thất bại (ms) |

P95 là phân vị 95, tức khoảng 95% số mẫu hội tụ có thời gian LM không vượt quá giá trị này. Nếu không có mẫu hội tụ, trung bình, P95 và lớn nhất là NaN. Bộ đếm và tổng thời gian hội tụ bằng 0.

## 8. Case True · Nối 3D Scatter Graph

### 8.1. Lấy sáu mảng 1D

Đặt **Index Array** cho Detail. Khi nhận mảng 2D, block hiện hai chân index. **Để trống row ở trên**, nối **column ở dưới** vào hằng số 1. Đầu ra là toàn bộ cột X. Nhân bản hai lần cho Y và Z. Làm tương tự với Used để thử trên bộ 200 mẫu hội tụ đủ.

| Mảng 2D | column 1 | column 2 | column 3 |
|---|---|---|---|
| Detail từ C | X_GT | Y_GT | Z_GT |
| Used từ Array Subset | X_LM | Y_LM | Z_LM |

Mỗi dây phải là **mảng 1D DBL**, kể cả lúc chỉ có một điểm. Hai bảng đều đã dùng mm. Nếu nối cả row và column, LabVIEW lấy một số đơn lẻ. Nếu để trống column và nối row, LabVIEW lấy cả một hàng.

**Khi có mẫu không hội tụ**, Row[1..3] chứa NaN. Để loại chúng khỏi đồ thị LM, có thể thay ba Index Array cột của Used bằng một **For Loop nhỏ chỉ để lọc điểm**. Nối Used vào vòng nhỏ với **Enable Indexing** để lấy từng hàng. Trong đó lấy phần tử 1, 2, 3 và 6. Đưa 1, 2, 3 qua ba tunnel ra riêng, nhấp phải từng tunnel → **Tunnel Mode → Indexing**, bật **Conditional**. Nối cùng kết quả `phần tử 6 == 1` vào cả ba chân điều kiện. Giữ nguyên Detail cho GT và Used cho B, C. Vòng nhỏ này không gọi Python và không điều khiển Start/End.

### 8.2. Đưa cả hai bộ điểm vào cùng đồ thị

1. Trên Front Panel, nhấp phải đồ thị → **3D Plot Properties → Scatter**. Trong **Plot List**, giữ plot đầu và thêm một plot bằng nút thêm. Đặt plot 0 tên **Ground truth**, plot 1 tên **LM**. Đặt hai thang màu riêng, ví dụ xanh và cam. Muốn mỗi nhóm chỉ có một màu thì đặt các mốc của color ramp của nhóm cùng màu. Chọn kích thước điểm khác nhau để nhận ra hai điểm gần trùng.
2. **Ctrl+E**. Tìm terminal của Scatter và block **3D Scatter Plot Helper** mà LabVIEW đặt kèm. Chuyển **cả hai** vào Case True sau Node C. Chọn instance **Plot Helper (Vector)** bằng bộ chọn dưới block hoặc nhấp phải → **Select Type** nếu có. Rê chuột với Ctrl+H, kiểm tra ba chân hiện **x vector, y vector, z vector**. Ví dụ có sẵn của NI có thể đang chọn Matrix nên cần đổi về Vector khi dùng ba mảng 1D.
3. Thử trước với **một** Helper. Nhấp phải chân **Plot ID → Create → Constant**, nhập 0. Nối X_GT, Y_GT, Z_GT đúng ba chân. Bỏ trống **3D Plot lvclass Array in** ở Helper đầu tiên. Nối **3D Plot lvclass Array out** vào terminal Scatter. Kiểm tra có điểm GT sau Start.
4. Sao chép **chỉ Helper**. Đặt ở giữa Helper đầu và terminal Scatter. Đổi **Plot ID = 1**, nối X_LM, Y_LM, Z_LM vào ba vector tương ứng. Tháo dây cũ đi thẳng từ Helper 0 đến Scatter và nối lại như sơ đồ dưới.

```text
X_GT ─▶ x vector ┌──────────────────────┐
Y_GT ─▶ y vector │ Plot Helper (Vector) │
Z_GT ─▶ z vector │ Plot ID = 0          │
                 └─ Array out ──────────┘
                       │  3D Plot lvclass Array
                       ▼
                 ┌─ Array in ───────────┐
X_LM ─▶ x vector │ Plot Helper (Vector) │
Y_LM ─▶ y vector │ Plot ID = 1          │
Z_LM ─▶ z vector └─ Array out ──────────┘
                       └──────────────────▶ 3D Scatter Graph

error out C ─▶ error in Helper 0 ─▶ error in Helper 1 ─▶ thanh ghi error
```

Mỗi lần vẽ lại, Helper đầu nhận toàn bộ điểm GT đã xử lý. Đừng đưa đầu ra class của lượt trước quay về đầu vào này. Không cần Bundle hay Build Array để ghép hai Helper. **Đồ thị nằm bên trong While**, sau khi đã có dữ liệu của mẫu mới. Kéo chuột trên hình để xoay, giữ Shift rồi kéo lên hoặc xuống để thu phóng.

Trên máy này có thể mở ví dụ bằng **Help → Find Examples…** rồi tìm `3D Scatter Graph`, hoặc **File → Open…** và dán đường dẫn sau.

```text
C:\Program Files\National Instruments\LabVIEW 2026\examples\Controls and Indicators\Graphs and Charts\Math Plots - 3D\3D Scatter Graph.vi
```

## 9. Nối cạnh phải của While để tự kết thúc và chạy lại

Đặt các block sau **ngoài Case Go? nhưng vẫn trong While**. Nối k mới, Results mới, session và error vào đúng bốn thanh ghi phải của chúng. Tạo các nhánh từ dây ngay trước thanh ghi.

| Tên dây | Block và chân vào | Dùng ở đâu |
|---|---|---|
| Hết file | **Greater Or Equal?** nhận k mới và N | Điều kiện tự kết thúc |
| Lỗi | **Unbundle By Name → status** trên dây error cuối | Dừng VI nếu có lỗi |
| Thoát VI | **OR** nhận Quit? và Lỗi | Chấm đỏ **Stop if True** của While |
| Về Start | **OR** nhận Hết file và Thoát VI | Điều khiển Case nhỏ để trả nút về False |
| Running mới | **AND** nhận Go? và **NOT** của Về Start | Thanh ghi Running bên phải và LED Đang chạy |

Tạo **Case Structure** nhỏ nhận `Về Start`. Nhấp phải terminal nút **Start/End → Create → Local Variable**. Đưa biến vào nhánh True của Case nhỏ, nhấp phải → **Change to Write** nếu đang ở chế độ đọc, nối **False Constant** vào. Nhánh False để trống. Chỉ ghi bằng biến cục bộ thông thường, tránh `Value (Signaling)` vì nó sẽ phát thêm sự kiện nhấn nút.

- **Bấm Start** tạo NewVal=True, Running cũ=False nên r=0. Xử lý hàng đầu rồi lưu k=1.
- **Timeout** đưa Running=True sang Go?, lần này r=k=1. Mỗi lượt chỉ thêm một hàng.
- **Bấm End** tạo NewVal=False, bỏ qua tính toán và giữ nguyên k, Results, mọi chỉ báo và đồ thị. Nếu A đang giải, End được xử lý khi lượt hiện tại xong. Không hủy ngang Python.
- **Hết N hàng** đưa nút về False và tắt đèn. While vẫn đợi lần Start tiếp theo. Mẫu đầu lượt mới ghi đè hàng 0 và Used chỉ còn một hàng, vì thế hình cũ biến mất khi có kết quả mới.
- **Bấm X** làm Quit?=True. Discard?=True giữ cửa sổ ở môi trường soạn thảo. While thoát, nối **session và error từ phía ngoài hai thanh ghi phải → Close Python Session → error out**. Khi VI đã dừng có thể đóng cửa sổ như bình thường.

## 10. Chạy thử từng mốc

| Thử | Dấu hiệu đúng |
|---|---|
| Bấm Run, chưa Start | Đèn tắt. VI chờ, chưa giải mẫu nào |
| Đổi Timeout tạm thành 1000 ms, bấm Start | Mẫu 1 có GT gần (68,411 · 743,159 · −7,630) mm. RMSE 3D gần 0,798 mm |
| Bấm End khi Đã xử lý bằng 3 | Nếu dừng đúng sau mẫu 3 thì Used có kích thước 3 × 14, RMSE 3D gần 2,672 mm, đồ thị đứng yên |
| Start lại | Chỉ còn một cặp điểm khi kết quả đầu hiện ra. ID bắt đầu lại từ 1 với bộ file này |
| Trả Timeout về 20 ms, chạy hết file | 200/200 hội tụ. RMSE 3D khoảng 5,076 mm và RMSE góc trục khoảng 5,993°. Nút về Start |

Các số đối chiếu lấy từ hai lượt chạy Python với bộ Random 171226, tọa độ mảng 145817, khởi tạo GT và Max nfev 150. Xem [kết quả đối chiếu với script gốc](benchmark_gt_sensor_positions_145817/summary.csv). Thời gian sẽ thay đổi theo máy và tải. Nếu muốn đo tốc độ, tắt Highlight Execution. Với file lớn, B, C và vẽ lại toàn bộ đám điểm từng mẫu có thể chậm. Có thể cập nhật thưa hơn, nhưng khi đó cần cập nhật cả lúc End và hết file để không bỏ qua những mẫu cuối.

### Tự tìm lỗi

| Hiện tượng | Kiểm tra trước |
|---|---|
| Bấm Run là tự chạy ngay | Nút mặc định False, thanh ghi Running có hằng False và chân Timeout khi chờ là −1 |
| End phải đợi hết file | Kiểm tra còn vòng For duyệt cả bảng Hall hoặc vòng While con chứa Node A không |
| Đồ thị chỉ hiện điểm cuối | Lấy cột của Used và Detail thay vì 3 số riêng của Row |
| GT lệch 1.000 lần | GTRow đưa vào A theo mét. Detail và Used đã là mm |
| Đồ thị chỉ có một màu | Đủ 2 plot, ID lần lượt 0 và 1. Array out đầu tiên nối vào Array in thứ hai |
| Lỗi ID trùng dù dữ liệu đúng | Cả B và C phải nhận Used có k mới hàng. Kiểm tra ID trong hai file có duy nhất hay không |
| Dây đứt ở viền Case | Chuyển từng nhánh và nối tất cả tunnel. Không bật Use Default If Unwired cho session, error hoặc bảng |

Tài liệu NI về [Event Structure](https://www.ni.com/docs/en-US/csh?context=lvcore_glang_event_structure), [Panel Close? và Discard?](https://knowledge.ni.com/KnowledgeArticleDetails?id=kA03q000000YIQtCAO&l=en-US), [3D Scatter Plot Helper](https://www.ni.com/docs/en-US/bundle/labview-api-ref/page/vi-lib/math-plots/3d-math-plots/3d-scatter/3d-scatter-datatype/public/plot-helper-vi.html) và [đặt màu riêng cho các plot](https://knowledge.ni.com/KnowledgeArticleDetails?id=kA0VU0000009mjl0AA&l=en-US).

### Lỗi phiên Python và đo thời gian

| Hiện tượng | Cách kiểm tra |
|---|---|
| Lỗi Open Python Session | Kiểm tra phiên bản 64 bit và đường dẫn. Thử lại test_node trước khi đọc CSV. |
| Python Node báo 1671 | Mở rộng source trong error out, xem dòng cuối traceback. Kiểm tra số input parameter là 0, 6, 1, 2 cho test_node, solve_lm_gt, timing_lm, score_lm và đúng bộ thư viện. |
| Thời gian gần 0 hoặc âm | Đặt t0, A, t1 vào ba frame riêng, kiểm tra t1 vào chân x, t0 vào chân y và chỉ nhân 1000 một lần. |

Có thể chạy các kiểm thử của phần tính toán trong PowerShell tại thư mục Git bằng `python -B -m unittest -v LabVIEW.test_lm_nodes`.

## 11. Ghi chú thêm

### Ý nghĩa số đo thời gian

- Script đã dùng `perf_counter()` bao quanh từng lần gọi `least_squares`. Chỉ số 7 biểu thị tổng thời gian các lần chạy LM của một mẫu khi bộ giải chọn được nghiệm hội tụ. Nếu thất bại, chỉ số 7 và 5 DOF trả NaN, còn chỉ số 9 vẫn ghi thời gian đã tiêu tốn.
- (Chế độ field) Chọn **Starts = 1** nếu bạn cần đo một lần giải LM. Với **Starts = 4**, thuật toán thử tối đa bốn điểm đầu rồi chọn nghiệm. Thời gian hiển thị cộng các lần thử, kể cả lần thử thất bại. Bộ đo này không ghi thời điểm nghiệm đầu tiên xuất hiện.
- `Max nfev = 150` là giới hạn số lần đánh giá hàm **mỗi lần bắt đầu**. Đơn vị của nó là số lần. nfev cũng khác số vòng lặp của LabVIEW.
- Thời gian chọn điểm đầu nằm ở cột 8. Việc lập lưới tìm điểm đầu được lưu lại theo thông số hiệu chuẩn và moment để dùng lại. Chi phí thiết lập xuất hiện trong thời gian gọi Node lần đầu, ngoài cột 7 và 8.

### Lưu kết quả ra CSV (tùy chọn)

Tạo **Write Delimited Spreadsheet.vi** bản DBL cho Used và Detail, đặt sau While. Muốn vậy cần đưa hai bảng ra ngoài vòng (ví dụ thêm thanh ghi cho Used và Detail). Delimiter là dấu phẩy, format `%.;%.12g`, transpose? = False, append to file? = False. Chọn tên file mới và chỉ ghi khi không lỗi.

## Phụ lục · Chế độ field (khởi tạo bằng từ trường)

Đây là số liệu và cách gọi của bản cũ, khi vị trí cảm biến còn lấy từ Calibration. Node A gọi `solve_lm` với 5 đối số: hàng Hall, Calibration, Moment, Starts (I32, 4), Max nfev (150). Hãy kiểm tra chữ ký hàm trong lm.py hiện tại trước khi dùng.

Đã chạy thử bằng Python, gọi cùng hàm LM với `--initialization field`, `max_nfev = 150` và bộ Random 171226. Thời gian dưới đây là một lần đo trên máy, có thể dao động theo tải. Thời gian ở bảng là thời gian nội bộ của LM. Chưa đo phần truyền dữ liệu thực tế trong LabVIEW.

| Starts | Hội tụ | LM trung bình | P95 | Tổng LM | RMSE 3D |
|---:|---:|---:|---:|---:|---:|
| 1 | 200/200 | 4,845 ms | 7,960 ms | 969,053 ms | 17,265 mm |
| 4 | 200/200 | 22,417 ms | 30,052 ms | 4.483,421 ms | 17,265 mm |

Hai cấu hình gần nhau về RMSE với bộ này. Muốn đối chiếu đúng cấu hình field mặc định của script, dùng Starts = 4. Tệp kết quả cũ trong Optimization có thể dùng `initialization=ground-truth`, tức được đưa đáp án ban đầu. Không so trực tiếp thời gian hay độ chính xác hai chế độ. Bộ Random này cũng là bộ được cấu hình để hiệu chuẩn trong [calibrate_metrics.py](../Calibration/calibrate_metrics.py). Cần một tập độc lập khi đánh giá khả năng định vị trên dữ liệu mới.

**Kiểm tra đèn và sai số** · ID 1 có sai số 3D xấp xỉ 2,10 mm. ID 2 sai khoảng 193,61 mm và ID 105 sai khoảng 134,59 mm mặc dù đều hội tụ. Trung vị sai số trên 200 mẫu khoảng 1,93 mm. Đèn báo trạng thái dừng thành công của LM, độ chính xác xem ở Detail.

## Tài liệu NI

- [Python Node](https://www.ni.com/docs/en-US/bundle/labview-api-ref/page/functions/python-node.html) và [Open Python Session](https://www.ni.com/docs/en-US/bundle/labview-api-ref/page/functions/open-python-session.html).
- [Read from Text File](https://www.ni.com/docs/en-US/bundle/labview-api-ref/page/functions/read-from-text-file.html) và [Fract/Exp String To Number](https://www.ni.com/docs/en-US/bundle/labview-api-ref/page/functions/fract-exp-string-to-number.html).
- [Indexing tại vòng lặp](https://www.ni.com/docs/en-US/bundle/labview/page/processing-individual-elements-in-an-array-or-a-collection-with-a-loop.html) và [đo thời gian bằng Flat Sequence](https://knowledge.ni.com/KnowledgeArticleDetails?id=kA00Z000000P839SAC&l=en-US).
- [Vẽ XY Graph nhiều đường](https://knowledge.ni.com/KnowledgeArticleDetails?id=kA03q000000YGwYCAW&l=en-US).
