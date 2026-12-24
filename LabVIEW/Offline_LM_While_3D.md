# Offline LM trong LabVIEW · Một nút Start/End và đồ thị 3D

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
6. Trên Front Panel, nhấn **Ctrl+Space**, tìm **3D Line Graph** và đặt graph tên `Quỹ đạo XYZ (mm)`. Chọn graph 3D gốc của LabVIEW có **3D Line Plot Setup** đi kèm. Hai đường sẽ biểu diễn XYZ thật và XYZ ước lượng theo thứ tự lấy mẫu. Đặt các chỉ báo XYZ, góc, thời gian và sai số ở kiểu **DBL** để giữ phần thập phân.

Gợi ý bố cục Front Panel

```text
 Hall CSV     Sensor XYZ CSV     Calibration CSV     Moment CSV     Coordinates CSV     Module path
 [ Start ]    ● Đang chạy         Đã xử lý 0 / 200                 Max nfev 150
 ┌────────────────────────────────────────┐    ID        Hội tụ?
 │  ○ Ground truth          ● LM          │    X mm      Y mm       Z mm
 │                                        │    Pitch °   Yaw °
 │           3D Line Graph                │    LM ms     Gọi Node ms
 │                                        │    TB ms     P95 ms
 └────────────────────────────────────────┘    RMSE 3D mm    RMSE trục °
 error out
```

## 2. Chuẩn bị trước vòng While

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

### 2.1. Nối dây lỗi của 5 file CSV

Đặt **5 block Read from Text File** trước While, theo thứ tự trong bảng trên. Để dễ tìm, bật **Visible Items → Label** hoặc đặt chú thích cạnh từng block. Mỗi block có hai đường ra cần dùng: `text` (dây hồng) chứa nội dung **của riêng file đó** và `error out` (dây vàng–đen) báo kết quả đọc. Nhấn **Ctrl+H**, rê chuột lên từng chân để kiểm tra tên.

| Bước | Kéo dây từ | Thả dây vào |
|---:|---|---|
| 1 | Ở block **Hall**, nhấp phải `error in` → **Create → Constant** và giữ mặc định `status = False, code = 0` | `error in` của **Hall**. Cũng có thể để trống chân đầu tiên |
| 2 | **Hall** · `error out` | **Coordinates** (ground truth của viên nang) · `error in` |
| 3 | **Coordinates** · `error out` | **Sensor XYZ** (tọa độ 16 cảm biến) · `error in` |
| 4 | **Sensor XYZ** · `error out` | **Calibration** (hệ số Hall) · `error in` |
| 5 | **Calibration** · `error out` | **Moment** · `error in` |
| 6 | **Moment** · `error out` | Khi thử đọc file, nhấp phải chân này → **Create → Indicator**, đặt tên `Lỗi đọc CSV`. Khi ghép VI, rẽ cùng dây tới phần kiểm tra rồi tới `error in` của **Open Python Session** |

```text
Dây error:    Hall ─────▶ Coordinates ─────▶ Sensor XYZ ─────▶ Calibration ─────▶ Moment
Dây file:      ▲               ▲                 ▲                 ▲                ▲
            Hall.csv       Pose thật.csv      Mảng XYZ.csv      Hệ số.csv       Moment.csv
Dây text:      ↓               ↓                 ↓                 ↓                ↓
            Hall 2D        Coordinates 2D     Sensor XYZ 2D     Calibration 2D   Moment DBL
```

Năm file độc lập nên bạn có thể giữ thứ tự khác nếu đã nối thành một chuỗi. Dây lỗi quy định thứ tự đọc và chuyển tiếp lỗi đầu tiên. Dây `text` của mỗi block rẽ xuống cụm tách CSV của chính nó. **Spreadsheet String To Array**, **Delete From Array** và **Fract/Exp String To Number** dùng dây dữ liệu. Chúng không có chân `error in`.

**Thử ngay.** Chọn năm đường dẫn trên Front Panel, bấm **Run**. `Lỗi đọc CSV` phải hiện `status = False` và `code = 0`. Nếu có lỗi, nhấp phải các dây lỗi giữa hai block → **Probe**, chạy lại. Block đầu tiên nhận `status = False` và trả `True` là nơi cần kiểm tra đường dẫn. Đọc file thành công chỉ cho biết LabVIEW đã lấy được văn bản. Bước sau kiểm tra nội dung của văn bản ấy. [NI – Read from Text File](https://www.ni.com/docs/en-US/bundle/labview-api-ref/page/functions/read-from-text-file.html)

### 2.2. Biến văn bản thành bảng số

Làm thử cụm **Hall** trước rồi sao chép cho bốn file còn lại.

1. Nối Path Control `Hall CSV` vào chân `file` của **Read from Text File**. Nhấp phải block, bỏ chọn **Read Lines**. Ở `count` tạo hằng `-1` để đọc hết. Để `refnum out` trống khi truyền đường dẫn.
2. Đặt **Spreadsheet String To Array**. Nối `text → spreadsheet string`. Nối String Constant `,` (một dấu phẩy) vào `delimiter` và String Constant `%s` vào `format string`. Tạo mẫu cho chân `array type` bằng **Initialize Array**: `element` là String Constant rỗng, kéo mép dưới block để có **hai** chân `dimension size`, nối số nguyên `1` vào từng chân. Nối đầu ra mảng chuỗi 2D vào `array type`.
3. Đưa bảng chuỗi 2D vào **Delete From Array**. Nối `index (row) = 0`, `length = 1`, bỏ trống `index (column)`. Lấy đầu **array w/ subset deleted** để giữ các hàng dữ liệu. Đầu **deleted portion** chứa tiêu đề vừa xóa.
4. Nối bảng còn lại vào `string` của **Fract/Exp String To Number**. Nối **False Constant** vào `use system decimal point?` để đọc dấu chấm trong file. Nối hằng **DBL NaN** vào `default` để nhận biết ô hỏng. Tạo hằng DBL bằng **Numeric Constant → Representation → DBL**, gõ `NaN`. Đầu `number` cho ra bảng DBL 2D. Rẽ dây qua **Array Size → Create → Indicator**.
5. Chạy thử Hall. Kích thước phải là `[200, 49]`, hàng 0 bắt đầu bằng `[1, -0.4122, -0.526, -0.1218]`. Sau ID là 16 giá trị Bx, 16 By, rồi 16 Bz, theo mT.
6. Với **Coordinates** và **Sensor XYZ**, sao chép cụm vừa làm, nối đường dẫn tương ứng. Coordinates phải có `[200, 9]`, XYZ viên nang tính bằng **mét**. Sensor XYZ phải có `[16, 3]`, hàng 0 là `[66.16, 735.44, -46.43]` **mm**, giữ nguyên thứ tự cảm biến 1–16.
7. Với **Calibration**, chèn hai **Search and Replace String** nối tiếp giữa `text` và `spreadsheet string`. Block thứ nhất tìm `,True,`, thay bằng `,1,`. Block thứ hai tìm `,False,`, thay bằng `,0,`. Nối `replace all? = True` ở cả hai. Kết quả phải là `[16, 11]`. Hàm Python dùng cờ, offset, gain ở đây và lấy vị trí từ bảng Sensor XYZ riêng.

### 2.3. Đọc Moment thành một số DBL

Sao chép cụm Hall đến hết **Delete From Array**. File Moment có nhiều cột, trong đó có chữ `optimized`. Ta chỉ cần ô đầu tiên của hàng dữ liệu.

```text
array w/ subset deleted → Index Array (row = 0, column = 0) → Fract/Exp String To Number → Moment (DBL)
                                  │                                       ▲
                         chuỗi "0.5034685641"                 use system decimal point? = False
```

Tạo một **String Indicator** trên dây ngay sau **Index Array** và một **Numeric Indicator** ngay sau **Fract/Exp String To Number**. Đặt `default = NaN` và **nối False ngay trên block chuyển số của Moment**. Với file đã chọn, hai chỉ báo phải lần lượt hiện `0.5034685641` và khoảng **0,503469 A·m²**. Nếu thấy `moment_magnitude_A_m2`, kiểm tra đầu ra của Delete From Array. Nếu chuỗi đúng mà số bằng 0, kiểm tra chân chọn dấu thập phân, kiểu **DBL** của chỉ báo và số chữ số hiển thị trong **Display Format**. [NI – Chuyển chuỗi sang số trong LabVIEW](https://knowledge.ni.com/KnowledgeArticleDetails?id=kA03q000000YGhTCAW&l=en-US)

### 2.4. Kiểm tra dữ liệu và mở phiên Python

1. Nối **Hall → Array Size → Index Array** với index `0` để lấy số hàng `N`, index `1` cho số cột. Đưa **Coordinates → Index Array**, để trống `row`, nối `column = 0`. Gọi đầu ra 1D là `IDs_GT`.
2. Trước khi mở Python, kiểm tra `N > 0`, số cột Hall bằng 49, Coordinates có 9 cột với bộ file này, Sensor XYZ là 16 × 3, Calibration là 16 × 11 và Moment dương, hữu hạn. Dùng **Equal?**, **Greater?**, **Less?** (Moment nhỏ hơn hằng DBL `Inf`) và **Compound Arithmetic** ở chế độ AND. Dùng **Unbundle By Name → status** lấy trạng thái từ dây lỗi cuối ở Moment. Chỉ vào nhánh xử lý khi dữ liệu đúng **và** status=False. Ở nhánh bỏ qua, chuyển lỗi đọc ra `error out`. Nếu đọc thành công nhưng bảng sai, dùng **Bundle By Name** đặt `status=True`, `code=5002` và `source` ghi tên bảng cùng kích thước hoặc giá trị cần kiểm tra.
3. Trong nhánh xử lý, đặt **Open Python Session**. Nối chuỗi `3.14` vào `Python version`, Path Constant `C:\Users\Admin\AppData\Local\Python\pythoncore-3.14-64\python.exe` vào `Python path` và dây lỗi từ Moment vào `error in`. Đây là đường dẫn đến **file thực thi trên máy này**. Đường dẫn chọn ở `Module path` là **file mã nguồn khác**: `C:\Users\Admin\OneDrive\Documents\Hall_sensor_array\Git\LabVIEW\lm.py`.
4. Tạo mẫu kiểu `D1` bằng **Initialize Array**, `element = 0.0 DBL`, một `dimension size = 1`. Tạo `D2` tương tự với hai chân kích thước, mỗi chân bằng 1. Kích thước 1 chỉ dùng làm mẫu kiểu dây cho Python Node.
5. Lần đầu, thử riêng chuỗi **Open Python Session → Python Node → Close Python Session → error out**. Nối cả dây `session out → session in` và `error out → error in`. Trên Node, nối `Module path`, String Constant `test_node` vào `function name`, `D1` vào `return type`. Hàm này có **0 đối số**, chỉ để hàng return type. Nhấp phải `return value → Create → Indicator`. Run phải cho `[1, 2, 3]`.
6. Khi ghép While, giữ **Open** và `test_node` trước vòng, dời **Close** ra sau vòng. Nếu Open lỗi thì chuyển thẳng lỗi ra chỉ báo. Nếu Open đã thành công thì luôn đi qua Close khi kết thúc, kể cả khi `test_node` hoặc vòng xử lý báo lỗi. Đặt Case kiểm tra `error.status` sau `test_node` để khi nạp module lỗi có thể bỏ qua While và chuyển session đến Close.

## 3. Tạo bộ nhớ của While

Trong Block Diagram, đặt **While Loop** đủ rộng. Nhấp phải cạnh trái → **Add Shift Register**. Mỗi lần thêm sẽ có hai ô đối diện nhau. Ô trái cho giá trị cũ, ô phải nhận giá trị mới cho lượt tiếp theo. Tạo **5 cặp**.

| Tên để ghi chú | Nối từ ngoài vào ô trái | Nối bên trong vào ô phải |
|---|---|---|
| Running | False Constant | Running mới |
| k | I32 0 | k mới, số hàng đã ghi |
| Results | Initialize Array, element DBL 0.0, kích thước trên N và dưới 14 | Bảng sau khi ghi |
| session | session out của test_node | session sau các Node |
| error | error out của test_node | error sau các Python Node và phần cập nhật đồ thị |

Hall, Sensor XYZ, Coordinates, IDs_GT, Calibration, Moment, N, Max nfev, Module path, D1 và D2 đi qua cạnh trái bằng dây thường. Với các mảng, **Disable Indexing**. Sensor XYZ đi nguyên bảng 16 × 3 vào mỗi lần gọi Node A. Dùng **k** để chọn hàng Hall.

## 4. Nối một nút Start/End

Trong While, đặt **Event Structure** bên trái và **Case Structure** bên phải. Để hai khung cạnh nhau. Mọi việc tính toán nằm trong Case bên phải, nhờ vậy mỗi lần xử lý xong một mẫu VI có thể nhận nút End.

1. Đặt **Select** trước Event Structure. Nối `Running` từ thanh ghi trái vào chân `s`, nối I32 **20** vào `t`, I32 **-1** vào `f`. Nối đầu ra vào chân đồng hồ **Timeout (ms)** trên góc trái Event Structure. Khi chờ, -1 cho phép VI ngủ đến lúc có sự kiện. Khi chạy, mỗi lần chờ 20 ms sẽ xử lý tiếp một hàng. Thời gian thực mỗi lượt còn có thời gian tính và vẽ.
2. Giữ event **Timeout**. Nhấp phải viền → **Add Event Case…** hai lần, chọn control **Start/End → Value Change** và **This VI → Panel Close?**. Chọn đúng tên có dấu hỏi.
3. Tạo hai dây đi xuyên cạnh phải Event Structure. Đặt nhãn dây `Go?` và `Quit?`. Lần đầu kéo dây qua viền sẽ tạo ô vuông gọi là tunnel. Đổi qua hai event còn lại và nối vào đúng hai ô đó.

| Event | Dây Go? | Dây Quit? | Làm thêm |
|---|---|---|---|
| Start/End → Value Change | `NewVal` ở khung bên trái | False | Đưa terminal nút vào event này. Dùng NewVal để biết người dùng vừa chọn gì |
| Timeout | `Running` từ thanh ghi trái | False | Chỉ xử lý một mẫu mỗi lần |
| This VI → Panel Close? | False | True | Nối True vào `Discard?` ở cạnh phải bên trong event |

4. Nối **Go?** vào dấu **?** của Case Structure. Ở **False**, nối thẳng k, Results, session và error từ trái sang phải. Để terminal đồ thị và các ô kết quả **bên trong True** để chúng giữ nguyên khi End. Ở **True**, lắp theo mục 5–7.
5. **Thử riêng nút trước** nếu chưa quen Event Structure. Tạm nối Go? vào thanh ghi Running bên phải và đèn, Quit? vào chấm đỏ While. Nối xuyên các thanh ghi còn lại. Bấm Run → Start → End → Start → X. Đèn phải lần lượt sáng, tắt, sáng rồi VI dừng. Đổi lại dây Running và Stop theo mục 8 khi ghép phần tính.

## 5. Case True · Chọn đúng một hàng và giải LM

### 5.1. Chọn hàng

1. Đặt **Select** trong True. `s = Running` cũ, `t = k` cũ, `f = I32 0`. Đầu ra gọi là `r`. Khi vừa bấm Start, Running cũ bằng False nên r trở về 0 dù lượt trước dừng ở đâu.
2. **Index Array** thứ nhất nhận Hall 2D. Nối `row = r`, bỏ trống `column` để lấy cả hàng `HallRow[49]`. **Index Array** thứ hai nhận HallRow, nối `index = 0` để lấy sample_id.
3. **Search 1D Array** nhận `IDs_GT` ở chân 1D array và `sample_id` ở chân element. Kết quả là chỉ số hàng `j`, bắt đầu từ 0. Kiểm tra **Greater Or Equal?** với 0 trước khi dùng j. Nếu j = -1, bỏ qua các Node, nối xuyên bảng, k và session, báo lỗi thiếu ID rồi dừng VI. Có thể tạo error cluster bằng **Bundle By Name** trên dây error, đặt `status=True`, `code=5001`, `source=Không tìm thấy sample_id trong Coordinates`.
4. Khi j hợp lệ, **Index Array** thứ ba nhận Coordinates, `row = j`, bỏ trống `column` để lấy `GTRow[9]`. Giữ XYZ theo **mét** cho Node A. Không dùng số ID làm chỉ số hàng.

### 5.2. Node A và thời gian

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

| Chỉ số Row | Nối tới |
|---|---|
| 0 | ID |
| 1, 2, 3 | X, Y, Z ước lượng, đã là mm |
| 4, 5 | Pitch và Yaw, độ |
| 6 | Equal? với 1 → LED Hội tụ? |
| 7 | **LM ms** của mẫu, NaN nếu chưa hội tụ |
| 8, 9 | Thời gian tìm khởi tạo, thời gian giải kể cả thất bại |
| 10, 11, 12, 13 | RMSE trường µT, số lần chạy LM, nfev, trạng thái |

Nếu muốn đo cả chi phí gọi Python, đặt **Flat Sequence Structure** 3 frame chỉ bao quanh A. Frame 0 dùng **High Resolution Relative Seconds.vi** lấy t0, frame 1 chạy A, frame 2 đọc t1. **Subtract** với x=t1, y=t0 → **Multiply** với 1000 → `Gọi Node ms`. Đặt phần chọn hàng trước frame 0 và đồ thị sau frame 2. Chỉ số Row[7] đo riêng thuật toán, không cộng 20 ms chờ, RMSE hay đồ thị.

### 5.3. Ghi kết quả

1. Rẽ **error out** của A vào **Unbundle By Name → status**. Nếu có lỗi hoặc **Array Size** của Row khác 14, giữ nguyên bảng và k, báo lỗi rồi thoát. Một hàng đủ 14 số với Row[6] = 0 vẫn là mẫu đã xử lý.
2. Đặt **Replace Array Subset**. Nối Results từ thanh ghi trái vào array, r vào **index (row)**, bỏ trống **index (column)**, nối Row vào **new element/subarray**. Đầu ra `Results mới` vẫn có N × 14 ô. Nối nó ra tunnel hướng tới thanh ghi bên phải.
3. Nối `r → Increment` để lấy **k mới**. Rẽ nhánh tới ô Đã xử lý và tunnel ra. Mẫu đầu ghi hàng 0 nên k mới là 1.
4. Đặt **Array Subset** vào nhánh rẽ của Results mới. Đặt **index row = 0**, **length row = k mới**, **index column = 0**, **length column = 14**. Gọi đầu ra là **Used**. Sau ba mẫu, Array Size của Used phải là `[3,14]`. Cả hai Node tiếp theo và đồ thị chỉ nhận các hàng này. Khi chạy lại, phần cuối còn sót từ lượt cũ sẽ nằm ngoài Used.

## 6. Case True · Thời gian và RMSE trong lúc chạy

Nối tiếp **cả hai dây** session và error theo thứ tự A → B → C. Rẽ nhánh từ **cùng Module path** tới B và C.

| Python Node | return type | input parameter 1 | input parameter 2 |
|---|---|---|---|
| B · `timing_lm` | D1 | Used | Không thêm hàng thứ hai |
| C · `score_lm` | **Bundle** có hai đầu vào, D1 ở trên và D2 ở dưới | Used | Toàn bộ bảng Coordinates 2D DBL, XYZ vẫn là mét |

1. Từ return value của B dùng **Index Array**. Chỉ số 0 cho số mẫu, 1 cho số hội tụ, 2 cho phần trăm hội tụ, 3 cho trung bình LM ms và 4 cho P95 ms. Thời gian trung bình và P95 chỉ lấy mẫu hội tụ.
2. Từ return value của C dùng **Unbundle**. Đầu trên là **RMSE** 1D. Dùng **Index Array** lấy index 5 → `RMSE 3D (mm)`, 6 → `RMSE góc trục (°)`. Chỉ số 0–4 là RMSE X, Y, Z, Pitch, Yaw.
3. Đầu dưới là **Detail** 2D có k mới hàng và 13 cột. Cột 0 là ID, 1–3 là XYZ thật **đã đổi ra mm và sắp theo ID của Used**, 4–5 là hai góc thật, 6–10 là 5 sai số, 11 là khoảng cách 3D và 12 là sai số góc trục. Điều này cho phép vẽ ngay cả khi file Coordinates có thứ tự hàng khác Hall.
4. Đưa session của C ra tunnel trả về thanh ghi. Dùng error của C để kiểm tra trước khi vẽ, nếu có lỗi bỏ qua đồ thị và chuyển tiếp lỗi. Ô số và đồ thị giữ giá trị vừa tính khi bấm End vì các terminal này chỉ nằm trong nhánh cập nhật.

## 7. Vẽ hai quỹ đạo trên một 3D Line Graph

Đặt phần vẽ trong **Case True** của While, sau khi `score_lm` đã trả về `Detail` thành công. Ở mẫu thứ nhất mỗi plot có một điểm. Từ mẫu thứ hai đã có thể nối thành đường.

### 7.1. Lấy sáu vector từ hai bảng

| Nguồn | Cột 1 | Cột 2 | Cột 3 | Đơn vị |
|---|---|---|---|---|
| `Detail` từ `score_lm` | X thật | Y thật | Z thật | mm |
| `Used` sau khi ghi hàng mới | X LM | Y LM | Z LM | mm |

Đặt **Index Array** nhận `Detail`. **Bỏ trống row** và **nối column = 1** để lấy toàn bộ cột X thành mảng 1D DBL. Nhân bản thêm hai block, đổi column thành 2 và 3. Làm tương tự với `Used`. Sau ba mẫu, mỗi vector có ba phần tử. Cả hai bảng đã theo thứ tự của các hàng Hall và đã dùng mm.

### 7.2. Nối hai plot

1. Trên Front Panel, mở thuộc tính đồ thị, tìm danh sách plot. Tạo hai plot, đặt tên **Ground truth** và **LM**, chọn hai màu khác nhau. Bật hiển thị điểm cùng với đường để thấy ngay mẫu đầu. Đặt nhãn ba trục là `X (mm)`, `Y (mm)`, `Z (mm)`.
2. Sang Block Diagram. Tìm terminal của graph và **3D Line Plot Setup**. Nếu chưa có block Setup, dùng Quick Drop tìm tên đó. Đưa terminal và Setup vào nhánh cập nhật. Nhấn **Ctrl+H** để nhận diện `x vector`, `y vector`, `z vector` và `plot ID`.
3. Ở Setup thứ nhất, để `plots in` trống, đặt `plot ID = 0`, nối ba vector **thật** vào x, y, z. Nối tạm `plots out` vào graph và thử đến mẫu 2. Sau đó chèn bản sao của **Setup** giữa Setup 0 và graph.
4. Ở Setup thứ hai, đặt `plot ID = 1`, nối ba vector **LM** vào x, y, z. Nối `plots out` của Setup 0 vào `plots in` của Setup 1. Nối `plots out` của Setup 1 tới **cùng một terminal 3D Line Graph**. Để `color vector` trống nếu đã chọn màu riêng cho plot.

```text
Detail cột 1,2,3 ──▶ x,y,z của Setup 0 (Ground truth)
                                     plots out
                                         └────▶ plots in của Setup 1 (LM)
Used   cột 1,2,3 ─────────────────────────────▶ x,y,z         │
                                                        plots out ──▶ 3D Line Graph
```

Mỗi lần cập nhật, truyền **toàn bộ vector đã xử lý**. Đường nối hai mẫu liên tiếp theo thứ tự ghi file. Với bộ Random, đoạn nối chỉ mô tả thứ tự lấy mẫu. Nếu muốn xem vị trí rời rạc, chọn cách hiển thị chỉ có điểm. Khi có một mẫu LM thất bại, `Row[6] = 0` và XYZ của nó là `NaN`. Với dữ liệu có khoảng trống, dùng hiển thị điểm cho LM hoặc vẽ riêng từng đoạn hội tụ liên tiếp để tránh nối tắt qua mẫu hỏng. Giữ mọi hàng trong `Used` để thống kê đủ số lần thử.

## 8. Nối cạnh phải của While để tự kết thúc và chạy lại

Đặt các block sau **ngoài Case Go? nhưng vẫn trong While**. Nối k mới, Results mới, session và error vào đúng bốn thanh ghi phải của chúng. Tạo các nhánh từ dây ngay trước thanh ghi.

| Tên dây | Block và chân vào | Dùng ở đâu |
|---|---|---|
| Hết file | **Greater Or Equal?** nhận k mới và N | Điều kiện tự kết thúc |
| Lỗi | **Unbundle By Name → status** trên dây error cuối | Dừng VI nếu có lỗi |
| Thoát VI | **OR** nhận Quit? và Lỗi | Chấm đỏ **Stop if True** của While |
| Về Start | **OR** nhận `(Go? AND Hết file)` và Thoát VI | Điều khiển Case nhỏ để trả nút về False |
| Running mới | **AND** nhận Go? và **NOT** của Về Start | Thanh ghi Running bên phải và LED Đang chạy |

Tạo **Case Structure** nhỏ nhận `Về Start`. Nhấp phải terminal nút **Start/End → Create → Local Variable**. Đưa biến vào nhánh True của Case nhỏ, nhấp phải → **Change to Write** nếu đang ở chế độ đọc, nối **False Constant** vào. Nhánh False để trống. Chỉ ghi bằng biến cục bộ thông thường, tránh `Value (Signaling)` vì nó sẽ phát thêm sự kiện nhấn nút.

- **Bấm Start** tạo NewVal=True, Running cũ=False nên r=0. Xử lý hàng đầu rồi lưu k=1.
- **Timeout** đưa Running=True sang Go?, lần này r=k=1. Mỗi lượt chỉ thêm một hàng.
- **Bấm End** tạo NewVal=False, bỏ qua tính toán và giữ nguyên k, Results, mọi chỉ báo và đồ thị. Nếu A đang giải, End được xử lý khi lượt hiện tại xong. Không hủy ngang Python.
- **Hết N hàng** đưa nút về False và tắt đèn. While vẫn đợi lần Start tiếp theo. Mẫu đầu lượt mới ghi đè hàng 0 và Used chỉ còn một hàng, vì thế hình cũ biến mất khi có kết quả mới.
- **Bấm X** làm Quit?=True. Discard?=True giữ cửa sổ ở môi trường soạn thảo. While thoát, nối **session và error từ phía ngoài hai thanh ghi phải → Close Python Session → error out**. Khi VI đã dừng có thể đóng cửa sổ như bình thường.

## 9. Chạy thử từng mốc

| Thử | Dấu hiệu đúng |
|---|---|
| Bấm Run, chưa Start | Đèn tắt. VI chờ, chưa giải mẫu nào |
| Đổi Timeout tạm thành 1000 ms, bấm Start | Mẫu 1 có GT gần (68,411 · 743,159 · −7,630) mm. RMSE 3D gần 0,798 mm |
| Bấm End khi Đã xử lý bằng 3 | Nếu dừng đúng sau mẫu 3 thì Used có kích thước 3 × 14, RMSE 3D gần 2,672 mm, đồ thị đứng yên |
| Start lại | Chỉ còn một cặp điểm khi kết quả đầu hiện ra. ID bắt đầu lại từ 1 với bộ file này |
| Trả Timeout về 20 ms, chạy hết file | 200/200 hội tụ. RMSE 3D khoảng 5,076 mm và RMSE góc trục khoảng 5,993°. Nút về Start |

### Đối chiếu với script gốc

Bộ Random 171226, tọa độ mảng **145817**, khởi tạo từ XYZ và hướng thật ở **từng mẫu**, `max_nfev = 150`. Bảng dưới lấy từ hai lượt chạy Python cho mỗi cách gọi. [Kết quả tổng hợp](benchmark_gt_sensor_positions_145817/summary.csv) · [Kết quả từng mẫu](benchmark_gt_sensor_positions_145817/by_sample.csv)

| Cách gọi | Hội tụ | RMSE 3D (mm) | RMSE góc trục (°) | LM trung bình (ms) | P95 LM (ms) |
|---|---:|---:|---:|---:|---:|
| Script gốc | 200/200 | 5,07647 | 5,99316 | 4,980 | 11,265 |
| Hàm `solve_lm_gt` dùng cho Python Node | 200/200 | 5,07647 | 5,99316 | 4,916 | 11,023 |

Dùng RMSE để kiểm tra dây và đơn vị. Thời gian phụ thuộc tải máy. Để đo trên VI của bạn, tắt **Highlight Execution**, xem `LM ms` riêng cho thuật toán và `Gọi Node ms` riêng cho chi phí một lần gọi từ LabVIEW (mục 5.2). Thời gian chạy cả While còn gồm Timeout, tính lại thống kê và vẽ đồ thị.

### Tự tìm lỗi

| Hiện tượng | Kiểm tra trước |
|---|---|
| Lỗi đọc CSV | Probe dây `error out` của từng Read theo thứ tự mục 2.1. Mở `source` ở block đầu tiên báo lỗi, kiểm tra đúng Path Control đi vào block đó |
| Moment = 0 | Xem chuỗi sau Index Array, kiểm tra `use system decimal point? = False` ở block Moment và indicator là DBL có đủ chữ số thập phân |
| 1672 tại Open Python Session | Kiểm tra `Python version = 3.14` và `Python path` kết thúc bằng `python.exe` của Python 64-bit trên máy này |
| 1671 tại Python Node | Mở rộng `error out → source` để đọc traceback. Kiểm tra `module path` tới đúng `LabVIEW\lm.py`, tên hàm, số đối số, kiểu mảng và các thư viện của đúng Python. Nếu vừa sửa module, đóng phiên và chạy lại VI |
| Bấm Run là tự chạy ngay | Nút mặc định False, thanh ghi Running có hằng False và chân Timeout khi chờ là −1 |
| End phải đợi hết file | Kiểm tra còn vòng For duyệt cả bảng Hall hoặc vòng While con chứa Node A không |
| Đồ thị chỉ hiện điểm cuối | Lấy cột của Used và Detail thay vì 3 số riêng của Row |
| GT lệch 1.000 lần | GTRow đưa vào A theo mét. Detail và Used đã là mm |
| Đồ thị chỉ có một màu | Đủ hai plot với ID 0 và 1. Nối plots out của Setup 0 vào plots in của Setup 1 |
| Lỗi ID trùng dù dữ liệu đúng | Cả B và C phải nhận Used có k mới hàng. Kiểm tra ID trong hai file có duy nhất hay không |
| Dây đứt ở viền Case | Chuyển từng nhánh và nối tất cả tunnel. Không bật Use Default If Unwired cho session, error hoặc bảng |

Tham khảo thêm cách nhận sự kiện và đóng Front Panel trong tài liệu NI. [Event Structure](https://www.ni.com/docs/en-US/csh?context=lvcore_glang_event_structure) · [Panel Close? và Discard?](https://knowledge.ni.com/KnowledgeArticleDetails?id=kA03q000000YIQtCAO&l=en-US)
