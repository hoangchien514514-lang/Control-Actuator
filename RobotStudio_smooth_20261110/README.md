# Robot Studio – Phần mềm mô phỏng và điều khiển robot 7 trục

![Python](https://img.shields.io/badge/Python-3.10%2B-3776AB?logo=python&logoColor=white)
![PyQt5](https://img.shields.io/badge/GUI-PyQt5-41CD52?logo=qt&logoColor=white)
![PyVista](https://img.shields.io/badge/3D-PyVista%20%2F%20VTK-1F6FB2)
![Windows](https://img.shields.io/badge/Platform-Windows-0078D6?logo=windows&logoColor=white)

**Đồ án tốt nghiệp – Trương Xuân Du**

## Giới thiệu

### Bối cảnh và mục tiêu
Robot công nghiệp nhỏ đặt trên **ray tịnh tiến** (trục ngoài) mở rộng vùng làm việc dọc một băng chuyền hay một dãy máy, nhưng việc điều khiển 7 trục (6 khớp quay + 1 ray) khó hơn robot 6 trục thông thường: bài toán động học ngược **dư bậc tự do**, phải chọn tư thế hợp lý, tránh giới hạn khớp, tránh va chạm, và đồng bộ 7 động cơ. Đồ án xây dựng **Robot Studio** – một phần mềm duy nhất bao trọn quy trình:

**thiết kế / thử trên mô hình 3D → dạy điểm, lập trình → chạy trên robot thật → giám sát an toàn**

với các mục tiêu:
1. Mô phỏng 3D chính xác robot thật (dựng từ bản lắp SolidWorks), động học thuận / ngược 7 trục chạy theo thời gian thực.
2. Điều khiển trực quan theo khớp hoặc theo toạ độ đầu công cụ (TCP), lập trình bằng **kéo thả** không cần viết code.
3. Điều khiển **trực tiếp** 7 động cơ RobStride từ máy tính bằng Python, an toàn: kết nối có xác nhận, giám sát liên tục, dừng khi bất thường.
4. Chống va chạm giữa các khâu và với sàn cho cả mô phỏng lẫn robot thật.

### Robot
- Tay máy 6 khớp quay **J1 – J6** đặt trên ray **GX** dài 400 mm → **7 bậc tự do**, dư 1 bậc so với 6 bậc cần để đặt TCP ở vị trí và hướng bất kỳ. Phần mềm dùng bậc dư để với xa hơn dọc ray và chọn tư thế tay máy thuận lợi.
- 7 động cơ tích hợp **RobStride RS00 / EL05** (động cơ + hộp số + driver + encoder trong một khối) trên **một bus CAN**, nối máy tính qua bộ chuyển **USB-CAN** (cổng COM, 921600 baud) – không có vi điều khiển ở giữa.
- Tư thế 0 của mô hình (mọi khớp = 0, ray ở đầu ray) là tư thế **đứng thẳng**.

### Phần mềm
- **Hai chế độ**:
  - *Mô phỏng* (mặc định, không cần phần cứng) – mọi chuyển động chỉ trên khung 3D, có kiểm tra va chạm;
  - *Robot thật* – phần mềm vẫn tính quỹ đạo như khi mô phỏng, một luồng điều khiển riêng nội suy, gửi lệnh 20 lần/giây và giám sát từng động cơ (vị trí, lệch bám, mô-men, nhiệt độ, lỗi phần cứng).
- **4 trang**:
  - **Home**: tổng quan, giá trị khớp, nhật ký;
  - **Move**: điều khiển theo khớp / toạ độ TCP, Step Mode, thả động cơ kéo tay;
  - **Program**: dạy điểm, lập trình kéo thả MoveJ / MoveL / Wait, chạy mô phỏng hoặc chạy thật;
  - **Setting**: 5 tab – Chung (ngôn ngữ, giao diện, màu mô hình và nền khung 3D), Robot thật (kết nối, chế độ động cơ, giám sát), Hiệu chỉnh (mốc 0, chiều quay động cơ, tỉ số truyền ray), Chuyển động (giới hạn ray GX, điểm Home), An toàn (chống va chạm).
- **Kiến trúc**:
  - `kinematics/` (động học, va chạm, nội suy – không phụ thuộc giao diện);
  - `hardware/` (robot thật);
  - `ui/` (PyQt5 + PyVista);
  - `core/` (log, đa ngôn ngữ, theme, cài đặt).
- Công nghệ: Python, PyQt5, PyVista / VTK, NumPy, SciPy, pyserial, PyInstaller.

![Trang Program – lập trình kéo thả và mô phỏng chạy chương trình](docs/images/program.png)

### Ảnh các chức năng

| | |
|---|---|
| ![Trang Home](docs/images/home.png) **Home** – thẻ số liệu, robot 3D, giá trị khớp, nhật ký | ![Trang Move](docs/images/move.png) **Move** – điều khiển khớp, toạ độ TCP, hệ trục TCP |
| ![Step Mode](docs/images/move_step.png) **Step Mode** – đi đúng từng bước khớp / toạ độ | ![Auto đi thẳng](docs/images/move_linear.png) **Auto đi thẳng** – TCP tới X, Y, Z theo đường thẳng, giữ hướng |
| ![Va chạm](docs/images/collision.png) **Chống va chạm** – khâu va chạm tô đỏ, robot bị khóa | ![Cập nhật điểm](docs/images/update_point.png) **Cập nhật điểm** – di chuyển robot rồi OK / CANCEL |
| ![Program](docs/images/program.png) **Program** – kéo thả MoveJ / MoveL / Wait, chạy mô phỏng | ![Chạy thật](docs/images/program_real.png) **Chạy thật** – chương trình gửi xuống robot thật* |
| ![Kết nối robot thật](docs/images/real_connected.png) **Kết nối robot thật** – tab Robot thật: trạng thái, bảng giám sát 7 động cơ, chế độ động cơ* | ![Thả động cơ](docs/images/release_motors.png) **Thả động cơ** – kéo tay robot (J1, J2 đang thả)* |
| ![Hiệu chỉnh mốc 0](docs/images/zero_calib.png) **Hiệu chỉnh mốc 0** – mẫu đứng thẳng, chỉ dịch khớp đang hiệu chỉnh* | ![Setting – tab Hiệu chỉnh](docs/images/settings_calib.png) **Setting – tab Hiệu chỉnh** – mốc 0 các khớp, tỉ số truyền ray GX |
| ![Setting – tab Chuyển động](docs/images/settings_motion.png) **Setting – tab Chuyển động** – giới hạn ray GX, ray khi giải IK, điểm Home | ![Giao diện tối](docs/images/dark_theme.png) **Giao diện tối** |
| ![English](docs/images/english.png) **English** – đổi ngôn ngữ ngay, không khởi động lại | ![Khung 3D tự chọn màu](docs/images/view3d_custom.png) **Khung 3D** – nền chuyển màu, màu từng khâu tự chọn |

\* Ảnh chế độ robot thật được chụp với **bus động cơ giả lập** (không nối phần cứng), chỉ để minh hoạ giao diện.

## Tính năng

**Mô phỏng và giao diện**
- Mô hình 3D dựng từ bản lắp SolidWorks, đồng bộ tư thế giữa mọi trang.
- Kéo đổi kích thước các vùng (khung 3D, bảng điều khiển, nhật ký…), bố cục được nhớ cho lần mở sau.
- Thanh camera gọn (thu phóng, xoay 45°, về góc nhìn mặc định); xoay / dịch / thu phóng bằng chuột.
- Tiếng Việt / English, theme Sáng / Tối, màu chủ đạo tuỳ chọn – đổi ngay, không cần khởi động lại.

**Điều khiển** (trang Move)
- Điều khiển từng khớp (thanh trượt – chỉ khi mô phỏng, nút ◄ ►, nhập số) hoặc theo toạ độ TCP (X, Y, Z – đi thẳng, giữ hướng TCP).
- Động học ngược 7 trục theo thời gian thực, tận dụng bậc dư; Auto tới toạ độ theo nội suy khớp hoặc **đi thẳng giữ hướng TCP**.
- Basic Mode (nhấn giữ chạy liên tục) / Step Mode (đi đúng từng bước); tăng / giảm tốc êm.
- Điểm Home, tốc độ chung 1 – 100 %, hiển thị hệ trục khớp và TCP.

**Lập trình** (trang Program)
- Dạy điểm, lập trình **kéo thả** MoveJ / MoveL / Wait, tốc độ riêng từng lệnh.
- Chạy / tạm dừng / từng lệnh / lặp lại; chạy **mô phỏng** hoặc **chạy thật**; lưu / mở chương trình `.json`.

**An toàn**
- Chống va chạm giữa các khâu và với sàn / ray, cho cả mô phỏng và robot thật. Với robot thật, phần mềm kiểm tra **cả đường đi** và cả tư thế khi **kéo tay**.
- Phát hiện va chạm thì khóa cứng (động cơ giữ lực tại chỗ), tô đỏ khâu va chạm, chờ **Mở khóa**.
- Nút **DỪNG KHẨN CẤP** (phím Esc), nút **Ngắt lực**.

**Robot thật** (7 động cơ RobStride)
- Kết nối theo trình tự có xác nhận của GUI V29 (STOP → chế độ CSP / PP / MIT → HOLD → ENABLE). Kết nối không được thì báo đúng lý do và **không treo giao diện**; chịu được bus CAN mất khung.
- Nội suy lệnh đồng bộ 7 khớp, có giới hạn tốc độ / gia tốc, 20 lần/giây.
- Giám sát vị trí, lệch bám, tốc độ, mô-men, nhiệt độ; đọc lỗi phần cứng (khung Type 2 / Type 21) và phát hiện động cơ tự mất lực.
- **Thả động cơ** để kéo tay robot (dạy điểm bằng tay).
- **Hiệu chỉnh mốc 0** trực quan: robot giữ lực, mô hình hiện tư thế đứng thẳng làm mẫu, dịch từng động cơ (hoặc cả 7) bằng ◄ ► rồi bấm OK.
- Tự bù **số vòng động cơ** bị mất sau khi tắt / bật nguồn.

**Tiện ích**
- Nhật ký thao tác và lỗi (lọc, xuất file, lưu theo ngày).
- Công cụ dòng lệnh: in từng bước động học, kiểm tra / đổi CAN ID động cơ, kiểm tra file ngôn ngữ.
- Đóng gói thành file `.zip` chạy được ngay trên máy không cài Python.

## Chạy nhanh

Yêu cầu: Windows 10/11, Python 3.10 trở lên.

```bash
git clone https://github.com/VitaminDuuu/DATN_TRUONGXUANDU.git
cd DATN_TRUONGXUANDU
pip install -r requirements.txt
python robot_studio.py
```

Không muốn cài Python? Tải file `.zip` đóng gói sẵn ở mục **Releases** của repo, giải nén rồi mở `Robot_Simulation\Robot_Simulation.exe` ([mục 9](#9-cài-đặt-và-đóng-gói)).

## Mục lục

1. [Tổng quan robot](#1-tổng-quan-robot)
2. [Giao diện chung](#2-giao-diện-chung)
3. [Trang Home – tổng quan và nhật ký](#3-trang-home--tổng-quan-và-nhật-ký)
4. [Trang Move – điều khiển robot](#4-trang-move--điều-khiển-robot)
5. [Trang Program – lập trình kéo thả](#5-trang-program--lập-trình-kéo-thả)
6. [Trang Setting – cài đặt](#6-trang-setting--cài-đặt)
7. [Chạy robot thật](#7-chạy-robot-thật)
8. [Thuật toán động học](#8-thuật-toán-động-học)
9. [Cài đặt và đóng gói](#9-cài-đặt-và-đóng-gói)
10. [Cấu hình robot và dữ liệu người dùng](#10-cấu-hình-robot-và-dữ-liệu-người-dùng)
11. [Cấu trúc mã nguồn](#11-cấu-trúc-mã-nguồn)
12. [Hướng phát triển](#12-hướng-phát-triển)

---

## 1. Tổng quan robot

Quy ước tên: **GX** là trục ray (trục ngoài), **J1 – J6** là 6 khớp quay của tay máy. Tư thế 0 của mô hình (mọi khớp = 0, ray ở đầu ray) là tư thế **đứng thẳng**.

| Khớp | Loại | Trục quay / trượt | Giới hạn |
|---|---|---|---|
| GX | Tịnh tiến (ray) | Y | 0 … 400 mm |
| J1 | Quay (xoay bệ) | Z | −180 … 180° |
| J2 | Quay (vai) | Y | −90 … 135° |
| J3 | Quay (khuỷu) | Y | −150 … 150° |
| J4 | Quay (cổ tay 1) | Y | −180 … 180° |
| J5 | Quay (cổ tay 2) | Z | −120 … 120° |
| J6 | Quay (mặt bích) | Y | −360 … 360° |

- Robot có 7 bậc tự do, nhiều hơn 6 bậc cần để đặt TCP ở một vị trí và hướng bất kỳ, nên **dư 1 bậc**. Phần mềm dùng bậc dư này để tránh giới hạn khớp và chạy êm hơn ([mục 8](#8-thuật-toán-động-học)).
- Kích thước, trục và giới hạn khớp đọc từ `config/robot_config.xml`. Mô hình 3D 8 khâu nằm trong `assets/STL/`: `RAIL` (ray đế), `BASE` (bàn trượt GX), `LINK1` … `LINK6`.
- Mô hình hiện tại (11/2026): trục J2 cao hơn mặt bàn trượt 47 mm; khoảng cách trục J2 → J3 là 198,43 mm, J3 → J4 là 163,26 mm. TCP nằm ở tâm mặt bích `LINK6`, tầm với 530 mm tính từ trục J1.
- Công nghệ: **Python**, **PyQt5** (giao diện), **PyVista / VTK** (đồ hoạ 3D), **NumPy / SciPy** (tính toán, va chạm), **pyserial** (USB-CAN), **PyInstaller** (đóng gói).

## 2. Giao diện chung

Mở phần mềm là cửa sổ **tự phóng to đầy màn hình**, vẫn giữ thanh tiêu đề của Windows. Bấm nút thu nhỏ cửa sổ (Restore) thì cửa sổ về 1450 × 850; bấm đúp thanh tiêu đề để phóng to lại.

**Thanh trên cùng**
- **Nhãn chế độ** (góc trái, mọi trang): `MÔ PHỎNG` (xám), `ĐANG KẾT NỐI ROBOT…` (cam) hoặc `ROBOT THẬT · COM5` (xanh).
- **Thanh cảnh báo** (đỏ, cạnh nhãn chế độ) chỉ hiện khi robot bị khóa, kèm nút **Mở khóa**:
  - va chạm, ví dụ `VA CHẠM: bàn trượt GX ↔ khâu J2 (2.1 mm) – đã khóa động cơ` ([mục 6.8](#68-an-toàn--chống-va-chạm));
  - dừng an toàn, ví dụ `DỪNG: Dừng khẩn cấp – đã khóa, robot giữ vị trí`, hoặc lệch bám / quá nhiệt ([mục 7.4](#74-an-toàn-khi-chạy-robot-thật)). Đang kết nối robot thật thì có thêm nút **Ngắt lực**.
- **Nút DỪNG KHẨN CẤP** (góc phải, hoặc phím **Esc**): dừng ngay mọi chuyển động – chương trình, Auto, Home, Zero, Step Mode. Robot thật dừng tại chỗ và vẫn giữ lực, bị khóa tới khi bấm **Mở khóa**. Nút này **không thay thế** nút dừng khẩn cấp phần cứng.

**Thanh điều hướng bên trái**
- **Home / Program / Setting / Move**: chuyển trang. Tư thế robot được đồng bộ giữa các trang.
- **Khối Tốc độ** (ví dụ "100%"): bấm để mở thanh trượt tốc độ nổi (1 – 100 %); bấm ra ngoài thì ẩn. Tốc độ này nhân với mọi chuyển động (◄ ►, Auto, Home, Zero, mũi tên toạ độ, chương trình) và được nhớ cho lần mở sau. Hai dòng bên dưới là **tốc độ tối đa thật** của thao tác trên trang đang mở, đúng đơn vị:
  - trang Move, Home, Setting (điều khiển tay): `30 °/s` cho khớp quay, `100 mm/s` cho ray GX và TCP đi thẳng (ở 100 %);
  - trang Program: `45 °/s` (MoveJ khớp quay, MoveL xoay) và `100 mm/s` (MoveL, ray khi MoveJ).
  
  Rê chuột lên hai dòng này để xem tốc độ từng thao tác ở % hiện tại. Các khớp chạy đồng bộ: khớp cần lâu nhất chạy đúng tốc độ này, khớp khác chậm hơn để cùng tới đích.
- **Nút tròn ▶**: chạy / tạm dừng chương trình (tự chuyển sang trang Program). Đang chạy thì hiển thị ⏸.

**Thoát phần mềm** (nút X của cửa sổ, Alt + F4): luôn có **bước xác nhận**, tránh tắt nhầm.
- Đang mô phỏng: hộp **Thoát phần mềm?** với 2 nút **Thoát / Huỷ**. Nút mặc định và phím Esc là **Huỷ**, nên lỡ tay bấm Enter / Esc vẫn không thoát.
- Đang nối robot thật: hộp **Giữ lực / Ngắt lực / Huỷ** ([mục 7.3](#73-khi-đang-chạy)) – cũng chính là bước xác nhận, không hỏi thêm lần nữa.
- Hộp nhắc thêm khi cần: *chương trình đang chạy sẽ dừng*; *trang Program đang có n điểm, m lệnh – nếu chưa bấm Lưu thì sẽ mất khi thoát* (điểm và lệnh không tự lưu giữa các lần mở).
- Chọn Huỷ: phần mềm vẫn mở như cũ, nhật ký ghi *Huỷ thoát phần mềm*. Cài đặt luôn được lưu tự động, không cần lưu trước khi thoát.

**Khung mô phỏng 3D** (trang Home, Move, Program)
- Chuột trái kéo để xoay, chuột giữa (hoặc Shift + chuột trái) kéo để dịch, con lăn để thu phóng.
- **Thanh camera** góc dưới bên phải: thu nhỏ / phóng to (− +, nhấn giữ để chạy liên tục), xoay quanh robot 45° (⭯ ⭮), về góc nhìn mặc định (⛶).
- Biểu tượng trục X, Y, Z ở góc cho biết hướng của hệ toạ độ gốc.

**Đổi kích thước các vùng** (trang Home, Move, Program): rê chuột vào khe giữa hai vùng rồi kéo. Mỗi vùng có kích thước tối thiểu nên không biến mất (bảng điều khiển trang Move ≥ 500 px). Bố cục được nhớ cho lần mở sau; **nhấp đúp** vào khe để về mặc định.

## 3. Trang Home – tổng quan và nhật ký

![Trang Home](docs/images/home.png)

- **Hàng thẻ số liệu**:
  - *Trạng thái*: Sẵn sàng / Đang chạy (xanh) / Tạm dừng (cam), kèm số điểm và số lệnh của chương trình;
  - *Tốc độ*: % tốc độ chung và tốc độ tối đa tương ứng;
  - *Vị trí TCP*: X, Y, Z (mm);
  - *Thời gian hoạt động*: cộng dồn qua mọi lần mở kể từ lần dùng đầu tiên (lưu mỗi 30 giây và khi đóng phần mềm).
- **Robot**: mô hình 3D ở tư thế hiện tại.
- **Các khớp**: giá trị GX, J1 … J6; thanh màu cho biết khớp đang ở đâu trong hành trình.
- **Nhật ký**: toàn bộ hoạt động của phần mềm.

**Những gì được ghi log**:

| Nhóm | Ghi gì |
|---|---|
| Mở / đóng phần mềm | Nơi lưu log; **môi trường chạy** (Python, Qt, PyVista / VTK, Windows, màn hình, bản đóng gói hay mã nguồn); **cài đặt đang dùng** (ngôn ngữ, giao diện, % tốc độ, chống va chạm, giới hạn ray, cách ray tham gia khi giải IK; cổng / baud, tự kết nối, chế độ động cơ, kp / kd, `loc_kp`, trễ nội suy, lực giữ khi thả từng khớp); bảng DH; đóng phần mềm, **huỷ thoát**, giữ / ngắt lực khi thoát |
| Giao diện | Chuyển trang, đổi % tốc độ, đưa bố cục một trang về mặc định, xoá màn hình nhật ký (kèm số dòng đã xoá) |
| Trang Move | Thanh trượt, ◄ ►, mũi tên toạ độ, Auto, Home, Zero, Step Mode (cả **đổi giá trị bước**), Auto đi thẳng, bật / tắt hệ trục, thả / giữ động cơ; kết quả động học ngược kèm thời gian tính; giới hạn khớp, điểm kỳ dị |
| Trang Program | Thêm / sửa / đổi tên / xoá điểm; thêm / xoá lệnh, **sửa lệnh** (loại, điểm, tốc độ, thời gian chờ), **đổi thứ tự lệnh**; mới / lưu / mở chương trình; nơi chạy, **Lặp lại**; chạy, tạm dừng, chạy tiếp, từng lệnh, kết thúc, lỗi MoveL |
| Trang Setting | Ngôn ngữ, giao diện, màu chủ đạo, màu và nền khung 3D; **chọn cổng COM / baud**, tự kết nối; chế độ động cơ, kp / kd, lực giữ khi thả **từng khớp** (mức cũ → mới); bắt đầu / **dừng đọc encoder**, chiều quay, encoder tăng khi quay, mốc 0, tỉ số truyền ray; giới hạn ray, ray khi giải IK, điểm Home; chống va chạm, va chạm với sàn, khoảng cách an toàn |
| Robot thật | Thử kết nối (cổng, baud), kết nối xong (động cơ, chế độ, tư thế đọc được), tiếp quản động cơ đang giữ lực, cảnh báo nhiệt độ / mô-men, lỗi động cơ, kết nối thất bại, mất kết nối, ngắt kết nối. Các bước trung gian lúc kết nối chỉ hiện ở dòng trạng thái tab Robot thật |
| An toàn | Va chạm (cặp khâu, khoảng cách), dừng khẩn cấp (cả khi bấm lúc robot đang bị khoá), lệch bám, mở khoá |
| Lỗi | **Lỗi bất ngờ** ở luồng giao diện và ở **luồng nền** (điều khiển robot thật, đọc encoder), kèm tên luồng và traceback – phần mềm không bị tắt; **cảnh báo / lỗi do Qt báo** |

Thao tác nhấn giữ chỉ ghi **1 dòng tổng kết** mỗi lần nhấn, ví dụ `J2 ►: 0.00 → 5.20 °`. Ô số sửa liên tục (bấm giữ mũi tên) chỉ ghi **giá trị cuối** sau khi dừng chỉnh 0,6 – 0,8 s, ví dụ `Sửa lệnh 1: tốc độ 100% → 75%`. Áp dụng cho: % tốc độ, giới hạn ray, điểm Home, khoảng cách an toàn, bước Step Mode, tốc độ / thời gian chờ của lệnh.

| Nút | Chức năng |
|---|---|
| ☑ Ghi log ra file | Bật / tắt ghi log ra file |
| Chọn nơi lưu… | Chọn thư mục lưu log (nhớ cho lần mở sau) |
| Mở thư mục | Mở thư mục log trong Windows Explorer |
| Xuất log… | Lưu log của phiên làm việc hiện tại ra một file tuỳ chọn |
| Xoá màn hình | Xoá phần đang hiển thị; file log giữ nguyên |
| Hiển thị | Lọc: tất cả, hoặc chỉ cảnh báo (cam) và lỗi (đỏ) |

Mỗi ngày một file `robot_log_YYYY-MM-DD.txt`, mặc định trong `Documents\RobotStudio_Logs` (thư mục đã chọn không ghi được thì tự quay về mặc định). Mỗi dòng có dạng:

```
2026-10-12 22:55:51 | INFO    | Program | Lệnh 2: MoveL → P2 (tốc độ 80%)
```

## 4. Trang Move – điều khiển robot

![Trang Move](docs/images/move.png)

Bên trái là khung 3D, bên phải là bảng điều khiển gồm nút gạt **Basic Mode / Step Mode** và các thẻ **Vị trí TCP**, **Các khớp**, **Di chuyển TCP** (và hàng **Thả động cơ** khi nối robot thật).

| | Basic Mode (mặc định) | Step Mode |
|---|---|---|
| Nút ◄ ► của khớp | Nhấn giữ: khớp chạy liên tục | Mỗi lần bấm: khớp đi đúng **1 bước** |
| Mũi tên X / Y / Z | Nhấn giữ: TCP chạy liên tục | Mỗi lần bấm: TCP đi thẳng đúng **1 bước** |
| Home, Zero, Auto | Nhấn giữ để chạy | Nhấn giữ để chạy |

- Ba nút **Home / Zero / Auto** để màu trung tính, chỉ nổi màu chủ đạo khi đang bấm hoặc nhấn giữ.
- Mọi chuyển động đều qua **kiểm tra va chạm** trước khi thực hiện: nhấn giữ về phía va chạm thì robot dừng ngay trước chỗ va chạm và bị khóa ([mục 6.8](#68-an-toàn--chống-va-chạm)).
- **Tăng / giảm tốc êm**: mọi thao tác nhấn giữ bắt đầu từ tốc độ 0, tăng đều trong 0,3 s; Auto, Home, Zero và Step Mode giảm tốc đều để dừng đúng đích.
- **Tốc độ đúng cả khi máy chậm**: quãng đi mỗi lần lặp = tốc độ × thời gian thực kể từ lần trước (tối đa 4 chu kỳ), nên nhấn giữ và chương trình (MoveJ / MoveL, đi bù tối đa 3 bước quỹ đạo) chạy đúng tốc độ đặt kể cả khi khung 3D vẽ chậm.

### 4.1. Vị trí TCP (X, Y, Z)
- Hiển thị vị trí đầu công cụ theo thời gian thực (mm, hệ toạ độ gốc).
- **Đi tới một toạ độ**: gõ X, Y, Z rồi **nhấn giữ Auto**. Lần lặp đầu, phần mềm giải động học ngược 7 trục; sau đó 7 khớp cùng xuất phát và cùng tới đích. Thả nút thì dừng.
- Điểm ngoài tầm với được báo ngay, kèm khoảng cách còn thiếu (mm).
![Auto đi thẳng tới toạ độ](docs/images/move_linear.png)

- **☐ Auto đi thẳng (giữ hướng TCP)**: bật thì Auto đưa TCP tới đích theo **đường thẳng**, giữ nguyên hướng dụng cụ (100 mm/s ở 100 %). Phần mềm tính trước cả đường (mỗi 2 mm); giữa đường chạm giới hạn khớp hoặc gần điểm kỳ dị thì báo ngay, robot đứng yên. Tắt thì các khớp nội suy góc (TCP đi đường cong). Lựa chọn được lưu.

### 4.2. Các khớp (GX, J1 – J6)
- **Thanh trượt**: độ phân giải 0,01° (0,01 mm với GX). **Chỉ dùng khi mô phỏng.** Khi đang kết nối / chạy robot thật, thanh trượt bị **khoá** (nút tròn chuyển xám), chỉ hiện vị trí robot; rê chuột lên sẽ thấy nhắc. Lý do: kéo thanh trượt làm đích nhảy xa, robot thật chạy tới với tốc độ trần cố định, không theo % tốc độ và không tăng / giảm tốc êm. Với robot thật hãy nhấn giữ ◄ ► hoặc gõ giá trị rồi nhấn giữ Auto. Ngắt kết nối thì thanh trượt dùng lại được.
- **Nút ◄ ►**: nhấn giữ để khớp chạy liên tục, 30 °/s (ray GX 100 mm/s) ở 100 %. Nút cỡ 42 × 34 px, mũi tên to, dễ nhấn giữ; ô giá trị cao bằng nút.
- **Ô giá trị**: gõ đích (Enter), rồi **nhấn giữ Auto**; các khớp có đích chạy đồng bộ: khớp quay tối đa 30 °/s, ray 100 mm/s ở 100 % – khớp cần lâu nhất quyết định thời gian (tính theo giây, không lấy mm của ray so thẳng với độ của khớp quay), các khớp khác chạy chậm hơn để cùng tới đích. Giá trị vượt giới hạn tự kẹp về trong giới hạn. Kéo thanh trượt / bấm ◄ ► của một khớp sẽ huỷ đích đang chờ của khớp đó.
- **Home** (nhấn giữ): chạy dần về điểm Home ([mục 6.7](#67-điểm-home)), cùng tốc độ như Auto. Mặc định Home là mọi khớp bằng 0.
- **Zero** (nhấn giữ): chạy dần về **vị trí 0** – mọi khớp bằng 0, ray GX về 0 mm (0 mm nằm ngoài giới hạn ray đang đặt thì dừng ở giới hạn gần nhất). Chạy theo **% tốc độ hệ thống** (khối Tốc độ ở thanh bên) giống Home và Auto: khớp quay tối đa 30 °/s, ray 100 mm/s ở 100 %, các khớp tới đích cùng lúc, tăng / giảm tốc êm. Thả nút thì dừng. Khác Home: đích luôn là 0, không phụ thuộc điểm Home đã đặt. Nhật ký ghi 1 dòng bắt đầu (đích, % tốc độ) và 1 dòng *đã về vị trí 0* hoặc *dừng giữa chừng tại …*.
  - Đo trong phần mềm (nhấn giữ bằng chuột, J6 đi 60°): 50 % → J6 chạy 14,99 °/s (đặt 15 °/s), 100 % → 30,0 °/s (đặt 30 °/s); 7 khớp đi cùng tỉ lệ quãng đường; robot thật nhận tư thế mới mỗi chu kỳ; bị khoá khi đang thả động cơ / hiệu chỉnh; dừng khẩn cấp khi vẫn giữ nút thì robot đứng yên.

### 4.3. Di chuyển TCP (X±, Y±, Z±)
- **X±, Y±, Z±**: nhấn giữ để TCP **đi thẳng** theo trục hệ gốc, giữ nguyên hướng (100 mm/s ở 100 %). Phần mềm không có nút xoay TCP (RX, RY, RZ); muốn đổi hướng dụng cụ thì chỉnh các khớp cổ tay J4 – J6.
- Mỗi chu kỳ 20 ms phần mềm giải động học ngược 7 khớp (mỗi khớp tối đa 2° mỗi chu kỳ), giữ đúng cả vị trí lẫn hướng TCP. Gần điểm kỳ dị robot tự đi chậm lại êm (không rung, không đổi hướng đột ngột); chạm giới hạn hoặc không đi tiếp được thì dừng và báo đỏ.

### 4.4. Step Mode – di chuyển từng bước

![Step Mode](docs/images/move_step.png)

Bấm **Step Mode**; ô nhập bước hiện trên tiêu đề thẻ:
- **Các khớp – Bước (°/mm)**: mỗi lần bấm ◄ ►, khớp đi đúng một bước (mặc định 1).
- **Di chuyển TCP – Bước** `mm`: mỗi lần bấm mũi tên, TCP đi thẳng đúng một bước, giữ nguyên hướng (mặc định 5 mm).

Robot chạy tới đích của bước theo % tốc độ; bấm liên tiếp thì các bước **cộng dồn**. Bước toạ độ được tinh chỉnh ở đích (sai số dưới 0,1 mm, hướng TCP lệch dưới 0,1°). Bước không thực hiện được thì robot đứng yên và báo đỏ. Giá trị bước được lưu; mỗi bước ghi một dòng log, ví dụ `Step J2 ►: 30.00 → 31.00 °`.

### 4.5. Hiển thị hệ trục
Hai nút ở góc trên khung 3D: **Base** – hệ trục từng khớp; **TCP** – hệ trục đầu công cụ (đỏ = X, xanh lá = Y, xanh dương = Z).

### 4.6. Thả động cơ – kéo tay robot (robot thật)
Hàng **Thả động cơ** ở cuối bảng điều khiển, chỉ hiện khi đã kết nối robot thật: `[Thả động cơ]  GX J1 J2 J3 J4 J5 J6`.

![Thả động cơ J1, J2 (bus giả lập)](docs/images/release_motors.png)
- Bấm các nút khớp nhỏ để chọn / bỏ chọn (viền cam = được chọn, mặc định cả 7), rồi bấm **Thả động cơ** và xác nhận. Các khớp đó được **thả lực** để kéo tay; khớp khác vẫn giữ lực. Mô hình 3D ở mọi trang chạy theo encoder.
- Đang thả: nút thành **Giữ động cơ** (cam cảnh báo), khớp đang thả tô cam, các nút điều khiển khác bị khoá. Đổi khớp được chọn thì áp dụng ngay. Rê chuột lên nút để xem nhắc an toàn.
- Bấm **Giữ động cơ**, rời trang Move, **Dừng khẩn cấp** hoặc khi robot bị khóa: các khớp bật lực lại theo trình tự có xác nhận và **giữ ngay tại vị trí mới**, không giật về chỗ cũ.
- **Kéo vào vùng va chạm**: robot bật lực giữ tại chỗ và khóa. Mở khóa rồi thả lại thì kéo ra được (chỉ khóa lại khi đã ra vùng an toàn rồi kéo vào lần nữa).
- Động cơ RobStride **không có phanh cơ**: thả hoàn toàn thì khớp rơi theo trọng lực – luôn đỡ cánh tay trước khi bấm.
- **Mức thả – đặt riêng từng khớp**: mục **Lực giữ khi thả động cơ** (trang Setting → tab Robot thật) có 6 ô **J1 … J6**, mỗi khớp một mức (`motion.release_hold_pct`). Sửa xong một ô (Enter hoặc bấm ra ngoài) là lưu và áp dụng ngay, kể cả khi đang thả. Nhật ký ghi `Lực giữ khi thả động cơ J2: 0 → 25 %`.
  - `0 %` (mặc định): khớp đó thả hoàn toàn (ngắt lực) như trên;
  - lớn hơn 0: khớp được thả vẫn bật lực ở chế độ MIT, giữ lại tối đa chừng ấy % mô-men của động cơ khớp đó (RS00 14 Nm, EL05 6 Nm). Khớp **đỡ được trọng lượng cánh tay**; đẩy tay mạnh hơn mức giữ thì khớp **đi theo tay**, buông tay thì **đứng lại tại chỗ** (lún tối đa mức giữ / `mit_kp`, ở 20 % với RS00 khoảng 2°). Kéo nhanh thì nặng tay hơn (giảm chấn `mit_kd`). Kéo tới giới hạn khớp thì khớp chặn lại;
  - nên bắt đầu 15 – 30 %; khớp chịu nhiều trọng lượng (J2, J3) thường cần mức cao hơn khớp cổ tay. Ví dụ J2 25 % (RS00: 3,5 Nm) đỡ được cánh tay, J4 10 % (EL05: 0,6 Nm) kéo nhẹ tay;
  - thả nhiều khớp cùng lúc: mỗi khớp theo mức của riêng nó (khớp 0 % ngắt lực, khớp > 0 % vẫn giữ);
  - đang chạy chế độ MIT thì thả / giữ lại không ngắt lực, giữ lại đúng chỗ không giật. Chế độ CSP / PP phải STOP để đổi sang MIT nên khớp có mức > 0 mềm ra một nhịp ngắn lúc thả và lúc giữ lại;
  - ray GX luôn thả hoàn toàn (quay quá ±720° trục động cơ, ngoài dải khung lệnh MIT);
  - file cũ ghi 1 số (`"release_hold_pct": 20`) vẫn đọc được: mọi khớp 20 %. Sửa một ô thì file được ghi lại kiểu từng khớp, các khớp khác giữ nguyên mức cũ.
  - Thử trên bus giả lập (J2 chịu 1,5 Nm trọng lực, mức giữ 20 %): buông tay lún 0°, tay đẩy 6 Nm thì J2 đi 14,6° trong 1 s, buông ra trôi 0°, đẩy nhẹ 1 Nm không trôi.
  - Thử mức riêng từng khớp (J2 25 %, J3 0 %, J4 10 %, thả cả 3): J2 và J4 vẫn có lực, J3 ngắt lực; cùng lực đẩy 1 Nm thì J4 đi theo tay 3,1° trong 1 s còn J2 đứng yên (0,7°, trong vùng chết).

### 4.7. Chế độ cập nhật điểm (OK / CANCEL)

![Cập nhật điểm P2 trên trang Move](docs/images/update_point.png)

Mở từ trang Program (**Cập nhật** một điểm → thanh "Cập nhật điểm Pn") hoặc trang Setting (**Cập nhật điểm Home**). Di chuyển robot bằng bất kỳ công cụ nào (kể cả thả động cơ kéo tay), rồi:
- **✓ OK**: lưu tư thế hiện tại vào điểm, quay lại trang đã mở;
- **✕ CANCEL**, hoặc chuyển trang: điểm giữ nguyên.

### 4.8. Chế độ hiệu chỉnh mốc 0

![Hiệu chỉnh mốc 0 cho J2 (bus giả lập)](docs/images/zero_calib.png)

Mở từ nút **Đặt 0** / **Đặt tất cả về 0** ở trang Setting ([mục 6.3](#63-hiệu-chỉnh-mốc-0--đồng-bộ-encoder-với-mô-hình-3d)). Mô hình 3D hiện **tư thế đứng thẳng** của khớp đang hiệu chỉnh (khâu tô xanh lá); chỉ nút ◄ ► của khớp đó (hoặc cả 7 khớp) được bật để dịch động cơ thật; thanh OK / CANCEL hiện vị trí hiện tại theo mốc cũ.

## 5. Trang Program – lập trình kéo thả

![Trang Program](docs/images/program.png)

### 5.1. Dạy điểm
1. Sang trang **Move**, đưa robot tới vị trí cần (hoặc thả động cơ kéo tay).
2. Quay lại **Program**, bấm **＋ Thêm điểm**. Điểm P1, P2… lưu theo góc 7 khớp; danh sách hiện X, Y, Z; trên khung 3D điểm là chấm cam kèm tên.

Với điểm đang chọn: **Cập nhật** ([mục 4.7](#47-chế-độ-cập-nhật-điểm-ok--cancel)), **Đi tới** (MoveJ tới điểm), **Đổi tên** (hoặc nháy đúp), **Xoá** (hỏi lại nếu điểm đang được dùng).

### 5.2. Lập trình bằng kéo thả
- **Kéo lệnh MoveJ, MoveL hoặc Wait** vào danh sách *Chương trình*; đường kẻ màu cho biết vị trí chèn. Lệnh mới tự lấy điểm đang chọn (chưa chọn thì lấy điểm cuối).
- **Kéo một điểm**: thả vào **giữa một lệnh** để gán điểm; thả vào **khoảng trống** để thêm MoveJ tới điểm đó; thả lên lệnh Wait thì thêm MoveJ ngay sau.
- **Kéo các dòng** để đổi thứ tự, hoặc dùng ▲ ▼. Khung bên dưới sửa lệnh đang chọn: loại, điểm, **tốc độ riêng 1 – 100 %** hoặc thời gian chờ; **Xoá lệnh** hoặc phím Delete.
- Lệnh chưa có điểm hiện đỏ; chương trình không chạy cho tới khi mọi MoveJ / MoveL đều có điểm.

### 5.3. Ba loại lệnh

| | MoveJ – theo khớp | MoveL – đường thẳng | Wait – chờ |
|---|---|---|---|
| Tác dụng | TCP đi đường cong, các khớp nội suy | TCP đi **đường thẳng**, hướng xoay đều | Robot **đứng yên** |
| Tham số | Điểm, tốc độ % | Điểm, tốc độ % | Thời gian 0,1 – 3600 s |
| Cách tính | Nội suy góc 7 khớp, cùng tới đích | Mỗi chu kỳ 20 ms giải động học ngược | Đếm thời gian thực, không nhân % |
| Tốc độ tối đa ở 100 % | 45 °/s, ray 100 mm/s | 100 mm/s và 45 °/s | – |
| Khi nào dùng | Di chuyển nhanh, an toàn với điểm kỳ dị | Tiếp cận chi tiết, hàn, dán, gắp đặt | Chờ kẹp, chờ băng tải |

- MoveJ và MoveL tăng / giảm tốc êm theo quỹ đạo đa thức bậc 5 (vận tốc, gia tốc bằng 0 ở hai đầu).
- MoveL dừng đúng đích (sai số dưới 0,05 mm). Đường thẳng đi qua vùng không với tới, chạm giới hạn hoặc gặp điểm kỳ dị (lệch quá 2 mm / 1°) thì chương trình **dừng an toàn** và gợi ý dùng MoveJ hoặc thêm điểm trung gian.
- Đang Wait thì thanh trạng thái đếm ngược; tạm dừng giữa lúc chờ thì giữ thời gian còn lại.

### 5.4. Chạy chương trình

| Nút | Chức năng |
|---|---|
| Chạy / Tiếp tục | Chạy từ lệnh đầu, hoặc chạy tiếp sau khi tạm dừng |
| Tạm dừng | Dừng tại chỗ, giữ vị trí trong chương trình |
| Từng lệnh | Chạy 1 lệnh (từ lệnh đang chọn) rồi tạm dừng |
| Dừng | Kết thúc chương trình |
| ☐ Lặp lại | Chạy xong lệnh cuối thì quay lại lệnh đầu |

- Dòng đang chạy được tô màu, có dấu ▶; thanh trạng thái hiện "Đang chạy lệnh 2/4: MoveL → P2" và toạ độ TCP.
- Tốc độ thực = tốc độ lệnh × tốc độ % chung. Kéo % chung ở thanh bên **khi chương trình đang chạy** thì lệnh đang chạy nhanh / chậm lại **ngay** (không chờ sang lệnh sau): quỹ đạo của lệnh được đi theo thời gian nhân tỉ lệ % mới / % lúc bắt đầu lệnh, nội suy giữa các mẫu nên chậm lại vẫn mượt. Thử: MoveJ J1 90° bắt đầu ở 20 %, sau 0,5 s kéo lên 100 % → xong sau 4,2 s (trước đây 18,8 s vì phải chạy hết lệnh ở 20 %). Chuyển trang thì chương trình tự tạm dừng; robot bị di chuyển ở trang Move trong lúc tạm dừng thì lệnh dở được tính lại từ tư thế mới. Đang chạy / tạm dừng thì phần chỉnh sửa bị khoá.
- Lệnh có điểm **ngoài giới hạn khớp** đang áp dụng thì chương trình không chạy và báo rõ lệnh, điểm, khớp.
- Sắp **va chạm** trên đường chạy thì chương trình dừng ngay, robot đứng ở tư thế an toàn cuối và bị khóa.

**Nơi chạy: Mô phỏng / Chạy thật** (nút gạt dòng thứ hai, áp dụng cho Chạy, Từng lệnh và Đi tới điểm):

![Chọn Chạy thật (bus giả lập)](docs/images/program_real.png)

| | Mô phỏng (mặc định) | Chạy thật |
|---|---|---|
| Chưa kết nối robot thật | Chạy trên khung 3D | Báo đỏ, không chạy – cần **Kết nối** ở trang Setting trước |
| Đang kết nối robot thật | **Chạy thử**: chỉ khung 3D chuyển động, robot thật đứng yên; xong thì khung 3D về đúng vị trí thật | Gửi chương trình xuống 7 động cơ |
| Trước khi chạy | Không hỏi | Hộp **xác nhận an toàn** (tốc độ %, vùng làm việc, nút dừng khẩn cấp) |

Chỉ đổi nơi chạy khi chương trình đang dừng; mỗi lần mở phần mềm luôn bắt đầu ở **Mô phỏng**. Khuyên dùng: chạy Mô phỏng trước, rồi mới Chạy thật với tốc độ % thấp.

### 5.5. Lưu / mở chương trình
Nút **Mới**, **Mở…**, **Lưu…**. Chương trình lưu dạng `.json`, mặc định trong `Documents\RobotStudio_Programs`:

```json
{
  "version": 1,
  "points": [
    {"id": 1, "name": "P1", "q": {"2": 100.0, "3": 20.0, "4": 30.0, "5": 60.0, "6": 10.0, "7": 40.0, "8": 0.0}}
  ],
  "commands": [
    {"type": "MoveJ", "point": 1, "speed": 100},
    {"type": "Wait", "point": null, "speed": 100, "time": 1.5},
    {"type": "MoveL", "point": 1, "speed": 80}
  ]
}
```

Trong `q`, khoá `"2"` là GX (mm), `"3"` … `"8"` là J1 … J6 (độ). Với Wait, `time` là thời gian chờ (giây).

## 6. Trang Setting – cài đặt

Các cài đặt được chia thành **5 tab** ở đầu trang, mỗi tab một nhóm việc; tab đang mở được nhớ cho lần mở sau, nội dung dài thì tab tự cuộn. Mọi cài đặt được lưu tự động và áp dụng lại ở lần mở sau.

**Mở lại phần mềm giữ nguyên cài đặt của lần trước:**

| Cài đặt | Lưu khi | Lưu ở |
|---|---|---|
| Ngôn ngữ, giao diện, màu chủ đạo, màu khâu và nền khung 3D | Chọn | Registry |
| Cổng COM, baud | Chọn trong ô (không cần bấm Kết nối) | Registry |
| Tự kết nối khi mở phần mềm | Bật / tắt ô | Registry |
| Chế độ động cơ, kp, kd, lực giữ khi thả (từng khớp J1 – J6) | Chọn / sửa ô (kể cả chỉ bấm mũi tên rồi đóng phần mềm) | `config/motor_config.json` |
| Chiều quay từng khớp, encoder tăng khi trục quay, mốc 0 | Bấm | `config/motor_config.json` |
| Tỉ số truyền ray | Bấm **Lưu** (hoặc OK khi đo trên robot thật) | `config/motor_config.json` |
| Giới hạn ray GX, cách ray tham gia khi giải IK, điểm Home | Sửa ô (giới hạn ray chỉ lưu khi hợp lệ) | Registry |
| Chống va chạm, va chạm với sàn, khoảng cách an toàn | Sửa ô | Registry |
| Tab Setting đang mở | Mở tab | Registry |
| **% tốc độ** ở thanh bên | Kéo thanh trượt | Registry |

**Không khôi phục** (vì an toàn):
- **đọc encoder** ở tab Hiệu chỉnh: mở lại luôn ở trạng thái chưa đọc;
- **trạng thái kết nối**: mở lại ở Mô phỏng, trừ khi bật **Tự kết nối**;
- **nơi chạy chương trình**: luôn bắt đầu ở Mô phỏng.

Cổng đã lưu đang rút thì ô cổng tạm hiện cổng khác nhưng không ghi đè cổng đã lưu, trừ khi bạn tự chọn cổng khác.

Đã thử bằng 2 lần mở riêng (lần 1 đổi 23 cài đặt rồi đóng, lần 2 mở lại): cả 23 giữ nguyên, encoder không tự đọc. Trước khi sửa, **baud** luôn về 921600 và **% tốc độ** luôn về 100 %.

| Tab | Nội dung | Xem |
|---|---|---|
| **Chung** | Ngôn ngữ, giao diện sáng / tối, màu chủ đạo, màu từng khâu của mô hình 3D và nền khung 3D | [6.1](#61-ngôn-ngữ), [6.2](#62-giao-diện-theme) |
| **Robot thật** | Kết nối (cổng COM, baud), bảng giám sát 7 động cơ, chế độ động cơ CSP / PP / MIT | [mục 7](#7-chạy-robot-thật) |
| **Hiệu chỉnh** | Mốc 0 các khớp, đọc encoder không cấp lực, chiều quay động cơ, tỉ số truyền ray GX | [6.3](#63-hiệu-chỉnh-mốc-0--đồng-bộ-encoder-với-mô-hình-3d), [6.4](#64-tỉ-số-truyền-ray-gx) |
| **Chuyển động** | Giới hạn ray GX, ray GX khi giải động học ngược, điểm Home | [6.5](#65-giới-hạn-trục-ngoài-ray-gx), [6.6](#66-ray-gx-khi-giải-động-học-ngược), [6.7](#67-điểm-home) |
| **An toàn** | Chống va chạm giữa các khâu và với sàn, khoảng cách an toàn | [6.8](#68-an-toàn--chống-va-chạm) |

![Trang Setting – tab Chung: ngôn ngữ, giao diện](docs/images/settings.png)

### 6.1. Ngôn ngữ
**Tiếng Việt** (mặc định) / **English**, áp dụng **ngay** cho mọi trang, hộp thoại và dòng log mới.

![Giao diện tiếng Anh](docs/images/english.png)

### 6.2. Giao diện (theme)
- **Chế độ** Sáng / Tối (toàn bộ cửa sổ, ô nhập, hộp thoại, nền khung 3D).
- **Màu chủ đạo**: 8 màu gợi ý; ô màu lớn hoặc **Chọn màu…** để chọn bất kỳ màu nào; **Ngẫu nhiên** (đủ đậm để chữ dễ đọc); **Mặc định** (cam `#FF8C00`).

**Khung 3D – màu mô hình và nền** (thẻ thứ ba của tab Chung): áp dụng **ngay** cho khung 3D ở các trang Home, Move và Program, lưu cho lần mở sau.
- **Nền khung 3D**:
  - *Theo giao diện* (mặc định): trắng khi giao diện Sáng, xám đậm khi Tối;
  - *Một màu*: bấm ô **Màu nền** để chọn;
  - *Chuyển màu (trên → dưới)*: chọn **Màu trên** và **Màu dưới**.
  Chữ X / Y / Z của hệ trục ở góc dưới khung 3D tự đổi trắng / đen theo màu nền. Ô chọn kiểu nền chỉ nhận lăn chuột khi đã bấm vào ô.
- **Màu các khâu**: 8 ô màu cho ray (đế), bàn trượt GX và khâu J1 … J6; bấm một ô để chọn màu.
- **Màu khâu mặc định** / **Nền mặc định**: trả về màu ban đầu (nút bị khoá khi đang ở mặc định).
- Khâu va chạm vẫn tô **đỏ**, khâu đang hiệu chỉnh mốc 0 vẫn tô **xanh lá**; hết va chạm / hiệu chỉnh thì về màu đã chọn.

![Khung 3D – nền chuyển màu và màu khâu tự chọn (trang Move)](docs/images/view3d_custom.png)

![Giao diện tối – trang Move](docs/images/dark_theme.png)

### 6.3. Hiệu chỉnh mốc 0 – đồng bộ encoder với mô hình 3D

![Tab Hiệu chỉnh – mốc 0 các khớp và tỉ số truyền ray GX](docs/images/settings_calib.png)

Đặt mốc 0 cho từng khớp để **tư thế 0 của mô hình – robot đứng thẳng** khớp với vị trí encoder của 7 động cơ.

**Đặt mốc 0** – chọn cổng COM ở tab **Robot thật**, rồi:
1. Bấm **Đặt 0** ở dòng một khớp, hoặc **Đặt tất cả về 0**. Chưa kết nối thì phần mềm **tự kết nối ở chế độ hiệu chỉnh**: động cơ bật lực **giữ ngay tại chỗ**, kể cả khi mốc cũ sai làm khớp "ngoài giới hạn" (kết nối thường sẽ từ chối). Đang kết nối thì dùng luôn kết nối đó.
2. Phần mềm chuyển sang trang **Move** ([mục 4.8](#48-chế-độ-hiệu-chỉnh-mốc-0)):
   - mô hình hiện tư thế đứng thẳng của khớp đang hiệu chỉnh, khâu đó tô **xanh lá**;
   - chỉ nút **◄ ►** của khớp đó (hoặc cả 7 khớp) được bật: nhấn giữ để **dịch động cơ thật** (30 °/s × tốc độ %; giảm % để chỉnh tinh, Step Mode: từng bước). Thanh trượt, ô nhập, Home / Zero / Auto, mũi tên TCP bị khoá; lệnh từ các trang khác bị bỏ qua. Có thể dùng **Thả động cơ** để xoay tay;
   - thanh OK / CANCEL hiện vị trí hiện tại theo mốc cũ.
3. Đưa robot thật về **đúng tư thế như mô hình**, bấm **OK**: vị trí encoder hiện tại thành mốc 0 (lưu vào `zero_deg` trong `config/motor_config.json`, không ghi vào động cơ). Robot **không chạy**, mô hình ở mọi trang về 0 cho các khớp đó, ghi log giá trị cũ → mới, quay lại trang Setting. **CANCEL** (hoặc rời trang Move): không lưu gì.
4. Kết nối mở riêng để hiệu chỉnh: xong mà mọi khớp trong giới hạn thì vẫn kết nối, chạy bình thường; còn khớp ngoài giới hạn thì ngắt kết nối và báo khớp cần hiệu chỉnh tiếp.

**Kiểm tra chiều quay (không cấp lực)**: bấm **Đọc encoder (không cấp lực)** và xác nhận (đỡ cánh tay trước). Phần mềm gửi **ngắt lực (STOP) có xác nhận** cho cả 7 động cơ – động cơ có thể vẫn giữ lực nếu lần trước phần mềm bị tắt ngang, rút cáp khi đang kết nối, hoặc vừa bật lực bằng GUI nhóm động cơ – rồi đọc vị trí 5 lần/giây. Động cơ chưa ngắt được lực thì báo đỏ đúng khớp và phần mềm tự gửi lại. Bảng hiện CAN ID, góc encoder, giá trị khớp, mốc 0; mô hình 3D chạy theo robot thật. Xoay tay từng khớp để kiểm tra mô hình quay **đúng khớp, đúng chiều** (sai khớp thì sửa `can_id`). Đang kết nối thì nút này bị khoá (rê chuột lên nút để xem nhắc).

**Chiều quay động cơ** – hai cột của bảng (chi tiết: [`docs/robstride_7_motor.md`](docs/robstride_7_motor.md) mục 4, 5):
- **Chiều quay (direction)**: chiều trục ra động cơ quay khi khớp quay theo chiều dương của mô hình 3D, nhìn thẳng vào mặt trục ra (mặt bích quay): **1 ↻ thuận** / **0 ↺ ngược chiều kim đồng hồ (KĐH)**. Mô hình 3D quay ngược tay mình xoay thì **bấm ô** của khớp đó: đổi `1` ↔ `0`, lưu ngay vào `config/motor_config.json`, mô hình đổi chiều ngay, robot thật dùng chiều mới từ lần kết nối sau. Mốc 0 không phải đặt lại.
- **Đang quay**: chiều trục động cơ đang quay lúc xoay tay (↻ / ↺, hiện thêm 1 giây sau khi ngừng xoay).
- Ô **Encoder tăng khi trục quay** (`encoder_positive`, mặc định ngược chiều KĐH – tài liệu hãng không ghi rõ): kiểm tra 1 lần bằng cách xoay tay một trục theo chiều kim đồng hồ – cột Đang quay phải hiện **↻ thuận KĐH**; nếu không thì đổi ô này. Đổi ô chỉ đổi nhãn: mọi `direction` tự đổi `1` ↔ `0`, robot chạy y như cũ.
- Ô Chiều quay và ô Encoder bị khoá khi đang kết nối robot thật (đổi chiều lúc động cơ giữ lực sẽ làm động cơ nhảy).

**Sau khi tắt / bật nguồn động cơ**: theo tài liệu giao thức RobStride, động cơ chỉ nhớ góc **trong 1 vòng** (0 … 360°), số vòng đã quay bị mất – ví dụ J1 ở −30° thì sau khi bật nguồn báo 330°. Phần mềm tự **chọn số vòng** để giá trị khớp nằm trong giới hạn (lúc kết nối và trong bảng hiệu chỉnh), dịch mốc 0 của lần kết nối đó theo (không sửa file) và ghi nhật ký, nên robot không bị từ chối kết nối và không quay thêm vòng nào. Khớp có nhiều vị trí khả dĩ (ray GX dài 4 vòng động cơ, J6 ±360°) thì chọn vị trí **gần lần chạy trước nhất** (tư thế robot thật được lưu mỗi 5 giây và khi ngắt kết nối); không chắc thì nhật ký nhắc kiểm tra. Ray bị đẩy đi trong lúc tắt nguồn thì đưa ray về 0 và **Đặt 0** lại cho GX.

### 6.4. Tỉ số truyền ray GX
Thẻ **Tỉ số truyền ray GX** (`mm_per_rev` trong `config/motor_config.json`): số mm bàn trượt đi khi trục ra động cơ quay 1 vòng – bước vít me hoặc chu vi puly kéo đai. Sai tỉ số thì ray thật đi nhiều / ít hơn số mm trên phần mềm.
- **Biết chính xác** (theo bản vẽ): nhập vào ô rồi bấm **Lưu**. Đang mô phỏng thì lưu cho lần kết nối sau; đang chạy robot thật thì áp dụng ngay.
- **Đo thực tế** (cần kết nối robot thật):

  ![Hiệu chỉnh tỉ số truyền ray GX](docs/images/rail_ratio.png)

  1. Bấm **Đo thực tế…**: phần mềm ghi vị trí encoder của ray làm điểm đầu và chuyển sang trang Move; chỉ điều khiển của GX (◄ ►, ô đích + Auto, Basic / Step) được bật (thanh trượt bị khoá vì đang chạy robot thật).
  2. Đánh dấu vị trí bàn trượt trên ray, cho ray chạy một quãng **dài** (ít nhất 50 mm; càng dài càng chính xác). Thanh dưới khung 3D hiện quãng phần mềm đo theo encoder.
  3. Khi ray dừng hẳn, đo quãng bàn trượt đi thật bằng thước, nhập vào ô **Quãng đo thật** rồi bấm **OK** (hoặc **CANCEL** để huỷ).
  4. Phần mềm tính `tỉ số mới = tỉ số cũ × quãng thật / quãng phần mềm đo` (số vòng động cơ đã quay = quãng phần mềm đo / tỉ số cũ), hỏi xác nhận rồi áp dụng ngay.
- Kiểm tra: quãng < 50 mm, chưa nhập số đo, hoặc tỉ số mới lệch quá ±15 % tỉ số cũ (nhiều khả năng đo / nhập nhầm) thì báo và chờ sửa. Theo tỉ số mới mà vị trí ray hiện tại ra ngoài giới hạn thì yêu cầu đưa ray vào trong trước.
- Đổi tỉ số **không làm robot chạy**: luồng điều khiển giữ nguyên góc động cơ của lệnh đang gửi, chỉ đổi cách quy ra mm (số mm của vị trí hiện tại đổi theo); trần tốc độ trong động cơ ghi lại theo tỉ số mới. Mốc 0 của ray là một góc động cơ nên **không cần đặt lại**. Thử trên bus giả lập (ray thật 102 mm/vòng, cấu hình 100): đo 148,8 mm theo encoder, nhập 151,8 mm → tỉ số 102,00 mm/vòng; sau đó lệnh 100 mm làm ray đi đúng 100,00 mm.

### 6.5. Giới hạn trục ngoài (ray GX)

![Tab Chuyển động – giới hạn ray GX, ray GX khi giải động học ngược, điểm Home](docs/images/settings_motion.png)

- Nhập **Nhỏ nhất** / **Lớn nhất (mm)** trong hành trình vật lý 0 – 400 mm, cách nhau ≥ 10 mm (sai thì báo đỏ, giữ giới hạn cũ). **Toàn hành trình** để quay về mặc định.
- Áp dụng **ngay** cho thanh trượt, ◄ ►, Auto, Home, Zero, Step Mode, di chuyển TCP, ô GX của điểm Home, chương trình và lệnh gửi xuống robot thật (luôn bị kẹp vào giới hạn).
- Đổi hành trình ray (`max` của khâu `BASE`) trong `config/robot_config.xml`: lần mở sau giới hạn đã đặt bị kẹp vào hành trình mới; nếu đang để **Toàn hành trình** thì theo luôn hành trình mới.

### 6.6. Ray GX khi giải động học ngược
Cách ray tham gia khi phần mềm tự tính góc khớp từ toạ độ (Auto với X, Y, Z, mũi tên TCP, MoveL):

| Chế độ | Auto với X, Y, Z | Mũi tên TCP, MoveL |
|---|---|---|
| **Tự do** (mặc định) | Ray và 6 khớp quay cùng được giải | Như nhau |
| **Ưu tiên tay máy** | Thử giữ ray đứng yên; tay máy không với tới mới cho ray chạy | Bước ray "đắt" gấp 10 lần |
| **Khoá ray** | Ray giữ nguyên; ngoài tầm tay máy thì báo không giải được | Ray đứng yên |

**Quãng ray tối đa mỗi lần giải (mm)**: ray chỉ chạy trong ± quãng này quanh vị trí hiện tại khi Auto với X, Y, Z (0 = không giới hạn). Thanh trượt, ◄ ► của GX, Home và MoveJ vẫn chạy ray bình thường.

### 6.7. Điểm Home
- Nhập GX (mm) … J6 (°) vào 7 ô (chỉ trong giới hạn khớp); bên cạnh hiện toạ độ TCP tương ứng.
- **Cập nhật điểm Home**: sang trang Move ở chế độ cập nhật điểm ([mục 4.7](#47-chế-độ-cập-nhật-điểm-ok--cancel)). **Đặt tất cả về 0**: về Home mặc định.

### 6.8. An toàn – chống va chạm

![Tab An toàn – chống va chạm](docs/images/settings_safety.png)

Phần mềm kiểm tra robot có **va vào chính nó** hoặc **xuống thấp hơn đáy ray** (sàn / mặt bàn) không, cho cả mô phỏng và robot thật.

**Cách tính** (`kinematics/collision.py`)
- Lúc mở phần mềm, bề mặt STL của 8 khâu được lấy mẫu thành tập điểm cách nhau 8 mm và dựng cây KD-tree (chạy ở nền ~3,5 giây với mô hình hiện tại 1,06 triệu tam giác; lần mở đầu tiên sau khi bật máy có thể lâu hơn vì Windows quét các file thư viện SciPy).
- Trước mỗi tư thế mới: động học thuận → đo **khoảng cách nhỏ nhất** giữa mọi cặp khâu **không liền kề** và từ khâu J1 … J6 tới sàn (~3 ms/lần; ~1,4 ms khi chỉ một khớp chạy).
  - Lọc thô bằng hình cầu bao, hộp bao rồi **lưới chiếm chỗ** (ô cạnh bằng ngưỡng cắt, giãn 1 ô): điểm rơi vào ô trống chắc chắn ở xa hơn ngưỡng nên bỏ qua – chỉ các điểm thật sự gần mới phải tra KD-tree, kết quả không đổi.
  - Khoảng cách một cặp khâu chỉ phụ thuộc các khớp nằm giữa hai khâu: các khớp đó không đổi (vd. đang nhấn giữ ◄ ► một khớp khác) thì dùng lại kết quả lần trước.
- Cặp khâu vốn **sát nhau do kết cấu** được đo bằng tập điểm dày (3 mm), ngưỡng bằng một nửa khe hở ở tư thế 0.
- Nhỏ hơn **khoảng cách an toàn** → va chạm.

**Với robot thật**, kiểm tra thêm:
- **Đường đi** khi đích nhảy xa (nhập số…; thanh trượt bị khoá khi chạy robot thật): các tư thế trung gian cách nhau ≤ 2° / 5 mm (tối đa 60 lần kiểm tra). Đường đi va chạm thì robot **không chạy**, giữ tại chỗ và khóa. Bước nhỏ khi nhấn giữ nút không tốn thêm thời gian.
- **Kéo tay** (thả động cơ): tư thế đọc từ encoder; kéo vào vùng va chạm thì robot giữ tại chỗ và khóa.

![Phát hiện va chạm: khâu tô đỏ, thanh cảnh báo, robot bị khóa](docs/images/collision.png)

**Khi phát hiện va chạm**: tư thế mới bị **từ chối**, robot dừng ở tư thế an toàn cuối; động cơ thật **vẫn giữ lực** (không để cánh tay rơi) và mọi lệnh mới bị bỏ qua; khâu va chạm **tô đỏ**, thanh cảnh báo ghi cặp khâu và khoảng cách, chương trình đang chạy bị dừng. Kiểm tra robot, bấm **Mở khóa**, rồi di chuyển **ra xa** chỗ va chạm.

**Tuỳ chọn**: bật / tắt kiểm tra va chạm (tắt thì báo đỏ); **có mặt bàn ngay dưới đáy ray** (tắt khi robot gá cao); **khoảng cách an toàn** 2 – 50 mm (mặc định 10).

**Giới hạn**: chỉ kiểm tra giữa các khâu robot và với sàn / ray theo mô hình 3D; **không** phát hiện vật cản bên ngoài (người, đồ gá, phôi). Vẫn phải giữ khoảng cách an toàn và dùng nút dừng khẩn cấp phần cứng.

### 6.9. Thêm ngôn ngữ / theme mới
- **Ngôn ngữ**: chép `assets/lang/en.json` thành `assets/lang/<mã>.json` (ví dụ `ja.json`), sửa `"_meta": {"name": "日本語"}`, dịch phần chữ bên phải (giữ tên khoá và tham số như `{name}`, `{x:.2f}`), chạy `python tools/check_lang.py`. Ngôn ngữ mới tự xuất hiện trong ô chọn; khoá chưa dịch hiện bằng tiếng Việt.
- **Theme**: chép `assets/themes/dark.json` (hoặc `light.json`), sửa `_meta.name` (theo mã ngôn ngữ), `order`, `_meta.dark`, `qt_style`, `palette` và các màu trong `colors` (`"@accent"` = màu chủ đạo). Stylesheet chung: `assets/themes/style.qss` (biến `$ten_mau`). Theme mới tự thành một nút ở trang Setting.
- Với bản `.exe`: đóng gói lại, hoặc chép file vào `Robot_Simulation/_internal/assets/…`.

## 7. Chạy robot thật

Robot thật gồm **7 động cơ RobStride RS00 / EL05** trên một bus CAN, điều khiển **trực tiếp bằng Python** qua bộ chuyển USB-CAN (cổng COM, 921600 baud), không cần vi điều khiển. Driver: [`hardware/robstride_driver_v0.py`](hardware/robstride_driver_v0.py) của nhóm động cơ – bản đi kèm GUI V29 (repo [Control-Actuator](https://github.com/hoangchien514514-lang/Control-Actuator), giữ nguyên, không sửa).

| | Mô phỏng (mặc định) | Robot thật |
|---|---|---|
| Chuyển động | Chỉ trên khung 3D | Khung 3D **và** 7 động cơ |
| Khi mở phần mềm | Luôn bắt đầu ở đây | Phải chủ động bấm **Kết nối** |

### 7.1. Chuẩn bị – gán khớp ↔ động cơ
Khai báo trong `config/motor_config.json` cho mỗi khớp: `can_id`, `profile` (RS00 / EL05), `direction` (`1` = trục ra quay thuận chiều kim đồng hồ khi khớp tăng, `0` = ngược chiều, nhìn vào mặt trục ra), `ratio` (tỉ số truyền ngoài; GX dùng `mm_per_rev`), `zero_deg` (mốc 0); cho cả file: `encoder_positive` (`"ccw"` / `"cw"`: chiều làm encoder tăng). Cấu hình hiện tại:

| Khớp | GX | J1 | J2 | J3 | J4 | J5 | J6 |
|---|---|---|---|---|---|---|---|
| CAN ID | 7 | 1 | 2 | 3 | 4 | 5 | 6 |
| Dòng động cơ | RS00 | EL05 | RS00 | RS00 | EL05 | EL05 | EL05 |

Đổi đơn vị: `góc_encoder = zero_deg + s × ratio × góc_khớp` (GX: `× 360 / mm_per_rev`, hiện 100 mm/vòng), với dấu `s = (+1 nếu direction = 1, −1 nếu 0) × (+1 nếu encoder_positive = "cw", −1 nếu "ccw")`. Hiện mọi khớp `direction = 0`, `encoder_positive = "ccw"` (tức `s = +1`, y như các bản trước); khớp nào quay ngược mô hình 3D thì đổi thành `1` ([mục 6.3](#63-hiệu-chỉnh-mốc-0--đồng-bộ-encoder-với-mô-hình-3d)). File kiểu cũ (`direction` = ±1, chưa có `encoder_positive`) vẫn đọc được, chạy như trước.

Công cụ dòng lệnh (không bật lực động cơ; đóng phần mềm trước vì hai chương trình không dùng chung một cổng COM):

```
python tools/robstride_check.py --port COM5 --scan          # động cơ nào trả lời, ở CAN ID nào
python tools/robstride_check.py --port COM5 --set-id 1 3    # đổi CAN ID 1 -> 3 (chỉ cắm 1 động cơ)
python tools/robstride_check.py --port COM5 --read          # bảng encoder -> giá trị khớp
```

Sau đó kiểm tra chiều quay và đặt mốc 0 ở trang Setting ([mục 6.3](#63-hiệu-chỉnh-mốc-0--đồng-bộ-encoder-với-mô-hình-3d)). Chi tiết và danh sách kiểm tra trước lần chạy đầu: [`docs/robstride_7_motor.md`](docs/robstride_7_motor.md).

### 7.2. Kết nối
1. Cắm bộ chuyển USB-CAN, bật nguồn động cơ, mở trang **Setting**, tab **Robot thật**, chọn **Cổng COM** (bấm **Quét lại** nếu vừa cắm) và **Baud** 921600. Cổng và baud được nhớ ngay khi chọn, lần mở sau chọn sẵn.
2. Bấm **Kết nối**. Dòng trạng thái hiện từng bước; nhãn góc trên chuyển sang `ROBOT THẬT · COMx` khi xong, kèm bảng giám sát 7 động cơ.
3. **Tự kết nối khi mở phần mềm** (ô dưới hàng cổng COM, mặc định tắt): bật nguồn động cơ, mở phần mềm là tự kết nối cổng COM / baud đang chọn sau khoảng 1,5 giây và giữ lực tại chỗ (robot không chạy). Cổng không có thì báo đỏ, ở lại mô phỏng.

**Không thể chỉ cắm điện là động cơ tự có lực**: động cơ RobStride vừa có điện luôn ở trạng thái không lực, chỉ bật lực khi nhận lệnh ENABLE qua CAN; hệ thống không có vi điều khiển nên phải có phần mềm chạy. Gần nhất là bật **Tự kết nối** cùng **Giữ lực khi thoát** (mục 7.3): tay máy chỉ mềm ở lần cấp điện đầu tiên, trước khi mở phần mềm.

![Đã kết nối robot thật – bảng giám sát 7 động cơ (bus giả lập)](docs/images/real_connected.png)

Trình tự kết nối (theo GUI V29, chạy ở luồng riêng – giao diện không bị treo):
1. Mở cổng COM (sai cổng, cổng bị chiếm → báo ngay).
2. Chờ bộ chuyển sẵn sàng 0,4 s, đọc encoder cả 7 động cơ (mỗi lần chờ 100 ms, hỏi lại tối đa 6 lần, quét lại động cơ còn thiếu). Thiếu động cơ nào thì báo đúng khớp và CAN ID.
3. Chọn số vòng động cơ ([mục 6.3](#63-hiệu-chỉnh-mốc-0--đồng-bộ-encoder-với-mô-hình-3d)) và kiểm tra trong giới hạn khớp; ngoài giới hạn (sai `can_id` / `direction` / `zero_deg`) thì **từ chối bật lực** – dùng **Đặt 0** để hiệu chỉnh.
4. **Kiểm tra động cơ còn giữ lực từ trước** (lần trước thoát có chọn Giữ lực): ghi `loc_ref` = vị trí vừa đọc (vô hại) và đọc trạng thái chạy, bit lỗi trong khung trả về, đọc chế độ chạy. Động cơ đang có lực, đúng chế độ đã chọn, không lỗi → **tiếp quản tại chỗ**: không STOP, không ENABLE lại, chỉ ghi trần tốc độ / `loc_kp` và giữ tại vị trí hiện tại – tay máy không lúc nào mất lực. Động cơ đang có lực nhưng khác chế độ hoặc có lỗi thì báo trong nhật ký và làm như bước 5 (khớp đó mềm ra một nhịp).
5. Các động cơ còn lại: **STOP có xác nhận**, kèm **xoá lỗi đã chốt** (ví dụ thấp áp lúc vừa cấp nguồn).
6. Từng động cơ: chế độ đã chọn – mặc định **CSP** (đọc lại xác nhận) → trần tốc độ (có xác nhận; PP: `vel_max`, `acc_set`) → ghi **vị trí hiện tại** làm `loc_ref` và đọc lại → **ENABLE có xác nhận** → ghi lại trần tốc độ (trình tự CSP của hãng).
7. Lấy vị trí encoder làm tư thế hiện tại ở mọi trang rồi mới nhận lệnh.

Mỗi bước có xác nhận được thử tối đa 8 lần (mỗi lần chờ 100 ms) – bus mất 40 % khung vẫn kết nối được, chỉ chậm hơn (4 – 6 giây). Bước nào không xác nhận được: dừng, báo đúng động cơ và bước, ngắt lực cả 7 động cơ, ở lại mô phỏng. Toàn bộ giới hạn 20 giây; bấm **Ngắt kết nối** giữa chừng thì huỷ ngay.

### 7.3. Khi đang chạy
- Điều khiển như bình thường; chỉ trang đang hiển thị gửi lệnh (trang Move, hoặc trang Program khi chọn **Chạy thật**).
- Mỗi chu kỳ **50 ms** (7 khung × 6 ms giãn cách theo quy tắc bộ chuyển USB-CAN + đọc phản hồi), luồng điều khiển:
  1. **Nội suy lệnh** về đích: cùng một hệ số cho cả 7 khớp (đồng bộ), không vượt tốc độ / gia tốc tối đa, kịp phanh dừng đúng đích;
  2. gửi 7 lệnh vị trí (cả khi đứng yên);
  3. đọc phản hồi: **vị trí, tốc độ, mô-men, nhiệt độ**, bit lỗi, trạng thái chạy; khung báo lỗi Type 21; khớp quay quá ±720° thì đọc thanh ghi `0x7019`;
  4. kiểm tra lệch bám, nhiệt độ, mô-men.
- **Bảng giám sát 7 động cơ** ở trang Setting, tab **Robot thật** (5 lần/giây): vị trí, lệch bám, tốc độ, mô-men (Nm, %), nhiệt độ; **vàng** khi đạt 70 % ngưỡng, **đỏ** khi vượt.
- Bấm **Ngắt kết nối** để về mô phỏng (ngắt lực cả 7 động cơ, trả động cơ về chế độ CSP). Đang kết nối thì ô cổng COM / baud và ô chế độ động cơ bị khoá.
- **Thoát phần mềm khi đang nối robot thật**: hộp hỏi **Giữ lực / Ngắt lực / Huỷ** (mặc định Ngắt lực). Đây cũng là bước xác nhận thoát; khi mô phỏng thì hỏi **Thoát / Huỷ** ([mục 2](#2-giao-diện-chung)).
  - **Giữ lực**: các khớp đang thả được giữ lại, robot dừng tại chỗ, phần mềm thoát **không gửi STOP** – động cơ giữ nguyên tư thế (vòng vị trí trong động cơ, MIT: lệnh trở kháng cuối) chừng nào còn điện. Lần sau bấm Kết nối (hoặc tự kết nối) thì phần mềm **tiếp quản** không nhả lực (mục 7.2, bước 4). Lúc này **không còn phần mềm giám sát** nhiệt độ, lỗi, va chạm: cắt nguồn / dùng nút dừng khẩn cấp phần cứng khi cần; J2, J3 giữ cánh tay liên tục sẽ nóng dần. Động cơ tự ngắt khi mất lệnh CAN hay không (thông số của hãng) chưa xác nhận được – thử trước trên robot thật.
  - **Ngắt lực**: như Ngắt kết nối (đỡ cánh tay trước). **Huỷ**: không thoát.
  - Thử trên bus giả lập (CSP và MIT): thoát giữ lực không gửi STOP, 2 giây sau J1, J2 (có trọng lực) không xê dịch; kết nối lại tiếp quản cả 7 động cơ không STOP / ENABLE lại; 1 động cơ vừa mất điện thì chỉ động cơ đó bật lại; đang giữ CSP mà đổi cấu hình sang MIT thì các khớp quay bật lại MIT, ray GX vẫn tiếp quản.

**Tốc độ mô phỏng và robot thật**: tốc độ % được áp dụng ở các trang, nên robot thật chạy đúng tốc độ như mô phỏng (◄ ►, Auto, Home, Zero 30 °/s và ray 100 mm/s; mũi tên TCP 100 mm/s, 30 °/s; MoveJ 45 °/s… ở 100 %). Đích từ giao diện được **nội suy theo thời gian** (`target_delay_s`, 50 ms): robot thật đi đúng quỹ đạo thời gian của mô phỏng, chỉ trễ cố định ~50 ms cộng độ trễ của vòng vị trí. Đo trên bus giả lập (Auto J1 90° ở 25 °/s): động cơ về đích sau giao diện 0,51 s (bộ lọc bậc 1 trước đây: 0,65 s), trễ khi chạy đều 4,6° (trước: 5,8°); ở 30 °/s Auto 90° xong sau 3,45 s so với 3,26 s ở mô phỏng. Riêng khi **đích nhảy xa** (nhập số…), mô phỏng nhảy ngay còn robot thật chạy tới với tốc độ trần cố định 90 °/s (150 mm/s), không nhân theo %. Vì vậy thanh trượt khớp ở trang Move bị khoá khi nối robot thật ([mục 4.2](#42-các-khớp-gx-j1--j6)).

**Chế độ điều khiển động cơ** – trang **Setting**, tab **Robot thật**, thẻ **Chế độ động cơ**. Chỉ đổi được khi đang mô phỏng (động cơ phải dừng mới đổi chế độ). Đổi chế độ phải bấm **Có** trong hộp xác nhận; ô chế độ và ô kp, kd chỉ nhận lăn chuột khi đã bấm vào ô (cuộn tab đi ngang qua không làm đổi chế độ). Lựa chọn lưu ngay vào `motion.control_mode` và áp dụng từ lần kết nối sau. Động cơ RobStride có 5 chế độ (thanh ghi `run_mode` 0x7005):

| Chế độ | `run_mode` | Trong phần mềm |
|---|---|---|
| **CSP** – vị trí đồng bộ chu kỳ | 5 | **Mặc định.** Gửi `loc_ref` 20 lần/giây, vòng vị trí của động cơ bám liên tục (`loc_kp`, trần tốc độ `limit_spd`), có lệnh đi trước. Chạy êm nhất, đã kiểm chứng |
| **PP** – vị trí theo hồ sơ | 1 | Gửi `loc_ref`; động cơ tự tăng / giảm tốc với `vel_max`, `acc_set` (= 1,2 × `max_speed_*`, `max_acc_*`). Hợp với di chuyển từng điểm |
| **MIT** – điều khiển trở kháng | 0 | Khung Type 1: mô-men = kp·(vị trí đặt − vị trí) + kd·(vận tốc đặt − vận tốc), với `mit_kp` (Nm/rad), `mit_kd` (Nm·s/rad) nhập ở ô kp, kd. kp nhỏ thì khớp mềm, va chạm nhẹ; kp lớn thì cứng. Vị trí đặt ở giữa chu kỳ 50 ms, kèm vận tốc đặt. Vừa ENABLE là gửi ngay khung giữ tại chỗ. Khớp quay quá ±720° trục động cơ (dải khung MIT – ray GX) vẫn chạy CSP, nhật ký báo |
| Vận tốc | 2 | Không dùng: không tự giữ vị trí, mất lệnh thì động cơ quay mãi |
| Dòng / mô-men | 3 | Không dùng: không giữ được vị trí, tay máy rơi theo trọng lực |

Thử trên bus giả lập (Auto J1 −60° → +30° ở 25 °/s; chưa thử PP, MIT trên robot thật):
- **CSP:** 25,1 ± 3,1 °/s.
- **PP:** về đích sớm hơn CSP (3,92 s so với 4,26 s), 25,0 ± 4,1 °/s.
- **MIT** (kp 80, kd 2, quán tính 0,02 kg·m²): 24,7 ± 9,7 °/s, dao động theo nhịp lệnh 20 Hz. Vai chịu 1,5 Nm trọng lực võng 1,07° (= mô-men / kp), vì MIT không có khâu tích phân.
- Thả rồi bật lực lại một khớp, và đổi tỉ số truyền ray ở chế độ PP: đúng chế độ, giữ tại chỗ.

**Giới hạn và ngưỡng** – mục `motion` của `config/motor_config.json` (bỏ trống thì dùng mặc định):

| Khoá | Mặc định | Ý nghĩa |
|---|---|---|
| `max_speed_deg`, `max_speed_mm` | 90 °/s, 150 mm/s | Tốc độ lệnh tối đa |
| `max_acc_deg`, `max_acc_mm` | 360 °/s², 600 mm/s² | Gia tốc lệnh tối đa |
| `follow_error_deg`, `follow_error_mm`, `follow_error_time_s` | 10°, 20 mm, 0,25 s | Lệch bám quá ngưỡng liên tục → dừng |
| `temp_warn_c`, `temp_stop_c` | 60 °C, 75 °C | Nhiệt độ cảnh báo / dừng |
| `torque_warn_ratio` | 0,9 | Mô-men trên 90 % tối đa liên tục 0,5 s → cảnh báo |
| `loc_kp` | 8 /s | Hệ số vòng vị trí CSP ghi vào động cơ khi kết nối (chống rung); 0 = giữ giá trị của động cơ |
| `control_mode` | `csp` | Chế độ điều khiển động cơ: `csp`, `pp` hoặc `mit` (chọn ở trang Setting) |
| `mit_kp`, `mit_kd` | 80 Nm/rad, 2 Nm·s/rad | Độ cứng và giảm chấn của chế độ MIT (trong 1 … 500 và 0 … 5); cũng dùng cho khớp thả có giữ lực |
| `release_hold_pct` | 0 % mọi khớp | Lực giữ khi thả động cơ, **riêng từng khớp**: `{"J1": 0, "J2": 25, …, "J6": 0}` – % mô-men tối đa còn giữ ở khớp được thả (0 = thả hoàn toàn; ray GX luôn thả hoàn toàn). Ghi 1 số = mọi khớp như nhau (kiểu cũ). Chỉnh ở trang Setting, [mục 4.6](#46-thả-động-cơ--kéo-tay-robot-robot-thật) |
| `target_delay_s` | 0,05 s | Nội suy đích từ giao diện tại (bây giờ − giá trị này) trên chuỗi đích đã nhận: vận tốc lệnh đều mà vẫn đúng quỹ đạo thời gian (0 = không trễ, lệnh giật hơn). Thay cho `target_filter_s` (lọc bậc 1) của bản trước |

**Chống rung**: lệnh vị trí chỉ gửi được 20 lần/giây (giãn cách 6 ms của bộ chuyển USB-CAN). Với hệ số vòng vị trí mặc định của động cơ (~40 /s), động cơ đuổi kịp mỗi bậc lệnh trong ~25 ms rồi đứng chờ, nên chạy giật theo nhịp 50 ms (rung lắc). Khi kết nối, phần mềm ghi `loc_kp` = 8 /s (đọc lại xác nhận; ngắt kết nối thì trả lại giá trị cũ) để động cơ chạy liên tục giữa hai lệnh, và gửi lệnh **đi trước** một khoảng `vận tốc / loc_kp` để bù độ trễ – không làm tăng lệch bám khi chạy đều. Đích từ giao diện (nhịp ~20 ms) được nội suy theo thời gian để hết dao động do lệch nhịp 20 ms / 50 ms: luồng điều khiển ghi chuỗi (thời điểm, đích) nhận được và mỗi chu kỳ lấy đích tại (bây giờ − `target_delay_s`); hai đích cách nhau quá 0,15 s thì coi là bậc nhảy (không nội suy qua khoảng trống). Khi dừng khẩn cấp / lệch bám, điểm giữ là vị trí encoder **cộng quãng động cơ đã đi** kể từ lúc đọc, nên robot phanh tại chỗ, không bị kéo ngược. Đo trên bus giả lập có vòng vị trí CSP (jog đều 30 °/s): dao động vận tốc trục động cơ giảm từ ±62 % xuống ±12 %, lệch bám lớn nhất < 5°, dừng đúng đích. Còn rung khi **đứng yên** thì do vòng tốc độ / dòng điện bên trong động cơ, cần chỉnh `spd_kp` / `spd_ki` bằng phần mềm của hãng.

**Bảng chọn chế độ cho chạy êm** (mô phỏng 11/2026, phần mềm hiện tại – chỉ đổi mục `motion`):

Cách đo:
- Phần mềm đầy đủ (giao diện, vòng điều khiển, driver giãn khung 6 ms) nối với 7 động cơ giả lập.
- Động cơ giả lập có vòng tốc độ 40 Hz, trọng lực và quán tính ước lượng: J1, J2 khoảng 0,25 kg·m²; J3 0,06; cổ tay 0,01–0,02.
- Mỗi cấu hình chạy 3 lần, kết quả chênh nhau ±1 điểm %.
- **Rung** = độ dao động vận tốc quanh trung bình trượt 100 ms, chia cho tốc độ đỉnh của khớp, lấy khớp xấu nhất.

| Cấu hình | Nhấn giữ J1 | Nhấn giữ X+ | MoveJ 7 khớp | Vượt đích khi dừng | Trễ |
|---|---|---|---|---|---|
| MIT `mit_kp` 80, `mit_kd` 2 | 5,9 % | **51,7 %** | **45,3 %** | J1 1,9°; J2, J3 lún theo trọng lực | 90 – 125 ms |
| CSP `loc_kp` 8, `target_delay_s` 0,05 (mặc định) | 12,9 % | 13,9 % | 10,8 % | 0,65° | 115 – 125 ms |
| CSP `loc_kp` 8, `target_delay_s` 0,08 | 12,5 % | 13,6 % | 10,7 % | 0,65° | 135 – 155 ms |
| **CSP `loc_kp` 6, `target_delay_s` 0,08 – êm nhất** | **10,8 %** | **11,2 %** | **9,1 %** | 1,1° | 135 – 160 ms |

- **MIT** chỉ êm ở khớp nặng (J1). Khi nhiều khớp cùng chạy, cổ tay rung mạnh: J6 dao động 16,5 °/s quanh 34 °/s. MIT cũng không có khâu tích phân nên khớp chịu trọng lực bị lún.
- **PP** (đợt đo đầu, quán tính 0,02 kg·m²): rung 15 – 34 %, trễ khoảng 200 ms. Không hợp với chuyển động liên tục như nhấn giữ nút hay MoveL.
- **Không hạ `loc_kp` xuống 4** với phần mềm hiện tại: trễ tăng tới 170 ms, vượt đích 1,2 – 1,7°. Tăng thêm `max_acc_deg` lên 720 thì J1 lệch bám 11,1° và robot bị khoá.
- Số đo là mô phỏng, nên thứ tự tốt/xấu giữa các cấu hình đáng tin hơn con số tuyệt đối. Thử trên robot thật ở 30 – 50 % tốc độ và xem cột lệch bám trong bảng giám sát.
- **Mô phỏng phát hiện 3 chỗ trong phần mềm làm rung thêm (chưa sửa):**
  - `sync_step` chốt lệnh đúng đích với vận tốc 0 khi đích còn đang tiến chậm (dưới khoảng 36 °/s). Hệ quả: CSP mất phần lệnh đi trước, còn MIT bị kd phanh khớp lại mỗi chu kỳ;
  - nội suy coi mỗi chu kỳ dài đúng 50 ms, trong khi thực tế là 45 – 70 ms;
  - bộ dọn rác của Python có lúc dừng khoảng 90 ms, làm vòng điều khiển ngừng gửi lệnh tới 185 ms.

  Mô phỏng sau khi sửa cả 3: CSP `loc_kp` 4 còn rung 4,9 – 6,9 %, vượt đích 0,3 – 0,5° (ray 0,8 mm); CSP `loc_kp` 6 còn 7,9 – 9,8 %; MIT 80 / 2 vẫn rung 40 – 47 %. Xem [mục 12](#12-hướng-phát-triển).

### 7.4. An toàn khi chạy robot thật
- Chỉ gửi lệnh **sau khi đọc được vị trí thực tế**; lệnh luôn được **kẹp vào giới hạn khớp** và **giới hạn tốc độ / gia tốc**.
- **Lệch bám** quá ngưỡng (khớp kẹt, vướng vật cản, quá tải): dừng **tại vị trí thực tế**, giữ lực, khóa.
- **Nhiệt độ**: từ 60 °C cảnh báo; từ 75 °C dừng và khóa (có thể bấm **Ngắt lực** để động cơ nguội – đỡ cánh tay trước). **Mô-men** cao kéo dài: cảnh báo.
- **Lỗi phần cứng** (khung Type 2: thấp áp, quá dòng, quá nhiệt, lỗi encoder từ, kẹt / quá tải, chưa hiệu chỉnh; khung Type 21: thêm quá áp, lỗi chip driver, quá dòng từng pha, lỗi khởi tạo vị trí…): báo đúng tên lỗi, ngắt lực cả 7 động cơ, về mô phỏng. Type 21 chỉ có cảnh báo quá nhiệt thì ghi nhật ký.
- Động cơ đang có lực mà **tự thoát trạng thái chạy** (3 khung liên tiếp báo Reset): dừng ngay, báo đúng khớp.
- **Dừng khẩn cấp phần mềm**: dừng tại vị trí thực tế, giữ lực, khóa; mọi lệnh mới bị bỏ qua.
- Không kết nối xong trong 20 giây, mất vị trí encoder quá 2 giây, cổng báo lỗi (rút cáp…): **ngắt lực cả 7 động cơ**, về mô phỏng, dừng chương trình, báo đỏ. Đóng phần mềm khi đang kết nối cũng ngắt lực trước khi đóng cổng.
- Chạy chương trình thật luôn phải xác nhận; **chống va chạm** áp dụng cả đường đi và kéo tay ([mục 6.8](#68-an-toàn--chống-va-chạm)).
- Vẫn phải dùng **nút dừng khẩn cấp phần cứng**.

## 8. Thuật toán động học

Toàn bộ nằm trong `kinematics/control_robot.py`. Công thức, **ví dụ tính bằng số từng bước** cho động học thuận theo bảng DH, Jacobian, động học ngược và bộ nội suy robot thật, kèm tài liệu tham khảo: [`docs/Dong_hoc_thuan_nguoc_7_truc.docx`](docs/Dong_hoc_thuan_nguoc_7_truc.docx).

Xem từng bước tính cho tư thế bất kỳ (dùng đúng bộ tính của phần mềm):

```bash
python tools/kinematics_steps.py fk 200 30 45 -60 30 45 0                 # GX (mm), J1 … J6 (°)
python tools/kinematics_steps.py ik 250 150 300 --start 200 30 45 -60 30 45 0
python tools/kinematics_steps.py ik 250 150 300 --rpy 0 90 0 --start 200 30 45 -60 30 45 0
python tools/kinematics_steps.py ik 100 600 300 --start 200 30 45 -60 30 45 0 --rail arm_first --travel 80
python tools/kinematics_steps.py fk 200 30 45 -60 30 45 0 --poe           # thêm PoE và phương trình gốc dạng đóng
python tools/kinematics_steps.py ika --pose 250 45 30 -45 20 60 30         # động học ngược giải tích, ray cố định
python tools/kinematics_steps.py ika 117.187 247.672 468.670 --rpy 95.129 32.401 107.659 --gx 250
```

- **Động học thuận** theo **Denavit–Hartenberg chuẩn**: `T_TCP = T_base·A1(GX)·A2(J1)…A7(J6)·T_tool`, `A_i = Rz(θ_i)·Tz(d_i)·Tx(a_i)·Rx(α_i)`. Bảng DH đọc từ **`config/dh_table.xml`** ([mục 10](#10-cấu-hình-robot-và-dữ-liệu-người-dùng)), lập tự động từ gốc khớp + trục khớp trong `config/robot_config.xml` và lập lại mỗi khi file này đổi (hàm `dh_from_cad`: trục song song J2 – J4 chọn d = 0, hệ cuối đặt tại TCP). Mọi phép tính dùng tư thế khâu / TCP (TCP và hệ trục TCP ở các trang, khung 3D, va chạm, Jacobian, động học ngược, tầm với) đều đi qua bảng này. Với cấu hình hiện tại:

  | i | Khớp | θ_i | d_i (mm) | a_i (mm) | α_i |
  |---|---|---|---|---|---|
  | 1 | GX | 0° | q_GX | 0 | +90° |
  | 2 | J1 | q1 + 180° | 47,00 | 0 | +90° |
  | 3 | J2 | q2 + 90° | 0 | 198,43 | 0° |
  | 4 | J3 | q3 | 0 | 163,26 | 0° |
  | 5 | J4 | q4 + 90° | −73,76 | 0 | +90° |
  | 6 | J5 | q5 + 180° | 65,50 | 0 | +90° |
  | 7 | J6 | q6 | −21,50 | 0 | 0° |

  - `T_base = Tz(28,5 mm)·Rx(−90°)`, `T_tool = Ry(180°)`.
  - Mô hình 3D vẫn đặt file STL theo hệ khâu CAD (hệ DH nhân một ma trận hằng). Vì vậy hình vẽ, va chạm, Jacobian và động học ngược cho kết quả trùng cách tính theo chuỗi CAD.
  - `tools/kinematics_steps.py fk …` in bảng DH, từng ma trận `A_i`, `T_i` và Jacobian.
- **Kiểm chứng bằng phương pháp thứ hai – tích hàm mũ (PoE)**: `T_TCP = e^[S1]·q_GX · e^[S2]·q1 ⋯ e^[S7]·q6 · M`, trục vít `S_i = (ω_i, v_i = −ω_i × r_i)` đọc thẳng từ gốc khớp / trục khớp trong `config/robot_config.xml`, `M` = TCP ở tư thế 0. Trùng DH tới 1e-12 mm trên 10 000 tư thế (`fk … --poe` in từng hàm mũ và độ lệch).
- **Phương trình gốc dạng đóng** (J2, J3, J4 song song nên các góc cộng dồn), với `C_i = cos q_i`, `S_i = sin q_i`, `C23 = cos(q2 + q3)`, `C234 = cos(q2 + q3 + q4)`:
  - vị trí `x = C1·ρ + S1·η`, `y = q_GX + S1·ρ − C1·η`, `z = h`, trong đó `ρ = L2·S2 + L3·S23 + L4·S234 + L5·C234·S5`, `η = b + L5·C5`, `h = L1 + L2·C2 + L3·C23 + L4·C234 − L5·S234·S5`;
  - hướng `R = Rz(q1)·Ry(q2 + q3 + q4)·Rz(q5)·Ry(q6)·Rx(90°)`;
  - kích thước lấy từ bảng DH: `L1 = 75,50` (độ cao trục J2), `L2 = 198,43`, `L3 = 163,26`, `L4 = 65,50`, `L5 = 21,50`, `b = 73,76 mm` (độ lệch ngang từ trục J1 tới trục J5).
- **Động học ngược giải tích khi cố định ray** (`ika`, dùng để kiểm chứng; phần mềm vẫn dùng DLS bên dưới): điểm cổ tay `W = p_d − L5·a_d` → `q1` (2 nghiệm vai, `ρ_W·sin(q1 − φ) = b`) → `N = Rz(−q1)·R_d·Rx(−90°) = Ry(q234)·Rz(q5)·Ry(q6)` cho `q5` (2 nghiệm cổ tay), `q6`, `q234` → chuỗi phẳng J2 – J3 – J4 cho `q3` (2 nghiệm khuỷu), `q2`, `q4`: tối đa 8 nghiệm, mọi nghiệm in kèm sai lệch FK và giới hạn khớp. Kỳ dị: `S5 = 0` (cổ tay), `ρ_W = b` (vai), `|C3| = 1` (khuỷu). Trên 10 000 tư thế ngẫu nhiên luôn tìm lại đúng tư thế ban đầu; nghiệm DLS luôn trùng một nhánh giải tích ở cùng vị trí ray. Chỉ áp dụng cho cấu trúc robot hiện tại (công cụ tự kiểm tra trước khi giải).

  ![Lời giải giải tích: (a) hai nghiệm vai – hai mặt phẳng tay tiếp xúc hình trụ bán kính b quanh trục J1; (b) chuỗi phẳng J2 – J3 – J4 với hai nghiệm khuỷu](docs/images/ik_geometry.png)

- **Jacobian hình học 6×7**: khớp tịnh tiến `[z; 0]`, khớp quay `[z × (p − o); z]`; 7 ma trận `A_i` tính cùng lúc (véc-tơ hoá), động học thuận và Jacobian chung một lần duyệt.
- **Động học ngược** – bình phương tối thiểu có giảm chấn (DLS) trên Jacobian **có trọng số**:
  - Biến nội bộ chuẩn hoá: khớp quay theo rad, GX theo mm / 300.
  - Sai số hướng `e_O = ϑ·k` lấy từ `R_d·Rᵀ`, góc tính bằng `atan2` (chính xác cả ở góc rất nhỏ).
  - Jacobian và sai số **cùng nhân** `W = diag(1, 1, 1, w_O, w_O, w_O)`, `w_O = 200 mm/rad`: `Δx = J_wᵀ(J_w·J_wᵀ + λ²I)⁻¹·e_w` với `J_w = W·J`, `e_w = W·e`, nên mọi hàng cùng đơn vị mm. (Trước 10/2026 chỉ sai số được nhân `w_O` còn 3 hàng hướng của J thì không: σ_min luôn < ε nên giảm chấn luôn ở mức tối đa, mỗi vòng chỉ sửa ~50 % sai số hướng và đôi khi vọt lố.)
  - Giảm chấn **thích nghi** `λ² = λ_min² + (1 − (σ_min/ε)²)·λ_max²` khi `σ_min < ε`:
    - giải toàn cục: `(λ_min, λ_max, ε) = (0,5; 15; 10) mm`;
    - bám thời gian thực: `(0,5; 30; 60) mm`, vì bước lớn nhất `|e|/(2λ)` với bước 2 mm mỗi chu kỳ phải ≤ 2° nên `λ_max ≥ 29 mm`.
  - Một lần SVD mỗi vòng cho cả `σ_min`, bước DLS và phép chiếu không gian null.
  - **Khoá khớp** chạm giới hạn; ray GX theo tuỳ chọn ([mục 6.6](#66-ray-gx-khi-giải-động-học-ngược)).
  - Bài toán vị trí tận dụng bậc dư kéo các khớp về giữa hành trình (chiếu vào không gian null).
  - Lần giải sai số không giảm thêm sau 20 vòng thì dừng sớm và thử điểm xuất phát khác (tối đa 16 lần).
  - Kiểm tra **tầm với** trước.
- **Điều khiển thời gian thực** (mũi tên TCP, MoveL, Step Mode, Auto đi thẳng): mỗi chu kỳ một bước nhỏ có giới hạn tốc độ khớp, cho phép trễ rồi bắt kịp, tư thế tham chiếu cộng dồn riêng nên sai số không tích luỹ.
- **Quỹ đạo**: `s(τ) = 10τ³ − 15τ⁴ + 6τ⁵`, thời gian `T = 1,875·D / v_max` nên tốc độ đỉnh đúng bằng `v_max`.

**Hiệu năng đo được** (máy phát triển, Windows 10, Intel UHD 630; 200 đích ngẫu nhiên trong toàn hành trình khớp; "xuất phát gần" = đích ± 10° mỗi khớp, ± 20 mm ray):

| Hạng mục | Kết quả |
|---|---|
| Động học thuận / động học thuận + Jacobian | ≈ 0,04 ms / ≈ 0,08 ms |
| Động học ngược – chỉ vị trí, xuất phát gần / từ tư thế 0 | 200/200 và 200/200, trung bình ≈ 0,9 ms / ≈ 7 ms, sai số trung vị 0,016 / 0,006 mm |
| Động học ngược – vị trí + hướng, xuất phát gần / từ tư thế 0 | 200/200 và 198/200, trung bình ≈ 1,2 ms / ≈ 24 ms, sai số trung vị 0,003 mm và 0,0006° |
| Báo "không giải được" (điểm trong mặt cầu tầm với nhưng ngoài tầm do giới hạn khớp) | ≈ 0,3 s |
| Một bước bám khi nhấn giữ mũi tên X / Y / Z / MoveL | ≈ 0,8 ms (chu kỳ giao diện 20 ms); hướng TCP lệch trung bình 0,04° |
| Kiểm tra tầm với / va chạm | ≈ 0,02 ms / ≈ 2,5 ms (≈ 1,3 ms khi chỉ một khớp chạy) |
| Vẽ một khung hình 3D | ≈ 11 – 16 ms với mô hình hiện tại (1,06 triệu tam giác, khử răng cưa FXAA); mô hình trước 0,15 triệu tam giác ≈ 8 ms (MSAA 8x mặc định của VTK ≈ 17 ms trên Intel UHD 630) |
| Mở phần mềm tới khi hiện cửa sổ (mô hình hiện tại) | ≈ 7,5 – 8 s: nạp thư viện ≈ 2,3 s + dựng và hiện cửa sổ ≈ 5,5 s (trước khi tối ưu: ≈ 13 s, dựng và hiện cửa sổ ≈ 10,7 s). Xuất STL với độ phân giải thô hơn trong SolidWorks sẽ mở nhanh hơn. |
| Nhấn giữ ◄ ► / mũi tên TCP (cửa sổ 1600 × 900, Intel UHD 630) | ≈ 40 lần cập nhật / s, đúng 30 °/s và 100 mm/s (đo lại với mô hình hiện tại: J1 29,8 °/s, TCP X+ 97 mm/s) |

**Tối ưu lúc mở phần mềm** (không đổi chức năng, hình 3D giữ nguyên):
- **Lưới vẽ 3D tính 1 lần, 3 khung 3D dùng chung.** Mỗi khâu được vẽ đổ bóng mượt và giữ nét ở cạnh sắc, nên phải tính pháp tuyến điểm và tách đỉnh ở cạnh sắc trên 1,06 triệu tam giác. Trước đây mỗi khung 3D (Home, Move, Program) tự tính lại việc này, tức 3 lần. Nay `load_link_render_mesh` (`kinematics/robot_model.py`) tính 1 lần đúng phép tính đó, cùng góc cạnh sắc 30° của pyvista, rồi 3 khung dùng chung.
- **Đọc STL và tính lưới của 8 khâu song song** (`preload_link_meshes`, VTK nhả khoá GIL khi đọc / tính): ≈ 0,9 s thay cho ≈ 3 s nếu làm tuần tự. Mỗi khâu chỉ đọc 1 lần cho cả luồng giao diện và luồng nền dựng mô hình va chạm (khoá theo từng khâu, luồng đến sau chờ kết quả).
- **Trục X / Y / Z ở góc khung 3D chỉ dựng lại khi màu chữ trục đổi.** Trước đây trang Program dựng trục xong lại xoá đi dựng lại y hệt ngay lúc mở.
- **Kết quả đo** (A/B trên cùng máy): dựng và hiện cửa sổ 10,7 s → 5,5 s; bộ nhớ ≈ 1200 MB → ≈ 1050 MB; thời gian vẽ một khung hình không đổi (cùng 963 421 điểm lưới). Ảnh chụp khung 3D của 3 trang trùng từng điểm ảnh với cách cũ, ở tư thế 0, tư thế gập và qua 6 lần đổi theme sáng / tối, nền một màu / chuyển màu.
- **Phần còn lại không giảm được bằng mã của phần mềm:**
  - nạp thư viện pyvista / VTK / matplotlib ≈ 2,3 s;
  - khởi tạo OpenGL của card đồ hoạ cho khung 3D đầu tiên ≈ 1 s;
  - lần vẽ đầu của mỗi khung 3D (đưa lưới lên card đồ hoạ) ≈ 0,7 s.
- **Mỗi chu kỳ 20 ms khi nhấn giữ nút:** phần tính toán chỉ mất 3 – 7 ms (va chạm ≈ 2,5 ms, bước động học ngược ≈ 2,4 ms). Phần còn lại là vẽ khung 3D trên card đồ hoạ. Phần tính giữ nguyên để không đụng tới logic an toàn.

## 9. Cài đặt và đóng gói

**Chạy từ mã nguồn** (đã kiểm tra trên Windows 10, Python 3.13):

```bash
pip install -r requirements.txt
python robot_studio.py
```

**Chạy bản đóng gói**: giải nén file `.zip` rồi mở `Robot_Simulation\Robot_Simulation.exe`; không cần cài Python. Phải giải nén **trước** khi chạy, và copy **cả thư mục** `Robot_Simulation` (gồm `_internal`), không chỉ file `.exe`. Windows hiện "Windows protected your PC" thì bấm **More info → Run anyway**.

**Đóng gói để gửi cho người khác** (trong thư mục dự án):

```bash
pip install -r requirements.txt pyinstaller
python tools/build_release.py              # build + kiểm tra tài nguyên + nén
python tools/build_release.py --no-build   # chỉ nén lại bản đã build
```

Kết quả: `release/Robot_Simulation_<ngày>.zip` (khoảng 160 MB; thư mục build khoảng 440 MB). Lệnh dừng và báo nếu bản build thiếu ngôn ngữ, theme, STL hoặc cấu hình. Danh sách file STL cần có được **đọc từ tên các khâu trong `config/robot_config.xml`** (thuộc tính `name` của `<Link>`, không phân biệt hoa thường), nên đổi mô hình hay đổi tên file STL chỉ cần sửa file config; khâu nào thiếu file thì báo ngay trước khi build. Bảng DH được lập lại như khi mở phần mềm nếu `robot_config.xml` đã đổi; lệnh chỉ dừng khi `config/dh_table.xml` là bảng sửa tay lệch mô hình CAD. `Robot_Simulation.spec` khai báo sẵn `assets/` và `config/` (trong bản đóng gói nằm ở `_internal/`), bỏ các phần thư viện không dùng (Qt QML/Web/Designer, module VTK đọc định dạng khoa học, VR/XR, VTK-m).

> Không gửi thư mục `dist` qua Git: `.gitignore` bỏ qua `dist/`, nên `_internal/assets` và `_internal/config` không lên GitHub – exe khi đó hiện tên khoá (`app.title`, `nav.move`…) và màn hình 3D màu hồng tím. Hãy gửi file `.zip` hoặc đăng ở mục **Releases**.

## 10. Cấu hình robot và dữ liệu người dùng

**`config/robot_config.xml`** – mỗi khâu khai báo trục khớp, giới hạn và vị trí gốc khâu tại tư thế 0:

```xml
<Link id="4" name="LINK2" axis="y" min="-90" max="135">
    <AbsolutePosition x="0.00" y="-50.76" z="75.5" />
</Link>
```

`axis`: trục khớp (`x`, `y`, `z`); `min`, `max`: giới hạn (độ, mm với ray); `AbsolutePosition`: vị trí gốc khâu (mm) ở tư thế 0, cũng là một điểm trên trục quay của khớp; `name`: file STL trong `assets/STL/`, xuất với gốc toạ độ đặt tại gốc khâu. Mô hình 3D, va chạm, giới hạn khớp và tầm với đọc thẳng từ file này.

**Sửa `robot_config.xml` thì các thông số liên quan tự cập nhật khi mở lại phần mềm** – không cần chạy công cụ nào:

| Thông số | Cách cập nhật |
|---|---|
| Bảng DH (`config/dh_table.xml`): động học thuận / ngược, TCP, Jacobian | Tự lập lại nếu gốc khâu, trục khớp hoặc tên khâu đổi; bảng cũ chép sang `config/dh_table.xml.bak`, nhật ký báo độ lệch của bảng cũ |
| Mô hình 3D (file STL theo `name`), vị trí đặt các khâu | Đọc lại |
| Giới hạn khớp: thanh trượt, ◄ ►, Auto, Home, Zero, Step Mode, chương trình, lệnh xuống robot thật | Đọc lại |
| Giới hạn ray GX đặt ở trang Setting | Bị kẹp vào hành trình mới. Nếu trước đó để **Toàn hành trình** thì theo luôn hành trình mới |
| Mô hình va chạm, tầm với | Dựng lại theo STL và bảng DH mới |

Sửa file **khi phần mềm đang mở** thì nhật ký báo *"robot_config.xml vừa thay đổi – khởi động lại phần mềm để áp dụng"*: các trang đã dựng theo cấu hình cũ nên phải mở lại. Tỉ số truyền, mốc 0 và gán động cơ nằm ở `config/motor_config.json`, không phụ thuộc file này.

**Đối chiếu trục khớp với file STL** (chỉ để tham khảo, không sửa file nào):

```bash
python tools/make_dh_table.py --stl
```

Công cụ ước lượng trục mỗi khớp quay là trục chung của các mặt trụ đồng trục quanh khớp trên lưới STL (khớp đường tròn qua các đỉnh lưới; chỉ nhận mặt trụ có đỉnh lệch đường tròn ≤ 0,03 mm, phủ cung ≥ 120°), rồi in độ lệch so với `AbsolutePosition`. Số trong `robot_config.xml` luôn là số người thiết kế nhập từ CAD; công cụ không ghi đè.

**`config/dh_table.xml`** – bảng Denavit–Hartenberg chuẩn mà phần mềm dùng để tính **động học thuận** (TCP, khung 3D, va chạm, Jacobian, động học ngược):

```xml
<Base x="0" y="0" z="28.5" rx="-90" ry="0" rz="0" />
<Joint id="2" name="GX" link="BASE" type="prismatic" theta="0" d="0" a="0" alpha="90" />
<Joint id="3" name="J1" link="LINK1" type="revolute" theta="180" d="47" a="0" alpha="90" />
…
<Tool x="0" y="0" z="0" rx="0" ry="180" rz="0" />
```

`A_i = Rz(θ_i)·Tz(d_i)·Tx(a_i)·Rx(α_i)`, `T_TCP = T_base·A_1…A_7·T_tool`. Khớp quay: `θ_i = q_i + theta`; khớp tịnh tiến GX: `d_i = q_GX + d` (mm, độ). `Base` / `Tool`: x y z (mm) và rx ry rz (°, thứ tự Rz·Ry·Rx). File được lập tự động từ `robot_config.xml`; thuộc tính `source_hash` của `<DHTable>` là dấu của phần hình học (gốc khâu, trục khớp, tên khâu) trong `robot_config.xml` đã dùng. Khi mở phần mềm:

- **Chưa có file / file lỗi** → lập từ `robot_config.xml` (file lỗi chép sang `.bak`).
- **`robot_config.xml` đã đổi** (dấu khác) **và bảng lệch mô hình CAD** quá 0,01 mm / 0,01° → lập lại, bảng cũ chép sang `dh_table.xml.bak`.
- **Dấu trùng nhưng bảng lệch** → đây là bảng **sửa tay**: giữ nguyên và **cảnh báo** (robot 3D, TCP có thể lệch). Muốn sửa tay thì giữ nguyên `source_hash`; muốn lập lại thì xoá file.
- **Không ghi được file** (thư mục chỉ đọc) → lần chạy đó dùng bảng lập từ `robot_config.xml` trong bộ nhớ và ghi log.

`python tools/make_dh_table.py` lập ngay mà không cần mở phần mềm; `--check` chỉ kiểm tra, không ghi.

**`config/motor_config.json`** – gán khớp ↔ động cơ, mốc 0 và mục `motion` ([mục 7](#7-chạy-robot-thật)).

**Dữ liệu người dùng**

| Dữ liệu | Vị trí mặc định |
|---|---|
| File log | `Documents\RobotStudio_Logs\robot_log_YYYY-MM-DD.txt` (đổi bằng "Chọn nơi lưu…") |
| Chương trình | `Documents\RobotStudio_Programs\*.json` |
| Cài đặt: ngôn ngữ, theme, màu chủ đạo, màu khâu và nền khung 3D (`view3d/*`), thư mục / bật tắt log, điểm Home, bước Step Mode, giới hạn và tuỳ chọn ray GX, Auto đi thẳng, cổng COM / baud, tự kết nối khi mở phần mềm (`robot/auto_connect`), % tốc độ (`ui/speed_pct`), chống va chạm, tab Setting đang mở, bố cục các vùng (`layout/*`), tư thế robot thật lần cuối (`robot/last_joints`), tổng thời gian hoạt động | Registry `HKEY_CURRENT_USER\Software\TruongXuanDu\RobotStudio` |

## 11. Cấu trúc mã nguồn

```
DATN_TRUONGXUANDU/
├── robot_studio.py      Điểm khởi chạy: cửa sổ chính
├── core/                Nền tảng dùng chung (đường dẫn, log, ngôn ngữ, theme, cài đặt)
├── kinematics/          Mô hình robot và thuật toán: động học, giới hạn khớp, va chạm, hồ sơ vận tốc
├── hardware/            Robot thật: 7 động cơ RobStride qua USB-CAN
├── ui/
│   ├── pages/           Các trang Home, Move, Program, Setting
│   └── widgets/         Thành phần giao diện dùng lại
├── config/              Cấu hình robot, bảng DH và động cơ (sửa được)
├── assets/              Mô hình 3D, ngôn ngữ, theme, logo
├── tools/               Công cụ dòng lệnh
└── docs/                Tài liệu và ảnh minh hoạ
```

`ui` dùng `kinematics`, `hardware`, `core`; `kinematics` và `hardware` không import `ui`, nên phần tính toán chạy được cả khi không mở giao diện.

| File | Nội dung |
|---|---|
| `robot_studio.py` | Cửa sổ chính (mở phóng to đầy màn hình): thanh điều hướng, đồng hồ, tốc độ %, nút ▶, dừng khẩn cấp, đồng bộ tư thế giữa các trang, điều phối cập nhật điểm / hiệu chỉnh mốc 0, tự kết nối lúc mở, hỏi giữ / ngắt lực khi thoát |
| `core/app_paths.py` | `resource_path`: tìm file trong `config/`, `assets/` đúng cả khi chạy từ `.exe` |
| `core/app_logger.py` | Log theo ngày, nhớ thư mục lưu, gom thao tác nhấn giữ, bắt lỗi (luồng giao diện, luồng nền, cảnh báo Qt) |
| `core/i18n.py` | Đa ngôn ngữ: `tr("khoá")`, tên khớp GX / J1 … J6 |
| `core/theme.py` | Theme: bảng màu, họ màu từ màu chủ đạo, stylesheet |
| `core/view_style.py` | Màu từng khâu của mô hình 3D và nền khung 3D (theo giao diện / một màu / chuyển màu), lưu và báo thay đổi cho các khung 3D |
| `core/user_settings.py` | Lưu / đọc điểm Home, thời gian hoạt động, bước Step Mode, cổng COM, tự kết nối, ray GX, tab Setting đang mở, bố cục, tư thế lần cuối |
| `kinematics/robot_model.py` | Đọc `robot_config.xml`, `dh_table.xml`, ma trận xoay cơ bản, đọc STL (1 lần, dùng chung giữa các luồng), lưới vẽ có pháp tuyến dùng chung cho 3 khung 3D, nạp trước song song |
| `kinematics/control_robot.py` | Động học thuận, Jacobian, động học ngược 7 trục, điều khiển thời gian thực, quỹ đạo |
| `kinematics/motion_profile.py` | Bộ nội suy đồng bộ 7 khớp (robot thật), tăng / giảm tốc khi nhấn giữ |
| `kinematics/joint_limits.py` | Giới hạn khớp dùng chung (vật lý + ray GX người dùng đặt) |
| `kinematics/collision.py` | Kiểm tra va chạm (tư thế, đường đi), khóa / mở khóa |
| `hardware/robot_link.py` | Mô phỏng / robot thật: kết nối có xác nhận, luồng điều khiển 7 động cơ, giám sát, thả động cơ (lực giữ riêng từng khớp), hiệu chỉnh mốc 0, đọc encoder không cấp lực |
| `hardware/motor_config.py` | Đọc / kiểm tra `motor_config.json`, đổi đơn vị encoder ↔ khớp (chiều quay `direction` 1 / 0 + `encoder_positive`), chọn số vòng, ghi mốc 0 / chiều quay, đọc / ghi lực giữ khi thả từng khớp (`parse_release_hold`, `save_release_hold`), đổi file kiểu cũ sang kiểu mới |
| `hardware/robstride_driver_v0.py` | Driver RobStride RS00 / EL05 của nhóm động cơ (GUI V29, giữ nguyên) |
| `ui/view3d.py` | Khung 3D dùng chung: dựng cảnh, vẽ robot (lưới vẽ dùng chung), thanh camera, màu khâu và nền theo `core/view_style.py`, tô màu khâu va chạm / hiệu chỉnh |
| `ui/pages/home_page.py` | Trang Home |
| `ui/pages/move_page.py` | Trang Move: Basic / Step Mode, TCP, khớp, Home, Zero, Auto, di chuyển TCP, thả động cơ, cập nhật điểm, hiệu chỉnh mốc 0 |
| `ui/pages/program_page.py` | Trang Program: dạy điểm, kéo thả lệnh, chạy mô phỏng / thật, lưu / mở |
| `ui/pages/setting_page.py` | Trang Setting, 5 tab: Chung (ngôn ngữ, giao diện, khung 3D), Robot thật (kết nối, giám sát, chế độ động cơ, lực giữ khi thả từng khớp), Hiệu chỉnh (mốc 0, chiều quay động cơ, tỉ số truyền ray), Chuyển động (giới hạn ray GX, điểm Home), An toàn |
| `ui/widgets/sidebar.py` | Nút điều hướng và nút chạy / tạm dừng (icon vẽ bằng nét) |
| `ui/widgets/jog_panel.py` | Các nút mũi tên X / Y / Z tự vẽ |
| `ui/widgets/log_panel.py` | Khung nhật ký |
| `ui/widgets/splitter.py` | Vùng chia kéo đổi kích thước, nhớ bố cục |
| `tools/kinematics_steps.py` | In từng bước động học thuận (DH, PoE, dạng đóng) / ngược (DLS, giải tích khi cố định ray) |
| `tools/make_dh_table.py` | Lập ngay bảng DH từ `robot_config.xml` (phần mềm cũng tự lập lại khi mở), ghi `config/dh_table.xml` (`--check`: chỉ kiểm tra; `--stl`: đối chiếu trục khớp quay với file STL, chỉ báo, không sửa file) |
| `tools/robstride_check.py` | Tìm / đổi CAN ID, bảng encoder, đặt mốc 0 (không bật lực) |
| `tools/check_lang.py` | Kiểm tra file ngôn ngữ |
| `tools/build_release.py` | Build `.exe`, kiểm tra tài nguyên, nén `release/*.zip` |
| `tools/make_icon.py` | Tạo `assets/logo.ico` từ `assets/Logo.png` |
| `docs/Dong_hoc_thuan_nguoc_7_truc.docx` | Phụ lục tính toán: động học thuận theo bảng DH, Jacobian, động học ngược DLS trên Jacobian có trọng số, điều khiển thời gian thực, nội suy; ví dụ tính bằng số từng bước và kết quả kiểm tra |
| `docs/Bao_cao_do_an_tot_nghiep.docx` | Khóa luận tốt nghiệp, định dạng theo lớp LaTeX [uet-graduation-latex](https://github.com/leduyquang753/uet-graduation-latex) (mẫu ĐH Công nghệ – ĐHQGHN) dựng lại trong Word: bìa và phụ bìa khung đôi, tóm tắt / lời cảm ơn / lời cam đoan, mục lục, danh sách hình / bảng / từ viết tắt, 5 chương, phương trình Word đánh số liên tục, tài liệu tham khảo theo ngôn ngữ, ảnh giao diện hiện tại |
| `docs/So_sanh_DH_va_CAD_PoE.docx` | So sánh động học thuận DH và chuỗi biến đổi CAD (PoE), bảng DH và kiểm chứng bằng số |
| `docs/robstride_7_motor.md` | Hướng dẫn 7 động cơ RobStride, danh sách kiểm tra |
| `docs/so_do_khoi_tong_the.drawio` | Sơ đồ khối tổng thể dự án (mở bằng draw.io / diagrams.net): 6 khối chính → module → chức năng |

## 12. Hướng phát triển

- Chạy thử 7 động cơ trên robot thật, tinh chỉnh gia tốc và ngưỡng lệch bám (mục `motion`); vẽ bóng mờ tư thế thực tế (encoder) chồng lên mô hình 3D.
- Sửa 3 chỗ làm rung mà mô phỏng phát hiện ([mục 7.3](#73-khi-đang-chạy), bảng chọn chế độ):
  - chỉ chốt lệnh đúng đích khi đích đã đứng yên;
  - nội suy theo thời gian thực của từng chu kỳ;
  - gọi `gc.freeze()` sau khi khởi động.

  Sau đó dùng CSP `loc_kp` 4 – 6.
- Cho tốc độ trần của robot thật nhân theo % khi đích nhảy xa (nhập số…); khi đó có thể mở lại thanh trượt cho robot thật.
- Thả động cơ có giảm chấn (chế độ MIT kp = 0, kd nhỏ) để khớp không rơi tự do khi kéo tay.
- Thêm lệnh vào/ra số (I/O), cung tròn (MoveC); nhập trực tiếp hướng RX, RY, RZ.
- Mở rộng chống va chạm ra **môi trường** (bàn, đồ gá, phôi từ file STL) và kiểm tra cả quỹ đạo chương trình trước khi chạy; phát hiện va chạm thật bằng dòng điện / mô-men động cơ.

## Tác giả

**Trương Xuân Du** – Đồ án tốt nghiệp · GitHub: [@VitaminDuuu](https://github.com/VitaminDuuu)
