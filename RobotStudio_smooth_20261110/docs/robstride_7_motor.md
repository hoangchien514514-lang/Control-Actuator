# Điều khiển 7 động cơ RobStride – chọn đúng thứ tự và đồng bộ encoder

Hướng dẫn nối phần mềm Robot Studio với 7 động cơ RobStride (RS00 / EL05). Phần mềm điều khiển **trực tiếp bằng Python** qua bộ chuyển USB-CAN, không có vi điều khiển ở giữa, dùng driver [`hardware/robstride_driver_v0.py`](../hardware/robstride_driver_v0.py) của nhóm động cơ (repo [Control-Actuator](https://github.com/hoangchien514514-lang/Control-Actuator)).

## 1. Sơ đồ kết nối

```
PC (Robot Studio) ──USB── bộ chuyển USB-CAN (lệnh AT, 921600 baud) ──CAN H/L── GX ── J1 ── … ── J6
                                                                    [120 Ω]                  [120 Ω]
```

- **Một** bộ chuyển USB-CAN, **một** cổng COM cho cả 7 động cơ. Các động cơ mắc nối tiếp trên cùng một bus CAN, mỗi đầu bus có điện trở 120 Ω.
- Phần mềm phân biệt động cơ **chỉ bằng CAN ID**. Thứ tự cắm dây trên bus không quan trọng; thứ tự khớp do file [`config/motor_config.json`](../config/motor_config.json) quyết định.
- Hai động cơ trùng CAN ID sẽ cùng trả lời một địa chỉ, làm loạn cả bus.

## 2. Quy ước: CAN ID = số thứ tự khớp

| Khớp phần mềm | Bộ phận | Trục (mô hình 3D) | CAN ID | Dòng động cơ (đã xác nhận, GUI V29) |
|---|---|---|---|---|
| GX | Ray tịnh tiến | Y (mm) | 1 | EL05 |
| J1 | Xoay bệ | Z | 2 | RS00 |
| J2 | Vai | Y | 3 | RS00 |
| J3 | Khuỷu | Y | 4 | EL05 |
| J4 | Cổ tay 1 | Y | 5 | EL05 |
| J5 | Cổ tay 2 | Z | 6 | EL05 |
| J6 | Mặt bích | Y | 7 | RS00 |

Quy ước này giúp nhìn CAN ID là biết khớp. Dòng động cơ theo cấu hình nhóm động cơ đã xác nhận (`motor_config_gui.json` trong repo Control-Actuator, GUI V29). Nếu lắp khác (ví dụ khớp vai dùng EL05), chỉ cần sửa `profile` trong `config/motor_config.json`.

## 3. Gán CAN ID cho từng động cơ (làm 1 lần khi lắp)

Tắt phần mềm Robot Studio trước khi dùng công cụ, vì hai chương trình không thể dùng chung một cổng COM.

1. **Chỉ cắm 1 động cơ** lên bus, cấp nguồn.
2. Tìm CAN ID hiện tại của động cơ đó (động cơ mới thường ở ID 1):
   ```
   python tools/robstride_check.py --port COM5 --scan
   ```
3. Đổi sang số của khớp sẽ lắp, ví dụ động cơ này lắp ở khớp vai J2:
   ```
   python tools/robstride_check.py --port COM5 --set-id 1 3
   ```
   Công cụ từ chối đổi nếu ID mới đã có thiết bị khác trả lời.
4. **Dán nhãn "J2 – ID 3"** lên động cơ và dây.
5. Lặp lại cho từng động cơ. Cuối cùng cắm cả 7 động cơ rồi chạy `--scan`: phải thấy đủ ID 1…7, không thiếu, không thừa.

## 4. Khai báo trong `config/motor_config.json`

```json
"encoder_positive": "ccw",
"joints": {
  "J2": {"can_id": 3, "profile": "RS00", "direction": 1, "ratio": 1.0, "zero_deg": 0.0},
  ...
}
```

| Trường | Ý nghĩa |
|---|---|
| `can_id` | CAN ID của động cơ lắp ở khớp này |
| `profile` | `RS00` hoặc `EL05`: dòng động cơ thật (quyết định dải tốc độ, mô-men) |
| `direction` | Chiều trục ra động cơ quay khi khớp quay theo **chiều dương của mô hình 3D** (giá trị khớp tăng), **nhìn thẳng vào mặt trục ra** (mặt bích quay) của động cơ: `1` = **thuận chiều kim đồng hồ**, `0` = **ngược chiều kim đồng hồ**. Khớp thật quay ngược mô hình 3D thì đổi `1` ↔ `0` (hoặc bấm ô **Chiều quay** ở trang Setting, mục 5) |
| `encoder_positive` | Một giá trị cho cả file: chiều trục ra quay (nhìn vào mặt trục ra) thì góc encoder RobStride **tăng** – `"ccw"` (mặc định) hoặc `"cw"`. Tài liệu hãng không ghi rõ nên **kiểm tra 1 lần** (mục 5). Đổi bằng ô **Encoder tăng khi trục quay** ở trang Setting: phần mềm đổi luôn mọi `direction` (`1` ↔ `0`) nên robot chạy y như cũ. Sửa tay thì phải tự đổi mọi `direction`, nếu không cả 7 khớp quay ngược |
| `ratio` | Tỉ số truyền **ngoài** giữa trục ra động cơ và khớp (`1` nếu gắn thẳng). Không tính hộp số bên trong động cơ, vì encoder đã đo ở trục ra |
| `mm_per_rev` | Chỉ cho GX (ray): số mm ray đi được khi trục ra động cơ quay 1 vòng (bước vít me, hoặc chu vi puly đai) |
| `zero_deg` | Góc encoder (độ) khi khớp ở vị trí 0 của mô hình. Đặt bằng công cụ, xem mục 6 |

Công thức đổi mà phần mềm dùng (góc encoder tính ở trục ra động cơ, đơn vị độ):

```
khớp quay : góc_encoder = zero_deg + s × ratio × góc_khớp
ray GX    : góc_encoder = zero_deg + s × (mm_khớp × 360 / mm_per_rev)
s = (+1 nếu direction = 1, −1 nếu 0) × (+1 nếu encoder_positive = "cw", −1 nếu "ccw")
```

Đổi `direction` không làm sai mốc 0: `zero_deg` là góc encoder khi khớp ở vị trí 0, không phụ thuộc chiều quay.

File kiểu cũ (chưa có `encoder_positive`, `direction` = `1` / `-1` chính là `s`) vẫn đọc được và chạy y như trước. Bấm ô **Chiều quay** hoặc đổi ô **Encoder tăng khi trục quay** lần đầu thì file tự chuyển sang kiểu mới, giữ nguyên chiều chạy của các khớp khác.

Phần mềm kiểm tra file khi kết nối: thiếu khớp, `can_id` trùng nhau, `profile`, `direction` hoặc `encoder_positive` sai đều bị báo lỗi ngay và không mở cổng.

## 5. Kiểm tra thứ tự và chiều quay (không cấp lực)

Mục tiêu: **xoay khớp nào thì đúng dòng khớp đó thay đổi, và đổi đúng dấu.**

**Cách nhanh nhất (trong phần mềm)**: trang **Setting → tab Hiệu chỉnh → Đọc encoder (không cấp lực)**. Mô hình 3D (trang Move) chạy theo robot thật; bảng có thêm cột **Chiều quay (direction)** (bấm để đổi `1` ↔ `0`, lưu ngay vào file) và **Đang quay** (chiều trục động cơ đang quay khi xoay tay, nhìn vào mặt trục ra):

1. **Kiểm tra `encoder_positive` (1 lần)**: xoay tay trục **một** động cơ theo **chiều kim đồng hồ**, nhìn thẳng vào mặt trục ra – cột **Đang quay** phải hiện **↻ thuận KĐH**. Nếu hiện ↺ ngược KĐH thì đổi ô **Encoder tăng khi trục quay** (chỉ đổi nhãn, robot chạy như cũ).
2. **Kiểm tra từng khớp**: xoay tay khớp nào thì phải thấy **đúng khớp đó** trên mô hình quay **cùng chiều**. Quay ngược chiều → bấm ô **Chiều quay** của khớp đó; mô hình đổi chiều ngay, robot thật dùng chiều mới từ lần kết nối sau. Ô bị khoá khi đang kết nối robot thật (động cơ giữ lực).

Hoặc dùng công cụ dòng lệnh:

1. Mở phần mềm ở chế độ **Mô phỏng**, trang Move. Bấm ► của J2 vài lần và **nhớ chiều** khớp vai trên mô hình 3D quay khi tăng góc. Làm tương tự cho cả 7 khớp; với GX, ► là ray đi theo chiều +Y.
2. Tắt phần mềm, chạy bảng đọc encoder (động cơ không có lực, xoay được bằng tay):
   ```
   python tools/robstride_check.py --port COM5 --read
   ```
3. Xoay **từng khớp** của robot thật bằng tay theo đúng chiều đã nhớ ở bước 1:
   - **Dòng khác** với khớp đang xoay thay đổi → sai `can_id`, đổi lại cho đúng.
   - Đúng dòng nhưng giá trị **giảm** → đổi `direction` của khớp đó (`1` ↔ `0`).
   - Đúng dòng, đúng dấu nhưng thay đổi nhiều hoặc ít hơn thực tế → sai `ratio` (hoặc `mm_per_rev` với GX – đo lại ở trang Setting → tab **Hiệu chỉnh** → thẻ **Tỉ số truyền ray GX** → **Đo thực tế…**: cho ray chạy một quãng, đo bằng thước, phần mềm tự tính và lưu).

## 6. Đặt mốc 0 – đồng bộ encoder với mô hình

**Trong phần mềm (khuyên dùng)**: trang **Setting → Hiệu chỉnh góc 0**. Bấm **Đặt 0** (1 khớp) hoặc **Đặt tất cả về 0**: phần mềm kết nối (giữ lực tại chỗ, kể cả khi mốc cũ sai làm khớp ngoài giới hạn) và mở trang Move với mô hình ở tư thế 0 – đứng thẳng. Dùng nút ◄ ► của khớp đó (hoặc Thả động cơ để xoay tay) đưa robot thật về đúng tư thế như mô hình rồi bấm **OK** – vị trí encoder lúc đó thành mốc 0 (`zero_deg`). Nút **Đọc encoder (không cấp lực)** dùng để kiểm tra chiều quay.

**Bằng công cụ dòng lệnh**:

1. Đưa robot thật về **đúng tư thế 0 của mô hình 3D**: mọi khớp quay bằng 0, ray GX ở đầu ray (0 mm).
2. Chạy:
   ```
   python tools/robstride_check.py --port COM5 --set-zero
   ```
   Công cụ đọc encoder của cả 7 động cơ, cho xem trước rồi ghi vào `zero_deg`. Cách này **không ghi gì vào bộ nhớ của động cơ**.
3. Chạy lại `--read`: mọi khớp phải xấp xỉ 0. Xoay thử từng khớp một góc đo được (ví dụ 90°) và so với giá trị hiển thị.

Lưu ý:
- Không trộn với nút **"Đặt góc 0 cơ học"** (`set_zero`) trong phần mềm của nhóm động cơ. Nút đó đổi mốc ngay trong động cơ; nếu lỡ bấm thì phải làm lại bước 2.
- **Sau khi tắt / bật nguồn**, động cơ RobStride chỉ nhớ góc trong 1 vòng trục ra (0 … 360°, tài liệu giao thức của hãng), số vòng bị mất: J1 ở −30° sẽ báo 330°. Phần mềm (lúc kết nối và trong thẻ Hiệu chỉnh góc 0) tự chọn số vòng để giá trị khớp nằm trong giới hạn và dịch mốc 0 của lần kết nối đó theo – không sửa `zero_deg`, robot không quay thêm vòng nào. Ray GX (4 vòng động cơ) và J6 (±360°) có nhiều vị trí khả dĩ: phần mềm chọn vị trí gần lần chạy trước nhất (lưu mỗi 5 giây khi chạy robot thật) và ghi nhật ký nhắc kiểm tra nếu không chắc. Ray bị đẩy đi khi tắt nguồn thì đưa về 0 và **Đặt 0** lại cho GX. Công cụ `--read` vẫn hiện góc thô, chưa chọn số vòng.

## 7. Phần mềm điều khiển và đọc encoder đồng bộ thế nào

Ở trang **Setting → Kết nối robot thật**, chọn cổng COM của bộ chuyển USB-CAN, baud **921600**, rồi bấm **Kết nối**.

**Khi kết nối** (mất vài giây, chạy ở luồng riêng nên giao diện không bị treo; dòng trạng thái hiện bước đang làm):
1. Mở cổng COM. Không mở được → báo *"không mở được cổng COMx: …"* (sai cổng, cổng đang bị chương trình khác dùng).
2. Chờ bộ chuyển sẵn sàng 0,4 s sau `AT+AT`, rồi đọc encoder của cả 7 động cơ (thanh ghi `mechPos 0x7019`); mỗi lần chờ 100 ms, hỏi lại tối đa 6 lần, quét lại riêng các động cơ còn thiếu. Thiếu động cơ nào thì báo đúng khớp và CAN ID, ví dụ *"không thấy động cơ J6 (CAN ID 7)"*.
3. Đổi encoder sang giá trị khớp theo `config/motor_config.json` và **kiểm tra trong giới hạn khớp** (`config/robot_config.xml`, dung sai 5° / 5 mm). Ngoài giới hạn thường là do sai `can_id`, `direction` hoặc `zero_deg`, nên phần mềm **từ chối bật lực**.
4. **Kiểm tra động cơ còn giữ lực từ trước**: với từng động cơ, ghi `loc_ref` = vị trí vừa đọc (Type 18 – vô hại: đang có lực thì giữ đúng chỗ đang đứng, đang không lực thì không có tác dụng) và đọc trạng thái chạy (bit 22–23), bit lỗi trong khung Type 2 trả về, rồi đọc `run_mode`. Đang chạy, đúng chế độ đã chọn, không lỗi → **tiếp quản**: bỏ qua STOP / đổi chế độ / ENABLE, chỉ ghi `limit_spd` + `loc_kp` (PP: `vel_max`, `acc_set`), ghi lại `loc_ref` = vị trí hiện tại và đọc lại (MIT: gửi ngay khung giữ tại chỗ). Đang chạy nhưng khác chế độ hoặc có lỗi → báo trong nhật ký và làm như các động cơ khác.
   Các động cơ không tiếp quản: **STOP có xác nhận** (gửi STOP cho tất cả trước, rồi chờ từng động cơ trả trạng thái Reset). STOP này kèm xoá lỗi đã chốt (byte 0 = 1), như GUI V29 và SDK EDULITE_A3.
5. Với từng động cơ: đọc chế độ, chưa phải chế độ đã chọn (`motion.control_mode`, mặc định **CSP**; xem mục 8) thì ghi và **đọc lại** để xác nhận (chỉ đổi chế độ khi đã dừng); đặt giới hạn tốc độ `limit_spd` (PP: `vel_max` và `acc_set`) bằng 1,2 lần tốc độ lệnh tối đa (mục `motion`, mặc định 90 °/s cho khớp quay, 150 mm/s cho ray), đổi sang tốc độ trục động cơ theo `ratio` / `mm_per_rev`, và không vượt giới hạn của dòng động cơ. Hệ số 1,2 giúp động cơ bám kịp lệnh đã được phần mềm nội suy.
6. Đọc vị trí mới, ghi vào `loc_ref` (giữ nguyên chỗ) và **đọc lại** `loc_ref` để xác nhận (lệch ≤ 0,1°) **trước** khi bật lực, rồi **ENABLE có xác nhận** (trạng thái Run, không bit lỗi), sau đó ghi lại `limit_spd` theo trình tự CSP của hãng (ENABLE → `limit_spd` → `loc_ref`).
7. Lấy vị trí đọc được làm tư thế hiện tại ở mọi trang; từ đây mới gửi lệnh.

Bước nào không xác nhận được (sau 8 lần thử, mỗi lần chờ 100 ms): dừng, báo đúng động cơ và bước, gửi STOP cho cả 7 động cơ, đóng cổng, ở lại mô phỏng. Cả quá trình giới hạn 20 giây; bấm **Ngắt kết nối** giữa chừng thì huỷ ngay.

**Khi chạy**: một vòng lặp 20 lần/giây (mỗi 50 ms) chạy ở luồng riêng, không phụ thuộc giao diện. Bộ chuyển USB-CAN cần các khung cách nhau ít nhất **6 ms** (quy tắc của GUI V29, driver tự giãn cách), nên 7 lệnh mất khoảng 42 ms:

```
1. Nội suy lệnh: tiến từ lệnh đang gửi về đích phần mềm vừa tính, 7 khớp đồng bộ,
   giới hạn tốc độ và gia tốc (mục motion) → không giật, không vượt đích
2. Gửi 7 khung loc_ref, mỗi khung cách nhau ≥ 6 ms (kể cả khi đứng yên)
3. Mỗi động cơ tự trả lại 1 khung Type 2: vị trí, tốc độ, mô-men, nhiệt độ, bit lỗi, trạng thái chạy (bit 22–23); khung báo lỗi Type 21 động cơ tự gửi cũng được đọc
   → giải mã ngay trong cùng chu kỳ
4. Khớp cần quay quá ±720° (ngoài dải khung Type 2) → đọc vị trí ở thanh ghi 0x7019
   (mỗi chu kỳ tối đa 1 động cơ, để không làm chậm vòng lặp)
5. Kiểm tra lệch bám, nhiệt độ, mô-men (mục 8)
6. Gửi vị trí thực tế lên giao diện 10 lần/giây, bảng trạng thái 7 động cơ 5 lần/giây
```

- Bộ nội suy chọn vận tốc `v = k·(đích − lệnh)` với cùng một hệ số `k` cho cả 7 khớp (lớn nhất sao cho không khớp nào vượt tốc độ tối đa và vẫn phanh kịp tại đích), rồi giới hạn độ thay đổi vận tốc mỗi chu kỳ theo gia tốc tối đa. Động cơ còn tự giới hạn bằng `limit_spd`.
- Khung Type 2 mã hoá vị trí trong khoảng ±4π rad (±720°) ở trục ra động cơ, độ phân giải khoảng 0,022°. Khớp nào cần quay quá dải này (thường là ray GX, khi `mm_per_rev` nhỏ) sẽ tự chuyển sang đọc thanh ghi `0x7019`, chậm hơn nhưng không bị tràn số. Kiểm tra trong manual động cơ dải vị trí tối đa của `loc_ref` cho khớp ray.
- Động cơ báo **bit lỗi** (quá dòng, quá nhiệt…) trong khung Type 2, mất tín hiệu quá 2 giây, hoặc cổng COM lỗi (ví dụ rút cáp): phần mềm **ngắt lực cả 7 động cơ** (gửi STOP cho tất cả trước, rồi chờ xác nhận từng động cơ), đóng cổng, về mô phỏng và dừng chương trình.
- Bấm **Ngắt kết nối** cũng ngắt lực cả 7 động cơ. **Đóng phần mềm** khi đang kết nối thì phần mềm hỏi **Giữ lực / Ngắt lực / Huỷ**. Giữ lực: các khớp đang thả được bật lực lại, gửi một chu kỳ lệnh giữ tại chỗ (vận tốc 0) rồi thoát vòng lặp **không gửi STOP**, không trả `loc_kp` / `run_mode` – động cơ giữ lệnh cuối (CSP / PP: `loc_ref`; MIT: khung Type 1 cuối) chừng nào còn điện; lần kết nối sau tiếp quản (bước 4). Không thoát kịp trong 3 giây thì STOP như thường. Lúc này không còn phần mềm giám sát nhiệt độ, lỗi, va chạm. Động cơ có tự ngắt khi mất lệnh CAN hay không (thông số thời gian chờ CAN của hãng) chưa xác nhận được – thử trên robot thật trước.
- **Thả động cơ có giữ lực** (`motion.release_hold_pct` của khớp đó > 0, chỉnh riêng từng khớp J1 … J6 ở trang Setting; file ghi `{"J1": %, …, "J6": %}`, kiểu cũ 1 số = mọi khớp như nhau): khớp được thả (trừ ray GX) không STOP mà chạy chế độ MIT (đang chạy chế độ khác thì STOP → `run_mode` 0 → ENABLE, lúc giữ lại STOP → chế độ cũ → ENABLE). Mỗi chu kỳ gửi khung Type 1 với điểm đặt bám vị trí thật trong vùng chết `db = release_hold_pct × mô-men tối đa / mit_kp` (kẹp trong giới hạn khớp), vận tốc đặt 0, `mit_kp`, `mit_kd`: mô-men giữ không quá `release_hold_pct` % mô-men tối đa, đủ đỡ trọng lượng cánh tay; đẩy tay mạnh hơn thì điểm đặt đi theo tay, buông tay khớp đứng lại (lún tối đa `db`). Giữ lại ở chế độ MIT: giữ đúng điểm đặt đang đỡ trọng lực (không lún thêm).
- **Va chạm** (phần mềm phát hiện tư thế mới làm các khâu chạm nhau hoặc chạm sàn / ray, xem README mục 6.8): lệnh đó **không được gửi**, vòng lặp giữ `loc_ref` của cả 7 động cơ ở vị trí an toàn cuối và bỏ qua mọi lệnh mới. Động cơ **vẫn cấp lực, giữ cứng tại chỗ** (không ngắt lực để cánh tay không rơi) cho tới khi bấm **Mở khóa**.

## 8. Giới hạn chuyển động và ngưỡng an toàn (mục `motion`)

Mục `motion` trong `config/motor_config.json` (mục nào bỏ trống thì dùng mặc định):

```json
"motion": {
  "max_speed_deg": 90.0,   "max_speed_mm": 150.0,
  "max_acc_deg": 360.0,    "max_acc_mm": 600.0,
  "follow_error_deg": 10.0, "follow_error_mm": 20.0, "follow_error_time_s": 0.25,
  "temp_warn_c": 60.0,     "temp_stop_c": 75.0,
  "torque_warn_ratio": 0.9,
  "loc_kp": 8.0,           "target_delay_s": 0.05,
  "control_mode": "csp",   "mit_kp": 80.0,          "mit_kd": 2.0
}
```

**Chế độ điều khiển** (`control_mode`, chọn ở trang Setting, tab Robot thật, khi đang mô phỏng, áp dụng ở lần kết nối sau):
- `csp` – Cyclic Synchronous Position (`run_mode` 5), mặc định: mỗi chu kỳ ghi `loc_ref` (`0x7016`); tốc độ trần `limit_spd` (`0x7017`); có ghi `loc_kp` và lệnh đi trước (chống rung, bên dưới).
- `pp` – Profile Position (`run_mode` 1): cũng ghi `loc_ref` mỗi chu kỳ, động cơ tự tạo hồ sơ tăng / giảm tốc với `vel_max` (`0x7024`) và `acc_set` (`0x7025`) = 1,2 × tốc độ / gia tốc tối đa của mục này; không ghi `loc_kp`, không gửi đi trước. Manual chặn lệnh đặt mốc 0 (Type 6) ở chế độ này; phần mềm và `robstride_check.py --set-zero` đặt mốc 0 bằng `zero_deg` trong file (không dùng Type 6) nên không bị ảnh hưởng, và khi ngắt kết nối động cơ được trả về CSP.
- `mit` – Operation control / MIT (`run_mode` 0): mỗi chu kỳ gửi khung **Type 1** (vị trí, vận tốc, `mit_kp` 0 … 500 Nm/rad, `mit_kd` 0 … 5 Nm·s/rad, mô-men bù 0), động cơ trả khung Type 2 như CSP. Vị trí đặt ở giữa chu kỳ 50 ms (`lệnh + vận tốc × 25 ms`), vận tốc đặt = vận tốc lệnh. Ngay sau ENABLE phần mềm gửi khung giữ tại vị trí vừa đọc (MIT vừa bật lực chưa có lệnh thì kp = 0). Khung MIT mã hoá vị trí trong ±720° trục động cơ như khung Type 2, nên khớp nào cần quay quá dải này (ray GX) vẫn chạy CSP và nhật ký báo. MIT không có khâu tích phân: khớp chịu mô-men trọng lực τ võng một góc τ / kp.
- Chế độ vận tốc (2) và dòng / mô-men (3) không dùng cho tay máy: không tự giữ vị trí khi mất lệnh.

Ngắt kết nối: STOP cả 7 động cơ rồi ghi lại `run_mode` = 5 (CSP) cho động cơ đã đổi chế độ (kể cả khớp thả có giữ lực đang chạy MIT tạm). Thoát phần mềm có chọn Giữ lực thì không làm bước này.

**Chống rung** (`loc_kp`, `target_delay_s`): lệnh chỉ gửi 20 lần/giây, nên với hệ số vòng vị trí CSP mặc định của động cơ (~40 /s) động cơ chạy giật theo từng bậc 50 ms. Khi kết nối, phần mềm ghi `loc_kp` (thanh ghi `0x701E`, mặc định 8 /s, đọc lại xác nhận) khi động cơ đang dừng, gửi lệnh đi trước `vận tốc / loc_kp` để bù độ trễ, và nội suy đích từ giao diện theo thời gian: mỗi chu kỳ lấy đích tại (bây giờ − `target_delay_s`) trên chuỗi (thời điểm, đích) đã nhận – vận tốc lệnh đều mà robot vẫn đi đúng quỹ đạo thời gian của mô phỏng (bản trước dùng bộ lọc bậc 1 `target_filter_s` = 0,08 s, làm robot trễ ~0,2 s và về đích muộn ~0,6 s; khoá cũ này không còn được đọc). Ngắt kết nối thì trả lại `loc_kp` ban đầu (GUI nhóm động cơ dùng như cũ). Đặt `loc_kp` = 0 để giữ nguyên giá trị của động cơ. Không ghi được `loc_kp` thì vẫn chạy (không gửi đi trước) và ghi cảnh báo.

| Kiểm tra | Điều kiện | Phần mềm làm gì |
|---|---|---|
| **Lệch bám** | \|encoder − lệnh\| > `follow_error_deg` (`follow_error_mm` với GX) liên tục `follow_error_time_s` | Dừng **tại vị trí thực tế** (không đẩy tiếp về lệnh cũ), giữ lực, khóa; thanh cảnh báo ghi khớp và độ lệch |
| **Nhiệt độ** | ≥ `temp_warn_c` | Ghi cảnh báo vào nhật ký, ô nhiệt độ tô vàng |
| | ≥ `temp_stop_c` | Dừng tại vị trí thực tế, khóa; có nút **Ngắt lực** trên thanh cảnh báo |
| **Mô-men** | ≥ `torque_warn_ratio` × mô-men tối đa của động cơ liên tục 0,5 s | Ghi cảnh báo vào nhật ký |
| **Bit lỗi** Type 2 (bit 16–21) | Thấp áp, quá dòng, quá nhiệt, lỗi encoder từ, kẹt / quá tải, chưa hiệu chỉnh | Ngắt lực cả 7 động cơ, về mô phỏng, báo đúng tên lỗi |
| **Khung báo lỗi** Type 21 | Từ lỗi 32 bit: thêm quá áp, lỗi chip driver, quá dòng pha A/B/C, lỗi nhận dạng phần cứng, lỗi khởi tạo vị trí | Như bit lỗi Type 2; chỉ có cảnh báo quá nhiệt thì ghi nhật ký 1 lần |
| **Trạng thái chạy** Type 2 (bit 22–23) | Khớp đang có lực mà 3 khung liên tiếp báo Reset / hiệu chỉnh (động cơ tự ngắt lực) | Dừng ngay, ngắt lực cả 7 động cơ, báo đúng khớp |
| **Dừng khẩn cấp** | Nút DỪNG KHẨN CẤP hoặc phím Esc | Dừng tại vị trí thực tế, giữ lực, khóa |

- Trong lúc khóa, luồng điều khiển **bỏ qua mọi lệnh mới** (kể cả lệnh đang trên đường tới) cho tới khi người dùng bấm **Mở khóa**.
- Lần chạy đầu nên giảm `max_acc_deg` (ví dụ 180) và theo dõi cột **Lệch bám** ở bảng giám sát (Setting → Kết nối robot thật). Lệch bám bình thường khi chạy nhanh chỉ vài độ; nếu thường xuyên gần 10° thì động cơ bám không kịp – giảm tốc độ / gia tốc hơn là tăng ngưỡng.
- Bảng giám sát ở Setting hiện vị trí, lệch bám, tốc độ, mô-men (Nm và % tối đa), nhiệt độ của 7 động cơ, cập nhật 5 lần/giây.

## 9. Danh sách kiểm tra trước lần chạy đầu tiên

- [ ] `--scan` thấy đủ CAN ID 1…7.
- [ ] `config/motor_config.json`: đúng `profile`, `ratio`, `mm_per_rev` của từng khớp.
- [ ] `--read`: xoay tay từng khớp thì đúng dòng thay đổi, đúng dấu, đúng độ lớn.
- [ ] Hiệu chỉnh góc 0 (Setting → Hiệu chỉnh góc 0, hoặc `--set-zero`) khi robot ở tư thế 0; sau đó mọi khớp ≈ 0 và mô hình 3D trùng tư thế robot.
- [ ] Có **nút dừng khẩn cấp phần cứng** cắt nguồn động cơ (nút DỪNG KHẨN CẤP / phím Esc của phần mềm chỉ là lớp bổ sung).
- [ ] Mục `motion` trong `config/motor_config.json`: giảm `max_speed_deg` / `max_acc_deg` cho lần chạy đầu.
- [ ] Setting → **An toàn – chống va chạm** đang bật; chạy chương trình ở chế độ **Mô phỏng** trước để chắc không có lệnh nào bị báo va chạm.
- [ ] Lần đầu: tốc độ % ở thanh bên để **10–20 %**, robot không mang tải, vùng làm việc không có người.
- [ ] Thử từng khớp bằng **Step Mode** (bước nhỏ, ví dụ 2°) trước khi chạy Auto hoặc chương trình.
