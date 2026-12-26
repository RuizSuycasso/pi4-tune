# Hướng dẫn: trạm tự động tuning PID trên Raspberry Pi 4 (phi công kích thích)

Mã nằm trên GitHub tại https://github.com/RuizSuycasso/pi4-tune. Tài liệu đi theo đúng thứ tự công việc:

| Phần | Làm ở đâu | Nội dung |
|---|---|---|
| A | Windows | Đẩy mã lên GitHub, tuỳ chọn xem thử giao diện |
| B | Pi 4 | Chuẩn bị Pi, lấy mã, kiểm tra rồi cài thư viện |
| C | Pi 4 + mạch bay | Bật UART, nối dây, cấu hình PX4, kiểm tra kết nối |
| D | Pi 4 | Cho trạm tự chạy khi cấp nguồn, phát WiFi |
| E | Bãi bay | **Nên làm trước chuyến bay lấy log đầu tiên** |
| F | Bãi bay | Quy trình một buổi bay tuning |
| G | Cả hai | Cập nhật mã, xử lý sự cố |

Quy ước: mỗi bước cài đặt đều có lệnh **kiểm tra trước**. Chỉ chạy lệnh cài khi kiểm tra báo chưa có.

## Hệ thống làm gì

```
Phi công: arm, cất cánh, Stabilized/Altitude, ──► PX4 ──ghi uORB──► ULog trên thẻ SD
          đánh cần roll rồi pitch qua lại              │ TELEM2 (UART, MAVLink)
                                                       ▼
                                   Raspberry Pi 4 (trên UAV)
     chỉ theo dõi khi bay → sau khi disarm: tải ULog → nhận dạng + tối ưu
     → luôn có gains đề xuất (kèm cảnh báo) → chờ xác nhận → ghi gains
                                             │ WiFi do Pi phát
                                             ▼
                        Laptop / điện thoại: http://10.42.0.1:8080
```

- **Phi công bay và tự kích thích.** Pi không gửi lệnh điều khiển, không đổi chế độ bay, không arm/disarm.
- Cần điều khiển của phi công (`manual_control_setpoint`) là tín hiệu từ ngoài vòng điều khiển, nên Pi dùng nó làm biến công cụ để nhận dạng vòng rate.
- **Mọi cổng chất lượng chỉ là cảnh báo.** Trục nào tính được đều có gains đề xuất, kèm danh sách điểm không đạt. Chỉ khi log thiếu dữ liệu đến mức không tính được (ví dụ không có `vehicle_torque_setpoint`) thì trục đó báo LỖI.
- Tải log, đọc/ghi tham số chỉ chạy khi UAV **đã disarm**. Gains chỉ được ghi khi bạn bấm nút và xác nhận, từng trục một. Đề xuất có cảnh báo phải xác nhận hai lần.

| File | Vai trò |
|---|---|
| [pymavlink_raspi/connection.py](pymavlink_raspi/connection.py) | Kết nối MAVLink qua UART, telemetry, đọc/ghi tham số |
| [pymavlink_raspi/log_download.py](pymavlink_raspi/log_download.py) | Liệt kê và tải ULog từ thẻ SD của PX4 |
| [pymavlink_raspi/tuner.py](pymavlink_raspi/tuner.py) | Gọi `tune/pi_tune.py` và đọc kết quả |
| [pymavlink_raspi/gains.py](pymavlink_raspi/gains.py) | Kiểm tra, sao lưu, ghi và hoàn nguyên `MC_*RATE_P/I/D` |
| [pymavlink_raspi/station.py](pymavlink_raspi/station.py) | Điều phối: disarm → tải log → tính → chờ xác nhận |
| [pymavlink_raspi/main.py](pymavlink_raspi/main.py), [web/index.html](pymavlink_raspi/web/index.html) | Máy chủ web và giao diện |
| [tune/pi_tune.py](tune/pi_tune.py) | Nhận dạng + đề xuất gains từ ULog (chạy được bằng tay) |
| [tune/px4_hybrid_bo_tune.py](tune/px4_hybrid_bo_tune.py) | Mô hình, mô phỏng vòng rate kiểu PX4, tối ưu ES có ràng buộc Ms |

---

# Phần A — Trên Windows

Sau mỗi lần sửa mã, đẩy lên GitHub để Pi lấy về (xem phần G):

```powershell
cd C:\Users\Admin\Downloads\pi4
git status
git push
```

## (Tuỳ chọn) Xem thử giao diện ngay trên Windows

```powershell
cd C:\Users\Admin\Downloads\pi4
python -c "import pymavlink; print('pymavlink da co')"
```

Chỉ khi báo `ModuleNotFoundError` mới cài: `python -m pip install pymavlink`. Sau đó:

```powershell
python pymavlink_raspi\main.py --device udpin:0.0.0.0:14540
```

Mở http://localhost:8080. Không có PX4 nên giao diện báo *Chờ kết nối PX4*, điều đó là bình thường. Dừng bằng `Ctrl+C`.

---

# Phần B — Trên Raspberry Pi 4

## B1. Chuẩn bị Pi và đăng nhập

Nếu Pi chưa có hệ điều hành: dùng **Raspberry Pi Imager** trên Windows ghi *Raspberry Pi OS (64-bit)* (bản Bookworm trở lên) vào thẻ nhớ. Trong phần cài đặt nâng cao của Imager hãy đặt tên người dùng, mật khẩu, WiFi nhà bạn, mã quốc gia WiFi và bật SSH.

Cắm thẻ, cấp nguồn, chờ khoảng một phút. Từ PowerShell trên Windows:

```powershell
ssh <user>@raspberrypi.local
```

Nếu không tìm thấy tên `raspberrypi.local`, xem địa chỉ IP của Pi trong trang quản lý router rồi dùng `ssh <user>@<ip>`.

**Từ đây tới hết phần D, mọi lệnh chạy trong phiên SSH trên Pi.**

```bash
grep VERSION_CODENAME /etc/os-release      # mong đợi: bookworm hoặc mới hơn
ping -c 2 github.com                       # phải có trả lời
```

## B2. Kiểm tra git

```bash
git --version
```

Chỉ khi báo `command not found`: `sudo apt update && sudo apt install -y git`.

## B3. Lấy mã

Kiểm tra đã clone trước đây chưa:

```bash
ls -d ~/pi4-tune
```

- In ra đường dẫn (đã clone theo bản hướng dẫn cũ): **không clone lại**, làm theo mục *Cập nhật mã* ở phần G.
- In ra `No such file or directory`: clone mới

  ```bash
  git clone https://github.com/RuizSuycasso/pi4-tune.git ~/pi4-tune
  ```

Kiểm tra đủ file:

```bash
ls ~/pi4-tune/pymavlink_raspi/main.py ~/pi4-tune/tune/pi_tune.py ~/pi4-tune/tune/px4_hybrid_bo_tune.py
```

Cả ba đường dẫn phải được in ra, không có dòng `No such file`.

## B4. Kiểm tra Python

```bash
python3 --version
```

Cần 3.9 trở lên (Bookworm có sẵn 3.11). Nếu không có lệnh: `sudo apt install -y python3`.

## B5. Kiểm tra các thư viện tính toán của hệ thống

```bash
for m in numpy scipy sklearn; do
  python3 -c "import $m" 2>/dev/null && echo "$m: da co" || echo "$m: CHUA CO"
done
```

Chỉ cài gói tương ứng với dòng báo `CHUA CO` (chạy `sudo apt update` trước nếu phải cài):

| Báo thiếu | Lệnh cài |
|---|---|
| `numpy` | `sudo apt install -y python3-numpy` |
| `scipy` | `sudo apt install -y python3-scipy` |
| `sklearn` | `sudo apt install -y python3-sklearn` |

Dùng `apt` cho ba gói này vì chúng có sẵn bản biên dịch cho Pi; cài bằng `pip` sẽ rất lâu.

## B6. Kiểm tra và tạo môi trường ảo

```bash
python3 -m venv --help >/dev/null 2>&1 && echo "venv: da co" || echo "venv: CHUA CO"
[ -x ~/px4tune/bin/python ] && echo "moi truong: da co" || echo "moi truong: CHUA CO"
```

Chỉ khi `venv: CHUA CO`: `sudo apt install -y python3-venv`. Chỉ khi `moi truong: CHUA CO`:

```bash
python3 -m venv --system-site-packages ~/px4tune
```

Kích hoạt (làm lại mỗi lần mở phiên SSH mới nếu muốn chạy tay):

```bash
. ~/px4tune/bin/activate
```

## B7. Kiểm tra và cài thư viện Python còn thiếu

Với môi trường đang kích hoạt:

```bash
for m in numpy scipy sklearn pyulog pymavlink serial; do
  python -c "import $m" 2>/dev/null && echo "$m: da co" || echo "$m: CHUA CO"
done
```

`numpy`, `scipy`, `sklearn` phải báo `da co` (nếu không, quay lại B5 và B6). Với ba dòng còn lại, chỉ cài cái báo `CHUA CO`:

| Báo thiếu | Lệnh cài |
|---|---|
| `pyulog` | `pip install pyulog` |
| `pymavlink` | `pip install pymavlink` |
| `serial` | `pip install pyserial` |

Chạy lại vòng kiểm tra; cả sáu dòng phải báo `da co`.

## B8. Kiểm tra trạm chạy được (chưa cần nối mạch bay)

```bash
cd ~/pi4-tune/pymavlink_raspi
python main.py --device udpin:0.0.0.0:14540
```

Phải thấy hai dòng: `Da mo udpin:...` và `Giao dien web: ... pi_tune: /home/<user>/pi4-tune/tune/pi_tune.py`. Nếu thay vào đó là `CANH BAO: khong tim thay tune/pi_tune.py`, kiểm tra lại B3.

Trên Windows mở http://raspberrypi.local:8080 (hoặc `http://<ip>:8080`). Thấy giao diện với trạng thái *Chờ kết nối PX4* là đạt. Dừng bằng `Ctrl+C`.

---

# Phần C — Nối Pi với mạch điều khiển bay

## C1. Bật UART phần cứng trên Pi

Kiểm tra trạng thái hiện tại:

```bash
ls -l /dev/serial0
grep -nE "^(enable_uart|dtoverlay=disable-bt)" /boot/firmware/config.txt
grep -o "console=serial0[^ ]*" /boot/firmware/cmdline.txt
```

Trạng thái đạt là: `/dev/serial0 -> ttyAMA0`, lệnh `grep` thứ nhất in ra cả hai dòng `enable_uart=1` và `dtoverlay=disable-bt`, lệnh `grep` thứ hai không in gì. Nếu đã đạt, sang C2. Nếu chưa:

1. `sudo raspi-config` → *Interface Options* → *Serial Port* → *login shell over serial*: **No** → *serial port hardware*: **Yes** → *Finish*.
2. Chỉ thêm dòng nào mà `grep` ở trên **chưa** in ra:

   ```bash
   echo "enable_uart=1" | sudo tee -a /boot/firmware/config.txt
   echo "dtoverlay=disable-bt" | sudo tee -a /boot/firmware/config.txt
   ```

   `disable-bt` trả UART PL011 về chân GPIO14/15 (mini-UART không ổn định ở 921600). WiFi không bị ảnh hưởng.
3. `sudo systemctl disable hciuart` (báo không tồn tại thì bỏ qua).

Kiểm tra quyền dùng cổng serial:

```bash
groups | grep -q dialout && echo "dialout: da co" || echo "dialout: CHUA CO"
```

Chỉ khi `CHUA CO`: `sudo usermod -aG dialout $USER`. Khởi động lại (`sudo reboot`), SSH vào lại và chạy lại ba lệnh kiểm tra ở đầu mục.

## C2. Nối dây

**Tắt nguồn cả Pi và mạch bay trước khi nối.** Dùng cổng **TELEM2** (JST-GH 6 chân theo chuẩn Pixhawk; đối chiếu sơ đồ chân của đúng mạch bạn dùng):

| TELEM2 | Pi 4 (header 40 chân) |
|---|---|
| Chân 2 – TX | Chân 10 – GPIO15 (RXD) |
| Chân 3 – RX | Chân 8 – GPIO14 (TXD) |
| Chân 6 – GND | Chân 6 – GND |
| Chân 1 – VCC 5 V | **Không nối** |

- TX nối RX, RX nối TX. Mức logic hai bên đều 3,3 V.
- Cấp nguồn cho Pi bằng BEC riêng 5 V / ≥ 3 A từ pin; cổng TELEM không đủ dòng cho Pi.
- Dây ngắn, đi xa dây động lực và ESC.

## C3. Cấu hình PX4

Nối mạch bay với máy tính qua USB, mở QGroundControl → *Vehicle Setup* → *Parameters*:

1. Đặt `MAV_1_CONFIG` = `TELEM 2`, rồi **khởi động lại mạch** (các tham số `MAV_1_*` khác chỉ hiện sau khi khởi động lại).
2. Đặt tiếp:

| Tham số | Giá trị | Ghi chú |
|---|---|---|
| `MAV_1_MODE` | `Onboard` | |
| `SER_TEL2_BAUD` | `921600` | Phải trùng `--baud` trên Pi |
| `MAV_1_RATE` | `80000` | Byte/s tối đa, quyết định tốc độ tải log. Giá trị gợi ý, chưa đo trên phần cứng |
| `SDLOG_MODE` | `0` (when armed until disarm) | Mỗi chuyến bay một file log |
| `SDLOG_PROFILE` | `25` = *Default set* + *System identification* + *High rate* | Để log có `vehicle_torque_setpoint` tốc độ cao. **Thiếu thì không tính được** |

3. Khởi động lại mạch lần nữa. Kiểm tra thẻ SD đã cắm trong mạch.

Log 30 hiện có đã đạt `SDLOG_PROFILE`. Còn **dao động pitch và điện áp pin nên sửa trước** (phần E).

Trong QGC → *Flight Modes*, gán sẵn **Stabilized** hoặc **Altitude** cho một vị trí công tắc trên tay RC.

## C4. Kiểm tra kết nối trên bàn

**Tháo cánh quạt.** Cấp nguồn mạch bay và Pi, SSH vào Pi:

```bash
. ~/px4tune/bin/activate
cd ~/pi4-tune/pymavlink_raspi
python main.py
```

Mong đợi lần lượt `Da mo /dev/serial0 @ 921600`, `Co heartbeat tu autopilot (sysid 1)`, `The SD cua PX4 co N log`.

Mở giao diện trên Windows: phải thấy **PX4: đã kết nối**, góc roll/pitch đổi theo khi nghiêng UAV, bảng *Tham số PX4* có giá trị và **không có dòng đỏ**. Dừng bằng `Ctrl+C`. Nếu không có dòng heartbeat, xem phần G.

---

# Phần D — Tự chạy và kết nối không dây

Làm D1 trước, D2 sau cùng: khi Pi phát WiFi nó **mất internet**, nên mọi việc cần mạng phải xong trước D2.

## D1. Cho trạm tự chạy khi cấp nguồn

```bash
systemctl is-enabled uav-tune 2>/dev/null || echo "CHUA CAI"
```

Chỉ khi in `CHUA CAI`:

```bash
bash ~/pi4-tune/pymavlink_raspi/install_service.sh
```

(Tham số tuỳ chọn theo thứ tự: cổng UART, baud, đường dẫn python; mặc định `/dev/serial0 921600 ~/px4tune/bin/python`.)

```bash
systemctl is-active uav-tune          # mong đợi: active
journalctl -u uav-tune -n 20          # phải thấy dòng heartbeat như ở C4
```

Khi dịch vụ đang chạy, đừng chạy `python main.py` bằng tay (hai tiến trình tranh cổng serial). Muốn chạy tay thì `sudo systemctl stop uav-tune` trước.

## D2. Pi phát WiFi

```bash
nmcli -v
sudo raspi-config nonint get_wifi_country
nmcli -t -f NAME connection show | grep -x uav-hotspot || echo "CHUA CO"
```

Nếu lệnh thứ hai không in ra mã nước: `sudo raspi-config` → *Localisation Options* → *WLAN Country*. Chỉ khi lệnh thứ ba in `CHUA CO`:

```bash
bash ~/pi4-tune/pymavlink_raspi/setup_hotspot.sh UAV-PI4 "mật-khẩu-ít-nhất-8-ký-tự" bg
```

- Tham số thứ ba là băng tần: `bg` = 2,4 GHz, `a` = 5 GHz. **Nếu tay điều khiển RC chạy 2,4 GHz, hãy dùng `a`** để WiFi của Pi đặt sát bộ thu RC không làm giảm tầm điều khiển.
- Phiên SSH sẽ rớt ngay khi lệnh chạy. Đó là bình thường.

Trên Windows: nối vào WiFi `UAV-PI4`, mở **http://10.42.0.1:8080**. SSH từ giờ dùng `ssh <user>@10.42.0.1`.

- Giao diện không có đăng nhập riêng: mật khẩu WiFi là lớp bảo vệ duy nhất, ai vào được WiFi là ghi được gains.
- Ăng-ten liền của Pi cho tầm khoảng vài chục mét. Người cầm máy mặt đất nên đứng gần phi công.

## D3. Kiểm tra toàn bộ

Tắt nguồn hết, cấp nguồn lại UAV, chờ khoảng một phút, nối Windows vào WiFi `UAV-PI4`, mở http://10.42.0.1:8080. Thấy **PX4: đã kết nối** mà không cần gõ lệnh nào là đạt.

---

# Phần E — Nên làm trước chuyến bay lấy log đầu tiên

Theo phân tích log 30 (`log_30_UnknownDate.ulg`, Durandal, airframe 4015). Trạm vẫn tính và đề xuất kể cả khi chưa sửa, nhưng log bay lúc máy đang dao động sẽ cho mô hình sai và đề xuất kém tin cậy.

## E1. Sửa dao động pitch ~20 Hz

Log 30 cho thấy pitch dao động liên tục ở 19,6 Hz suốt chuyến bay (gyro dải 10–20 Hz: pitch 29 °/s, roll 3,6 °/s; motor chạm 0 khoảng 13–19 % thời gian). Thành phần D chiếm gần hết torque ở tần số này: `MC_PITCHRATE_D = 0.01`, gấp 3,3 lần mặc định PX4 (0.003).

1. Trong QGC đặt `MC_PITCHRATE_P = 0.15`, `MC_PITCHRATE_I = 0.2`, `MC_PITCHRATE_D = 0.003`.
2. Bay treo khoảng 30 s, không đánh cần mạnh.
3. Tải log, gửi phân tích lại: mục tiêu là hết đỉnh 20 Hz, gyro pitch dải 10–20 Hz ngang roll (khoảng 4 °/s).

## E2. Kiểm tra đo điện áp pin

Log 30 đọc điện áp pin 6S nhảy từ 6,1 V tới 30,1 V giữa các mẫu (đúng phải trong khoảng 19,8–25,2 V), nên PX4 báo xen kẽ *over voltage* và *Emergency battery level* suốt chuyến. Failsafe pin có thể kích hoạt bất ngờ khi đang bay:

1. Đo điện áp pin bằng đồng hồ, so với số trong QGC → *Vehicle Setup* → *Power*.
2. Kiểm tra dây và giắc của module nguồn, `BAT1_V_CHANNEL`, rồi hiệu chỉnh `BAT1_V_DIV` trong QGC nếu lệch đều.
3. Cấp nguồn, quan sát điện áp trên giao diện trạm vài phút: phải ổn định.

## E3. Kiểm tra tầm RC

Range check dưới đất với Pi đang bật và phát WiFi.

---

# Phần F — Quy trình một buổi bay tuning

1. Cấp nguồn UAV. Nối máy mặt đất vào WiFi của Pi, mở giao diện, chờ **PX4: đã kết nối**. Bảng *Tham số PX4* không có dòng đỏ.
2. Phi công arm, cất cánh, lên độ cao an toàn, xa vật cản, chuyển sang **Stabilized** hoặc **Altitude**, treo ổn định vài giây.
3. **Roll:** đánh cần roll qua lại quanh tâm, biên độ nhỏ (máy nghiêng khoảng 5–10°), bắt đầu chậm rồi nhanh dần, liên tục 30–60 s. Không đánh cần trục khác. Thấy máy rung hoặc lắc bất thường thì dừng, treo lại cho ổn định.
4. Treo ổn định vài giây, rồi làm tương tự với cần **pitch**.
5. Hạ cánh, **disarm**. Nếu chuyến bay dài từ 30 s (`--min-flight`), sau 5 s Pi tự tải log (có thanh tiến độ) và chạy `pi_tune.py` cho các trục đã chọn ở mục *Trạng thái*. Chuyến ngắn hơn thì bấm **Tải log mới nhất & tính**.
6. Bảng **Kết quả tuning**: mỗi trục tính được đều có **ĐỀ XUẤT**.
   - `ĐỀ XUẤT`: mọi cổng đạt, tối ưu cải thiện > 5 % chi phí xấu nhất với Ms mạnh ≤ 2.
   - `ĐỀ XUẤT (có cảnh báo)`: có cổng chất lượng không đạt, hoặc tối ưu cải thiện ít / Ms vượt 2. Danh sách cảnh báo hiện ngay dưới kết luận; ô đỏ *Gains chạm mép vùng tìm kiếm* hoặc *Mô hình kém tin cậy* là dấu hiệu đề xuất dễ sai nhất.
   - `LỖI – không tính được`: log thiếu dữ liệu, xem dòng lỗi.
7. Với trục muốn dùng: bấm **Ghi vào PX4** → xác nhận (đề xuất có cảnh báo hỏi thêm một lần). Ghi **một trục**, bay thử ở độ cao an toàn, ổn rồi mới ghi trục tiếp theo. Rung hoặc mất ổn định: hạ cánh, disarm, bấm **Hoàn nguyên**.

Xem kỹ tỉ lệ mới/cũ của từng hệ số trước khi ghi. Ví dụ trên log 30, đề xuất pitch **tăng D lên 2,5 lần** trong khi D đang là nguyên nhân dao động: đây là lúc nên bỏ qua đề xuất.

## Các cảnh báo thường gặp

| Cảnh báo | Ý nghĩa |
|---|---|
| `du_dai>=30s` | Log ngắn, ít dữ liệu |
| `kich_thich` | Đánh cần quá ít, torque gần như không đổi |
| `cong_cu_manh>=0.05` | Cần điều khiển gần như không giải thích được chuyển động: kích thích yếu hoặc nhiễu lớn |
| `rollout_skill>=0.3` | Mô hình dự đoán kém trên đoạn dữ liệu kiểm tra |
| `dau_he_so_b>0`, `b_khong_trieu_tieu` | Hệ số khuếch đại của mô hình vô lý |
| `khop_baseline_da_bay` | Mô hình nói gains đang bay không ổn định trong khi máy đã bay được: mô hình sai (hoặc máy đang dao động thật, như log 30) |
| `Tối ưu: cải thiện ... (< 5%)` | Gains mới không tốt hơn rõ rệt theo mô hình |
| `Tối ưu: Ms manh ... > 2` | Biên độ bền thấp theo mô hình |

## Hệ số MC_*RATE_K

PX4 nhân `MC_*RATE_K` vào P, I, D (máy hiện có K ≈ 0,76–0,79). `pi_tune.py` mô phỏng bằng gains hiệu dụng K × P/I/D, rồi đổi đề xuất về tham số P/I/D để ghi thẳng vào PX4 với K giữ nguyên.

## Các lớp an toàn khi ghi gains

- Từ chối khi đang arm hoặc mất heartbeat.
- Gains trên PX4 phải còn khớp (±2 %) với gains lúc bay log.
- Gains mới phải nằm trong khoảng ¼ đến 4 lần gains hiện tại.
- Gains cũ được lưu ra `data/backups/` trước khi ghi; ghi dở dang thì tự trả lại giá trị cũ.

Dữ liệu nằm ở `~/pi4-tune/pymavlink_raspi/data/`: `logs/` (ULog), `out/` (kết quả tính), `backups/` (gains cũ).

---

# Phần G — Cập nhật và xử lý sự cố

## Cập nhật mã về sau

Trên Windows: `git push` (phần A). Trên Pi (cần internet: cắm dây LAN, hoặc tạm xoá hotspot bằng `sudo nmcli connection delete uav-hotspot`, xong thì tạo lại theo D2):

```bash
cd ~/pi4-tune
git pull
ls tune/pi_tune.py tune/px4_hybrid_bo_tune.py      # kiểm tra đã có cấu trúc mới
sudo systemctl restart uav-tune
```

Thư mục `data/` không nằm trong git nên log, kết quả và sao lưu gains trên Pi không bị ảnh hưởng.

## Xử lý sự cố

| Hiện tượng | Kiểm tra |
|---|---|
| `Khong mo duoc /dev/serial0: Permission denied` | Chưa vào nhóm `dialout` hoặc chưa khởi động lại (C1) |
| Mở được cổng nhưng không có heartbeat | TX/RX nối ngược; `SER_TEL2_BAUD` khác `--baud`; `MAV_1_CONFIG` chưa là TELEM 2; `/dev/serial0` chưa trỏ tới `ttyAMA0` |
| `could not open port` khi chạy tay | Dịch vụ `uav-tune` đang giữ cổng: `sudo systemctl stop uav-tune` |
| `PX4 khong tra loi yeu cau danh sach log` | Thẻ SD chưa cắm hoặc lỗi; `MAV_1_MODE` chưa là Onboard |
| `CANH BAO: khong tim thay tune/pi_tune.py` | Mã chưa cập nhật đủ (B3, G), hoặc chỉ đường dẫn bằng `--tune-script` |
| Trục báo `LỖI`, log không có `vehicle_torque_setpoint` | `SDLOG_PROFILE` chưa đúng (C3), bay lại |
| Bay xong không tự tải log | Chuyến bay ngắn hơn 30 s, hoặc ô *Tự động* đang tắt: bấm *Tải log mới nhất & tính* |
| Đề xuất nhiều cảnh báo `cong_cu_manh`, `rollout_skill` | Đánh cần rõ hơn, đều hơn, lâu hơn (30–60 s mỗi trục), lúc lặng gió |
| `LOI (ghi_gains): Gains tren PX4 ... khac gains luc bay log` | Gains trên PX4 đã đổi sau khi bay log: bay log mới với gains hiện tại |
| Không thấy WiFi `UAV-PI4` | Chưa đặt mã quốc gia WiFi; thử băng `bg` thay cho `a` |
| Tải log quá chậm | Rút thẻ SD, chép file `.ulg` vào `~/pi4-tune/pymavlink_raspi/data/logs/` rồi bấm *Tính lại* |

## Đã kiểm và chưa kiểm

- `pi_tune.py` đã chạy trên log 30 (bay tay): cả roll và pitch đều có đề xuất kèm cảnh báo.
- Trạm đã chạy trên Windows với một kết nối PX4 giả (không mô phỏng vật lý): tính log cục bộ, ghi gains có cảnh báo, sao lưu, không tự tải log khi chuyến bay ngắn; trang web hiển thị đúng.
- Trạm (bản có Offboard trước đó) đã chạy trên Pi thật với PX4 thật qua UART: heartbeat, đọc tham số, đọc danh sách log.
- **Chưa chạy** bản này trên Pi thật, chưa thử với một log có phi công đánh cần kích thích đúng cách, chưa bay thử gains đề xuất nào. Nếu một bước cho kết quả khác mô tả, dừng ở bước đó thay vì làm tiếp.
