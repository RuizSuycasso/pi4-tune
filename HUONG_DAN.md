# Hướng dẫn: trạm tự động tuning PID trên Raspberry Pi 4 bằng kích thích Offboard

Mã nằm trên GitHub tại https://github.com/RuizSuycasso/pi4-tune. Tài liệu đi theo đúng thứ tự công việc:

| Phần | Làm ở đâu | Nội dung |
|---|---|---|
| A | Windows | Đẩy mã lên GitHub, tuỳ chọn xem thử giao diện |
| B | Pi 4 | Chuẩn bị Pi, lấy mã, kiểm tra rồi cài thư viện |
| C | Pi 4 + mạch bay | Bật UART, nối dây, cấu hình PX4, kiểm tra kết nối |
| D | Pi 4 | Cho trạm tự chạy khi cấp nguồn, phát WiFi |
| E | Bãi bay | **Bắt buộc trước chuyến bay kích thích đầu tiên** |
| F | Bãi bay | Quy trình một buổi bay tuning |
| G | Cả hai | Cập nhật mã, xử lý sự cố |

Quy ước: mỗi bước cài đặt đều có lệnh **kiểm tra trước**. Chỉ chạy lệnh cài khi kiểm tra báo chưa có.

## Hệ thống làm gì

```
Phi công: arm, cất cánh ở Position, lên độ cao an toàn ──► PX4 ──ghi uORB──► ULog trên thẻ SD
          tự gạt công tắc sang Offboard                      ▲ │
                                                 góc đặt chirp │ │ TELEM2 (UART, MAVLink)
                                                             │ ▼
                                   Raspberry Pi 4 (trên UAV)
     chờ đủ điều kiện → phát chirp 1 trục → xin trở về Position → (trục tiếp theo)
     → sau khi disarm: tải ULog → nhận dạng + tối ưu → chờ xác nhận → ghi gains
                                             │ WiFi do Pi phát
                                             ▼
                        Laptop / điện thoại: http://10.42.0.1:8080
```

- **Phi công vẫn làm chủ chuyến bay.** Pi không bao giờ arm, cất cánh, hạ cánh hay tự vào Offboard. Phi công tự gạt sang Offboard khi giao diện báo *SẴN SÀNG*, và gạt về để lấy lại quyền bất cứ lúc nào.
- Trong Offboard, Pi phát **góc đặt** (`SET_ATTITUDE_TARGET`): một sóng chirp biên độ nhỏ (mặc định 2°) quét tần số tăng dần trên roll **hoặc** pitch. Bộ điều khiển tư thế của PX4 vẫn giữ máy bay. Xong một trục, Pi xin PX4 trở về chế độ trước (Position). Mỗi lần gạt Offboard chỉ chạy một trục.
- Góc đặt do Pi phát là tín hiệu ngoại sinh, nên dùng được làm biến công cụ để nhận dạng vòng rate từ dữ liệu vòng kín mà không bị lệch (`tune/freq_id.py`).
- **Mất Pi hoặc Pi treo**: không còn setpoint, sau `COM_OF_LOSS_T` PX4 tự chuyển sang chế độ theo `COM_OBL_RC_ACT` (đặt Position). Mất WiFi không ảnh hưởng: Pi vẫn tự làm việc.
- Tải log, đọc/ghi tham số chỉ chạy khi UAV **đã disarm**. Gains chỉ được ghi khi bạn bấm nút và xác nhận, từng trục một.
- Offboard theo góc **không giữ vị trí**: trong lúc chirp máy có thể trôi theo gió. Cần bãi trống.

| File | Vai trò |
|---|---|
| [pymavlink_raspi/connection.py](pymavlink_raspi/connection.py) | Kết nối MAVLink qua UART, telemetry, đọc/ghi tham số |
| [pymavlink_raspi/excite.py](pymavlink_raspi/excite.py) | Kích thích chirp qua Offboard: điều kiện sẵn sàng, phát góc đặt, điều kiện cắt, xin trở về |
| [pymavlink_raspi/log_download.py](pymavlink_raspi/log_download.py) | Liệt kê và tải ULog từ thẻ SD của PX4 |
| [pymavlink_raspi/tuner.py](pymavlink_raspi/tuner.py) | Gọi `tune/pi_tune.py` và đọc kết quả |
| [pymavlink_raspi/gains.py](pymavlink_raspi/gains.py) | Kiểm tra, sao lưu, ghi và hoàn nguyên `MC_*RATE_P/I/D` |
| [pymavlink_raspi/station.py](pymavlink_raspi/station.py) | Điều phối: kích thích → tải log → tính → chờ xác nhận |
| [pymavlink_raspi/main.py](pymavlink_raspi/main.py), [web/index.html](pymavlink_raspi/web/index.html) | Máy chủ web và giao diện |
| [tune/pi_tune.py](tune/pi_tune.py) | Nhận dạng + đề xuất gains từ ULog (chạy được bằng tay) |
| [tune/freq_id.py](tune/freq_id.py) | Nhận dạng miền tần số với biến công cụ là góc đặt |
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
ls -d ~/uav_pi4
```

- In ra đường dẫn (đã clone theo bản hướng dẫn cũ): **không clone lại**, làm theo mục *Cập nhật mã* ở phần G.
- In ra `No such file or directory`: clone mới

  ```bash
  git clone https://github.com/RuizSuycasso/pi4-tune.git ~/uav_pi4
  ```

Kiểm tra đủ file:

```bash
ls ~/uav_pi4/pymavlink_raspi/main.py ~/uav_pi4/pymavlink_raspi/excite.py ~/uav_pi4/tune/pi_tune.py ~/uav_pi4/tune/freq_id.py ~/uav_pi4/tune/px4_hybrid_bo_tune.py
```

Cả năm đường dẫn phải được in ra, không có dòng `No such file`.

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
cd ~/uav_pi4/pymavlink_raspi
python main.py --device udpin:0.0.0.0:14540
```

Phải thấy hai dòng: `Da mo udpin:...` và `Giao dien web: ... pi_tune: /home/<user>/uav_pi4/tune/pi_tune.py`. Nếu thay vào đó là `CANH BAO: khong tim thay tune/pi_tune.py`, kiểm tra lại B3.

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
| `MAV_FWDEXTSP` | `1` | PX4 nhận setpoint ngoài. **Trạm chặn kích thích nếu khác 1** |
| `COM_OF_LOSS_T` | `1.0` | Mất setpoint quá thời gian này (s) thì PX4 failsafe |
| `COM_OBL_RC_ACT` | `0` (Position) | Hành động khi mất Offboard. **Trạm chặn nếu là Terminate/Disarm** |
| `SDLOG_MODE` | `0` (when armed until disarm) | Mỗi chuyến bay một file log |
| `SDLOG_PROFILE` | `25` = *Default set* + *System identification* + *High rate* | Để log có `vehicle_torque_setpoint`, `vehicle_attitude_setpoint` tốc độ cao. **Trạm chặn nếu thiếu** |

3. Khởi động lại mạch lần nữa. Kiểm tra thẻ SD đã cắm trong mạch.

Log 30 hiện có đã đạt `MAV_FWDEXTSP`, `COM_OF_LOSS_T`, `COM_OBL_RC_ACT`, `SDLOG_PROFILE`. Còn **điện áp pin và dao động pitch phải sửa trước** (phần E).

## C4. Kiểm tra kết nối trên bàn

**Tháo cánh quạt.** Cấp nguồn mạch bay và Pi, SSH vào Pi:

```bash
. ~/px4tune/bin/activate
cd ~/uav_pi4/pymavlink_raspi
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
bash ~/uav_pi4/pymavlink_raspi/install_service.sh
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
bash ~/uav_pi4/pymavlink_raspi/setup_hotspot.sh UAV-PI4 "mật-khẩu-ít-nhất-8-ký-tự" bg
```

- Tham số thứ ba là băng tần: `bg` = 2,4 GHz, `a` = 5 GHz. **Nếu tay điều khiển RC chạy 2,4 GHz, hãy dùng `a`** để WiFi của Pi đặt sát bộ thu RC không làm giảm tầm điều khiển.
- Phiên SSH sẽ rớt ngay khi lệnh chạy. Đó là bình thường.

Trên Windows: nối vào WiFi `UAV-PI4`, mở **http://10.42.0.1:8080**. SSH từ giờ dùng `ssh <user>@10.42.0.1`.

- Giao diện không có đăng nhập riêng: mật khẩu WiFi là lớp bảo vệ duy nhất, ai vào được WiFi là bật được kích thích và ghi được gains.
- Ăng-ten liền của Pi cho tầm khoảng vài chục mét. Người cầm máy mặt đất nên đứng gần phi công.

## D3. Kiểm tra toàn bộ

Tắt nguồn hết, cấp nguồn lại UAV, chờ khoảng một phút, nối Windows vào WiFi `UAV-PI4`, mở http://10.42.0.1:8080. Thấy **PX4: đã kết nối** mà không cần gõ lệnh nào là đạt.

---

# Phần E — Bắt buộc trước chuyến bay kích thích đầu tiên

Theo hướng dẫn của tác giả và phân tích log 30 (`log_30_UnknownDate.ulg`, Durandal, airframe 4015). Trạm **tự chặn** kích thích khi gặp hai lỗi E1, E2, nhưng phải sửa tận gốc trên máy bay.

## E1. Sửa dao động pitch ~20 Hz

Log 30 cho thấy pitch dao động liên tục ở 19,6 Hz suốt chuyến bay (gyro dải 10–20 Hz: pitch 29 °/s, roll 3,6 °/s; torque pitch đỉnh tới 0,9; motor chạm 0 khoảng 13–19 % thời gian). Thành phần D chiếm gần hết torque ở tần số này (0,34 so với P 0,06): `MC_PITCHRATE_D = 0.01`, gấp 3,3 lần mặc định PX4 (0.003); D hiệu dụng (K × D) của pitch gấp 4,4 lần roll.

1. Trong QGC đặt `MC_PITCHRATE_D` về khoảng `0.003` (mặc định PX4). Không đổi `IMU_DGYRO_CUTOFF` lên cao hơn.
2. Bay treo ở Position khoảng 30 s, không đánh cần mạnh.
3. Tải log, gửi phân tích lại: mục tiêu là hết đỉnh 20 Hz, gyro pitch dải 10–20 Hz ngang roll (khoảng 4 °/s).

Trạm từ chối cho vào Offboard khi RMS tốc độ góc roll/pitch trong 1 s vượt 17 °/s lúc đang treo (*máy đang dao động*).

## E2. Kiểm tra đo điện áp pin

Log 30 đọc điện áp pin 6S nhảy từ 6,1 V tới 30,1 V giữa các mẫu (đúng phải trong khoảng 19,8–25,2 V), nên PX4 báo xen kẽ *over voltage* và *Emergency battery level* suốt chuyến. Đây là lỗi phần cứng/dây đo hoặc module nguồn:

1. Đo điện áp pin bằng đồng hồ, so với số trong QGC → *Vehicle Setup* → *Power*.
2. Kiểm tra dây và giắc của module nguồn, `BAT1_V_CHANNEL`, rồi hiệu chỉnh `BAT1_V_DIV` trong QGC nếu lệch đều.
3. Cấp nguồn, quan sát điện áp trên giao diện trạm vài phút: phải ổn định.

Trạm từ chối kích thích khi điện áp nằm ngoài số cell × [3,0; 4,35] V (`BAT1_N_CELLS`) hoặc nhảy quá 1,5 V trong 10 s.

## E3. Thử vào/ra Offboard trên mặt đất (ĐÃ THÁO CÁNH)

1. **Tháo hết cánh quạt.** Cấp nguồn, mở giao diện, chờ *PX4: đã kết nối*.
2. Trong mục *Kích thích Offboard*: chọn trục Roll, mức *Thử an toàn*, tích **Thử trên mặt đất (đã tháo cánh)**, sửa *Thời gian* còn 20 s, bấm **Bật**.
3. Arm dưới đất (Position hoặc Stabilized). Ô trạng thái phải chuyển **SẴN SÀNG**.
4. Gạt sang Offboard. Ô trạng thái báo *ĐANG CHIRP*; motor có thể đổi tiếng. Sau 20 s Pi xin trở về chế độ cũ: kiểm tra trên tay điều khiển/QGC rằng chế độ đã đổi lại.
5. Bật lại và thử lần lượt:
   - giữa lúc chirp, **tự gạt công tắc về** Position: nhật ký phải báo `phi_cong_lay_lai`;
   - giữa lúc chirp, bấm **Cắt chirp & trả quyền** trên web: Pi phải xin trở về;
   - giữa lúc chirp, dừng trạm bằng SSH `sudo systemctl stop uav-tune`: sau khoảng `COM_OF_LOSS_T` PX4 phải tự rời Offboard sang Position. Sau đó `sudo systemctl start uav-tune`.
6. Disarm.

Chế độ thử trên mặt đất phát ga = 0 và chỉ chạy khi máy báo đang ở dưới đất; lần thử này không tự tải log.

## E4. Kiểm tra tầm RC

Range check dưới đất với Pi đang bật và phát WiFi.

---

# Phần F — Quy trình một buổi bay tuning

1. Cấp nguồn UAV. Nối máy mặt đất vào WiFi của Pi, mở giao diện, chờ **PX4: đã kết nối**. Bảng *Tham số PX4* không có dòng đỏ.
2. Phi công arm, cất cánh ở **Position**, lên độ cao an toàn, xa vật cản, treo ổn định.
3. Người cầm máy mặt đất: trong mục *Kích thích Offboard* chọn trục (mặc định Roll rồi Pitch) và mức, bấm **Bật – chờ Offboard**.
4. Khi ô trạng thái xanh **SẴN SÀNG – phi công gạt sang Offboard (trục ROLL)**: phi công gạt sang Offboard. Pi chirp khoảng 40–45 s. Phi công không đánh cần, sẵn sàng gạt về nếu thấy bất thường.
5. Xong, Pi tự xin trở về Position. Ô trạng thái chuyển sang chờ trục PITCH; khi lại **SẴN SÀNG**, phi công gạt Offboard lần nữa.
6. Hạ cánh, **disarm**. Sau 5 s Pi tự tải log (có thanh tiến độ) và chạy `pi_tune.py --offboard` cho các trục đã chirp **trọn vẹn**. Trục bị cắt giữa chừng không được tính tự động.
7. Bảng **Kết quả tuning**:
   - `ĐỀ XUẤT`: mọi cổng bắt buộc đạt và tối ưu cải thiện > 5 % chi phí xấu nhất với Ms mạnh ≤ 2.
   - `KHÔNG ĐỀ XUẤT`: có cổng bắt buộc (chữ đỏ) không đạt, hoặc không tìm được gains tốt hơn rõ rệt.
8. Với trục có đề xuất: bấm **Ghi vào PX4** → xác nhận. Ghi **một trục**, bay thử ở độ cao an toàn, ổn rồi mới ghi trục tiếp theo. Rung hoặc mất ổn định: hạ cánh, disarm, bấm **Hoàn nguyên**.

## Tăng dần mức kích thích

| Mức | Chirp | Dùng khi |
|---|---|---|
| Thử an toàn | 2°, 0,3 → 4 Hz, quét log, 40 s, 2 lượt | Các chuyến đầu: kiểm tra máy giữ được, không bị cắt |
| Nhận dạng | 2°, 0,3 → 6 Hz, quét log, 45 s, 2 lượt | Để có đề xuất: kích thích phải tới ≥ 5 Hz mới qua cổng nhận dạng |
| Tần số cao | 2°, 1 → 15 Hz, quét tuyến tính, 60 s, 2 lượt | Chỉ sau khi 4 và 6 Hz đã ổn. Trần cứng 20 Hz, 8° |

Pi phát góc đặt ở 10 × f1 (50–200 Hz). Dòng `nhip_phat` trong nhật ký cho biết tần số phát thực tế trên Pi.

## Pi tự cắt chirp khi

Dao động trục kích thích (RMS 0,5 s) > 46 °/s · nghiêng > 20° · tốc độ góc > 2 rad/s · lệch độ cao > 2 m · trôi ngang > 10 m · mất vị trí > 1 s · bấm **Cắt chirp & trả quyền**. Khi cắt, Pi giữ thăng bằng và xin trở về chế độ trước; sau 10 s chưa về được thì ngừng phát để PX4 tự failsafe. Mất ATTITUDE > 0,3 s, mất heartbeat hoặc disarm: ngừng phát ngay.

## Các cổng chất lượng với log Offboard

Đều **bắt buộc**: đủ đoạn phổ mỗi nửa log, dải kích thích tới ≥ 5 Hz, coherence công cụ ≥ 0,3, hệ số b tái lập giữa hai nửa log (≤ 25 %) và khớp toàn log, sai số khớp, b không chạm cận, đủ bin tần số, dấu và độ lớn hệ số b hợp lý, baseline đang bay phải ổn định theo mô hình (Ms ≤ 3), và log Offboard ≥ 30 s. Các cổng còn lại chỉ là cảnh báo.

Với log bay tay (`pi_tune.py` không có `--offboard`, chỉ chạy bằng tay) chỉ `du_dai>=30s` là bắt buộc. Trên log 30, chế độ này đề xuất **tăng** D pitch lên gấp 3 trong khi D đang là nguyên nhân dao động: không dùng đề xuất từ log bay tay để ghi lên máy.

## Hệ số MC_*RATE_K

PX4 nhân `MC_*RATE_K` vào P, I, D (máy hiện có K ≈ 0,76–0,79). `pi_tune.py` mô phỏng bằng gains hiệu dụng K × P/I/D, rồi đổi đề xuất về tham số P/I/D để ghi thẳng vào PX4 với K giữ nguyên.

## Các lớp an toàn khi ghi gains

- Từ chối khi đang arm, mất heartbeat, hoặc kích thích đang bật.
- Chỉ ghi trục có kết luận `de_xuat`.
- Gains trên PX4 phải còn khớp (±2 %) với gains lúc bay log.
- Gains mới phải nằm trong khoảng ¼ đến 4 lần gains hiện tại.
- Gains cũ được lưu ra `data/backups/` trước khi ghi; ghi dở dang thì tự trả lại giá trị cũ.

Dữ liệu nằm ở `~/uav_pi4/pymavlink_raspi/data/`: `logs/` (ULog), `out/` (kết quả tính), `backups/` (gains cũ), `chirp/` (nhật ký từng lần kích thích).

---

# Phần G — Cập nhật và xử lý sự cố

## Cập nhật mã về sau

Trên Windows: `git push` (phần A). Trên Pi (cần internet: cắm dây LAN, hoặc tạm xoá hotspot bằng `sudo nmcli connection delete uav-hotspot`, xong thì tạo lại theo D2):

```bash
cd ~/uav_pi4
git pull
ls tune/pi_tune.py pymavlink_raspi/excite.py      # kiểm tra đã có cấu trúc mới
sudo systemctl restart uav-tune
```

Thư mục `data/` không nằm trong git nên log, kết quả và sao lưu gains trên Pi không bị ảnh hưởng. Bản cũ dùng `dist/pi4_bundle/`; sau `git pull` thư mục đó bị xoá và trạm dùng `tune/`.

## Xử lý sự cố

| Hiện tượng | Kiểm tra |
|---|---|
| `Khong mo duoc /dev/serial0: Permission denied` | Chưa vào nhóm `dialout` hoặc chưa khởi động lại (C1) |
| Mở được cổng nhưng không có heartbeat | TX/RX nối ngược; `SER_TEL2_BAUD` khác `--baud`; `MAV_1_CONFIG` chưa là TELEM 2; `/dev/serial0` chưa trỏ tới `ttyAMA0` |
| `could not open port` khi chạy tay | Dịch vụ `uav-tune` đang giữ cổng: `sudo systemctl stop uav-tune` |
| `PX4 khong tra loi yeu cau danh sach log` | Thẻ SD chưa cắm hoặc lỗi; `MAV_1_MODE` chưa là Onboard |
| `CANH BAO: khong tim thay tune/pi_tune.py` | Mã chưa cập nhật đủ (B3, G), hoặc chỉ đường dẫn bằng `--tune-script` |
| Mãi không *SẴN SÀNG* | Đọc lý do trong ô trạng thái: chưa ở trên không, không phải Position/Altitude, ga chưa ổn định, máy đang dao động (E1), điện áp pin (E2), cấu hình PX4 (C3), không có `LOCAL_POSITION_NED` (chờ GPS) |
| Gạt Offboard nhưng PX4 từ chối | Ô trạng thái chưa SẴN SÀNG nên Pi chưa phát setpoint; hoặc `MAV_FWDEXTSP` ≠ 1 |
| Chirp bị cắt `dao_dong` / `nghieng` / `toc_do_goc` | Giảm biên độ hoặc f1; xem lại gains (E1) |
| Chirp bị cắt `lech_do_cao` / `troi_ngang` | Gió mạnh; chọn lúc lặng gió, bãi rộng |
| Log không có `vehicle_torque_setpoint` | `SDLOG_PROFILE` chưa đúng (C3) |
| Cổng `dai_kich_thich_toi>=5Hz` không đạt | Bay mức *Nhận dạng* (f1 = 6 Hz) thay cho *Thử an toàn* |
| Cổng coherence / `b_tai_lap_2_nua` không đạt | Kích thích yếu hoặc nhiễu: thử lại lúc lặng gió, tăng biên độ lên 3° khi máy đã ổn |
| `nhip_phat` thấp hơn tần số đặt nhiều | Pi quá tải; giảm f1 |
| Không thấy WiFi `UAV-PI4` | Chưa đặt mã quốc gia WiFi; thử băng `bg` thay cho `a` |
| Tải log quá chậm | Rút thẻ SD, chép file `.ulg` vào `~/uav_pi4/pymavlink_raspi/data/logs/` rồi bấm *Tính lại* |

## Đã kiểm và chưa kiểm

- **Đã chạy trên Windows** với một PX4 giả lập qua UDP (chỉ giả giao thức, không mô phỏng vật lý): chirp roll rồi pitch với hai lần gạt Offboard, xin trở về Position, tự tải log và tính sau khi disarm; chặn khi dao động 20 Hz, khi điện áp pin nhảy, khi `SDLOG_PROFILE` sai; phi công lấy lại quyền giữa chừng; cắt bằng nút trên web; thử trên mặt đất; phát đạt 150 Hz ở f1 = 15 Hz.
- `pi_tune.py` đã chạy trên log 30 (bay tay) và trên một log SITL có Offboard (không phải chirp, bị chặn đúng ở các cổng bắt buộc).
- Tác giả đã thử phần chirp trên PX4 SITL (SIH): chạy trọn roll và pitch, tự cắt khi nghiêng quá ngưỡng, phi công lấy lại quyền giữa chừng.
- **Chưa chạy** trên Pi thật, mạch PX4 thật, UART thật, hay một log chirp thật. Chưa thử: mất dữ liệu thật, cắt do lệch độ cao hoặc trôi ngang trên máy thật. Tốc độ tải log, tần số phát thực tế và thời gian tính trên Pi chưa đo. Nếu một bước cho kết quả khác mô tả, dừng ở bước đó thay vì làm tiếp.
