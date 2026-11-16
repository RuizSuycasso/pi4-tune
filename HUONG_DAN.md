# Hướng dẫn: từ thư mục `pi4` trên Windows tới trạm tuning PID chạy trên Raspberry Pi 4

Thư mục này hiện nằm trên máy Windows. Tài liệu đi theo đúng thứ tự công việc:

| Phần | Làm ở đâu | Nội dung |
|---|---|---|
| A | Windows | Kiểm tra, chạy thử giao diện, commit và đẩy lên git |
| B | Pi 4 | Chuẩn bị Pi, `git clone` ra thư mục mới, kiểm tra rồi cài thư viện |
| C | Pi 4 + mạch bay | Bật UART, nối dây, cấu hình PX4, kiểm tra kết nối |
| D | Pi 4 | Cho trạm tự chạy khi cấp nguồn, phát WiFi |
| E | Bãi bay | Quy trình một buổi bay |
| F | Cả hai | Cập nhật mã về sau, xử lý sự cố |

Quy ước: mỗi bước cài đặt đều có lệnh **kiểm tra trước**. Chỉ chạy lệnh cài khi kiểm tra báo chưa có.

Phần nhận dạng + đề xuất gains (`pi_tune.py`) được mô tả ở [README_PI.md](README_PI.md) và giữ nguyên.

## Hệ thống làm gì

```
Phi công (tay điều khiển RC) ──► PX4 ──ghi uORB topic──► ULog trên thẻ SD
                                  │ TELEM2 (UART, MAVLink)
                                  ▼
                        Raspberry Pi 4 (trên UAV)
          theo dõi → tải ULog sau khi disarm → pi_tune.py → chờ xác nhận → ghi gains
                                  │ WiFi do Pi phát
                                  ▼
                 Laptop / điện thoại: http://10.42.0.1:8080
```

- **Pi không điều khiển bay.** Nó không gửi lệnh arm, đổi chế độ hay setpoint. Phi công bay bằng tay điều khiển.
- Pi không đọc uORB trực tiếp được (uORB chỉ tồn tại bên trong PX4). Logger của PX4 ghi các uORB topic vào file ULog trên thẻ SD, sau khi hạ cánh Pi tải file đó về qua MAVLink.
- Mọi thao tác với PX4 (tải log, đọc/ghi tham số) chỉ chạy khi UAV **đã disarm**.
- Gains chỉ được ghi khi bạn bấm nút và xác nhận trên giao diện, từng trục một.
- Mất Pi hoặc mất WiFi không ảnh hưởng tới chuyến bay.

| File trong [pymavlink_raspi/](pymavlink_raspi/) | Vai trò |
|---|---|
| [connection.py](pymavlink_raspi/connection.py) | Kết nối MAVLink qua UART, telemetry, đọc/ghi tham số |
| [log_download.py](pymavlink_raspi/log_download.py) | Liệt kê và tải ULog từ thẻ SD của PX4 |
| [tuner.py](pymavlink_raspi/tuner.py) | Gọi `pi_tune.py` (không sửa) và đọc kết quả |
| [gains.py](pymavlink_raspi/gains.py) | Kiểm tra, sao lưu, ghi và hoàn nguyên `MC_*RATE_P/I/D` |
| [station.py](pymavlink_raspi/station.py) | Điều phối: bay → tải log → tính → chờ xác nhận |
| [main.py](pymavlink_raspi/main.py), [web/index.html](pymavlink_raspi/web/index.html) | Máy chủ web và giao diện |
| [offboard.py](pymavlink_raspi/offboard.py) | Mã bay tự động cũ, **không dùng**. Đừng chạy cùng lúc với trạm |

---

# Phần A — Trên Windows

Mở PowerShell và chuyển vào thư mục dự án:

```powershell
cd C:\Users\Admin\Downloads\pi4
```

## A1. (Tuỳ chọn) Xem thử giao diện ngay trên Windows

Bước này chỉ để bạn nhìn giao diện trước; bỏ qua cũng được.

Kiểm tra Python:

```powershell
python --version
```

Nếu báo lỗi không tìm thấy lệnh, cài Python từ https://www.python.org/downloads/ (tick *Add python.exe to PATH*), rồi mở lại PowerShell.

Kiểm tra pymavlink:

```powershell
python -c "import pymavlink; print('pymavlink da co')"
```

Chỉ khi báo `ModuleNotFoundError` mới cài:

```powershell
python -m pip install pymavlink
```

Chạy trạm (không có PX4 nên sẽ báo chưa kết nối, điều đó là bình thường):

```powershell
python pymavlink_raspi\main.py --device udpin:0.0.0.0:14540
```

Mở trình duyệt vào http://localhost:8080. Dừng bằng `Ctrl+C`. Lần chạy này tạo thư mục `pymavlink_raspi\data\`; nó đã nằm trong `.gitignore` nên không bị đưa lên git.

## A2. Kiểm tra git

```powershell
git --version
```

Nếu báo lỗi không tìm thấy lệnh, cài rồi mở lại PowerShell:

```powershell
winget install --id Git.Git -e
```

Kiểm tra tên và email dùng cho commit:

```powershell
git config --global user.name
git config --global user.email
```

Dòng nào in ra rỗng thì mới đặt:

```powershell
git config --global user.name "Tên của bạn"
git config --global user.email "email-của-bạn"
```

## A3. Tạo kho git cho thư mục (chỉ làm một lần)

Kiểm tra thư mục đã là kho git chưa:

```powershell
git status
```

- Nếu in ra `fatal: not a git repository`: tạo kho.

  ```powershell
  git init -b main
  ```

- Nếu in ra trạng thái file bình thường: kho đã có, bỏ qua lệnh trên.

## A4. Commit

Xem những gì sẽ được đưa vào:

```powershell
git add .
git status
```

Trong danh sách phải có `pymavlink_raspi/...`, `dist/pi4_bundle/...`, `pi_tune.py`, `HUONG_DAN.md`. **Không** được có `pymavlink_raspi/data/` hay `__pycache__`. Thư mục `dist/pi4_bundle/` bắt buộc phải có vì Pi lấy `pi_tune.py` và `px4_hybrid_bo_tune.py` từ đó.

```powershell
git commit -m "Tram tuning PID tren Pi: UART, tai ULog, giao dien web"
```

## A5. Tạo kho trên GitHub và đẩy lên

1. Vào https://github.com/new, đặt tên kho (ví dụ `pi4-tune`). **Không** tick *Add a README*, *.gitignore* hay *license* (kho phải rỗng).
2. Chọn **Public** hoặc **Private**:
   - Public: Pi clone về không cần đăng nhập, nhưng ai cũng xem được mã.
   - Private: Pi cần token để clone (xem bước B4).
3. Sao chép địa chỉ HTTPS của kho, dạng `https://github.com/<tài-khoản>/pi4-tune.git`.

Kiểm tra đã gắn kho từ xa chưa:

```powershell
git remote -v
```

Nếu không in ra gì thì gắn:

```powershell
git remote add origin https://github.com/<tài-khoản>/pi4-tune.git
```

Đẩy lên (lần đầu Windows sẽ mở cửa sổ đăng nhập GitHub):

```powershell
git push -u origin main
```

Mở trang kho trên trình duyệt để chắc chắn file đã lên đủ.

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

Kiểm tra phiên bản hệ điều hành và mạng:

```bash
grep VERSION_CODENAME /etc/os-release      # mong đợi: bookworm hoặc mới hơn
ping -c 2 github.com                       # phải có trả lời
```

## B2. Kiểm tra git trên Pi

```bash
git --version
```

Chỉ khi báo `command not found` mới cài:

```bash
sudo apt update
sudo apt install -y git
```

## B3. Kiểm tra thư mục đích chưa tồn tại

Mã sẽ được clone ra một thư mục **mới** là `~/uav_pi4`. Kiểm tra tên này chưa bị dùng:

```bash
ls -d ~/uav_pi4
```

- In ra `No such file or directory`: tốt, sang B4.
- In ra đường dẫn: thư mục đã có. Đừng clone đè lên; hãy chọn tên khác (ví dụ `~/uav_pi4_v2`) và thay tên đó trong tất cả các lệnh phía sau.

## B4. Clone

```bash
git clone https://github.com/<tài-khoản>/pi4-tune.git ~/uav_pi4
```

Nếu kho là **Private**, git sẽ hỏi tên và mật khẩu. Mật khẩu ở đây là một *personal access token*: tạo tại GitHub → Settings → Developer settings → Personal access tokens → Fine-grained tokens, chỉ cấp quyền *Contents: Read-only* cho đúng kho này. Để Pi nhớ token cho các lần `git pull` sau:

```bash
git config --global credential.helper store
```

Kiểm tra đã đủ file:

```bash
ls ~/uav_pi4/pymavlink_raspi/main.py ~/uav_pi4/dist/pi4_bundle/pi_tune.py ~/uav_pi4/dist/pi4_bundle/px4_hybrid_bo_tune.py
```

Cả ba đường dẫn phải được in ra, không có dòng `No such file`.

## B5. Kiểm tra Python

```bash
python3 --version
```

Cần 3.9 trở lên (Raspberry Pi OS Bookworm có sẵn 3.11). Nếu không có lệnh: `sudo apt install -y python3`.

## B6. Kiểm tra các thư viện tính toán của hệ thống

```bash
for m in numpy scipy sklearn; do
  python3 -c "import $m" 2>/dev/null && echo "$m: da co" || echo "$m: CHUA CO"
done
```

Chỉ cài gói tương ứng với dòng báo `CHUA CO`:

| Báo thiếu | Lệnh cài |
|---|---|
| `numpy` | `sudo apt install -y python3-numpy` |
| `scipy` | `sudo apt install -y python3-scipy` |
| `sklearn` | `sudo apt install -y python3-sklearn` |

Nếu phải cài ít nhất một gói, chạy `sudo apt update` trước. Cài xong chạy lại vòng kiểm tra, cả ba phải báo `da co`.

Dùng `apt` cho ba gói này vì chúng có sẵn bản biên dịch cho Pi; cài bằng `pip` sẽ rất lâu.

## B7. Kiểm tra và tạo môi trường ảo

Kiểm tra mô-đun `venv`:

```bash
python3 -m venv --help >/dev/null 2>&1 && echo "venv: da co" || echo "venv: CHUA CO"
```

Chỉ khi `CHUA CO`:

```bash
sudo apt install -y python3-venv
```

Kiểm tra môi trường `~/px4tune` đã tồn tại chưa:

```bash
[ -x ~/px4tune/bin/python ] && echo "moi truong: da co" || echo "moi truong: CHUA CO"
```

Chỉ khi `CHUA CO` mới tạo (tuỳ chọn `--system-site-packages` để môi trường dùng được numpy/scipy/sklearn vừa kiểm tra ở B6):

```bash
python3 -m venv --system-site-packages ~/px4tune
```

Kích hoạt môi trường (phải làm lại mỗi lần mở phiên SSH mới nếu muốn chạy tay):

```bash
. ~/px4tune/bin/activate
```

Dấu nhắc lệnh sẽ có thêm `(px4tune)` ở đầu.

## B8. Kiểm tra và cài thư viện Python còn thiếu

Với môi trường đang kích hoạt:

```bash
for m in numpy scipy sklearn pyulog pymavlink serial; do
  python -c "import $m" 2>/dev/null && echo "$m: da co" || echo "$m: CHUA CO"
done
```

`numpy`, `scipy`, `sklearn` phải báo `da co` (nếu không, quay lại B6 và B7). Với ba dòng còn lại, chỉ cài cái báo `CHUA CO`:

| Báo thiếu | Lệnh cài |
|---|---|
| `pyulog` | `pip install pyulog` |
| `pymavlink` | `pip install pymavlink` |
| `serial` | `pip install pyserial` |

Chạy lại vòng kiểm tra; cả sáu dòng phải báo `da co`.

## B9. Kiểm tra trạm chạy được (chưa cần nối mạch bay)

```bash
cd ~/uav_pi4/pymavlink_raspi
python main.py --device udpin:0.0.0.0:14540
```

Phải thấy hai dòng: `Da mo udpin:...` và `Giao dien web: ... pi_tune: /home/<user>/uav_pi4/dist/pi4_bundle/pi_tune.py`. Nếu thay vào đó là `CANH BAO: khong tim thay pi_tune.py`, kiểm tra lại bước B4.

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

Trạng thái đạt là: `/dev/serial0 -> ttyAMA0`, lệnh `grep` thứ nhất in ra cả hai dòng `enable_uart=1` và `dtoverlay=disable-bt`, lệnh `grep` thứ hai không in gì. Nếu đã đạt, sang C2. Nếu chưa, làm các việc còn thiếu:

1. Tắt console trên cổng serial và bật phần cứng: `sudo raspi-config` → *Interface Options* → *Serial Port* → *login shell over serial*: **No** → *serial port hardware*: **Yes** → *Finish* (chưa cần khởi động lại).
2. Chỉ thêm dòng nào mà `grep` ở trên **chưa** in ra:

   ```bash
   echo "enable_uart=1" | sudo tee -a /boot/firmware/config.txt
   echo "dtoverlay=disable-bt" | sudo tee -a /boot/firmware/config.txt
   ```

   `disable-bt` trả UART PL011 về chân GPIO14/15 (mặc định nó bị Bluetooth chiếm, còn mini-UART không ổn định ở 921600). WiFi không bị ảnh hưởng.
3. Tắt dịch vụ Bluetooth dùng UART (báo không tồn tại thì bỏ qua):

   ```bash
   sudo systemctl disable hciuart
   ```

Kiểm tra quyền dùng cổng serial:

```bash
groups | grep -q dialout && echo "dialout: da co" || echo "dialout: CHUA CO"
```

Chỉ khi `CHUA CO`:

```bash
sudo usermod -aG dialout $USER
```

Khởi động lại rồi SSH vào lại và chạy lại ba lệnh kiểm tra ở đầu mục:

```bash
sudo reboot
```

## C2. Nối dây

**Tắt nguồn cả Pi và mạch bay trước khi nối.** Dùng cổng **TELEM2** (JST-GH 6 chân theo chuẩn Pixhawk; hãy đối chiếu sơ đồ chân của đúng mạch bạn dùng):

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
| `SDLOG_MODE` | `when armed until disarm` (0, mặc định) | Mỗi chuyến bay một file log |
| `SDLOG_PROFILE` | tick *Default set*, *System identification*, *High rate* | Tick theo **tên**. Cần để log có `vehicle_angular_velocity` và `vehicle_torque_setpoint` ở tần số đầy đủ |

3. Khởi động lại mạch lần nữa. Kiểm tra thẻ SD đã cắm trong mạch.

## C4. Kiểm tra kết nối trên bàn

**Tháo cánh quạt.** Cấp nguồn mạch bay và Pi, SSH vào Pi:

```bash
. ~/px4tune/bin/activate
cd ~/uav_pi4/pymavlink_raspi
python main.py
```

Mong đợi lần lượt:

```
Da mo /dev/serial0 @ 921600
Co heartbeat tu autopilot (sysid 1)
The SD cua PX4 co N log
```

Mở giao diện trên Windows: phải thấy **PX4: đã kết nối**, góc roll/pitch đổi theo khi bạn nghiêng UAV, và bảng kết quả hiện gains đang có trên PX4. Dừng bằng `Ctrl+C`.

Nếu không có dòng heartbeat, xem bảng xử lý sự cố ở phần F.

---

# Phần D — Tự chạy và kết nối không dây

Làm D1 trước, D2 sau cùng: khi Pi chuyển sang phát WiFi nó **mất internet**, nên mọi việc cần mạng (clone, cài thư viện) phải xong trước D2.

## D1. Cho trạm tự chạy khi cấp nguồn

Kiểm tra dịch vụ đã cài chưa:

```bash
systemctl is-enabled uav-tune 2>/dev/null || echo "CHUA CAI"
```

Chỉ khi in `CHUA CAI`:

```bash
bash ~/uav_pi4/pymavlink_raspi/install_service.sh
```

(Tham số tuỳ chọn theo thứ tự: cổng UART, baud, đường dẫn python; mặc định `/dev/serial0 921600 ~/px4tune/bin/python`.)

Kiểm tra:

```bash
systemctl is-active uav-tune          # mong đợi: active
journalctl -u uav-tune -n 20          # phải thấy dòng heartbeat như ở C4
```

Khi dịch vụ đang chạy, đừng chạy `python main.py` bằng tay nữa (hai tiến trình sẽ tranh cổng serial). Muốn chạy tay thì `sudo systemctl stop uav-tune` trước.

## D2. Pi phát WiFi

Kiểm tra NetworkManager và mã quốc gia WiFi:

```bash
nmcli -v
sudo raspi-config nonint get_wifi_country
```

Nếu lệnh thứ hai không in ra mã nước (ví dụ `VN`): `sudo raspi-config` → *Localisation Options* → *WLAN Country*.

Kiểm tra hotspot đã được tạo chưa:

```bash
nmcli -t -f NAME connection show | grep -x uav-hotspot || echo "CHUA CO"
```

Chỉ khi `CHUA CO`:

```bash
bash ~/uav_pi4/pymavlink_raspi/setup_hotspot.sh UAV-PI4 "mật-khẩu-ít-nhất-8-ký-tự" bg
```

- Tham số thứ ba là băng tần: `bg` = 2,4 GHz, `a` = 5 GHz. **Nếu tay điều khiển RC của bạn chạy 2,4 GHz, hãy dùng `a`** để WiFi của Pi đặt sát bộ thu RC không làm giảm tầm điều khiển; đổi lại tầm WiFi ngắn hơn.
- Phiên SSH sẽ rớt ngay khi lệnh chạy. Đó là bình thường.

Trên Windows: nối vào WiFi `UAV-PI4`, rồi mở **http://10.42.0.1:8080**. SSH từ giờ dùng `ssh <user>@10.42.0.1`.

Hotspot tự bật lại mỗi lần Pi khởi động. Lưu ý:

- Giao diện không có đăng nhập riêng: mật khẩu WiFi là lớp bảo vệ duy nhất, ai vào được WiFi là ghi được gains.
- Ăng-ten liền của Pi cho tầm khoảng vài chục mét. Trong lúc bay mất WiFi cũng không sao: Pi vẫn tự làm việc, khi UAV về gần trang web tự cập nhật lại.
- Kiểm tra tầm RC dưới đất (range check) với Pi đang bật trước chuyến bay đầu.

## D3. Kiểm tra toàn bộ

Tắt nguồn hết, cấp nguồn lại UAV (Pi và mạch bay), chờ khoảng một phút, nối Windows vào WiFi `UAV-PI4`, mở http://10.42.0.1:8080. Thấy **PX4: đã kết nối** mà không cần gõ lệnh nào là hệ thống đã sẵn sàng.

---

# Phần E — Quy trình một buổi bay

1. Cấp nguồn UAV. Nối máy mặt đất vào WiFi của Pi, mở giao diện, chờ **PX4: đã kết nối**.
2. Chọn trục cần tính (mặc định Roll + Pitch) và để bật **Tự động chạy sau khi disarm**.
3. Phi công arm và bay. Giao diện chuyển sang **Đang bay – chỉ theo dõi**, hiện góc, tốc độ góc, pin.
4. Để log qua được cổng dữ liệu của `pi_tune.py`: bay liên tục ≥ 30 s, và **lắc cần dứt khoát, biên độ nhỏ, lần lượt từng trục** (gạt nhanh sang một bên rồi sang bên kia, nhiều lần). Treo yên thì không đủ kích thích và sẽ không có đề xuất. Giữ chuyến bay ngắn (1–2 phút) để file log nhỏ.
5. Hạ cánh và **disarm**. Sau 5 s Pi tự tải log mới nhất (có thanh tiến độ), rồi chạy `pi_tune.py`. Chuyến bay ngắn hơn 30 s thì không tự chạy.
6. Bảng **Kết quả tuning** hiện từng trục: `ĐỀ XUẤT` kèm gains mới, hoặc `KHÔNG ĐỀ XUẤT` kèm các cổng chưa đạt.
7. Với trục có đề xuất: bấm **Ghi vào PX4** → xác nhận. Pi lưu gains cũ, ghi 3 tham số, đọc lại để kiểm tra. Ghi **một trục**, bay thử ở độ cao an toàn, ổn rồi mới ghi trục tiếp theo.
8. Nếu rung hoặc mất ổn định: hạ cánh, disarm, bấm **Hoàn nguyên** ở mục sao lưu.

Các nút khác: *Tải & tính* cho một log bất kỳ trên thẻ SD, *Tính lại* cho log đã có trên Pi, bấm tên file để tải `.ulg` về máy mặt đất, *Huỷ* để dừng tải/tính. Dữ liệu nằm ở `~/uav_pi4/pymavlink_raspi/data/` (`logs/`, `out/`, `backups/`).

## Các lớp an toàn khi ghi gains

- Từ chối khi đang arm hoặc mất heartbeat.
- Chỉ ghi trục có kết luận `de_xuat` (đã qua hết cổng của `pi_tune.py`).
- Gains trên PX4 phải còn khớp (±2 %) với gains lúc bay log; nếu bạn đã đổi tay thì đề xuất bị coi là hết hiệu lực.
- Gains mới phải nằm trong khoảng ¼ đến 4 lần gains hiện tại.
- Gains cũ được lưu ra `data/backups/` trước khi ghi; ghi dở dang thì tự trả lại giá trị cũ.

`pi_tune.py` ghi rõ đề xuất là **chưa bay, chưa qua SITL**. Các lớp trên giảm rủi ro chứ không thay cho việc bay thử thận trọng với phi công sẵn sàng lấy lại quyền.

---

# Phần F — Cập nhật và xử lý sự cố

## Cập nhật mã về sau

Trên Windows, sau khi sửa:

```powershell
cd C:\Users\Admin\Downloads\pi4
git status
git add .
git commit -m "Mô tả thay đổi"
git push
```

Trên Pi (cần internet: cắm dây mạng LAN, hoặc tạm xoá hotspot bằng `sudo nmcli connection delete uav-hotspot` để Pi nối lại WiFi nhà, xong thì tạo lại theo D2):

```bash
cd ~/uav_pi4
git pull
sudo systemctl restart uav-tune
```

Thư mục `data/` không nằm trong git nên log, kết quả và sao lưu gains trên Pi không bị ảnh hưởng khi `git pull`.

## Xử lý sự cố

| Hiện tượng | Kiểm tra |
|---|---|
| `Khong mo duoc /dev/serial0: Permission denied` | Chưa vào nhóm `dialout` hoặc chưa khởi động lại sau khi thêm (C1) |
| Mở được cổng nhưng không có heartbeat | TX/RX nối ngược; `SER_TEL2_BAUD` khác `--baud`; `MAV_1_CONFIG` chưa là TELEM 2 hoặc chưa khởi động lại mạch; `/dev/serial0` chưa trỏ tới `ttyAMA0` |
| `could not open port` khi chạy tay | Dịch vụ `uav-tune` đang giữ cổng: `sudo systemctl stop uav-tune` |
| `PX4 khong tra loi yeu cau danh sach log` | Thẻ SD chưa cắm hoặc lỗi; `MAV_1_MODE` chưa là Onboard |
| `CANH BAO: khong tim thay pi_tune.py` | Thiếu `dist/pi4_bundle/` trong kho (A4), hoặc chỉ đường dẫn bằng `--tune-script` |
| `Log khong co vehicle_torque_setpoint` | `SDLOG_PROFILE` chưa bật *System identification* / *High rate* (C3) |
| Cổng `dt<=10ms` không đạt | Như trên: log đang ghi ở tần số thấp |
| Cổng `kich_thich` hoặc `du_dai>=30s` không đạt | Bay lại, lắc cần rõ hơn và đủ lâu (E, bước 4) |
| Không thấy WiFi `UAV-PI4` | Chưa đặt mã quốc gia WiFi; thử băng `bg` thay cho `a` |
| Tải log quá chậm | Rút thẻ SD, chép file `.ulg` vào `~/uav_pi4/pymavlink_raspi/data/logs/` rồi bấm *Tính lại* |

## Đã kiểm và chưa kiểm

- **Đã chạy** trên Windows với một PX4 giả lập qua UDP: phát hiện arm/disarm, tải log có 4 % gói rớt (file tải về trùng từng byte), gọi script tính, ghi gains, hoàn nguyên, từ chối thao tác khi đang arm.
- **Chưa chạy** trên Pi thật, với mạch PX4 thật, UART thật, hay `pi_tune.py` thật trên log thật. Các lệnh ở phần B–D viết cho Raspberry Pi OS Bookworm và chưa được chạy thử trên máy; tốc độ tải log và thời gian tính trên Pi chưa đo. Nếu một lệnh kiểm tra cho kết quả khác mô tả, hãy dừng ở bước đó thay vì làm tiếp.
