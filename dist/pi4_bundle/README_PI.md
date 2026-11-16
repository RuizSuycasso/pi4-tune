# Nhận dạng + đề xuất gains trên Raspberry Pi 4

Chỉ **đề xuất**; không nối PX4, không áp gains. Đầu vào là file ULog sau chuyến bay.

## Cài (Raspberry Pi OS 64-bit)
```bash
sudo apt install -y python3-numpy python3-scipy python3-sklearn python3-venv
python3 -m venv --system-site-packages ~/px4tune && . ~/px4tune/bin/activate
pip install pyulog
tar xzf pi4_bundle.tar.gz && cd pi4_bundle
```

## Chạy
```bash
python3 pi_tune.py --ulog /đường/dẫn/flight.ulg --axis 0 1       # log có vehicle_torque_setpoint
python3 pi_tune.py --ulog flight.ulg --axis 0 --acro             # log ACRO không có torque setpoint (gần đúng)
```
Kết quả trong `out/`: `summary.txt`, `proposal_*.json`, và `proposal_*.txt` (chỉ khi qua hết cổng).

## Điều kiện để có đề xuất
Log ≥ 30 s, dt ≤ 10 ms, đủ kích thích, mô hình dự báo đạt, Ms mạnh ≤ 2 trên lưới nhiễu ±20 %, cải thiện chi phí xấu nhất > 5 %. Log hiện có của dự án (47 Hz, không chirp) **không qua cổng** — cần log mới có chirp và `vehicle_torque_setpoint` (xem `docs/analysis_report.md`).

## Chưa kiểm
Chưa chạy trên phần cứng Pi 4 (thời gian chạy ES 400 chưa đo trên Pi). Trước khi áp bất kỳ gain nào: SITL, bay thử có công tắc lấy lại quyền, áp từng trục, luôn giữ gains cũ để hoàn nguyên.
