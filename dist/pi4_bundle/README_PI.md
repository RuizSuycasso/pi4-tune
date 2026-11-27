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
Kết quả trong `out/`: `summary.txt`, `proposal_*.json`, và `proposal_*.txt` (khi có đề xuất).

## Điều kiện để có đề xuất
Mặc định (chế độ "cảnh báo"): **chỉ cần log ≥ 30 s** là đủ để tính và có thể in đề xuất. Các điều kiện khác
(dt ≤ 10 ms, đủ kích thích, mô hình dự báo đạt, Ms mạnh ≤ 2 trên lưới nhiễu ±20 %, hệ số mô hình hợp lý...)
**chỉ còn là cảnh báo** đi kèm kết quả (xem `proposal_*.json` mục `gates`, hoặc dòng `CO CANH BAO` trong
`summary.txt`) — không còn chặn việc tính/đề xuất. Người lái xem các cảnh báo và tự quyết định có dùng đề
xuất đó hay không; cải thiện chi phí xấu nhất > 5 % vẫn là điều kiện để optimizer kết luận "de_xuat" thay vì
"khong_de_xuat". Dùng `--strict` để quay lại kiểu cũ: phải đạt HẾT các cổng mới có đề xuất.

## Chưa kiểm
Chưa chạy trên phần cứng Pi 4 (thời gian chạy ES 400 chưa đo trên Pi). Trước khi áp bất kỳ gain nào: SITL, bay thử có công tắc lấy lại quyền, áp từng trục, luôn giữ gains cũ để hoàn nguyên.
