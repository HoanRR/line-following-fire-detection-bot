# Xe dò line phát hiện lửa

Xe dùng Arduino Uno: bám vạch, dừng khi gặp vật cản hoặc lửa, điều khiển qua Bluetooth từ trang web trên laptop.

## Tính năng

- **Dò line:** rẽ, xoay tại chỗ khi gặp cua gắt, tự tìm lại khi mất line. Có thêm chế độ PID (`pid=1`).
- **Vật cản:** siêu âm phát hiện vật trong 20 cm thì xe dừng, servo quay đo hai bên và chạy tiếp khi đường trống. Bật `av=1` để xe tự né vòng qua vật (đang né mà gặp vật khác phía trước thì xe dừng chờ).
- **Lửa:** cảm biến báo lửa thì xe dừng. Sau khi hết lửa phải gửi `g` để chạy lại.
- **Encoder:** điều tốc hai bánh và đo quãng đường khi né vật.
- **Điều khiển từ web:** chạy, dừng, gửi lệnh, xem trạng thái; cảnh báo lửa và vật cản bằng giọng nói tiếng Việt.

## Phần cứng

- Arduino Uno
- Mạch cầu H L298N và 2 động cơ DC
- 2 encoder
- Module dò line 5 mắt (đang dùng 4 mắt)
- Cảm biến siêu âm HC-SR04 gắn trên servo
- Cảm biến lửa (ngõ ra analog)
- Module Bluetooth BLE (trang web dùng Web Bluetooth)

## Nối dây

| Linh kiện | Chân linh kiện | Chân Arduino |
|---|---|---|
| L298N, bánh trái | IN1, IN2, ENA | D2, D3, D10 |
| L298N, bánh phải | IN3, IN4, ENB | D4, D7, D11 |
| Encoder | trái, phải | D13, D12 |
| Siêu âm HC-SR04 | Trig, Echo | D9, A1 |
| Servo | Signal | D8 |
| Dò line | OUT2, OUT3, OUT4, OUT5 | A2, A3, A4, A5 |
| Cảm biến lửa | AO | A0 |
| Bluetooth | TXD, RXD | D6, D5 |

Mắt OUT1 của module dò line không dùng, vì chân A1 dành cho Echo.

## Nạp code

Dùng [PlatformIO](https://platformio.org/):

```bash
pio run -t upload
pio device monitor
```

Cổng Serial USB chạy ở 115200 baud. Bluetooth mặc định 38400 baud, đổi bằng lệnh `bt=`.

## Điều khiển từ trang web

1. Mở `dieukhien.html` bằng Chrome hoặc Edge trên laptop.
2. Bật Bluetooth trên laptop và bật nguồn xe.
3. Bấm **Kết nối** rồi chọn module Bluetooth của xe. Nếu Windows đã ghép đôi module này, hãy xoá thiết bị đó trước.
4. Bấm **CHẠY**. Phím Space để dừng khẩn cấp.

Bấm **Thử loa** để nghe thử cảnh báo. Máy nên cài giọng đọc tiếng Việt, nếu không trình duyệt sẽ đọc bằng giọng mặc định.

## Lệnh

Gửi qua Serial USB hoặc Bluetooth. Kết quả chi tiết chỉ in ra Serial USB.

| Lệnh | Tác dụng |
|---|---|
| `g` / `x` | Chạy / dừng |
| `ne` hoặc `?` | Xem toàn bộ thông số |
| `ten=so` | Đổi thông số, ví dụ `base=100` |
| `save` / `reset` | Lưu vào EEPROM / trả về mặc định |
| `test` | Kiểm tra phần cứng (nên nhấc bánh xe khỏi mặt sàn) |
| `test l`, `test r` | Kiểm tra bánh trái, bánh phải và encoder |
| `test u`, `test line`, `test bt` | Kiểm tra siêu âm, dò line, Bluetooth |
| `cl=0` / `cl=1` | Tắt / bật cảm biến lửa (bật nguồn lại là bật). Trang web có nút riêng |
| `a` / `al` | Thử né vật bên phải / trái |
| `u` / `l` | Đọc siêu âm / đọc số liệu thô của cảm biến line |
| `q` | Bật, tắt in trạng thái |
| `e` | Xoá bộ đếm encoder |

## Thông số hay chỉnh

| Thông số | Mặc định | Ý nghĩa |
|---|---|---|
| `base` | 85 | Tốc độ đi thẳng (PWM) |
| `arc` | 85 | Tốc độ bánh ngoài khi rẽ |
| `ls`, `rs` | 75, 100 | Hệ số bánh trái, phải (%) để xe đi thẳng |
| `pid`, `kp`, `kd` | 0, 100, 60 | Bật PID và các hệ số |
| `dist` | 20 | Khoảng cách dừng trước vật cản (cm) |
| `av` | 0 | 1 = tự né vật cản |
| `fire` | 350 | Ngưỡng lửa: giá trị A0 thấp hơn ngưỡng thì báo lửa |

Nếu cảm biến lửa của bạn cho giá trị **tăng** khi có lửa thì phải sửa điều kiện trong hàm `flameUpdate`.
