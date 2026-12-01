# CF-Drone IDF (`drone-mini`)

Firmware điều khiển bay Quadcopter Mini viết trên nền **ESP-IDF v6.1** kết hợp thành phần **Arduino-ESP32** (`espressif/arduino-esp32`).

## Cấu trúc thư mục

- `main/` — Mã nguồn điều khiển bay (IMU, ước lượng thái, PID, RC/SBUS/CRSF, Web RC, MAVLink, SPARC UDP Bridge, CLI, bộ nhớ tham số NVS).
- `reports/` — Thư mục lưu trữ các báo cáo kỹ thuật và quá trình debug.
- `CMakeLists.txt`, `sdkconfig.defaults`, `dependencies.lock` — Cấu hình build ESP-IDF.

## Báo cáo kỹ thuật

- [Báo cáo kỹ thuật: Xử lý lỗi build, debug và tối ưu firmware Drone Mini](reports/BAO_CAO_KY_THUAT_DRONE_MINI.md)

## Build & Nạp Firmware (ESP-IDF)

```powershell
# Build cho target cấu hình hiện tại (esp32)
idf.py build

# Nạp firmware và mở Serial Monitor qua cổng COM6
idf.py -p COM6 flash monitor
```

> Cấu hình chân phần cứng và cờ tính năng (`esp32`, `esp32s3`, `esp32c3`) nằm tại [`main/board_config.h`](main/board_config.h).
