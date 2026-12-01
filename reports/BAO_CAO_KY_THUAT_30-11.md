# Báo Cáo Kỹ Thuật: Xử Lý Lỗi Build, Debug Và Tối Ưu Firmware Drone Mini (`cf_drone_idf`)

> **Mục đích tài liệu**: Tổng hợp đầy đủ quy trình rà soát, phân tích nguyên nhân, phương pháp sửa lỗi, diễn biến thực hiện, kết quả kiểm chứng và đánh giá kỹ thuật cho hạng mục phần mềm điều khiển bay **Drone Mini (`cf_drone_idf`)**.

---

## 1. Nội Dung Chính Của Hôm Nay

Trong phiên làm việc ngày **30/11 – 01/12/2026**, công việc tập trung vào 4 trọng tâm chính đối với firmware Drone Mini (`C:\Users\ACER\Documents\Drone\dronemini\cf_drone_idf`) chạy trên nền **ESP-IDF v6.1.0** kết hợp **espressif/arduino-esp32 (4.0.0-rc1)** cho target **ESP32**:

1. **Khôi phục khả năng build sạch và đồng bộ hệ thống build ESP-IDF**: Xử lý lỗi cấu hình biên dịch trùng driver do chuyển tiếp từ Arduino IDE sang ESP-IDF và đồng bộ lock-file phụ thuộc.
2. **Chuẩn hóa biên dịch có điều kiện đa phần cứng**: Sửa các điểm gãy khi tắt WiFi / Web RC (`WIFI_ENABLED == 0`, `WEB_RC_ENABLED == 0`, điển hình trên cấu hình `ESP32-C3`).
3. **Khắc phục lỗi logic thời gian thực & giao diện điều khiển Web RC**: Loại bỏ nguy cơ tràn bộ đếm 32-bit `micros()`, trôi độ chính xác `dt` theo thời gian bay, và sửa lỗi hiển thị/thống kê mất gói trên Web RC.
4. **Dọn sạch toàn bộ cảnh báo biên dịch (`compiler warnings`) trong `main/`, build hoàn chỉnh và nạp thử lên mạch thực tế qua cổng `COM6`**: Đảm bảo người dùng có thể tự chạy `idf.py build` thành công không còn cảnh báo từ mã nguồn dự án.

---

## 2. Những Thứ Lỗi (Hiện Trạng Ban Đầu)

Khi tiếp nhận dự án và kiểm tra quá trình build, các lỗi và bất thường được ghi nhận gồm:

1. **Lỗi cấu hình build driver trùng lặp**:
   - File `main/CMakeLists.txt` đưa cả `"drivers.cpp"` và `${DRIVER_SRCS}` (`drivers/*.cpp`) vào `SRCS`, trong khi `main/drivers.cpp` lại `#include` trực tiếp cả 3 file `.cpp` trong thư mục `drivers/`.
2. **Lỗi biên dịch có điều kiện (`WIFI_ENABLED == 0` / `WEB_RC_ENABLED == 0`)**:
   - `main/sparc_bridge.ino` không được bọc `#if`, vẫn dùng `WiFiUDP` và truy cập các biến/hàm của Web RC (`webRCLastUpdate`, `webRCUpdated`, `setWebRCInput()`).
   - `main/main.cpp` bọc `setupSparcBridge()` theo `#if WEB_RC_ENABLED`, bọc `loopSparcBridge()` theo `#if WIFI_ENABLED`, còn `applySparcMotorTest()` và khai báo hàm lại để trống không có `#if`.
   - `main/parameters.ino` tham chiếu các biến toàn cục của WiFi và MAVLink (`wifiMode`, `udpLocalPort`, `udpRemotePort`, `mavlinkSysId`, `telemetrySlow`, `telemetryFast`) mà không có `#if WIFI_ENABLED`, đồng thời chú thích `WIFI_MODE` ghi nhầm thứ tự `1=STA, 2=AP`.
3. **Lỗi tính thời gian vòng lặp (`main/time.ino`)**:
   - Dùng `micros()` 32-bit và tính `dt` bằng phép trừ hai biến `float` 32-bit (`float now = micros() / 1000000.0; dt = now - t;`).
4. **Lỗi giao diện điều khiển Web RC (`main/web_rc_html.h`)**:
   - Hàm `toggleConsole()` truy vấn `btn-5` thay vì `btn-4` cho nút mở console debug.
   - Biến `packetStats.lost` không bao giờ được tăng khi request thất bại (`.catch()`), làm chỉ số mất gói luôn hiển thị `0%`.
5. **Cảnh báo biên dịch tiềm ẩn lỗi trong `main/` (ghi nhận khi build sạch không dùng `ccache`)**:
   - `main/drivers/MPU9250.cpp`: `warning: 'val' may be used uninitialized [-Wmaybe-uninitialized]` trong `MPU9250::setDLPF()`.
   - `main/drivers/IMU.h`: `warning: 'virtual bool IMUInterface::setupInterrupt()' was hidden [-Woverloaded-virtual=]` bởi `IMUBase::setupInterrupt(int)`.
   - `main/pid.h`: `warning: 'PID::lpf' will be initialized after 'PID::dtMax' [-Wreorder]`.
   - `main/web_rc.ino`: 2 cảnh báo `warning: variable 'ts' set but not used [-Wunused-but-set-variable]` và 1 cảnh báo `warning: multi-line comment [-Wcomment]` ở dòng 405 (`// \ → \\`).
   - `main/mavlink/common/*.h` (qua `main/MAVLink.h`): hàng loạt cảnh báo `[-Waddress-of-packed-member]`.
6. **Lỗi phụ thuộc & flash trong log cũ (`build/log/`)**:
   - `dependencies.lock` thiếu dependency tùy chọn `espressif/lan867x` của `espressif/arduino-esp32 (4.0.0-rc1)`.
   - Log cũ lúc 17:01 (`build/log/idf_py_stderr_output_29004`) ghi nhận thất bại ở bước flash `esptool` trên `COM6` (`PermissionError(13)` — cổng đang bận hoặc mất kết nối).

---

## 3. Xác Định Lỗi (Phân Tích Nguyên Nhân Gốc Rễ)

| Nhóm lỗi | Nguyên nhân gốc rễ | Tác động kỹ thuật |
|---|---|---|
| **Trùng driver (`CMakeLists.txt` vs `drivers.cpp`)** | Dự án chuyển từ Arduino IDE sang ESP-IDF. Arduino IDE không tự compile thư mục con `drivers/`, nên trước đây phải tạo `drivers.cpp` để `#include` 3 file `.cpp`. Khi sang CMake, người chuyển thêm `GLOB DRIVER_SRCS` nhưng quên bỏ `drivers.cpp` khỏi `SRCS`. | Toàn bộ `MPU9250.cpp`, `invensense_imu.cpp`, `SBUS.cpp` bị biên dịch 2 lần vào 2 object file riêng, dễ gây lỗi linker `multiple definition`. |
| **Gãy build khi tắt WiFi / Web RC** | `main/board_config.h` tắt `BOARD_WIFI_ENABLED` và `BOARD_WEB_RC_ENABLED` cho `ESP32-C3`, nhưng module cầu nối SPARC (`sparc_bridge.ino`) và bảng tham số (`parameters.ino`) viết sau lại mặc định luôn bật WiFi & Web RC. | Khi compile cho `ESP32-C3` hoặc cấu hình `WIFI_ENABLED=0`, trình biên dịch/linker báo lỗi thiếu định nghĩa `WiFiUDP`, `setWebRCInput`, `wifiMode`, `mavlinkSysId`, v.v. |
| **Tràn timer & trôi `dt`** | `micros()` trả về `uint32_t` microsecond, tràn về `0` sau $2^{32}\ \mu s \approx 71{,}58$ phút. Ngoài ra, `float` 32-bit chỉ có 24 bit mantissa ($\approx 7{,}2$ chữ số có nghĩa); khi `t` vượt quá $\sim 15$ phút ($\sim 900\text{ s}$), phép trừ `now - t` mất dần độ chính xác ở hàng microsecond. | Làm sai lệch `dt` cung cấp cho bộ lọc bù ước lượng góc (`estimate.ino`) và vòng lặp PID (`pid.h`), có thể gây giật bậc hoặc `dt == 0` khi bay/chạy lâu. |
| **Lỗi Web RC UI (`btn-5` & `lost`)** | `buttonConfigs` có 5 phần tử đánh số `btn-0` đến `btn-4` (nút 调试 là `btn-4`), nhưng hàm `toggleConsole()` lại viết nhầm `'btn-5'`. Trong `sendToESP()`, `packetStats.sent++` nằm ở `sendJoystickData()`, còn nhánh `.catch()` chỉ tăng `consecutiveFails` mà quên tăng `packetStats.lost`. | Nút console không đổi trạng thái `active` khi bật/tắt; thông số `packet-loss` trên UI luôn là `0%` dù mất gói thực tế. |
| **Cảnh báo trình biên dịch trong `main/`** | Thiếu nhánh `default:` ở `switch (dlpf)`, che hàm ảo lớp cơ sở (`IMUInterface`), sai thứ tự initializer list (`PID`), biến tạm dư (`ts`), dấu `\` cuối comment dòng 405, và truy cập mảng trong struct packed của MAVLink dưới GCC 15 (`esp-15.2.0`). | Có nguy cơ lỗi UB nếu truyền enum `DLPF` ngoài danh sách (`val` chứa giá trị rác); làm build log nhiễu nặng và sẽ fail nếu bỏ `-Wno-error`. |
| **Lỗi flash `COM6` & lock file** | Cổng `COM6` tại thời điểm chạy trước đó bị tiến trình khác giữ hoặc lỏng kết nối; `dependencies.lock` chưa cập nhật optional dependency `espressif/lan867x`. | `esptool` bị `PermissionError(13)`; CMake phải chạy lại solver để cập nhật `dependencies.lock`. |

---

## 4. Các Phương Pháp Sửa

1. **Tách bỏ entry compile kiểu Arduino khỏi CMake ESP-IDF**:
   - Chọn gỡ `"drivers.cpp"` khỏi `SRCS` trong `main/CMakeLists.txt` (thay vì xóa `GLOB DRIVER_SRCS`), giữ nguyên file `drivers.cpp` trên đĩa để không ảnh hưởng nếu người dùng tham chiếu lại trên Arduino IDE, đồng thời tuân theo chuẩn biên dịch tách object file của ESP-IDF.
2. **Thống nhất điều kiện biên dịch theo phụ thuộc thực tế**:
   - SPARC UDP Bridge vừa dùng `WiFiUDP` (`WIFI_ENABLED`) vừa đẩy dữ liệu điều khiển vào lớp Web RC (`WEB_RC_ENABLED`), nên điều kiện chính xác cho toàn bộ `sparc_bridge.ino` và các lời gọi liên quan trong `main.cpp` là `#if WIFI_ENABLED && WEB_RC_ENABLED`.
   - Tách riêng khai báo `extern` và nhóm tham số WiFi/MAVLink trong `parameters.ino` bằng `#if WIFI_ENABLED`.
3. **Tính `dt` bằng số nguyên 64-bit rồi mới ép sang `float`**:
   - Dùng `esp_timer_get_time()` (`int64_t`, chu kỳ tràn $\approx 292{.}000$ năm), lưu mốc `lastStepUs` dạng `int64_t`, tính hiệu `deltaUs = nowUs - lastStepUs` ở miền nguyên 64-bit trước khi chia `1000000.0f` (đảm bảo `dt` giữ độ phân giải $1\ \mu s$ vĩnh viễn), đồng thời nâng cấp `computeLoopRate()` dùng cửa sổ `1000000LL` microsecond.
4. **Đồng nhất đối tượng thống kê mất gói trên Web RC**:
   - Trong `.catch()` của `sendToESP()`, chỉ tăng `packetStats.lost++` khi gói thất bại là gói joystick (`data && data.t === 1`), khớp hoàn toàn với vị trí tăng `packetStats.sent++` trong `sendJoystickData()` để tránh sai lệch mẫu số (không để nút bấm hoặc heartbeat làm tỷ lệ mất gói vượt `100%`).
5. **Xử lý cảnh báo tận gốc trong mã nguồn `main/` và cô lập cảnh báo header sinh tự động**:
   - Sửa trực tiếp lỗi logic/khởi tạo trong `IMU.h`, `MPU9250.cpp`, `pid.h`, `web_rc.ino`.
   - Đối với thư viện MAVLink sinh tự động (`main/mavlink/common/*.h`), bọc `#include "common/mavlink.h"` trong `main/MAVLink.h` bằng `#pragma GCC diagnostic push / ignored "-Waddress-of-packed-member" / pop` thay vì sửa thủ công hàng trăm file header sinh tự động.

---

## 5. Quá Trình Sửa

Quá trình thực hiện và debug diễn ra theo trình tự sau:

1. **Bước 1 — Khảo sát cấu trúc và nguyên nhân cản trở build**:
   - Đọc `main/CMakeLists.txt`, `main/drivers.cpp`, `main/sparc_bridge.ino`, `main/main.cpp`, `main/parameters.ino`, `main/time.ino`, `main/web_rc_html.h`, `main/board_config.h`, `build/log/`.
   - Ghi nhận môi trường ESP-IDF `v6.1` tại `C:\esp\v6.1\esp-idf` và toolchain `C:\Espressif\tools`.
2. **Bước 2 — Sửa 4 nhóm lỗi cốt lõi (Build, Conditional, Timing, UI)**:
   - Sửa `main/CMakeLists.txt` (dòng 3): bỏ `"drivers.cpp"` khỏi `SRCS`.
   - Sửa `main/sparc_bridge.ino`: bọc toàn bộ file bằng `#if WIFI_ENABLED && WEB_RC_ENABLED ... #endif`.
   - Sửa `main/main.cpp`: bọc khai báo trước và các lời gọi `setupSparcBridge()`, `applySparcMotorTest()`, `loopSparcBridge()` theo `#if WIFI_ENABLED && WEB_RC_ENABLED`; chuẩn hóa chú thích.
   - Sửa `main/parameters.ino`: bọc nhóm `extern` và tham số `WIFI_*`, `MAV_*` bằng `#if WIFI_ENABLED`; sửa comment `WIFI_MODE` thành `0=关闭，1=AP（自建热点），2=STA（连接已有热点）`.
   - Sửa `main/time.ino`: dùng `<esp_timer.h>`, `esp_timer_get_time()`, `lastStepUs` (`int64_t`) cho `step()` và `computeLoopRate()`.
   - Sửa `main/web_rc_html.h`: đổi `'btn-5'` → `'btn-4'` tại `toggleConsole()` và thêm `if (data && data.t === 1) packetStats.lost++;` trong `sendToESP()`.
3. **Bước 3 — Build & Flash lần 1 cho target `esp32` (`COM6`)**:
   - Chạy `idf.py build` cho target `esp32`: hoàn tất (`cf_drone.bin` đạt `0x114940` bytes).
   - Theo yêu cầu chỉ build target đang cắm vào máy, hủy bản build thử nghiệm đầy đủ cho `esp32c3`, sau đó chạy `idf.py -p COM6 flash`: trong quá trình này, CMake đồng bộ lại `dependencies.lock` (bổ sung `espressif/lan867x`) và nạp thành công firmware lên ESP32 qua `COM6`.
4. **Bước 4 — Debug sâu khi clean rebuild & xử lý toàn bộ cảnh báo biên dịch**:
   - Chạy rebuild sạch không dùng `ccache` (`IDF_CCACHE_ENABLE=0`) và chạy kiểm tra cú pháp nhánh tắt WiFi/Web RC (`-DCONFIG_IDF_TARGET_ESP32C3 -UCONFIG_IDF_TARGET_ESP32` với `xtensa-esp32-elf-g++ -fsyntax-only`).
   - Phát hiện và sửa nốt 5 nhóm cảnh báo trong `main/`:
     - Thêm `using IMUInterface::setupInterrupt;` vào `public:` của `IMUBase` (`main/drivers/IMU.h`).
     - Thêm `default: return false;` vào `MPU9250::setDLPF()` (`main/drivers/MPU9250.cpp`).
     - Sắp xếp lại initializer list `dtMax(dtMax), lpf(dAlpha)` trong `main/pid.h`.
     - Xóa biến thừa `ts` và sửa comment `// escape backslash` trong `main/web_rc.ino`.
     - Bọc `#pragma GCC diagnostic` cho `#include "common/mavlink.h"` trong `main/MAVLink.h`.
5. **Bước 5 — Build kiểm chứng cuối cùng**:
   - Chạy lại `idf.py build` trên cả môi trường thực thi và phía người dùng trực tiếp chạy `idf.py build` để xác nhận kết quả sạch hoàn toàn.

---

## 6. Kết Quả

### 6.1. Kết quả kiểm chứng trực tiếp

| Hạng mục kiểm tra | Trạng thái / Số liệu ghi nhận |
|---|---|
| **Build firmware `esp32` cuối cùng** (`idf.py build` sau khi dọn hết warning) | **Thành công (`exit code 0`)** — Biên dịch `MPU9250.cpp` và `main.cpp` với **0 lỗi, 0 cảnh báo**. Người dùng tự chạy `idf.py build` trên máy xác nhận `Project build complete.` |
| **Kích thước firmware & bộ nhớ app (`esp32`)** | `cf_drone.bin`: **`0x114910` bytes** (`1.132.816` bytes); phân vùng app `0x177000` bytes còn trống **`0x626f0` bytes (26%)**. Bootloader: `0x6640` bytes (còn trống `0x9c0` bytes / 9%). |
| **Clean rebuild toàn dự án (`IDF_CCACHE_ENABLE=0`)** | **Thành công (`1861/1861` bước, `exit code 0`)**. |
| **Kiểm tra nhánh tắt WiFi / Web RC (`ESP32-C3`)** | Chạy `xtensa-esp32-elf-g++ -fsyntax-only` với `-DCONFIG_IDF_TARGET_ESP32C3 -UCONFIG_IDF_TARGET_ESP32` trên `main/main.cpp`: **`exit code 0`**, **0 lỗi**. |
| **Nạp firmware lên mạch (`COM6`)** | Ở lần chạy `idf.py -p COM6 flash` (ngay trước bước dọn warning cuối): nạp thành công **`1132864` bytes** (`711570` compressed) tại `0x0002f000` trong `17.6s` (`515.1 kbit/s`), **`Hash of data verified.`**, **`Hard resetting via RTS pin... Done`**. |

### 6.2. Bảng đối chiếu Trước vs. Sau khi sửa

| Tiêu chí | Trước khi sửa | Sau khi sửa & debug |
|---|---|---|
| Biên dịch `drivers/*.cpp` | Biên dịch 2 lần qua `drivers.cpp` và `${DRIVER_SRCS}` | Biên dịch 1 lần duy nhất qua `${DRIVER_SRCS}` |
| Build với `WIFI_ENABLED=0` / `WEB_RC_ENABLED=0` | Lỗi thiếu symbol ở `sparc_bridge.ino`, `main.cpp`, `parameters.ino` | Đã bọc `#if` đồng bộ; kiểm tra cú pháp C3 (`0` lỗi) |
| Cảnh báo biên dịch trong `main/` | Nhiều cảnh báo (`-Wmaybe-uninitialized`, `-Woverloaded-virtual`, `-Wreorder`, `-Wunused-but-set-variable`, `-Wcomment`, `-Waddress-of-packed-member`) | **0 cảnh báo, 0 lỗi** trong `main/` |
| Chú thích `WIFI_MODE` | Đảo ngược (`1=STA, 2=AP`) | Đúng thực tế code (`1=AP, 2=STA`) |
| Đo thời gian `step()` / `dt` | `micros()` 32-bit tràn ~71,58 phút; `float` subtraction mất độ phân giải µs sau ~15 phút | `esp_timer_get_time()` 64-bit, hiệu nguyên `int64_t` trước khi chia `float` |
| Web RC Console & Packet Loss UI | Nút `btn-5` sai ID; `packetStats.lost` luôn là `0` | Nút `btn-4` đúng ID; `packetStats.lost` tăng khi gói joystick (`t===1`) lỗi |
| Tính tái lập lệnh `idf.py build` | Thiếu `espressif/lan867x` trong `dependencies.lock` | `dependencies.lock` đã đồng bộ; người dùng tự build thành công ngay |

---

## 7. Đánh Giá

### 7.1. Hiệu quả đạt được
- **Loại bỏ triệt để rủi ro dừng build và lỗi ngầm khi chạy thực tế**: Không còn tình trạng biên dịch kép driver, thiếu guard cho cấu hình không WiFi, hoặc nguy cơ sử dụng biến chưa khởi tạo `val` trong driver IMU `MPU9250`.
- **Nâng cao độ tin cậy của vòng lặp điều khiển bay theo thời gian**: Việc chuyển sang `esp_timer_get_time()` 64-bit giúp `dt` không bị nhảy bậc hoặc quay về `0` khi cấp nguồn kéo dài, bảo vệ độ ổn định của bộ lọc ước lượng thái và bộ điều khiển PID.
- **Tăng tính nhất quán và trải nghiệm bảo trì**: Toàn bộ mã nguồn do nhóm phát triển trong `main/` biên dịch sạch không còn cảnh báo, giúp phát hiện ngay cảnh báo mới nếu sau này chỉnh sửa thuật toán bay.

### 7.2. Giới hạn & những phần cần lưu ý
- **Phạm vi đã kiểm chứng vs. chưa kiểm chứng**:
  - Đã kiểm chứng đầy đủ bằng biên dịch, kiểm tra cú pháp nhánh `WIFI_ENABLED=0 / WEB_RC_ENABLED=0` và nạp thành công qua `COM6` (ở bản `0x114940` bytes trước bước dọn warning cuối).
  - **Chưa kiểm chứng thực nghiệm trên không / chạy tải dài hạn**: Chưa test bay thực tế, chưa đo đáp ứng PID trên thân máy bay, chưa kiểm tra trực tiếp giao diện Web RC trên trình duyệt và chưa chạy soak-test >15–71 phút.
- **Cảnh báo từ thư viện bên thứ ba**: Khi rebuild toàn bộ từ đầu, vẫn còn một số cảnh báo thuộc ESP-IDF `v6.1` (`esp_wifi`/`wpa_supplicant` include dir validation) và `managed_components/espressif__arduino-esp32` (`ledcAttachChannel`, `ESP_I2S`, `RainMaker`, `ssl_client`). Đây là mã nguồn của SDK/component ngoài, không ảnh hưởng tới `cf_drone.bin` và không nên sửa thủ công trong `managed_components/`.
- **Đồng bộ bản nạp cuối lên mạch**: Vì lần nạp `COM6` được thực hiện ngay trước bước dọn 5 nhóm warning cuối (`0x114940` → `0x114910` bytes), nên nếu cần bản binary mới nhất (`0x114910` bytes, có thêm nhánh `default: return false;` trong `MPU9250::setDLPF()`) chạy trên mạch, hãy chạy lại:
  ```powershell
  idf.py -p COM6 flash monitor
  ```
