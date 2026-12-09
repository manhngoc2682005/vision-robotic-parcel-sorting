# Hệ thống Phân loại Kiện hàng Tự động: Thị giác Máy tính, Băng tải Thông minh & Cánh tay Robot 6 Bậc Tự do

![Python](https://img.shields.io/badge/Python-3.11%20%7C%203.12-3776AB?logo=python&logoColor=white)
![PyQt6](https://img.shields.io/badge/HMI-PyQt6%20%2B%20PyVista-41CD52?logo=qt&logoColor=white)
![OpenCV](https://img.shields.io/badge/Vision-OpenCV%204.10%20%2B%20ZXing--C%2B%2B-5C3EE8?logo=opencv&logoColor=white)
![ESP32](https://img.shields.io/badge/Firmware-ESP32%20%7C%20ESP32--S3%20(FreeRTOS)-E7352C?logo=espressif&logoColor=white)
![Drivers](https://img.shields.io/badge/Motion-6%C3%97%20TMC2209%20%7C%20BTS7960-6A5ACD)
![CAD](https://img.shields.io/badge/CAD-OpenCascade%20(STEP%20%2F%20STL)-0A66C2)
![Supabase](https://img.shields.io/badge/Cloud%20DB-Supabase%20(PostgreSQL)-3FCF8E?logo=supabase&logoColor=white)
![Tests](https://img.shields.io/badge/Tests-206%20passed-4FB985)

**`vision-robotic-parcel-sorting`** là hệ thống cơ điện tử tích hợp hoàn chỉnh cho bài toán **kiểm tra ngoại quan, giải mã vận đơn và phân loại tự động kiện hàng thương mại điện tử**, kết hợp đồng bộ giữa **Thị giác máy tính (Machine Vision)**, **Băng tải điều khiển qua mạng LAN (ESP32 + W5500 UDP)**, **Cánh tay Robot 6 bậc tự do in 3D (ESP32-S3 + TMC2209)**, **Bản sao số 3D thời gian thực (Digital Twin)** và **Cơ sở dữ liệu đám mây (Supabase / PostgreSQL)**.

<p align="center">
  <img src="robotarm-6-axis/assets/media/cad_tram_xoay_360.gif" width="48%" alt="Mô hình CAD 3D toàn trạm xoay 360 độ">
  <img src="robotarm-6-axis/docs/media/robot_chu_trinh_gap_tha.gif" width="48%" alt="Quỹ đạo gắp thả tính bằng động học nghịch PoE + DLS">
</p>
<p align="center">
  <i>Trái: Mô hình lắp ráp CAD 3D toàn trạm (267 khối chi tiết: robot 6 trục, băng tải, giá camera/đèn ring, cảm biến quang, cụm bơm hút và 3 thùng phân loại). Phải: Mô phỏng quỹ đạo gắp – thả giải bằng động học nghịch PoE + Damped Least Squares.</i>
</p>

![Giao diện vận hành trạm hợp nhất](Webcamandconveyor/too/MachineVision/docs/images/gui_van_hanh.png)
<p align="center">
  <i>Giao diện vận hành hợp nhất (PyQt6): luồng camera thời gian thực, điều khiển chu trình tự động, dải theo dõi hành trình kiện 5 bước, Digital Twin 3D toàn trạm và thống kê ca làm việc.</i>
</p>

---

## Mục lục

1. [Tổng quan & Kiến trúc hệ thống](#1-tổng-quan--kiến-trúc-hệ-thống)
2. [Chu trình vận hành tự động & Quy tắc phân loại](#2-chu-trình-vận-hành-tự-động--quy-tắc-phân-loại)
3. [Cấu trúc Repository](#3-cấu-trúc-repository)
4. [Chi tiết kỹ thuật từng phân hệ](#4-chi-tiết-kỹ-thuật-từng-phân-hệ)
   - [4.1. Thị giác máy tính (Machine Vision Pipeline)](#41-thị-giác-máy-tính-machine-vision-pipeline)
   - [4.2. Cánh tay Robot 6 bậc tự do: Động học PoE/DLS & Firmware ESP32-S3](#42-cánh-tay-robot-6-bậc-tự-do-động-học-poedls--firmware-esp32-s3)
   - [4.3. Thiết kế Cơ khí & CAD 3D tham số](#43-thiết-kế-cơ-khí--cad-3d-tham-số)
   - [4.4. Hệ thống Điện – Điện tử & Điều khiển băng tải](#44-hệ-thống-điện--điện-tử--điều-khiển-băng-tải)
   - [4.5. Ứng dụng Trạm hợp nhất (HMI) & Digital Twin 3D](#45-ứng-dụng-trạm-hợp-nhất-hmi--digital-twin-3d)
   - [4.6. Cơ sở dữ liệu Đám mây (Supabase) & Đồng bộ Offline-First](#46-cơ-sở-dữ-liệu-đám-mây-supabase--đồng-bộ-offline-first)
5. [Kết quả thực nghiệm & Kiểm thử tự động](#5-kết-quả-thực-nghiệm--kiểm-thử-tự-động)
6. [Hướng dẫn cài đặt & Khởi chạy](#6-hướng-dẫn-cài-đặt--khởi-chạy)
7. [Quy trình hiệu chuẩn & An toàn vận hành](#7-quy-trình-hiệu-chuẩn--an-toàn-vận-hành)
8. [Phạm vi dữ liệu bảo mật không đưa lên Git](#8-phạm-vi-dữ-liệu-bảo-mật-không-đưa-lên-git)
9. [Tác giả](#9-tác-giả)

---

## 1. Tổng quan & Kiến trúc hệ thống

Hệ thống giải quyết trọn vẹn bài toán phân loại kiện hàng tự động từ khâu tiếp nhận trên băng tải đến khi cập nhật trạng thái đơn hàng trên nền tảng Web:

1. **Phát hiện & Kiểm tra bằng Thị giác máy tính**: Webcam 2K gắn cố định phía trên băng tải tự động phát hiện kiện hàng đi vào vùng quan sát, ra lệnh dừng băng tải đúng tâm khung hình, chụp loạt ảnh (burst) để giải mã QR vận đơn (`ZXing-C++`), đối chiếu logo/tình trạng tem nhãn và tra cứu tuyến giao hàng.
2. **Vận chuyển thông minh hai điểm dừng**: Băng tải DC điều khiển bởi `ESP32 + W5500` qua giao thức Ethernet UDP đưa kiện đạt chuẩn (`PASS`) tiến tới cảm biến quang `E18-D80NK` đặt trước điểm gắp và tự động dừng chính xác sau thời gian trễ định trước (`2200 ms`); các kiện lỗi (`REJECT`) đi thẳng qua cảm biến rơi vào sọt loại cuối băng.
3. **Gắp – Thả bằng Cánh tay Robot 6 trục**: Phần mềm trạm giải bài toán động học nghịch từ mô hình CAD, điều khiển `ESP32-S3` phát xung đồng bộ qua 6 driver `TMC2209` và kích hoạt giác hút chân không đưa kiện vào đúng thùng phân loại theo khu vực địa lý.
4. **Giám sát Digital Twin & Đồng bộ Cloud**: Mọi chuyển động khớp thực tế (telemetry) và trạng thái băng tải được tái hiện trực tiếp trên không gian 3D PyVista/VTK; kết quả phân loại được lưu bền vững vào hàng đợi cục bộ (`outbox`) và đồng bộ nền lên **Supabase**, kích hoạt trigger tự động chuyển đơn hàng sang trạng thái `SORTED`.

```mermaid
flowchart TB
    subgraph HW["Tầng Phần cứng & Chấp hành"]
        CAM["Webcam 2K (2560×1440 @ 30 FPS)<br/>Đèn chiếu sáng cố định"]
        CONV_MCU["ESP32 DevKit V1 + W5500<br/>BTS7960 (24V DC) + Cảm biến E18-D80NK"]
        ROB_MCU["ESP32-S3 (FreeRTOS + Timer 40 kHz)<br/>6× TMC2209 + L298N (Bơm & Van hút)"]
    end

    subgraph PC["Máy tính Trạm Hợp nhất (SortingStation - Python / PyQt6)"]
        VIS["Machine Vision Pipeline<br/>ArrivalDetector · ZXing QR · SIFT Logo · Damage"]
        SEQ["Bộ Tuần tự Chu trình & Phân loại<br/>CameraStationCycle · SortingSequencer"]
        KIN["Động học PoE + DLS IK<br/>Trích xuất trực tiếp từ CAD STEP"]
        TWIN["Digital Twin 3D (PyVista / VTK)<br/>Đồng bộ Telemetry < 0.5s"]
        OUTBOX["Local Cache & JSONL Outbox<br/>Chống nghẽn mạng (Offline-First)"]
    end

    subgraph CLOUD["Tầng Dữ liệu & Quản lý (Supabase PostgreSQL)"]
        DB_ORD[("Bảng orders<br/>Mã vận đơn & Hub đích")]
        DB_LOG[("Bảng sorting_logs<br/>Lịch sử & Bằng chứng kiểm tra")]
        TRG["Trigger trg_sorting_logs_apply<br/>Views: v_order_tracking, v_chute_summary"]
    end

    CAM -- "USB UVC (MSMF/DShow)" --> VIS
    VIS --> SEQ
    SEQ -- "Ethernet UDP (8120 / 8121)" <--> CONV_MCU
    SEQ --> KIN
    KIN -- "USB Serial 115200 (Gói 30B + CRC16)" <--> ROB_MCU
    ROB_MCU -- "Góc khớp thực (Telemetry)" --> TWIN
    CONV_MCU -- "Trạng thái băng & Cảm biến" --> TWIN
    DB_ORD -- "Đồng bộ danh sách đơn (60s)" --> OUTBOX
    VIS --> OUTBOX
    OUTBOX -- "Luồng nền (Retry 10s)" --> DB_LOG
    DB_LOG --> TRG --> DB_ORD
```

---

## 2. Chu trình vận hành tự động & Quy tắc phân loại

### Chu trình 5 pha trên trang Vận hành

```mermaid
flowchart LR
    P1["1. Camera kiểm tra<br/>Phát hiện kiện trọn khung → STOP<br/>Chụp burst → Giải mã QR & Tra đơn"]
    P2["2. Tới điểm gắp<br/>PASS: Bật AUTO:1:2200 tới cảm biến<br/>REJECT: Chạy thẳng rơi sọt lỗi"]
    P3["3. Chờ gắp<br/>ESP32 tự dừng đúng vị trí gắp<br/>Báo cờ ASTOP=1 về trạm"]
    P4["4. Robot thả vào thùng<br/>Tiếp cận → Hạ → Hút → Nhấc<br/>→ Tới thùng đích → Nhả → Về HOME"]
    P5["5. Lưu lên Web<br/>Ghi outbox → Upload Supabase<br/>Trigger cập nhật đơn SORTED"]

    P1 --> P2 --> P3 --> P4 --> P5
```

- **Xử lý thông minh các tình huống thực tế trên băng tải**:
  - *Bù quán tính dừng lố*: Nếu kiện dừng bị lố mép khung hình do quán tính, hệ thống tự động lùi băng từng nhịp ngắn (`REV` PWM 30 trong `0.15 s`, tối đa 3 nhịp) để đưa kiện trọn vào khung trước khi chụp.
  - *Thu hồi kiện đi sát nhau*: Nếu kiện phía sau bị cuốn qua camera khi kiện trước đang di chuyển tới điểm gắp, cảm biến điểm gắp sẽ phát hiện kiện chưa kiểm tra và điều khiển băng **chạy lùi tự động** (`backup_max_s = 15 s`) đưa kiện quay về dưới camera để kiểm tra lại.
  - *Chống nhiễu ánh sáng & phản chiếu*: Bộ dò chuyển động phân biệt kiện thật với vệt chói đèn di chuyển trên bề mặt băng bóng dựa trên độ sáng trung vị (`L >= 100`) và độ chi tiết bề mặt (`texture >= 30`), đồng thời tự học các vùng tĩnh sau `4 s` và cảnh báo `FAULT` nếu đèn chiếu sáng bị tắt hoặc camera bị xê dịch.

### Ánh xạ phân loại 3 thùng đích (`SortingStation/config/station.yaml`)

| Thùng đích | Mã cấu hình | Tọa độ thả `(X, Y, Z)` (mm) | Điều kiện phân loại & Tuyến giao hàng (Hub) |
|---|---|---|---|
| **Thùng Đồng Bằng** | `DONG_BANG` | `(100, 255, 140)` | Kiện `PASS` thuộc **Hub 1** (Hà Nội), **Hub 3** (Hải Phòng – Quảng Ninh), **Hub 5** (Nam Định – Thanh Hóa) |
| **Thùng Trung Du – MN** | `TRUNG_DU` | `(320, 30, 180)` | Kiện `PASS` thuộc **Hub 2** (Bắc Ninh – Bắc Giang – Lạng Sơn), **Hub 4** (Thái Nguyên – Phú Thọ) |
| **Thùng Lỗi** | `LOI` | `(220, 170, 150)` | Kiện `REJECT` (tem rách/mờ QR, hư hỏng, mã lạ), `MANUAL_REVIEW`, **Hub 0** hoặc mã tuyến không xác định |

---

## 3. Cấu trúc Repository

> **Lưu ý quan trọng:** Giữ nguyên tên và vị trí tương đối giữa các thư mục cấp cao nhất vì ứng dụng hợp nhất `SortingStation` liên kết trực tiếp tới `Webcamandconveyor/too/MachineVision` và `robotarm-6-axis` thông qua cấu hình đường dẫn tương đối trong [`SortingStation/config/station.yaml`](SortingStation/config/station.yaml).

| Phân hệ / Thư mục | Vai trò chính | Tài liệu chuyên sâu |
|---|---|---|
| [`SortingStation/`](SortingStation/) | **Ứng dụng Trạm hợp nhất**: Ghép GUI Vision, Băng tải và Robot vào một cửa sổ PyQt6; Digital Twin PyVista toàn trạm; bộ tuần tự gắp – thả 3 thùng và công cụ dạy tư thế (`taught_poses.json`). | [`SortingStation/README.md`](SortingStation/README.md)<br/>[`HUONG_DAN_VAN_HANH.md`](SortingStation/docs/HUONG_DAN_VAN_HANH.md) |
| [`Webcamandconveyor/too/MachineVision/`](Webcamandconveyor/too/MachineVision/) | **Thị giác máy tính & Băng tải**: Pipeline xử lý ảnh 2K, giải mã QR/Logo/Damage, máy trạng thái chu trình tự động, đồng bộ Supabase và firmware `ESP32 + W5500` v2.1. | [`MachineVision/README.md`](Webcamandconveyor/too/MachineVision/README.md)<br/>[`station_auto_cycle.md`](Webcamandconveyor/too/MachineVision/docs/station_auto_cycle.md) |
| [`robotarm-6-axis/`](robotarm-6-axis/) | **Động học & Firmware Robot 6 trục**: Mô hình động học thuận/nghịch PoE + DLS trích xuất từ CAD, firmware `ESP32-S3` đa tác vụ FreeRTOS, GUI điều khiển độc lập và bộ script hiệu chỉnh khớp. | [`robotarm-6-axis/README.vi.md`](robotarm-6-axis/README.vi.md)<br/>[`Huong_dan_dong_hoc.pdf`](robotarm-6-axis/docs/Huong_dan_dong_hoc_robot_6_truc.pdf)<br/>[`Huong_dan_firmware.pdf`](robotarm-6-axis/docs/Huong_dan_firmware_robot_6_truc.pdf) |
| [`robotarm-6-axis/assets/`](robotarm-6-axis/assets/) & [`src/cad/`](robotarm-6-axis/src/cad/) | **Cơ khí & CAD 3D**: Toàn bộ thiết kế STEP/STL của cánh tay robot v3, cơ cấu hộp số `1:27`, căng đai, giác hút dài, mô hình lắp ráp toàn trạm 267 khối và script OpenCascade sinh chi tiết tự động. | [`assets/README.vi.md`](robotarm-6-axis/assets/README.vi.md) |
| [`dien-dien-tu/`](dien-dien-tu/) | **Điện – Điện tử**: Kiến trúc phần cứng 2 vi điều khiển, sơ đồ nguyên lý mạch băng tải ESP32, bảng phân bổ chân GPIO (pinout), cấu hình dòng driver TMC2209 và danh mục linh kiện (BOM). | [`dien-dien-tu/README.vi.md`](dien-dien-tu/README.vi.md)<br/>[`esp32_contract.md`](Webcamandconveyor/too/MachineVision/docs/esp32_contract.md) |
| [`web-server/`](web-server/) | **Cơ sở dữ liệu & Web**: Schema PostgreSQL trên Supabase, hàm & trigger tự động cập nhật trạng thái đơn hàng, cùng các SQL View phục vụ theo dõi và thống kê sản lượng theo thùng. | [`web-server/README.vi.md`](web-server/README.vi.md)<br/>[`HUONG_DAN_UPLOAD_TRANG_THAI.md`](Webcamandconveyor/too/MachineVision/docs/HUONG_DAN_UPLOAD_TRANG_THAI.md) |

```text
vision-robotic-parcel-sorting/
├── SortingStation/                         # Ứng dụng hợp nhất toàn trạm (HMI + Digital Twin + Sequencer)
│   ├── config/station.yaml                 # Cấu hình bố trí 3D, kết nối phần cứng, tọa độ gắp/thả & ánh xạ Hub
│   ├── sorting_station/                    # Mã nguồn: app, main_window, cell_twin, robot_model, robot_bridge, sorting
│   ├── docs/HUONG_DAN_VAN_HANH.md          # Quy trình bật trạm và xử lý sự cố tại hiện trường
│   ├── scripts/                            # Dựng mesh băng tải, kiểm tra tỉ lệ và chụp ảnh smoke test tự động
│   ├── tests/                              # 22 bài test động học PoE, IK và máy trạng thái phân loại
│   └── run_station.bat                     # Script khởi chạy nhanh trạm hợp nhất trên Windows
├── Webcamandconveyor/too/MachineVision/    # Phân hệ Thị giác máy tính, Băng tải UDP & Đồng bộ Cloud
│   ├── src/machine_vision/                 # Camera worker 30 FPS, QR/Logo/Damage readers, ArrivalDetector, UDP link
│   ├── config/default.yaml                 # Tham số camera 2K, phơi sáng, khổ tem A6/A7/A7_QR28, chu trình tự động
│   ├── firmware/conveyor_sensor/           # Firmware ESP32 + W5500 + BTS7960 + E18-D80NK (v2.1)
│   ├── assets/station_twin/                # Mô hình mesh 3D (.ply) của giá camera, đèn ring, cảm biến
│   ├── docs/                               # Tài liệu kiến trúc, giao thức UDP, SQL schema Supabase
│   └── tests/                              # 184 bài test xử lý ảnh, UDP giả lập, outbox và 52 ca phát lại băng thật
├── robotarm-6-axis/                        # Phân hệ Cánh tay Robot 6 bậc tự do
│   ├── kinematics_poe.py & dong_hoc_step.py# Động học PoE & DLS IK tự trích xuất từ file lắp ráp CAD STEP
│   ├── robotarmver2/                       # Firmware ESP32-S3 điều khiển 6× TMC2209 + bơm/van giác hút
│   ├── assets/                             # Toàn bộ mô hình STEP/STL, URDF, lắp ráp v3, trạm tổng & gói in 3D (A–F)
│   ├── src/cad/ & research/                # Bộ script Python OpenCascade sinh chi tiết CAD & kiểm tra mô-men/va chạm
│   ├── docs/                               # Sách hướng dẫn PDF/HTML về động học và quy hoạch quỹ đạo firmware
│   └── tests/                              # Sketch kiểm tra từng khớp và công cụ hiệu chỉnh tỉ số truyền
├── dien-dien-tu/                           # Sơ đồ đấu nối, bảng chân GPIO, thông số dòng động cơ & BOM phần cứng
├── web-server/                             # Tài liệu tích hợp cơ sở dữ liệu Supabase, trigger & views theo dõi đơn
└── README.md                               # Tài liệu tổng quan hệ thống (file này)
```

---

## 4. Chi tiết kỹ thuật từng phân hệ

### 4.1. Thị giác máy tính (Machine Vision Pipeline)

Phân hệ Vision được thiết kế tối ưu cho môi trường băng tải thực tế với yêu cầu xử lý nhanh, chống chói và chịu được sai lệch gá đặt:

- **Thu nhận ảnh tốc độ cao & Tách luồng**: Sử dụng webcam 2K (`2560×1440 @ 30 FPS`, định dạng `YUY2`), khóa mức phơi sáng thủ công (`exposure = -7`, xấp xỉ `1/128 s`) giúp chống cháy sáng nền tem trắng trên mặt băng tối (nâng tỷ lệ giải mã QR từng khung từ `33–50%` ở chế độ tự động lên `93–100%`). Luồng đọc camera chạy độc lập ở `29.9 FPS`, tách biệt hoàn toàn khỏi luồng tính độ nét (`Laplacian` / `Tenengrad`) và cập nhật giao diện Qt.
- **Giải mã QR đa tầng & Kiểm định độ tin cậy**: Kết hợp `ZXing-C++` làm bộ đọc chính và `OpenCV` làm dự phòng, tự động thử phóng đại vùng cắt (`2.0×`, `3.0×`) và quét bổ sung các khung lân cận trong loạt chụp (`extra_frame_attempts`). Kiện hàng chỉ được công nhận đạt chuẩn đọc khi cùng một mã vận đơn xuất hiện ở tối thiểu `50%` số khung hình trong loạt chụp (`min_qr_read_ratio: 0.5`), giúp loại bỏ chính xác các tem có mã QR bị rách mảng hoặc in nhòe.
- **Chuẩn hóa nhãn neo theo QR & Hỗ trợ đa khổ tem (`A6` / `A7` / `A7_QR28`)**: Sử dụng 4 đỉnh mã QR làm mốc hình học (`QR-anchored similarity transform`) để nắn ảnh tem về hệ quy chiếu chuẩn `1050×1480 px` mà không gây biến dạng phối cảnh lên vùng logo. Mọi ngưỡng kiểm tra hình học được chuẩn hóa theo **độ dài cạnh mã QR**, giúp hệ thống bất biến với độ cao lắp camera.
- **Nhận diện Logo & Phát hiện hư hỏng**: Hỗ trợ đối chiếu đặc trưng `SIFT + Lowe Ratio Test + RANSAC` cho logo đơn vị vận chuyển (có công cụ cắt và hiệu chuẩn mẫu trực tiếp trên GUI) cùng thuật toán phân tích độ nguyên vẹn viền giấy, vết móp cạnh và lỗ thủng bề mặt thùng carton dựa trên đối chiếu ảnh nền băng trống.

### 4.2. Cánh tay Robot 6 bậc tự do: Động học PoE/DLS & Firmware ESP32-S3

#### Cấu hình truyền động cơ điện của 6 khớp

| Khớp | Chức năng | Động cơ & Cơ cấu truyền động | Mật độ xung (Bước/độ) | Dòng RMS (`TMC2209`) |
|---|---|---|---|---|
| **J1** | Xoay đế (Base) | Stepper `42STH38` + Hộp số hành tinh `1:27` + Đai răng `×3` | `360.0` | `1500 mA` |
| **J2** | Khớp vai (Shoulder) | Stepper `42STH38` + Hộp số `1:27` + Đai `×4` *(khóa bảo vệ ở `0°`)* | `480.0` | `500 mA` (trần `700 mA`) |
| **J3** | Khớp khuỷu (Elbow) | Stepper `42STH38` + Hộp số hành tinh `1:27` + Đai răng `×3` | `360.0` | `1770 mA` |
| **J4** | Xoay cẳng tay (Roll) | Stepper `17HS13-0404S-PG5` + Hộp số `1:5.18` | `46.0` | `400 mA` |
| **J5** | Gập cổ tay (Pitch) | Stepper `17PM-K4xx` + Truyền đai `×2.5` | `22.0` | `1400 mA` |
| **J6** | Xoay giác hút (Yaw) | Stepper `17HS3401` truyền trực tiếp + Đầu giác hút chân không | `8.9` | `900 mA` |

#### Mô hình Động học Product of Exponentials (PoE) & Nghịch đảo DLS

Thay vì lập bảng Denavit–Hartenberg (DH) lý tưởng vốn dễ sai lệch `7–12 mm` trên kết cấu robot in 3D, script [`tinh_dong_hoc_tu_step.py`](robotarm-6-axis/src/cad/tinh_dong_hoc_tu_step.py) đọc trực tiếp file lắp ráp `STEP` để trích xuất tâm và véc-tơ trục quay thực của cả 6 khớp vào [`dong_hoc_step.py`](robotarm-6-axis/dong_hoc_step.py):

$$T(q) = e^{[S_1]q_1}\,e^{[S_2]q_2}\cdots e^{[S_6]q_6}\,M$$

- **Đồng nhất tuyệt đối với Digital Twin**: Cùng một chuỗi phép biến đổi Rodrigues được dùng cho cả bộ giải động học và bộ dựng hình PyVista, đạt độ khớp toán học `1e-16` giữa tọa độ tính toán và mô hình 3D.
- **Động học nghịch ưu tiên 2 cấp (Null-space Damped Least Squares)**: Khi khóa cứng khớp vai `J2 = 0°` để bảo vệ dây đai chịu tải, bộ giải lặp $\Delta q = J^T(JJ^T + \lambda^2 I)^{-1}e$ ($\lambda = 0.02$) ưu tiên đưa đầu giác hút tới **đúng tuyệt đối tọa độ $(X, Y, Z)$** (sai số `0.000 mm` tại điểm gắp và các thùng phân loại), đồng thời chiếu mục tiêu giữ đầu hút thẳng đứng vào không gian null của Jacobian vị trí (cho phép nghiêng tối đa `15°`).

#### Kiến trúc Firmware thời gian thực trên ESP32-S3

<p align="center">
  <img src="robotarm-6-axis/docs/huong_dan_firmware/hinh_profile_hinh_thang.png" width="49%" alt="Quy hoạch vận tốc hình thang 1 kHz">
  <img src="robotarm-6-axis/docs/huong_dan_firmware/hinh_dong_bo_khop.png" width="49%" alt="Đồng bộ thời gian về đích 6 khớp">
</p>

- **Giao tiếp gói nhị phân an toàn**: PC và `ESP32-S3` trao đổi khung dữ liệu đóng gói 30 byte (`Header 0xAA55 / 0x55AA` + mã lệnh + trạng thái giác hút + 6 góc `float32` + mã kiểm tra **`CRC16-Modbus`**).
- **Điều khiển chuyển động 3 tầng**:
  1. `MotorTask (5 ms)`: Quy đổi góc mục tiêu sang số bước tuyệt đối, kẹp giới hạn an toàn khớp và tự động nội suy vận tốc đỉnh từng khớp (`moveSynchronized()`) để **cả 6 khớp khởi hành và chạm đích cùng một thời điểm**.
  2. `ProfileTask (1 kHz)`: Cập nhật vận tốc hình thang thời gian thực theo khoảng cách phanh còn lại $v = \min(v_{\max}, \sqrt{2 a d})$, triệt tiêu hiện tượng trượt/mất bước khi khởi động và dừng gấp.
  3. `Hardware Timer ISR (40 kHz)`: Bộ tích lũy pha **DDA (Digital Differential Analyzer)** phát xung `STEP` đồng thời cho cả 6 trục ngay trong một chu kỳ ngắt phần cứng với jitter tối thiểu.

### 4.3. Thiết kế Cơ khí & CAD 3D tham số

Toàn bộ kết cấu cơ khí của cánh tay và trạm phân loại được cải tiến qua nhiều vòng lặp kỹ thuật và tự động hóa bằng mã nguồn Python OpenCascade (`src/cad/`):

<p align="center">
  <img src="robotarm-6-axis/assets/CAD_lap_rap_v3/anh_lap_rap_v3.png" width="45%" alt="Lắp ráp cánh tay robot phiên bản v3">
  <img src="robotarm-6-axis/assets/CAD_tram_tong/tram_phan_loai_tong.png" width="45%" alt="Mô hình lắp ráp toàn trạm phân loại">
</p>

- **Nâng cấp truyền động chịu tải**: Tích hợp hộp số hành tinh `1:27` cho các khớp chịu mô-men lớn (`J1–J3`) kèm đế nâng `J1` cao `43 mm`; bổ sung mặt bích khóa puly chống trượt trục và cơ cấu rãnh trượt / guốc tăng đơ căng đai chủ động cho `J2`, `J3`.
- **Tối ưu mô-men trọng lực & Đầu công tác**: Rút ngắn chiều dài cẳng tay và cụm cổ tay, nghiên cứu mô phỏng cơ cấu lò xo bù trọng lực khớp vai `J2`, đồng thời thiết kế gá giác hút chân không nối dài (`tool_length = 126 mm`) đã kiểm chứng không va chạm với khung băng tải và thành thùng.
- **Sẵn sàng cho chế tạo (3D Print-Ready)**: Toàn bộ chi tiết in 3D (nhựa `PLA` / `PETG`) đã được xoay sẵn hướng đặt tối ưu chịu lực và chia thành các đợt in A–F trong [`robotarm-6-axis/assets/Gui_xuong_in/`](robotarm-6-axis/assets/Gui_xuong_in/).

### 4.4. Hệ thống Điện – Điện tử & Điều khiển băng tải

Hệ thống điện sử dụng kiến trúc **2 vi điều khiển chuyên biệt** giúp cách ly hoàn toàn tải công suất động cơ băng tải khỏi bus điều khiển xung tốc độ cao của robot:

<p align="center">
  <img src="dien-dien-tu/media/so_do_bang_tai_esp32.png" width="75%" alt="Sơ đồ nguyên lý mạch điều khiển băng tải ESP32 + W5500 + BTS7960">
</p>

- **Bộ điều khiển Robot (`ESP32-S3`)**: Giao tiếp PC qua USB Serial (`115200 baud`), điều khiển 6 driver `TMC2209` (cấu hình dòng, vi bước `8/8/8/16/16/16` và chẩn đoán hở mạch/quá nhiệt qua 2 bus `UART1`, `UART2`) cùng module cầu H `L298N` (12V) đóng cắt bơm hút chân không (`GPIO10`) và van điện từ xả khí (`GPIO11`).
- **Bộ điều khiển Băng tải (`ESP32 DevKit V1 + W5500`)**: Giao tiếp qua Ethernet LAN tĩnh (`192.168.2.100`, cổng lệnh UDP `8120`, cổng sự kiện `8121`), lái cầu H công suất cao `BTS7960` (24V DC, xung LEDC `5 kHz`) và đọc cảm biến quang NPN `E18-D80NK` (`GPIO13`, lọc nhiễu phần mềm `15 ms`).
- **Cơ chế an toàn tích hợp trong Firmware Băng tải v2.1**:
  - Chế độ `AUTO:1:<ms>` tự động đếm trễ dừng kiện ngay trên vi điều khiển mà không phụ thuộc độ trễ gói mạng từ PC.
  - **Watchdog 3 giây & Phát hiện đứt cáp LAN (`LinkOFF`)**: Tự động ngắt hoàn toàn động cơ nếu mất liên lạc với phần mềm điều khiển quá `3 s`.
  - **Khóa chéo đảo chiều**: Tự động chèn thời gian chết `150 ms` ngắt cả hai nhánh cầu H trước khi chuyển giữa `FWD` và `REV`, kèm kênh ADC đọc dòng `R_IS` / `L_IS` chống quá tải.

### 4.5. Ứng dụng Trạm hợp nhất (HMI) & Digital Twin 3D

Phân hệ [`SortingStation`](SortingStation/) hợp nhất toàn bộ công cụ vận hành vào một giao diện duy nhất gồm 5 không gian làm việc chuyên biệt:

1. **Trang Vận hành**: Khung hình camera trực tiếp / ảnh kết quả kiểm tra, nút điều khiển chu trình tự động, dải đèn trạng thái hành trình kiện `1 → 5`, khung Digital Twin thu gọn và thống kê năng suất theo ca.
2. **Tab Mô hình 3D (Full-Station Digital Twin)**: Hiển thị mô hình mesh CAD thực của robot 6 trục, băng tải, giá đỡ camera/đèn ring, cảm biến quang và 3 thùng hàng; tự động bám theo góc khớp telemetry thực từ `ESP32-S3` (chuyển mượt sang góc lệnh khi chạy chế độ **Mô phỏng không phần cứng**).
3. **Tab Băng tải & Camera**: Kiểm tra kết nối `PING/PONG`, điều khiển tiến/lùi/dừng có xác nhận `ACK`, theo dõi độ nét quang học và cắt mẫu hiệu chuẩn logo.
4. **Tab Robot**: Bảng điều khiển jog từng khớp, điều khiển tọa độ Descartes (`MoveL`), đóng/ngắt giác hút và lưu tư thế gốc (`HOME`).
5. **Tab Phân loại & Tư thế**: Bảng quản lý tọa độ gắp/thả, chức năng **Dạy tư thế trực tiếp từ vị trí robot thật** (`GHI TƯ THẾ`), kiểm tra tầm với IK trước khi chạy và nhật ký chi tiết từng chu trình.

### 4.6. Cơ sở dữ liệu Đám mây (Supabase) & Đồng bộ Offline-First

- **Tách rời giao tiếp (Database-mediated Decoupling)**: Máy trạm và nền tảng Web chia sẻ chung cơ sở dữ liệu PostgreSQL trên Supabase mà không phụ thuộc API trực tiếp của nhau:
  - Bảng `orders`: Lưu thông tin đơn hàng, mã vận đơn (`tracking_code`), tuyến phân loại (`destination_chute_id`) và trạng thái.
  - Bảng `sorting_logs`: Ghi nhận mọi lượt kiểm tra cùng mã định danh chống trùng `inspection_uuid`, quyết định (`PASS` / `REJECT` / `MANUAL_REVIEW`), loại lỗi và đường dẫn ảnh bằng chứng.
  - Trigger PL/pgSQL `trg_sorting_logs_apply`: Tự động chuyển `orders.status` sang `SORTED` và ghi dấu thời gian `sorted_at` ngay khi nhận bản ghi `PASS`.
  - Hệ thống View quản trị: `v_order_tracking` (hành trình đơn), `v_chute_summary` (sản lượng theo sọt) và `v_sorting_exceptions` (danh sách kiện lỗi/cần kiểm tra lại).
- **Kiến trúc Offline-First không dừng băng**: Danh sách đơn hàng (chỉ gồm các cột định tuyến, không lưu thông tin nhạy cảm) được cache cục bộ và làm mới mỗi `60 s`. Kết quả kiểm tra luôn được ghi tức thời xuống file hàng đợi bền vững `captures/supabase_outbox.jsonl` trước khi luồng nền đẩy lên Supabase (tự động thử lại mỗi `10 s` nếu rớt mạng, bảo toàn dữ liệu cả khi tắt máy đột ngột).

---

## 5. Kết quả thực nghiệm & Kiểm thử tự động

### Thực nghiệm vận hành trên băng tải thật (25/11/2026)

Toàn bộ các phiên chạy thực tế được ghi nhật ký khung hình để có thể phát lại và kiểm chứng định lượng qua mã nguồn:

| Kịch bản thử nghiệm thực tế | Kết quả hệ thống |
|---|---|
| Băng tải chạy trống dưới ánh đèn phản chiếu mạnh trên mặt băng bóng | Không kích hoạt dừng giả (`0` lần dừng nhầm) |
| Kiện hàng tiêu chuẩn, tem vận đơn mới | `100% PASS`, giải mã QR đạt `12/12` khung hình (`~0.5 s/kiện`), dừng chính xác tại điểm gắp |
| Kiện lỗi: tem rách mất góc QR, mã QR mờ nhòe hoặc chập chờn (`< 50%` khung) | `100% REJECT`, băng tải tự động bỏ qua điểm dừng gắp và đẩy kiện rơi đúng vào sọt lỗi |
| Kiện kích thước lớn hoặc đặt chéo dài hơn khung hình camera | Phát hiện đúng thời điểm đầu kiện chạm biên khung để dừng kiểm tra an toàn |
| Hai kiện đặt quá sát nhau (kiện sau bị cuốn qua camera khi kiện trước đang chuyển) | Cảm biến điểm gắp phát hiện, tự động đảo chiều lùi băng đưa kiện về dưới camera kiểm tra: `3/3 PASS` |
| Dải tốc độ vận hành PWM `30 / 40 / 50` & Đồng bộ Cloud | Dừng kiểm tra ổn định (vận hành chuẩn ở `PWM 40`); trigger Supabase cập nhật đơn sang `SORTED` chính xác |

### Kiểm thử phần mềm tự động: **206 bài test đạt (`100% passed`)**

- **Phân hệ `MachineVision` (184 tests)**: Kiểm thử thuật toán xử lý ảnh, giải mã QR/Logo, phát hiện hư hỏng, giao thức UDP với `FakeESP32`, máy trạng thái chu trình tự động hai điểm dừng, cơ chế đồng bộ `outbox` khi mất mạng/khởi động lại, và **52 ca phát lại trực tiếp từ dữ liệu chạy băng tải thật**.
- **Phân hệ `SortingStation` (22 tests)**: Kiểm chứng độ trùng khớp giữa mô hình động học PoE và Digital Twin (`sai số < 1e-16`), ma trận Jacobian, hội tụ IK khứ hồi, từ chối điểm ngoài vùng với, quy trình dạy tư thế và các khóa liên động an toàn (thiếu `ACK` băng tải, chưa lưu gốc `HOME`, sai lệch telemetry).

---

## 6. Hướng dẫn cài đặt & Khởi chạy

### 6.1. Yêu cầu môi trường

- **Hệ điều hành**: Windows 10 / 11 (64-bit).
- **Python**: Phiên bản **3.11** hoặc **3.12** (khuyến nghị Python 3.12).
- **Phần cứng tùy chọn**: Phần mềm hỗ trợ mở đầy đủ giao diện HMI và chạy mô phỏng Digital Twin 3D ngay cả khi chưa cắm Webcam, ESP32 băng tải hay Cánh tay Robot.

### 6.2. Cài đặt môi trường ảo dùng chung (tại thư mục gốc repository)

> Đặt môi trường `.venv` ngay tại thư mục gốc `vision-robotic-parcel-sorting` để script `SortingStation\run_station.bat` tự động nhận diện.

```powershell
# 1. Tạo môi trường ảo Python tại thư mục gốc dự án
python -m venv .venv

# 2. Nâng cấp pip và cài đặt thư viện cho phân hệ Robot 6 trục + Digital Twin 3D (PyQt6, PyVista, VTK, SciPy...)
.\.venv\Scripts\python.exe -m pip install --upgrade pip
.\.venv\Scripts\python.exe -m pip install -r robotarm-6-axis\requirements.txt

# 3. Cài đặt gói MachineVision kèm bộ thư viện kiểm thử (dev) và kết nối Supabase (database)
.\.venv\Scripts\python.exe -m pip install -e "Webcamandconveyor\too\MachineVision[dev,database]"
```

### 6.3. Cấu hình kết nối Supabase (Tùy chọn)

Tạo file `Webcamandconveyor\too\MachineVision\.env` (sao chép từ `.env.example`) với thông tin Project Supabase của bạn:

```env
SUPABASE_URL=https://<project-id>.supabase.co
SUPABASE_KEY=<service-role-or-station-key>
```

*(Nếu không tạo file `.env`, hệ thống tự động vận hành ở **Chế độ kiểm tra cục bộ — Local Test Mode** mà không phát sinh lỗi).*

### 6.4. Các lệnh khởi chạy & Kiểm thử

Chạy các lệnh sau từ thư mục gốc repository:

| Tác vụ | Lệnh thực thi |
|---|---|
| **Khởi chạy Trạm hợp nhất (Khuyến nghị)** | `SortingStation\run_station.bat` |
| **Khởi chạy riêng GUI Cánh tay Robot 6 trục** | `cd robotarm-6-axis` rồi chạy `..\.venv\Scripts\python.exe main.py` |
| **Khởi chạy riêng GUI Thị giác & Băng tải** | `cd Webcamandconveyor\too\MachineVision` rồi chạy `..\..\..\.venv\Scripts\python.exe -m machine_vision.app --config config\default.yaml` |
| **Chạy bộ kiểm thử tự động `SortingStation`** | `cd SortingStation` rồi chạy `..\.venv\Scripts\python.exe -m pytest -q` |
| **Chạy bộ kiểm thử tự động `MachineVision`** | `cd Webcamandconveyor\too\MachineVision` rồi chạy `..\..\..\.venv\Scripts\python.exe -m pytest -q` |
| **Đóng gói file thực thi Windows (`MachineVision.exe`)** | `cd Webcamandconveyor\too\MachineVision` → cài `.[build]` → `..\..\..\.venv\Scripts\python.exe scripts\build_windows_exe.py` |

### 6.5. Nạp Firmware cho Vi điều khiển

- **Firmware Cánh tay Robot (`ESP32-S3`)**: Mở [`robotarm-6-axis/robotarmver2/robotarmver2.ino`](robotarm-6-axis/robotarmver2/robotarmver2.ino) trên Arduino IDE (chọn board `ESP32S3 Dev Module`, cài thư viện `TMCStepper`) và nạp qua USB (hoặc dùng bản `.bin` biên dịch sẵn trong `robotarmver2/firmware_xuat/`).
- **Firmware Băng tải (`ESP32 + W5500`)**: Mở [`Webcamandconveyor/too/MachineVision/firmware/conveyor_sensor/conveyor_sensor.ino`](Webcamandconveyor/too/MachineVision/firmware/conveyor_sensor/conveyor_sensor.ino) trên Arduino IDE (Arduino-ESP32 core 3.x, board `DOIT ESP32 DEVKIT V1`). Cấu hình IPv4 card Ethernet máy tính về cùng lớp mạng `192.168.2.10 / 255.255.255.0`. Xem chi tiết tại [`NAP_FIRMWARE.md`](Webcamandconveyor/too/MachineVision/firmware/conveyor_sensor/NAP_FIRMWARE.md).

---

## 7. Quy trình hiệu chuẩn & An toàn vận hành

Trước khi kích hoạt chế độ gắp – thả tự động trên phần cứng thật, thực hiện tuần tự các bước kiểm tra an toàn sau:

1. **Cấp nguồn đúng thứ tự**: Bật nguồn động lực `24 V` cho hệ driver `TMC2209` và `BTS7960` **trước** khi cắm cáp USB vào `ESP32-S3` để toàn bộ 6 driver khởi tạo giao tiếp UART thành công (`[DIAG] J1..J6 OK`). Đảm bảo nối chung `GND` giữa nguồn `24 V`, `12 V` và các vi điều khiển.
2. **Chụp ảnh nền băng tải trống**: Đảm bảo đèn chiếu sáng ổn định, lấy hết vật cản khỏi băng tải và nhấn **Chụp nền trống** trên trang Vận hành mỗi khi thay đổi góc camera hoặc điều kiện ánh sáng.
3. **Lưu gốc tọa độ (`HOME`) & Dạy tư thế (`Teach Pose`)**: Đưa cánh tay robot về tư thế chuẩn cơ khí, nhấn **Lưu Gốc** trên tab Robot. Khuyến nghị jog thực tế tới điểm gắp và tâm 3 thùng để ghi lại tư thế chuẩn vào `SortingStation/config/taught_poses.json`.
4. **Giám sát dừng khẩn**: Luôn bố trí công tắc ngắt nguồn động lực vật lý (`E-Stop`) trong tầm tay. Nút **Dừng toàn trạm** trên phần mềm gửi lệnh dừng khẩn qua phần mềm (UDP/Serial) và không thay thế công tắc cắt điện cơ khí.

---

## 8. Phạm vi dữ liệu bảo mật không đưa lên Git

Để đảm bảo an toàn thông tin cá nhân và tuân thủ giới hạn lưu trữ mã nguồn:

| Thành phần được lược bỏ | Lý do & Giải pháp thay thế |
|---|---|
| File `.env` chứa khóa truy cập Supabase | Bảo mật thông tin xác thực; khởi tạo cục bộ từ file mẫu `.env.example`. |
| Thư mục `captures/`, `dataset/station_runs/` | Ảnh chụp tem vận đơn thực tế có chứa họ tên, số điện thoại và địa chỉ người nhận. Các test phát lại sẽ tự động bỏ qua (`skip`) nếu thiếu thư mục ảnh này. |
| Trọng số các mô hình thử nghiệm (`SAM2`, `DINOv2`) | Dung lượng lớn, có thể tải lại tự động từ Hugging Face khi chạy script đánh giá ngoại tuyến. |
| Các file lắp ráp `.STEP` thô vượt quá `100 MB` | Đã được đóng gói nén không suy hao dưới định dạng `.step.zip` trong [`CAD_lap_rap_v3/`](robotarm-6-axis/assets/CAD_lap_rap_v3/) và [`CAD_tram_tong/`](robotarm-6-axis/assets/CAD_tram_tong/). |

---

## 9. Tác giả

- **ĐÀO MẠNH NGỌC**
- Ngành Công nghệ Kỹ thuật Cơ điện tử — Trường Đại học Công nghệ, Đại học Quốc gia Hà Nội (**VNU-UET**)
- Email: [23021316@vnu.edu.vn](mailto:23021316@vnu.edu.vn)
- GitHub: [github.com/manhngoc2682005](https://github.com/manhngoc2682005)
