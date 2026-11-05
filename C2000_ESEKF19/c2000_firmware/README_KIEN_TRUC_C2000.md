# HƯỚNG DẪN KIẾN TRÚC FIRMWARE ĐA NHÂN DUAL-CORE TI C2000 (`TMS320F28379D`)
## Phân Tầng Chức Năng, Bộ Nhớ Dùng Chung (Shared Memory) & Quy Trình Vận Hành HIL

---

## 1. Tổng Quan Kiến Trúc Phần Cứng TMS320F28379D

Vi điều khiển **TI C2000 TMS320F28379D (Delfino Dual-Core)** là dòng DSP hiệu năng cao chuyên dụng cho điều khiển thời gian thực và dẫn đường quán tính:
- **Nhân 1 (CPU1 - 200 MHz):** Đảm nhiệm làm **Master Executive**: quản lý ngoại vi truyền thông tốc độ cao (SCIA UART FIFO 921600 bps), tính kiểm tra toàn vẹn dữ liệu phần cứng VCU-II CRC-16, đồng xử lý CLA1 và điều phối luồng dữ liệu sang CPU2.
- **Nhân 2 (CPU2 - 200 MHz):** Đảm nhiệm làm **Dedicated Math Engine**: dành 100% tài nguyên tính toán dấu phẩy động 32-bit (FPU32) và bộ tăng tốc lượng giác phần cứng (TMU0) để thực thi giải thuật lọc dẫn đường quán tính **ES-EKF 19 trạng thái** (tự hiệu chuẩn online DVL Scale Factor & Boresight 3 trục).
- **Bộ nhớ Dùng chung Phần cứng (Hardware Shared Memory):**
  * `CPU1_TO_CPU2_MSGRAM` (`0x0003FC00`, 1K Words): Chứa gói dữ liệu cảm biến do CPU1 đẩy sang.
  * `CPU2_TO_CPU1_MSGRAM` (`0x0003F800`, 1K Words): Chứa nghiệm ước lượng 20 trạng thái do CPU2 tính toán xong đẩy về.
  * `Global Shared RAM (GS RAM 64K Words)`: GS0-GS1 dành cho CPU1 (8K Words), GS2-GS15 dành trọn vẹn cho CPU2 (56K Words).
  * `Thanh ghi IPC phần cứng (IpcRegs tại 0x00050000)`: Sử dụng `IPC_FLAG0` (CPU1 gọi CPU2) và `IPC_FLAG1` (CPU2 báo hoàn tất về CPU1).

---

## 2. Cấu Trúc Thư Mục Phân Tầng Module Hóa (Directory Structure)

Thư mục `c2000_firmware/` được phân chia thành **4 phân tầng độc lập**, tách biệt rõ ràng theo từng nhân và tầng chức năng:

```text
c2000_firmware/
├── build/                           <-- [CÔ LẬP TOÀN BỘ FILE SINH TỰ ĐỘNG - KHÔNG ĐỂ RÁC Ở NGOÀI]
│   ├── cpu1/                        - Chứa toàn bộ file đối tượng .obj, .pp trung gian của CPU1
│   ├── cpu2/                        - Chứa toàn bộ file đối tượng .obj, .pp trung gian của CPU2
│   └── bin/                         - Chứa file thực thi nhị phân cuối: cpu1_master.out, cpu2_esekf.out, .map
│
├── common/                          <-- [TẦNG DÙNG CHUNG CHO CẢ 2 NHÂN]
│   ├── include/
│   │   ├── c2000_hw_regs.h          - Bản đồ thanh ghi phần cứng F28379D (ClkCfg, Gpio, Sci, Ipc, MemCfg)
│   │   ├── c2000_hil_protocol.h     - Cấu trúc gói tin nhị phân HIL 104-byte, magic 0x55AA, CRC-16
│   │   ├── c2000_shared_ipc.h       - Khai báo cấu trúc Shared Memory MSGRAM/GS RAM & cờ IPC liên nhân
│   │   └── c2000_bsp_sys.h          - Khai báo khởi tạo xung nhịp 200 MHz, CpuTimer0 (5ns), LED
│   └── src/
│       ├── c2000_bsp_sys.c          - Triển khai cấu hình PLL 200 MHz, CpuTimer0 và GPIO LED LD2/LD3
│       └── c2000_shared_ipc.c       - Triển khai cơ chế Shared Memory + IPC Handshake chống deadlock
│
├── cpu1_master/                     <-- [NHÂN 1: MASTER I/O, UART 921600 BPS, CLA1, IPC DISPATCHER]
│   ├── app/
│   │   └── c2000_cpu1_main.c        - Vòng lặp chính 100 Hz của CPU1: Nhận UART -> CLA1 -> Gửi IPC -> Xuất UART
│   ├── drivers/
│   │   ├── c2000_scia_driver.h/.c   - Driver UART SCIA 16-level FIFO tốc độ cao 921600 bps (GPIO42/43)
│   │   ├── c2000_vcu2_crc.h/.c      - Bộ tăng tốc bảng tra nhanh VCU-II CRC-16-CCITT (< 2 us/gói)
│   │   └── c2000_cla_preproc.h/.c   - Module tiền xử lý cảm biến & kiểm tra ngưỡng qua CLA1 Message RAM
│   ├── linker/
│   │   └── 2837xD_RAM_cpu1.cmd      - Linker command file phân bổ bộ nhớ riêng cho CPU1 (RAMGS0_GS1, RAMLS0)
│   └── build_cpu1.bat               - Script biên dịch riêng cho CPU1 -> build/bin/cpu1_master.out
│
├── cpu2_esekf/                      <-- [NHÂN 2: DEDICATED ES-EKF19 NAVIGATION CO-PROCESSOR]
│   ├── app/
│   │   └── c2000_cpu2_main.c        - Vòng lặp thời gian thực của CPU2: Nhận IPC0 -> Giải ESEKF -> Phất cờ IPC1
│   ├── esekf_engine/
│   │   ├── c2000_esekf_core.h/.c    - Tầng cầu nối tích hợp thuật toán ma trận thưa F*P*F', Joseph update
│   │   └── (Liên kết 15 file C codegen toán học trong ../codegen_src/)
│   ├── linker/
│   │   └── 2837xD_RAM_cpu2.cmd      - Linker command file phân bổ bộ nhớ riêng cho CPU2 (RAMGS2_GS15 56KB, RAMLS4_LS5)
│   └── build_cpu2.bat               - Script biên dịch riêng cho CPU2 -> build/bin/cpu2_esekf.out
│
├── target_config/                   <-- [CẤU HÌNH NẠP MẠCH JTAG XDS100v2]
│   └── TMS320F28379D_XDS100v2.ccxml - File cấu hình chuẩn JTAG cho LaunchPad TMS320F28379D
│
├── Makefile                         <-- [MAKEFILE CHUẨN GNU MAKE / TI GMAKE]
├── make.bat                         <-- [CLI TIỆN ÍCH WINDOWS: make, make flash, make clean]
├── CMakeLists.txt                   <-- [CẤU HÌNH CMAKE CHO CÁC IDE HIỆN ĐẠI]
├── build_all_dual_core.bat          <-- [SCRIPT MASTER GỌI make all & make flash]
├── build_and_flash_c2000.bat        <-- [FORWARDER GỌI make flash]
└── README_KIEN_TRUC_C2000.md        <-- [TÀI LIỆU NÀY]
```

---

## 3. Sơ Đồ Luồng Dữ Liệu & Phân Công Nhiệm Vụ Trong Chu Kỳ 100 Hz ($10,000\ \mu\text{s}$)

```text
[PC MATLAB Master] 
       │
       │ (1) Gửi gói TX 104-byte qua UART 921600 bps (Thời gian truyền chỉ 1.13 ms)
       ▼
[CPU1 Master: SCIA FIFO] ────► [VCU-II: Kiểm tra CRC-16 (< 2 us)]
                                         │
                                         ▼
                               [CLA1: Tiền xử lý cảm biến (15 us)]
                                         │
                                         ▼
                               [Shared Memory: Ghi 0x03FC00 & Bật IPC_FLAG0]
                                         │
 ┌───────────────────────────────────────┘
 ▼
[CPU2 Co-Processor: Nhận cờ IPC_FLAG0]
       │
       ├─► Bắt đầu đo thời gian CpuTimer0 (Độ phân giải 5 ns)
       ├─► [esekf19_align] nếu đang căn chỉnh ban đầu
       ├─► [esekf19_step]  nếu đang chạy điều hướng:
       │     * Tích phân Quaternion Lie Algebra SO(3)
       │     * Cập nhật hiệp phương sai ma trận thưa F*P*F'
       │     * Cập nhật đo lường Joseph Rank-1 (Áp kế, Từ kế)
       │     * Cập nhật đo lường Joseph Rank-3 (DVL + Boresight + Scale Factor)
       ├─► Ghi nghiệm 20 trạng thái vào CPU2_TO_CPU1_MSGRAM (0x03F800)
       └─► Phất cờ phần cứng IPC_FLAG1 báo hoàn tất về CPU1
                 │
 ┌───────────────┘
 ▼
[CPU1 Master: Nhận cờ IPC_FLAG1]
       │
       ├─► Đọc nghiệm từ 0x03F800
       ├─► Đóng gói gói RX 104-byte kèm Header 0x55AA + VCU-II CRC-16
       ├─► Bật tắt LED LD2/LD3 báo trạng thái chu kỳ
       └─► Đẩy ra SCIA TX FIFO về PC MATLAB
                 │
                 ▼
          [PC MATLAB HIL Live Cockpit]
```

---

## 4. Hướng Dẫn Biên Dịch & Nạp Code Bằng Makefile / make.bat

Hệ thống cung cấp `Makefile` chuẩn GNU Make và wrapper `make.bat` cho Windows. Mọi file trung gian `.obj`, `.pp` đều được cô lập tuyệt đối trong thư mục `build/`, không bao giờ làm bẩn thư mục mã nguồn:

### Các Lệnh make Thường Dùng:
```cmd
make               # Biên dịch cả 2 nhân CPU1 & CPU2 vào build/bin/
make flash         # Biên dịch và nạp cả 2 nhân xuống chip TI C2000 qua JTAG XDS100v2
make cpu1          # Chỉ biên dịch CPU1 Master
make cpu2          # Chỉ biên dịch CPU2 ES-EKF Engine
make flash-cpu1    # Nạp riêng CPU1
make flash-cpu2    # Nạp riêng CPU2
make clean         # Dọn dẹp sạch toàn bộ file .obj, .out, .map trong build/
make help          # Xem danh sách lệnh trợ giúp
```

Hoặc chạy nhanh bằng script master:
```cmd
build_all_dual_core.bat
```

### Cách 2: Mở & Nạp Bằng Code Composer Studio (CCS 21)
1. Trong CCS Theia, mở thư mục `c2000_firmware`.
2. File cấu hình JTAG nằm tại `target_config/TMS320F28379D_XDS100v2.ccxml`.
3. File nhị phân nạp nằm tại `build/bin/cpu1_master.out` (CPU1) và `build/bin/cpu2_esekf.out` (CPU2).
1. Mở CCS 21 -> `File` -> `Open Projects from File System...` (hoặc `Open Folder`) -> Trỏ vào:
   `C:\Users\Thinkpad\Desktop\BORESIGHT_ES_EKF\C2000_ESEKF19\c2000_firmware`
2. Mở tab **Target Configurations** (menu `View` -> `Target Configurations`).
3. Chuột phải vào `target_config/TMS320F28379D_XDS100v2.ccxml` -> Chọn **Launch Selected Configuration**.
4. Cửa sổ Debug hiện ra danh sách các core của chip:
   - Chuột phải vào **Texas Instruments XDS100v2 USB Debug Probe/C28xx_CPU1** -> Chọn **Connect Target**.
   - Chọn menu `Run` -> `Load` -> `Load Program...` -> Chọn file:
     `cpu1_master\cpu1_master.out`
   - Chuột phải vào **Texas Instruments XDS100v2 USB Debug Probe/C28xx_CPU2** -> Chọn **Connect Target**.
   - Chọn menu `Run` -> `Load` -> `Load Program...` -> Chọn file:
     `cpu2_esekf\cpu2_esekf.out`
5. Nhấn **Resume (F8)** trên cả CPU1 và CPU2. Quan sát đèn **LED Xanh LD2 (GPIO31)** và **LED Đỏ LD3 (GPIO34)** trên mạch C2000 nháy sáng báo hiệu hệ điều hành đa nhân đã sẵn sàng nhận lệnh từ MATLAB!
