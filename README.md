# DE10-Standard SoC: 8-Point FFT / IFFT Polynomial Multiplier

Đồ án cuối kỳ thiết kế hệ thống SoC trên kit **Terasic DE10-Standard (Cyclone V `5CSXFC6D6F31C6`, 50 MHz)** thực hiện phép **nhân hai đa thức bậc $\le 3$** thông qua hai IP phần cứng tự thiết kế (`fft_8pt`, `ifft_8pt`) giao tiếp Avalon-MM với CPU mềm **Nios II/e**.

## Kiến trúc hệ thống
- **Phần cứng IP tự thiết kế (Avalon-MM Slave, Fixed-Point Q16 twiddle + làm tròn đối xứng):**
  - [`fft_8pt.v`](fft_8pt.v) / [`fft_hw.tcl`](fft_hw.tcl): FFT Radix-2 DIT 8 điểm (Stage 1–2 không dùng bộ nhân, Stage 3 dùng Q16 có làm tròn, hỗ trợ `is_busy`, `is_done`, `wr_cnt` và soft-reset).
  - [`ifft_8pt.v`](ifft_8pt.v) / [`ifft_hw.tcl`](ifft_hw.tcl): IFFT 8 điểm bằng phương pháp liên hợp + chia 8 có làm tròn (`div8_round`).
- **Tích hợp hệ thống Qsys ([`system.qsys`](system.qsys)):**
  - `nios2_gen2_0` (50 MHz), `onchip_memory2_0` (64 KB, `0x00000..0x0FFFF`), `jtag_uart_0` (`0x11088`), `timer_0` (`0x11000`), `fft_0` (`0x11040`), `ifft_0` (`0x11060`).
  - Các PIO nối ra ngoại vi board: `pio_hex3_0` (`0x11020`), `pio_hex5_4` (`0x11030`), `pio_led` (`0x11090`), `pio_sw` (`0x110A0`), `pio_key` (`0x110B0`).
- **Firmware ([`software/bai1/source.c`](software/bai1/source.c)):**
  - Chuẩn dữ liệu **Q24.8** (`<< 8`, làm tròn đối xứng `round_q8`, phạm vi hệ số an toàn `[-200..200]`).
  - Giao tiếp tương tác JTAG UART (hỗ trợ nhập liệu, echo, Backspace, kiểm tra hợp lệ), tự đối chứng với tích chập tham chiếu (`PASS / FAIL`), đo chu kỳ thực thi **HW IP vs SW C** bằng `timer_0`, và điều khiển trực tiếp `HEX5..0` / `LEDR[9:0]` / `SW` / `KEY`.

## Kết quả biên dịch & kiểm chứng
- **ModelSim (`sim/tb_fft_ifft.v`):** `0 errors, 0 warnings` (pass soft-reset và 4 bộ đa thức từ `(1+x)^2` đến biên `±200`).
- **Quartus Prime 18.1 (`CLOCK_50 = 50 MHz`):**
  - `Fmax = 56.68 MHz`, Setup Slack = `+2.356 ns` (Slow 85C) / `+2.317 ns` (Slow 0C), Hold Slack = `+0.128 ns`, `TNS = 0.000`.
  - Tài nguyên: `4,800 ALMs (11%)`, `16 / 112 DSP Blocks (14%)`, `69 RAM Blocks (12%)`.

## Chạy nhanh trên kit DE10-Standard
Firmware đã được nhúng sẵn vào [`output_files/top_soc_fft.sof`](output_files/top_soc_fft.sof). Trong **Nios II Command Shell**:

```bash
quartus_pgm -m jtag -o "p;output_files/top_soc_fft.sof@2" && nios2-terminal
```
Hoặc nạp lại riêng ELF rồi mở terminal:
```bash
nios2-download -g software/bai1/bai1.elf && nios2-terminal
```

### Mô phỏng ModelSim
```tcl
cd sim
do run_sim.do
```

## Điều khiển trên board DE10-Standard
- **`KEY[0]`**: Reset toàn hệ thống (tự chạy Preset 1).
- **`KEY[1]`**: Xoay vòng 4 bộ đa thức Demo Preset.
- **`KEY[2]`**: Chạy lại Benchmark tốc độ HW vs SW bằng `timer_0`.
- **`KEY[3]`**: Soft-reset IP FFT/IFFT và xóa hiển thị.
- **`SW[2:0]`**: Chọn bậc `i` (`0..7`) để xem giá trị có dấu của hệ số `C[i]` trên `HEX5..HEX0` (`HEX5` = bậc `i`, `HEX4..0` = `C[i]`).
- **`SW[9]`**: `0` = xem `C[i]`; `1` = xem số chu kỳ xung nhịp phần cứng (`hw_cycles`).
- **`LEDR[9:0]`**: `LEDR[7:0]` sáng khi `C[i] != 0`, `LEDR[8]` = `PASS`, `LEDR[9]` = Ready.
