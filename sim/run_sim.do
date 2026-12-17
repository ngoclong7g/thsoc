vlib work
vlog ../fft_8pt.v ../ifft_8pt.v tb_fft_ifft.v
vsim -voptargs=+acc work.tb_fft_ifft

add wave -divider "Clock & Reset"
add wave /tb_fft_ifft/clk
add wave /tb_fft_ifft/reset_n

add wave -divider "FFT_8PT Avalon-MM & FSM"
add wave -radix unsigned /tb_fft_ifft/fft_address
add wave /tb_fft_ifft/fft_write
add wave /tb_fft_ifft/fft_read
add wave -radix decimal /tb_fft_ifft/fft_writedata
add wave -radix decimal /tb_fft_ifft/fft_readdata
add wave -radix unsigned /tb_fft_ifft/u_fft/state
add wave /tb_fft_ifft/u_fft/is_busy
add wave /tb_fft_ifft/u_fft/is_done
add wave -radix unsigned /tb_fft_ifft/u_fft/wr_cnt

add wave -divider "IFFT_8PT Avalon-MM & FSM"
add wave -radix unsigned /tb_fft_ifft/ifft_address
add wave /tb_fft_ifft/ifft_write
add wave /tb_fft_ifft/ifft_read
add wave -radix decimal /tb_fft_ifft/ifft_writedata
add wave -radix decimal /tb_fft_ifft/ifft_readdata
add wave -radix unsigned /tb_fft_ifft/u_ifft/state
add wave /tb_fft_ifft/u_ifft/is_busy
add wave /tb_fft_ifft/u_ifft/is_done
add wave -radix unsigned /tb_fft_ifft/u_ifft/wr_cnt

run -all
wave zoom full
