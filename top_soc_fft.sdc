# 50 MHz system clock on DE10-Standard (20.000 ns period)
create_clock -name CLOCK_50 -period 20.000 [get_ports {CLOCK_50}]

# Automatically derive clock uncertainty for Cyclone V
derive_clock_uncertainty

# Asynchronous board human-interface I/Os (push-buttons, switches, LEDs, 7-seg displays)
set_false_path -from [get_ports {KEY[*]}] -to *
set_false_path -from [get_ports {SW[*]}]  -to *
set_false_path -from * -to [get_ports {LEDR[*]}]
set_false_path -from * -to [get_ports {HEX0[*] HEX1[*] HEX2[*] HEX3[*] HEX4[*] HEX5[*]}]
