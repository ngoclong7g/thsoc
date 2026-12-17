module top_soc_fft (
    input  wire       CLOCK_50,
    input  wire [3:0] KEY,
    input  wire [9:0] SW,
    output wire [9:0] LEDR,
    output wire [6:0] HEX0,
    output wire [6:0] HEX1,
    output wire [6:0] HEX2,
    output wire [6:0] HEX3,
    output wire [6:0] HEX4,
    output wire [6:0] HEX5
);

    wire [31:0] hex3_0_bus;
    wire [15:0] hex5_4_bus;

    assign HEX0 = hex3_0_bus[6:0];
    assign HEX1 = hex3_0_bus[14:8];
    assign HEX2 = hex3_0_bus[22:16];
    assign HEX3 = hex3_0_bus[30:24];
    assign HEX4 = hex5_4_bus[6:0];
    assign HEX5 = hex5_4_bus[14:8];

    system u_system (
        .clk_clk       (CLOCK_50),
        .reset_reset_n (KEY[0]),
        .key_export    (KEY[3:1]),
        .sw_export     (SW),
        .led_export    (LEDR),
        .hex3_0_export (hex3_0_bus),
        .hex5_4_export (hex5_4_bus)
    );

endmodule
