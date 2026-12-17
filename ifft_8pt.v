module ifft_8pt (
    input  wire               clk,
    input  wire               reset_n,

    input  wire        [2:0]  avs_address,
    input  wire               avs_write,
    input  wire               avs_read,
    input  wire signed [31:0] avs_writedata,
    output reg  signed [31:0] avs_readdata
);

    localparam [2:0] ST_IDLE   = 3'd0,
                     ST_BITREV = 3'd1,
                     ST_STAGE1 = 3'd2,
                     ST_STAGE2 = 3'd3,
                     ST_STAGE3 = 3'd4,
                     ST_SCALE  = 3'd5,
                     ST_DONE   = 3'd6;

    reg [2:0] state;
    reg       is_busy;
    reg       is_done;

    reg signed [31:0] tmp_real;
    reg        [2:0]  wr_cnt;
    reg        [2:0]  rd_idx;

    reg signed [31:0] buf_real [0:7];
    reg signed [31:0] buf_imag [0:7];

    // Multiply 33-bit signed value by (sqrt(2)/2) in Q16 (46341 / 65536) with rounding
    function automatic signed [31:0] mul_inv_sqrt2_q16;
        input signed [32:0] x;
        reg signed [63:0] x64;
        reg signed [63:0] prod;
        begin
            x64  = {{31{x[32]}}, x};
            prod = (x64 * 64'sd46341) + 64'sd32768;
            mul_inv_sqrt2_q16 = $signed(prod[47:16]);
        end
    endfunction

    // Divide signed 32-bit value by 8 with symmetric half-up rounding
    function automatic signed [31:0] div8_round;
        input signed [31:0] val;
        reg signed [32:0] sum33;
        begin
            sum33 = $signed({val[31], val}) + 33'sd4;
            div8_round = $signed({{2{sum33[32]}}, sum33[32:3]});
        end
    endfunction

    wire signed [32:0] s5_add = $signed({buf_real[5][31], buf_real[5]}) + $signed({buf_imag[5][31], buf_imag[5]});
    wire signed [32:0] s5_sub = $signed({buf_imag[5][31], buf_imag[5]}) - $signed({buf_real[5][31], buf_real[5]});
    wire signed [31:0] w1_re  = mul_inv_sqrt2_q16(s5_add);
    wire signed [31:0] w1_im  = mul_inv_sqrt2_q16(s5_sub);

    wire signed [32:0] s7_add = $signed({buf_real[7][31], buf_real[7]}) + $signed({buf_imag[7][31], buf_imag[7]});
    wire signed [32:0] s7_sub = $signed({buf_imag[7][31], buf_imag[7]}) - $signed({buf_real[7][31], buf_real[7]});
    wire signed [31:0] w3_re  =  mul_inv_sqrt2_q16(s7_sub);
    wire signed [31:0] w3_im  = -mul_inv_sqrt2_q16(s7_add);

    always @(posedge clk or negedge reset_n) begin
        if (!reset_n) begin
            state        <= ST_IDLE;
            is_busy      <= 1'b0;
            is_done      <= 1'b0;
            tmp_real     <= 32'sd0;
            wr_cnt       <= 3'd0;
            rd_idx       <= 3'd0;
            avs_readdata <= 32'sd0;

            buf_real[0] <= 32'sd0; buf_imag[0] <= 32'sd0;
            buf_real[1] <= 32'sd0; buf_imag[1] <= 32'sd0;
            buf_real[2] <= 32'sd0; buf_imag[2] <= 32'sd0;
            buf_real[3] <= 32'sd0; buf_imag[3] <= 32'sd0;
            buf_real[4] <= 32'sd0; buf_imag[4] <= 32'sd0;
            buf_real[5] <= 32'sd0; buf_imag[5] <= 32'sd0;
            buf_real[6] <= 32'sd0; buf_imag[6] <= 32'sd0;
            buf_real[7] <= 32'sd0; buf_imag[7] <= 32'sd0;
        end else begin
            // Soft-reset command via write to status/control register (addr 2, bit 0 = 1)
            if (avs_write && (avs_address == 3'd2) && avs_writedata[0]) begin
                state    <= ST_IDLE;
                is_busy  <= 1'b0;
                is_done  <= 1'b0;
                wr_cnt   <= 3'd0;
                rd_idx   <= 3'd0;
                tmp_real <= 32'sd0;
            end else begin
                if (avs_write) begin
                    case (avs_address)
                        3'd0: begin
                            if (!is_busy) begin
                                tmp_real <= avs_writedata;
                            end
                        end
                        3'd1: begin
                            if (!is_busy) begin
                                buf_real[wr_cnt] <= tmp_real;
                                buf_imag[wr_cnt] <= avs_writedata;
                                is_done          <= 1'b0;
                                if (wr_cnt == 3'd7) begin
                                    wr_cnt  <= 3'd0;
                                    is_busy <= 1'b1;
                                    state   <= ST_BITREV;
                                end else begin
                                    wr_cnt <= wr_cnt + 3'd1;
                                end
                            end
                        end
                        3'd3: rd_idx <= avs_writedata[2:0];
                        default: ;
                    endcase
                end

                case (state)
                    ST_IDLE: begin
                        // Waiting for 8 samples via Avalon-MM
                    end

                    ST_BITREV: begin
                        // Bit-reverse + input conjugation: IFFT(X) = (1/8) * conj(FFT(conj(X)))
                        buf_real[0] <=  buf_real[0]; buf_imag[0] <= -buf_imag[0];
                        buf_real[1] <=  buf_real[4]; buf_imag[1] <= -buf_imag[4];
                        buf_real[2] <=  buf_real[2]; buf_imag[2] <= -buf_imag[2];
                        buf_real[3] <=  buf_real[6]; buf_imag[3] <= -buf_imag[6];
                        buf_real[4] <=  buf_real[1]; buf_imag[4] <= -buf_imag[1];
                        buf_real[5] <=  buf_real[5]; buf_imag[5] <= -buf_imag[5];
                        buf_real[6] <=  buf_real[3]; buf_imag[6] <= -buf_imag[3];
                        buf_real[7] <=  buf_real[7]; buf_imag[7] <= -buf_imag[7];
                        state <= ST_STAGE1;
                    end

                    ST_STAGE1: begin
                        buf_real[0] <= buf_real[0] + buf_real[1]; buf_imag[0] <= buf_imag[0] + buf_imag[1];
                        buf_real[1] <= buf_real[0] - buf_real[1]; buf_imag[1] <= buf_imag[0] - buf_imag[1];

                        buf_real[2] <= buf_real[2] + buf_real[3]; buf_imag[2] <= buf_imag[2] + buf_imag[3];
                        buf_real[3] <= buf_real[2] - buf_real[3]; buf_imag[3] <= buf_imag[2] - buf_imag[3];

                        buf_real[4] <= buf_real[4] + buf_real[5]; buf_imag[4] <= buf_imag[4] + buf_imag[5];
                        buf_real[5] <= buf_real[4] - buf_real[5]; buf_imag[5] <= buf_imag[4] - buf_imag[5];

                        buf_real[6] <= buf_real[6] + buf_real[7]; buf_imag[6] <= buf_imag[6] + buf_imag[7];
                        buf_real[7] <= buf_real[6] - buf_real[7]; buf_imag[7] <= buf_imag[6] - buf_imag[7];

                        state <= ST_STAGE2;
                    end

                    ST_STAGE2: begin
                        buf_real[0] <= buf_real[0] + buf_real[2]; buf_imag[0] <= buf_imag[0] + buf_imag[2];
                        buf_real[2] <= buf_real[0] - buf_real[2]; buf_imag[2] <= buf_imag[0] - buf_imag[2];

                        buf_real[4] <= buf_real[4] + buf_real[6]; buf_imag[4] <= buf_imag[4] + buf_imag[6];
                        buf_real[6] <= buf_real[4] - buf_real[6]; buf_imag[6] <= buf_imag[4] - buf_imag[6];

                        buf_real[1] <= buf_real[1] + buf_imag[3]; buf_imag[1] <= buf_imag[1] - buf_real[3];
                        buf_real[3] <= buf_real[1] - buf_imag[3]; buf_imag[3] <= buf_imag[1] + buf_real[3];

                        buf_real[5] <= buf_real[5] + buf_imag[7]; buf_imag[5] <= buf_imag[5] - buf_real[7];
                        buf_real[7] <= buf_real[5] - buf_imag[7]; buf_imag[7] <= buf_imag[5] + buf_real[7];

                        state <= ST_STAGE3;
                    end

                    ST_STAGE3: begin
                        buf_real[0] <= buf_real[0] + buf_real[4]; buf_imag[0] <= buf_imag[0] + buf_imag[4];
                        buf_real[4] <= buf_real[0] - buf_real[4]; buf_imag[4] <= buf_imag[0] - buf_imag[4];

                        buf_real[1] <= buf_real[1] + w1_re; buf_imag[1] <= buf_imag[1] + w1_im;
                        buf_real[5] <= buf_real[1] - w1_re; buf_imag[5] <= buf_imag[1] - w1_im;

                        buf_real[2] <= buf_real[2] + buf_imag[6]; buf_imag[2] <= buf_imag[2] - buf_real[6];
                        buf_real[6] <= buf_real[2] - buf_imag[6]; buf_imag[6] <= buf_imag[2] + buf_real[6];

                        buf_real[3] <= buf_real[3] + w3_re; buf_imag[3] <= buf_imag[3] + w3_im;
                        buf_real[7] <= buf_real[3] - w3_re; buf_imag[7] <= buf_imag[3] - w3_im;

                        state <= ST_SCALE;
                    end

                    ST_SCALE: begin
                        // Output conjugation + rounded divide-by-8
                        buf_real[0] <= div8_round(buf_real[0]); buf_imag[0] <= div8_round(-buf_imag[0]);
                        buf_real[1] <= div8_round(buf_real[1]); buf_imag[1] <= div8_round(-buf_imag[1]);
                        buf_real[2] <= div8_round(buf_real[2]); buf_imag[2] <= div8_round(-buf_imag[2]);
                        buf_real[3] <= div8_round(buf_real[3]); buf_imag[3] <= div8_round(-buf_imag[3]);
                        buf_real[4] <= div8_round(buf_real[4]); buf_imag[4] <= div8_round(-buf_imag[4]);
                        buf_real[5] <= div8_round(buf_real[5]); buf_imag[5] <= div8_round(-buf_imag[5]);
                        buf_real[6] <= div8_round(buf_real[6]); buf_imag[6] <= div8_round(-buf_imag[6]);
                        buf_real[7] <= div8_round(buf_real[7]); buf_imag[7] <= div8_round(-buf_imag[7]);

                        is_busy <= 1'b0;
                        is_done <= 1'b1;
                        state   <= ST_DONE;
                    end

                    ST_DONE: begin
                        // Output valid; ready for next 8-sample write or readback
                    end

                    default: begin
                        is_busy <= 1'b0;
                        state   <= ST_IDLE;
                    end
                endcase
            end

            if (avs_read) begin
                case (avs_address)
                    3'd2:    avs_readdata <= {26'd0, wr_cnt, 1'b0, is_done, is_busy};
                    3'd3:    avs_readdata <= buf_real[rd_idx];
                    3'd4:    avs_readdata <= buf_imag[rd_idx];
                    default: avs_readdata <= 32'sd0;
                endcase
            end
        end
    end

endmodule
