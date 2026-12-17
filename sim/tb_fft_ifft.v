`timescale 1ns/1ps

module tb_fft_ifft;

    localparam integer DATA_SHIFT = 8;
    localparam signed [63:0] ROUND_HALF = 64'sd128;

    reg clk;
    reg reset_n;

    // FFT Avalon-MM signals
    reg        [2:0]  fft_address;
    reg               fft_write;
    reg               fft_read;
    reg signed [31:0] fft_writedata;
    wire signed [31:0] fft_readdata;

    // IFFT Avalon-MM signals
    reg        [2:0]  ifft_address;
    reg               ifft_write;
    reg               ifft_read;
    reg signed [31:0] ifft_writedata;
    wire signed [31:0] ifft_readdata;

    fft_8pt u_fft (
        .clk           (clk),
        .reset_n       (reset_n),
        .avs_address   (fft_address),
        .avs_write     (fft_write),
        .avs_read      (fft_read),
        .avs_writedata (fft_writedata),
        .avs_readdata  (fft_readdata)
    );

    ifft_8pt u_ifft (
        .clk           (clk),
        .reset_n       (reset_n),
        .avs_address   (ifft_address),
        .avs_write     (ifft_write),
        .avs_read      (ifft_read),
        .avs_writedata (ifft_writedata),
        .avs_readdata  (ifft_readdata)
    );

    // 50 MHz clock (20 ns period)
    initial clk = 1'b0;
    always #10 clk = ~clk;

    integer err_cnt;

    function automatic signed [31:0] round_q8;
        input signed [63:0] val;
        reg signed [63:0] mag;
        begin
            if (val >= 64'sd0) begin
                round_q8 = (val + ROUND_HALF) >>> DATA_SHIFT;
            end else begin
                mag = (-val + ROUND_HALF) >>> DATA_SHIFT;
                round_q8 = -mag[31:0];
            end
        end
    endfunction

    task avalon_write;
        input              sel_ifft;
        input [2:0]        addr;
        input signed [31:0] data;
        begin
            @(negedge clk);
            if (!sel_ifft) begin
                fft_address   = addr;
                fft_writedata = data;
                fft_write     = 1'b1;
            end else begin
                ifft_address   = addr;
                ifft_writedata = data;
                ifft_write     = 1'b1;
            end
            @(posedge clk);
            @(negedge clk);
            fft_write  = 1'b0;
            ifft_write = 1'b0;
        end
    endtask

    // Avalon-MM read matching readLatency=0, readWaitTime=1
    task avalon_read;
        input               sel_ifft;
        input  [2:0]        addr;
        output signed [31:0] rdata;
        begin
            @(negedge clk);
            if (!sel_ifft) begin
                fft_address = addr;
                fft_read    = 1'b1;
            end else begin
                ifft_address = addr;
                ifft_read    = 1'b1;
            end
            @(posedge clk);
            @(negedge clk);
            rdata = (!sel_ifft) ? fft_readdata : ifft_readdata;
            @(posedge clk);
            @(negedge clk);
            fft_read  = 1'b0;
            ifft_read = 1'b0;
        end
    endtask

    reg signed [31:0] t_a [0:7];
    reg signed [31:0] t_b [0:7];
    reg signed [31:0] t_exp [0:7];

    task run_poly_case;
        input [8*48-1:0] case_name;
        integer i, j, k, case_err;
        reg signed [31:0] A_re [0:7];
        reg signed [31:0] A_im [0:7];
        reg signed [31:0] B_re [0:7];
        reg signed [31:0] B_im [0:7];
        reg signed [31:0] P_re [0:7];
        reg signed [31:0] P_im [0:7];
        reg signed [31:0] C_re_q8 [0:7];
        reg signed [31:0] C_im_q8 [0:7];
        reg signed [31:0] C_re [0:7];
        reg signed [31:0] C_im [0:7];
        reg signed [31:0] status;
        reg signed [63:0] ar, ai, br, bi;
        begin
            // Compute exact reference convolution
            for (i = 0; i < 8; i = i + 1) t_exp[i] = 32'sd0;
            for (i = 0; i < 4; i = i + 1) begin
                for (j = 0; j < 4; j = j + 1) begin
                    t_exp[i + j] = t_exp[i + j] + (t_a[i] * t_b[j]);
                end
            end

            // 1. FFT(A)
            avalon_write(1'b0, 3'd2, 32'sd1); // soft-reset
            for (i = 0; i < 8; i = i + 1) begin
                avalon_write(1'b0, 3'd0, t_a[i] <<< DATA_SHIFT);
                avalon_write(1'b0, 3'd1, 32'sd0);
            end
            status = 32'sd1;
            while (status[0] == 1'b1) begin
                avalon_read(1'b0, 3'd2, status);
            end
            if (status[1] !== 1'b1) begin
                $display("[FAIL] %0s: FFT(A) is_done flag not set (status=0x%08x)", case_name, status);
                err_cnt = err_cnt + 1;
            end
            for (i = 0; i < 8; i = i + 1) begin
                avalon_write(1'b0, 3'd3, i);
                avalon_read(1'b0, 3'd3, A_re[i]);
                avalon_read(1'b0, 3'd4, A_im[i]);
            end

            // 2. FFT(B)
            avalon_write(1'b0, 3'd2, 32'sd1); // soft-reset
            for (i = 0; i < 8; i = i + 1) begin
                avalon_write(1'b0, 3'd0, t_b[i] <<< DATA_SHIFT);
                avalon_write(1'b0, 3'd1, 32'sd0);
            end
            status = 32'sd1;
            while (status[0] == 1'b1) begin
                avalon_read(1'b0, 3'd2, status);
            end
            for (i = 0; i < 8; i = i + 1) begin
                avalon_write(1'b0, 3'd3, i);
                avalon_read(1'b0, 3'd3, B_re[i]);
                avalon_read(1'b0, 3'd4, B_im[i]);
            end

            // 3. Pointwise spectral multiply in Q24.8
            for (k = 0; k < 8; k = k + 1) begin
                ar = {{32{A_re[k][31]}}, A_re[k]};
                ai = {{32{A_im[k][31]}}, A_im[k]};
                br = {{32{B_re[k][31]}}, B_re[k]};
                bi = {{32{B_im[k][31]}}, B_im[k]};
                P_re[k] = round_q8(ar * br - ai * bi);
                P_im[k] = round_q8(ar * bi + ai * br);
            end

            // 4. IFFT(P)
            avalon_write(1'b1, 3'd2, 32'sd1); // soft-reset
            for (i = 0; i < 8; i = i + 1) begin
                avalon_write(1'b1, 3'd0, P_re[i]);
                avalon_write(1'b1, 3'd1, P_im[i]);
            end
            status = 32'sd1;
            while (status[0] == 1'b1) begin
                avalon_read(1'b1, 3'd2, status);
            end
            if (status[1] !== 1'b1) begin
                $display("[FAIL] %0s: IFFT(P) is_done flag not set (status=0x%08x)", case_name, status);
                err_cnt = err_cnt + 1;
            end

            case_err = 0;
            for (i = 0; i < 8; i = i + 1) begin
                avalon_write(1'b1, 3'd3, i);
                avalon_read(1'b1, 3'd3, C_re_q8[i]);
                avalon_read(1'b1, 3'd4, C_im_q8[i]);
                C_re[i] = round_q8({{32{C_re_q8[i][31]}}, C_re_q8[i]});
                C_im[i] = round_q8({{32{C_im_q8[i][31]}}, C_im_q8[i]});
                if (C_re[i] !== t_exp[i] || C_im[i] !== 32'sd0) begin
                    $display("  Mismatch at idx %0d: got (%0d + %0dj), exp (%0d + 0j)", i, C_re[i], C_im[i], t_exp[i]);
                    case_err = case_err + 1;
                    err_cnt  = err_cnt + 1;
                end
            end

            if (case_err == 0) begin
                $display("[PASS] %0s -> C = [%0d, %0d, %0d, %0d, %0d, %0d, %0d, %0d]",
                    case_name, C_re[0], C_re[1], C_re[2], C_re[3], C_re[4], C_re[5], C_re[6], C_re[7]);
            end else begin
                $display("[FAIL] %0s (%0d mismatches)", case_name, case_err);
            end
        end
    endtask

    reg signed [31:0] st_check;
    integer n;

    initial begin
        err_cnt        = 0;
        reset_n        = 1'b0;
        fft_address    = 3'd0;
        fft_write      = 1'b0;
        fft_read       = 1'b0;
        fft_writedata  = 32'sd0;
        ifft_address   = 3'd0;
        ifft_write     = 1'b0;
        ifft_read      = 1'b0;
        ifft_writedata = 32'sd0;

        repeat (4) @(posedge clk);
        reset_n = 1'b1;
        repeat (2) @(posedge clk);

        $display("========================================================");
        $display("  FFT_8PT & IFFT_8PT AVALON-MM VERIFICATION TESTBENCH   ");
        $display("========================================================");

        // Test 0: Soft-reset & wr_cnt observability
        for (n = 0; n < 3; n = n + 1) begin
            avalon_write(1'b0, 3'd0, 32'sd100);
            avalon_write(1'b0, 3'd1, 32'sd0);
        end
        avalon_read(1'b0, 3'd2, st_check);
        if (st_check[5:3] !== 3'd3) begin
            $display("[FAIL] Soft-reset pre-check: expected wr_cnt=3, got %0d", st_check[5:3]);
            err_cnt = err_cnt + 1;
        end
        avalon_write(1'b0, 3'd2, 32'sd1);
        avalon_read(1'b0, 3'd2, st_check);
        if (st_check[5:3] !== 3'd0 || st_check[1:0] !== 2'b00) begin
            $display("[FAIL] Soft-reset post-check: expected status=0, got 0x%08x", st_check);
            err_cnt = err_cnt + 1;
        end else begin
            $display("[PASS] Soft-reset & wr_cnt status check");
        end

        // Case 1: (1 + x) * (1 + x) = 1 + 2x + x^2
        for (n = 0; n < 8; n = n + 1) begin t_a[n] = 0; t_b[n] = 0; end
        t_a[0] = 1; t_a[1] = 1;
        t_b[0] = 1; t_b[1] = 1;
        run_poly_case("Case 1: (1 + x)*(1 + x)");

        // Case 2: (1 + 2x + 3x^2 + 4x^3) * (1 + x)
        for (n = 0; n < 8; n = n + 1) begin t_a[n] = 0; t_b[n] = 0; end
        t_a[0] = 1; t_a[1] = 2; t_a[2] = 3; t_a[3] = 4;
        t_b[0] = 1; t_b[1] = 1;
        run_poly_case("Case 2: (1+2x+3x^2+4x^3)*(1+x)");

        // Case 3: Signed coefficients
        for (n = 0; n < 8; n = n + 1) begin t_a[n] = 0; t_b[n] = 0; end
        t_a[0] = -5; t_a[1] = 12; t_a[2] = -3; t_a[3] = 8;
        t_b[0] =  4; t_b[1] = -7; t_b[2] =  2; t_b[3] = -9;
        run_poly_case("Case 3: Signed poly mul");

        // Case 4: Max dynamic range [-200, 200]
        for (n = 0; n < 8; n = n + 1) begin t_a[n] = 0; t_b[n] = 0; end
        t_a[0] = 200; t_a[1] = -200; t_a[2] = 200; t_a[3] = -200;
        t_b[0] = 200; t_b[1] = -200; t_b[2] = 200; t_b[3] = -200;
        run_poly_case("Case 4: Max range (+/-200)^2");

        $display("========================================================");
        if (err_cnt == 0) begin
            $display("ALL TESTS PASSED (0 errors)");
        end else begin
            $display("TESTS FAILED (%0d errors)", err_cnt);
        end
        $display("========================================================");
        $finish;
    end

endmodule
