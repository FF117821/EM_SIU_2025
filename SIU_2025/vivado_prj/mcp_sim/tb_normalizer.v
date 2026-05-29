// tb_normalizer.v — TDD testbench for normalizer.v
// Tests Q8.24 fixed-point multiply-shift normalizer for 3 gain levels.
//
// Gain encoding (gain_state[1:0]):
//   2'b00 = 51x  -> norm = (raw_signed * K51) >>> 30,  K51 = 21074756
//   2'b01 = 15x  -> norm = (raw_signed * K15) >>> 30,  K15 = 71582788
//   2'b10 =  1x  -> norm = raw_signed <<< 24
//
// Output format: Q8.24 signed 32-bit
// Tolerance: ±1 LSB (rounding artifact from integer arithmetic)

`timescale 1ns/1ps

module tb_normalizer;
    `include "mcp_report.vh"

    // -----------------------------------------------------------------------
    // DUT signals
    // -----------------------------------------------------------------------
    reg         clk;
    reg         rst_n;
    reg         data_valid;

    reg  signed [23:0] raw0, raw1, raw2, raw3, raw4, raw5, raw6, raw7;
    reg         [1:0]  gs0,  gs1,  gs2,  gs3,  gs4,  gs5,  gs6,  gs7;

    wire signed [31:0] norm0, norm1, norm2, norm3,
                       norm4, norm5, norm6, norm7;

    // -----------------------------------------------------------------------
    // DUT instantiation
    // -----------------------------------------------------------------------
    normalizer dut (
        .clk        (clk),
        .rst_n      (rst_n),
        .data_valid (data_valid),
        .raw0       (raw0),  .raw1  (raw1),  .raw2  (raw2),  .raw3  (raw3),
        .raw4       (raw4),  .raw5  (raw5),  .raw6  (raw6),  .raw7  (raw7),
        .gain0      (gs0),   .gain1 (gs1),   .gain2 (gs2),   .gain3 (gs3),
        .gain4      (gs4),   .gain5 (gs5),   .gain6 (gs6),   .gain7 (gs7),
        .norm0      (norm0), .norm1 (norm1), .norm2 (norm2), .norm3 (norm3),
        .norm4      (norm4), .norm5 (norm5), .norm6 (norm6), .norm7 (norm7)
    );

    // -----------------------------------------------------------------------
    // 100 MHz clock
    // -----------------------------------------------------------------------
    initial clk = 0;
    always #5 clk = ~clk;

    // -----------------------------------------------------------------------
    // Reference computation wires (combinational, used in tasks)
    // -----------------------------------------------------------------------
    // Compute expected Q8.24 for a given raw/gain via 64-bit intermediates.
    // K51 = round(2^30 / 51) = 21074756
    // K15 = round(2^30 / 15) = 71582788
    localparam [31:0] K51   = 32'd21053761;  // round(2^30/51)
    localparam [31:0] K15   = 32'd71582788;
    localparam        SHIFT = 30;

    // Shared variables used by tasks (Verilog-2001 tasks share module scope)
    reg signed [63:0] t_prod;
    reg signed [31:0] t_exp;
    reg signed [31:0] t_diff;

    // Compute expected value into t_exp (sets module-level t_exp)
    task compute_expected;
        input signed [23:0] raw;
        input        [1:0]  gs;
        begin
            case (gs)
                2'b00: begin  // 51x
                    t_prod = $signed({{8{raw[23]}}, raw}) * $signed({32'd0, K51});
                    t_exp  = t_prod >>> SHIFT;
                end
                2'b01: begin  // 15x
                    t_prod = $signed({{8{raw[23]}}, raw}) * $signed({32'd0, K15});
                    t_exp  = t_prod >>> SHIFT;
                end
                2'b10: begin  // 1x
                    t_exp  = $signed({{8{raw[23]}}, raw}) <<< 24;
                end
                default: t_exp = 32'sd0;
            endcase
        end
    endtask

    // Assert that got is within ±1 of exp
    task check_within1;
        input signed [31:0] got;
        input signed [31:0] exp;
        input [255:0]       label;
        begin
            t_diff = got - exp;
            `MCP_ASSERT(label, (t_diff >= -1 && t_diff <= 1))
            if (t_diff < -1 || t_diff > 1)
                $display("  FAIL %s: got=%0d exp=%0d diff=%0d", label, got, exp, t_diff);
        end
    endtask

    // Apply same raw/gs to all 8 channels, pulse data_valid, wait, then check ch0
    task apply_uniform_and_check;
        input signed [23:0] raw;
        input        [1:0]  gs;
        input [255:0]       label;
        begin
            raw0=raw; raw1=raw; raw2=raw; raw3=raw;
            raw4=raw; raw5=raw; raw6=raw; raw7=raw;
            gs0=gs; gs1=gs; gs2=gs; gs3=gs;
            gs4=gs; gs5=gs; gs6=gs; gs7=gs;
            @(posedge clk); #1;
            data_valid = 1'b1;
            @(posedge clk); #1;
            data_valid = 1'b0;
            @(posedge clk); #1; // allow output register to latch
            compute_expected(raw, gs);
            check_within1(norm0, t_exp, label);
            check_within1(norm3, t_exp, label);
            check_within1(norm7, t_exp, label);
        end
    endtask

    // -----------------------------------------------------------------------
    // Saved values for hold test
    // -----------------------------------------------------------------------
    reg signed [31:0] saved_norm0, saved_norm7;

    // -----------------------------------------------------------------------
    // Main test sequence
    // -----------------------------------------------------------------------
    initial begin
        `MCP_INIT
        `MCP_GROUP_BEGIN("normalizer_tests")

        // --- Reset ---
        rst_n = 1'b0; data_valid = 1'b0;
        raw0=24'sd0; raw1=24'sd0; raw2=24'sd0; raw3=24'sd0;
        raw4=24'sd0; raw5=24'sd0; raw6=24'sd0; raw7=24'sd0;
        gs0=2'b0; gs1=2'b0; gs2=2'b0; gs3=2'b0;
        gs4=2'b0; gs5=2'b0; gs6=2'b0; gs7=2'b0;
        repeat(3) @(posedge clk);
        rst_n = 1'b1;
        repeat(2) @(posedge clk);

        // ----------------------------------------------------------------
        // 51x (gs=2'b00)
        // ----------------------------------------------------------------
        `MCP_LOG("51x gain tests")

        // raw = 0 -> norm = 0
        apply_uniform_and_check(24'sd0, 2'b00, "51x_zero");

        // raw = 51 -> norm should be exactly 1 (integer part), i.e. 1 in Q8.24
        // In Q8.24: integer 1 = 1<<24 = 16777216. But norm here is raw/51 in Q8.24
        // raw=51, /51 = 1.0 exact, Q8.24 = 1<<24 = 16777216
        apply_uniform_and_check(24'sd51, 2'b00, "51x_raw51");

        // raw = 510 -> norm = 10.0 in Q8.24 = 10<<24 = 167772160
        apply_uniform_and_check(24'sd510, 2'b00, "51x_raw510");

        // raw = mid-scale positive = 4194304 (2^22)
        apply_uniform_and_check(24'sh400000, 2'b00, "51x_mid_pos");

        // raw = -51 -> norm = -1.0 in Q8.24
        apply_uniform_and_check(-24'sd51, 2'b00, "51x_neg51");

        // raw = full-scale negative = -8388608
        apply_uniform_and_check(24'sh800000, 2'b00, "51x_neg_full");

        // ----------------------------------------------------------------
        // 15x (gs=2'b01)
        // ----------------------------------------------------------------
        `MCP_LOG("15x gain tests")

        apply_uniform_and_check(24'sd0,   2'b01, "15x_zero");
        apply_uniform_and_check(24'sd15,  2'b01, "15x_raw15");    // -> 1.0 exact
        apply_uniform_and_check(24'sd150, 2'b01, "15x_raw150");   // -> 10.0
        apply_uniform_and_check(24'sd1500,2'b01, "15x_raw1500");
        apply_uniform_and_check(-24'sd15, 2'b01, "15x_neg15");
        apply_uniform_and_check(24'sh400000, 2'b01, "15x_mid_pos");

        // ----------------------------------------------------------------
        // 1x (gs=2'b10): output = raw << 24
        // ----------------------------------------------------------------
        `MCP_LOG("1x gain tests")

        apply_uniform_and_check(24'sd0,   2'b10, "1x_zero");
        apply_uniform_and_check(24'sd1,   2'b10, "1x_raw1");      // -> 16777216
        apply_uniform_and_check(24'sd100, 2'b10, "1x_raw100");
        apply_uniform_and_check(-24'sd1,  2'b10, "1x_neg1");
        apply_uniform_and_check(24'sd127, 2'b10, "1x_raw127");

        // ----------------------------------------------------------------
        // Mixed: each channel gets a different raw/gain pair
        // ----------------------------------------------------------------
        `MCP_LOG("Mixed gains across 8 channels")
        raw0 = 24'sd51;       gs0 = 2'b00;  // 51x,  /51 = 1.0
        raw1 = 24'sd15;       gs1 = 2'b01;  // 15x,  /15 = 1.0
        raw2 = 24'sd1;        gs2 = 2'b10;  // 1x
        raw3 = -24'sd51;      gs3 = 2'b00;  // 51x neg
        raw4 = -24'sd15;      gs4 = 2'b01;  // 15x neg
        raw5 = 24'sd0;        gs5 = 2'b10;  // 1x zero
        raw6 = 24'sd1000;     gs6 = 2'b01;  // 15x
        raw7 = 24'sh400000;   gs7 = 2'b00;  // 51x mid
        @(posedge clk); #1;
        data_valid = 1'b1;
        @(posedge clk); #1;
        data_valid = 1'b0;
        @(posedge clk); #1;

        compute_expected(24'sd51,      2'b00); check_within1(norm0, t_exp, "mix_ch0_51x");
        compute_expected(24'sd15,      2'b01); check_within1(norm1, t_exp, "mix_ch1_15x");
        compute_expected(24'sd1,       2'b10); check_within1(norm2, t_exp, "mix_ch2_1x");
        compute_expected(-24'sd51,     2'b00); check_within1(norm3, t_exp, "mix_ch3_51x_neg");
        compute_expected(-24'sd15,     2'b01); check_within1(norm4, t_exp, "mix_ch4_15x_neg");
        compute_expected(24'sd0,       2'b10); check_within1(norm5, t_exp, "mix_ch5_1x_zero");
        compute_expected(24'sd1000,    2'b01); check_within1(norm6, t_exp, "mix_ch6_15x_1000");
        compute_expected(24'sh400000,  2'b00); check_within1(norm7, t_exp, "mix_ch7_51x_mid");

        // ----------------------------------------------------------------
        // Output register holds value when data_valid=0
        // ----------------------------------------------------------------
        `MCP_LOG("Output hold test")
        saved_norm0 = norm0;
        saved_norm7 = norm7;
        repeat(5) @(posedge clk);
        check_within1(norm0, saved_norm0, "hold_ch0_stable");
        check_within1(norm7, saved_norm7, "hold_ch7_stable");

        // ----------------------------------------------------------------
        // Reset clears outputs to 0
        // ----------------------------------------------------------------
        `MCP_LOG("Reset clears output")
        rst_n = 1'b0;
        @(posedge clk); #1;
        @(posedge clk); #1;
        `MCP_ASSERT("reset_norm0_zero", (norm0 === 32'sd0))
        `MCP_ASSERT("reset_norm7_zero", (norm7 === 32'sd0))
        rst_n = 1'b1;

        `MCP_GROUP_END("normalizer_tests")
        `MCP_FINISH
        $finish;
    end

    // Timeout guard
    initial begin
        #500000;
        $display("TIMEOUT: tb_normalizer did not finish");
        $finish;
    end

endmodule
