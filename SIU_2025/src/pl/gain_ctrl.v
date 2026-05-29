`timescale 1ns / 1ps
//==============================================================================
// gain_ctrl.v — 8-lane automatic gain control
//
// Responsibilities:
//   1. On each data_valid_pulse, update per-lane peak = max(|sen_data[i]|)
//      across all 8 coil time slots within one 40Hz cycle.
//   2. Detect cycle boundary: previous coil_id == 7 and current == 0.
//   3. At boundary: decide gain step (up/down/stay) per lane with hysteresis.
//   4. Output new gain_state[0..7] and a pulse gain_changed when any lane
//      changed, so the caller can issue an SPI write.
//
// 增益编码：
//   2'b00 = 51.16x（最高增益）
//   2'b01 = 3.51x
//   2'b10 = 0.23x（最低增益）
//   2'b11 = 保留
//
// Hysteresis:
//   step down when peak > (high_thresh + hyst)
//   step up   when peak < (low_thresh  - hyst)
//   The thresholds and hyst are in units of raw 24-bit FS counts.
//   24-bit signed FS positive peak = 0x7FFFFF = 8388607.
//   Default: high_thresh = 75% FS ≈ 6291456, low_thresh = 15% FS ≈ 1258291
//            hyst = 5% FS ≈ 419430
//
// Inputs sen_data0..7 are signed 24-bit from axi_ad4030_24.
// coil_id_in[2:0] = slot index (0-7) for the current trigger.
//==============================================================================
module gain_ctrl (
    input  wire        clk,
    input  wire        rst_n,

    // Control
    input  wire        enable,          // CTRL.gain_auto_en
    input  wire        sw_clear,        // CTRL.clear — clears peak regs

    // From axi_ad4030_24 (PL internal wires)
    input  wire        data_valid_pulse,
    input  wire [7:0]  coil_id_in,      // 3 LSBs used as slot index 0-7
    input  wire [23:0] sen_data0,       // CH1_G1
    input  wire [23:0] sen_data1,       // CH1_G2
    input  wire [23:0] sen_data2,       // CH2_G1
    input  wire [23:0] sen_data3,       // CH2_G2
    input  wire [23:0] sen_data4,       // CH3_G1
    input  wire [23:0] sen_data5,       // CH3_G2
    input  wire [23:0] sen_data6,       // CH4_G1
    input  wire [23:0] sen_data7,       // CH4_G2

    // Gain thresholds (in raw FS counts, 24-bit range)
    input  wire [23:0] high_thresh,     // default 75% FS
    input  wire [23:0] low_thresh,      // default 15% FS
    input  wire [23:0] hyst,            // default  5% FS

    // Gain state outputs (2-bit per lane)
    output reg  [1:0]  gain_state0,
    output reg  [1:0]  gain_state1,
    output reg  [1:0]  gain_state2,
    output reg  [1:0]  gain_state3,
    output reg  [1:0]  gain_state4,
    output reg  [1:0]  gain_state5,
    output reg  [1:0]  gain_state6,
    output reg  [1:0]  gain_state7,

    // Peak registers (unsigned 23-bit magnitude)
    output reg  [22:0] peak0,
    output reg  [22:0] peak1,
    output reg  [22:0] peak2,
    output reg  [22:0] peak3,
    output reg  [22:0] peak4,
    output reg  [22:0] peak5,
    output reg  [22:0] peak6,
    output reg  [22:0] peak7,

    // Notification
    output reg         gain_changed,    // 1-clk pulse: one or more lanes changed
    output reg         cycle_boundary   // 1-clk pulse: boundary detected (for debug)
);

    // ----------------------------------------------------------------
    // Absolute value helper — signed 24-bit → unsigned 23-bit magnitude
    // For -8388608 (0x800000), abs saturates to 0x7FFFFF (same as +FS-1).
    // ----------------------------------------------------------------
    function [22:0] abs24;
        input [23:0] v;
        begin
            if (v[23])
                abs24 = (~v[22:0]) + 23'd1;  // 2's complement negate lower 23b
            else
                abs24 = v[22:0];
        end
    endfunction

    // ----------------------------------------------------------------
    // Track previous coil_id to detect 7→0 boundary
    // ----------------------------------------------------------------
    reg [2:0] prev_coil_id;
    reg       boundary_pulse;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            prev_coil_id <= 3'd0;
            boundary_pulse <= 1'b0;
        end else begin
            boundary_pulse <= 1'b0;
            if (data_valid_pulse) begin
                if (prev_coil_id == 3'd7 && coil_id_in[2:0] == 3'd0)
                    boundary_pulse <= 1'b1;
                prev_coil_id <= coil_id_in[2:0];
            end
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            cycle_boundary <= 1'b0;
        else
            cycle_boundary <= boundary_pulse;
    end

    // ----------------------------------------------------------------
    // Peak accumulation: update on every valid pulse (before boundary eval)
    // Clear after boundary decision is committed (one cycle later).
    // ----------------------------------------------------------------
    wire [22:0] abs0 = abs24(sen_data0);
    wire [22:0] abs1 = abs24(sen_data1);
    wire [22:0] abs2 = abs24(sen_data2);
    wire [22:0] abs3 = abs24(sen_data3);
    wire [22:0] abs4 = abs24(sen_data4);
    wire [22:0] abs5 = abs24(sen_data5);
    wire [22:0] abs6 = abs24(sen_data6);
    wire [22:0] abs7 = abs24(sen_data7);

    // clear_peak fires one cycle after boundary_pulse so the gain decision
    // has already been registered before we wipe the accumulators.
    reg clear_peak;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            clear_peak <= 1'b0;
        else
            clear_peak <= boundary_pulse;   // delayed by 1
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            peak0 <= 23'd0; peak1 <= 23'd0; peak2 <= 23'd0; peak3 <= 23'd0;
            peak4 <= 23'd0; peak5 <= 23'd0; peak6 <= 23'd0; peak7 <= 23'd0;
        end else if (sw_clear || clear_peak) begin
            peak0 <= 23'd0; peak1 <= 23'd0; peak2 <= 23'd0; peak3 <= 23'd0;
            peak4 <= 23'd0; peak5 <= 23'd0; peak6 <= 23'd0; peak7 <= 23'd0;
        end else if (data_valid_pulse) begin
            if (abs0 > peak0) peak0 <= abs0;
            if (abs1 > peak1) peak1 <= abs1;
            if (abs2 > peak2) peak2 <= abs2;
            if (abs3 > peak3) peak3 <= abs3;
            if (abs4 > peak4) peak4 <= abs4;
            if (abs5 > peak5) peak5 <= abs5;
            if (abs6 > peak6) peak6 <= abs6;
            if (abs7 > peak7) peak7 <= abs7;
        end
    end

    // ----------------------------------------------------------------
    // Hysteresis thresholds
    //   down_thresh = high_thresh + hyst  (saturate at 23'h7FFFFF)
    //   up_thresh   = low_thresh  - hyst  (saturate at 0)
    // Using 24-bit arithmetic to detect overflow/underflow.
    // ----------------------------------------------------------------
    wire [23:0] down_thresh_full = {1'b0, high_thresh[22:0]} + {1'b0, hyst[22:0]};
    wire [22:0] down_thresh = down_thresh_full[23] ? 23'h7FFFFF : down_thresh_full[22:0];

    wire [23:0] up_thresh_full   = {1'b0, low_thresh[22:0]}  - {1'b0, hyst[22:0]};
    wire [22:0] up_thresh   = up_thresh_full[23] ? 23'h000000 : up_thresh_full[22:0];

    // ----------------------------------------------------------------
    // Gain decision function (combinatorial, applied at boundary)
    // ----------------------------------------------------------------
    function [1:0] next_gain;
        input [1:0]  cur;
        input [22:0] peak_v;
        input [22:0] d_thresh;   // down_thresh
        input [22:0] u_thresh;   // up_thresh
        begin
            case (cur)
                2'b00: // 51.16x 只能降到 3.51x
                    next_gain = (peak_v > d_thresh) ? 2'b01 : 2'b00;
                2'b01: // 3.51x 可升到 51.16x 或降到 0.23x
                    if      (peak_v > d_thresh) next_gain = 2'b10;
                    else if (peak_v < u_thresh) next_gain = 2'b00;
                    else                        next_gain = 2'b01;
                2'b10: // 0.23x 只能升到 3.51x
                    next_gain = (peak_v < u_thresh) ? 2'b01 : 2'b10;
                default: next_gain = 2'b00; // 保留态回到最高增益
            endcase
        end
    endfunction

    // ----------------------------------------------------------------
    // Gain state update — triggered by boundary_pulse, gated by enable
    // ----------------------------------------------------------------
    wire [1:0] ng0 = next_gain(gain_state0, peak0, down_thresh, up_thresh);
    wire [1:0] ng1 = next_gain(gain_state1, peak1, down_thresh, up_thresh);
    wire [1:0] ng2 = next_gain(gain_state2, peak2, down_thresh, up_thresh);
    wire [1:0] ng3 = next_gain(gain_state3, peak3, down_thresh, up_thresh);
    wire [1:0] ng4 = next_gain(gain_state4, peak4, down_thresh, up_thresh);
    wire [1:0] ng5 = next_gain(gain_state5, peak5, down_thresh, up_thresh);
    wire [1:0] ng6 = next_gain(gain_state6, peak6, down_thresh, up_thresh);
    wire [1:0] ng7 = next_gain(gain_state7, peak7, down_thresh, up_thresh);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gain_state0 <= 2'b00; gain_state1 <= 2'b00;
            gain_state2 <= 2'b00; gain_state3 <= 2'b00;
            gain_state4 <= 2'b00; gain_state5 <= 2'b00;
            gain_state6 <= 2'b00; gain_state7 <= 2'b00;
            gain_changed <= 1'b0;
        end else begin
            gain_changed <= 1'b0;

            if (boundary_pulse && enable) begin
                gain_state0 <= ng0; gain_state1 <= ng1;
                gain_state2 <= ng2; gain_state3 <= ng3;
                gain_state4 <= ng4; gain_state5 <= ng5;
                gain_state6 <= ng6; gain_state7 <= ng7;

                // Raise changed pulse if any lane actually changed
                if ((ng0 != gain_state0) || (ng1 != gain_state1) ||
                    (ng2 != gain_state2) || (ng3 != gain_state3) ||
                    (ng4 != gain_state4) || (ng5 != gain_state5) ||
                    (ng6 != gain_state6) || (ng7 != gain_state7))
                    gain_changed <= 1'b1;
            end
        end
    end

endmodule
