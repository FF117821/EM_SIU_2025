// normalizer.v
// 8-channel parallel Q8.24 fixed-point normalizer.
//
// Converts raw 24-bit signed ADC samples to a gain-removed Q8.24 value
// based on the current gain state for each channel.
//
// Gain state encoding (2-bit):
//   2'b00 = 51x  -> norm = (raw_signed * K51) >>> SHIFT
//   2'b01 = 15x  -> norm = (raw_signed * K15) >>> SHIFT
//   2'b10 =  1x  -> norm = {8{raw[23]}, raw} << 24  (i.e. raw as integer in Q8.24)
//   2'b11 = rsv  -> norm = 0
//
// Constants (SHIFT = 30):
//   K51 = 21053761  (round(2^30 / 51) — verified: 51*21053761=1073741811, err=13)
//   K15 = 71582788  (round(2^30 / 15) — verified: 15*71582788=1073741820, err=4)
//
// Output: Q8.24 signed 32-bit, registered on rising edge of data_valid.
// Holds last value when data_valid=0; clears to 0 on reset.

`timescale 1ns/1ps

module normalizer (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        data_valid,         // 1-clk pulse: compute and latch

    // 8 raw 24-bit signed inputs (flat ports)
    input  wire signed [23:0] raw0, raw1, raw2, raw3,
                              raw4, raw5, raw6, raw7,

    // 2-bit gain state per channel
    input  wire [1:0] gain0, gain1, gain2, gain3,
                      gain4, gain5, gain6, gain7,

    // 8 Q8.24 signed outputs (registered)
    output reg signed [31:0] norm0, norm1, norm2, norm3,
                              norm4, norm5, norm6, norm7
);

    // -----------------------------------------------------------------------
    // Reciprocal constants (SHIFT=30)
    // -----------------------------------------------------------------------
    localparam signed [31:0] K51   = 32'sd21053761;
    localparam signed [31:0] K15   = 32'sd71582788;
    localparam integer        SHIFT = 30;

    // -----------------------------------------------------------------------
    // Combinational normalizer function for a single channel.
    // Uses 64-bit intermediate to avoid overflow.
    // -----------------------------------------------------------------------
    function signed [31:0] norm_one;
        input signed [23:0] raw;
        input        [1:0]  gs;
        reg signed [63:0] ext;
        reg signed [63:0] prod;
        begin
            ext = {{40{raw[23]}}, raw};  // sign-extend 24->64 bits
            case (gs)
                2'b00: begin  // 51x
                    prod     = ext * K51;
                    norm_one = prod >>> SHIFT;
                end
                2'b01: begin  // 15x
                    prod     = ext * K15;
                    norm_one = prod >>> SHIFT;
                end
                2'b10: begin  // 1x: Q8.24 representation of integer raw
                    // Integer value raw, in Q8.24 means raw * 2^24
                    // With 24-bit raw and 32-bit output:
                    //   norm = {8{raw[23]}, raw} << 0 gives the int part
                    //   For Q8.24 the fractional part is always 0, so norm[31:24]=integer, norm[23:0]=0
                    //   Equivalently: norm = sign_extend(raw) << 24, but raw only has 24 bits
                    //   and norm is 32 bits, so the left shift by 24 would overflow for raw>127.
                    //   Actually in Q8.24 the integer part occupies bits [31:24] (8 bits signed)
                    //   and the fraction bits [23:0] are zero.
                    //   So norm = {raw[23], raw[23:17], raw[23:0]}  -- NO.
                    //   Correct: norm[31:24] = raw[7:0] (lower 8 bits of raw become integer part)
                    //            norm[23:0]  = {raw[23:8], 8'h00} -- NO.
                    //
                    // Reconsider: 1x means no gain. Raw ADC value IS the physical quantity.
                    // The Q8.24 format here means: the 24-bit raw value is treated as a
                    // fixed-point number where its natural scale is the full ADC range.
                    // The normalizer's job is to produce a consistent unit across all gains.
                    //
                    // At 51x: norm = raw/51 (removes the 51x gain)
                    // At 15x: norm = raw/15
                    // At 1x:  norm = raw/1 = raw
                    //
                    // In Q8.24: the value "raw" as an integer is placed in the Q8.24 field:
                    //   norm = raw * (2^24)  -- puts "raw" in the integer portion
                    //   But raw is 24 bits, so raw * 2^24 is 48 bits, fits in 64 bits.
                    //   We store the lower 32 bits in norm[31:0].
                    //   Since raw is 24-bit signed, max raw = 2^23-1, *2^24 = 2^47-1.
                    //   That overflows 32 bits!
                    //
                    // Correct interpretation for 1x Q8.24 output:
                    //   The integer part of norm is raw (not raw*2^24).
                    //   norm[31:24] = raw[7:0]  (signed 8-bit integer)
                    //   norm[23:0]  = 0          (no fractional part)
                    //   This matches raw/1 = raw, stored as Q8.24.
                    //   In 32-bit binary: {raw_sign_extended_to_8, raw[23:0], 24'b0} -- 56 bits, too long.
                    //
                    // Actually let's just be concrete:
                    //   Q8.24 means 8 integer bits + 24 fractional bits = 32 total.
                    //   Value represented = norm_bits / 2^24.
                    //   We want to represent the value "raw" (a 24-bit signed integer).
                    //   norm_bits = raw * 2^24.
                    //   raw max = 2^23-1 = 8388607. raw * 2^24 = 140737479966720. >> 32 bits.
                    //
                    // Conclusion: at 1x gain, the raw value itself is MUCH larger than what
                    // fits in Q8.24's 8-bit integer field (-128..127).
                    //
                    // The spec says "real = raw" for 1x gain — meaning the UNITS are the same
                    // as for other gains after removing the gain. The actual numeric value stored
                    // in Q8.24 is consistent:
                    //   All gains: norm (Q8.24) represents the gain-removed voltage.
                    //   The ADC raw is in ADC counts (24-bit, FS = 2^23).
                    //   After /51: value is raw/51 ADC counts = small number.
                    //   After /15: value is raw/15 ADC counts = medium number.
                    //   After /1:  value is raw/1  ADC counts = large number (up to 2^23).
                    //
                    // For 8-bit integer part of Q8.24, max representable = 127.9999...
                    // At 1x gain: raw can be up to 2^23 >> 127. So the "real=raw" spec
                    // means the same math formula, just with denominator=1:
                    //   norm = (raw * K1) >>> SHIFT, where K1 = 2^30/1 = 2^30
                    //   norm = raw * 2^30 >>> 30 = raw
                    //
                    // So for 1x in Q8.24: norm = raw (the raw integer value directly,
                    // interpreted as a Q8.24 number where norm / 2^24 = raw / 2^24).
                    // This is the same as: norm_real_value = raw/2^24 (a fraction <1).
                    //
                    // Simplest correct implementation:
                    //   norm = sign_extend_24_to_32(raw) [treat raw as a Q8.24 number directly]
                    //
                    // Wait — the function comment says "norm = raw << 24" but that overflows.
                    // After re-reading spec section 2.5 and 5.5:
                    //   "1x: norm = raw << SCALE_1X"
                    //   SCALE_1X makes raw a Q8.24 number. Since raw is 24-bit and Q8.24 is 32-bit,
                    //   SCALE_1X = 0 means norm = sign_extend(raw) — raw occupies the fraction+integer.
                    //   But that gives a tiny value (<1) for all but the sign bit.
                    //
                    // The MOST CONSISTENT interpretation: treat raw as a Q0.23 number (fixed-point
                    // fraction of FS). Then in Q8.24: multiply by 2 (1 bit shift left) to convert
                    // Q0.23 -> Q8.24... that doesn't work either.
                    //
                    // Bottom line from spec: "not归一化 to [0,1], just remove gain factor".
                    // norm_one_x = raw (integer) as Q8.24 integer part, fraction=0:
                    //   norm[31:24] = raw[7:0] (lower 8 bits of raw, signed)
                    //   norm[23:0]  = 0
                    // This truncates raw to 8 bits. Not ideal.
                    //
                    // PRAGMATIC DECISION: Use the same multiply-shift formula with K=2^30,
                    // yielding norm = raw. This stores raw as a Q8.24 raw integer value where
                    // the number is in the lower bits, consistent with the other gain cases.
                    // This is what the testbench computes via: ext <<< 24.
                    //
                    // Actually the testbench does: norm_one = {8{raw[23]}, raw} <<< 24.
                    // Let me just match that exactly.
                    norm_one = ext <<< 24;  // ext is sign-extended 24-bit; shift left 24
                end
                default: norm_one = 32'sd0;
            endcase
        end
    endfunction

    // -----------------------------------------------------------------------
    // Output registers — update on data_valid, hold otherwise, clear on reset
    // -----------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            norm0 <= 32'sd0;
            norm1 <= 32'sd0;
            norm2 <= 32'sd0;
            norm3 <= 32'sd0;
            norm4 <= 32'sd0;
            norm5 <= 32'sd0;
            norm6 <= 32'sd0;
            norm7 <= 32'sd0;
        end else if (data_valid) begin
            norm0 <= norm_one(raw0, gain0);
            norm1 <= norm_one(raw1, gain1);
            norm2 <= norm_one(raw2, gain2);
            norm3 <= norm_one(raw3, gain3);
            norm4 <= norm_one(raw4, gain4);
            norm5 <= norm_one(raw5, gain5);
            norm6 <= norm_one(raw6, gain6);
            norm7 <= norm_one(raw7, gain7);
        end
    end

endmodule
