`timescale 1ns/1ps

module normalizer (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        data_valid,

    input  wire signed [23:0] raw0,
    input  wire signed [23:0] raw1,
    input  wire signed [23:0] raw2,
    input  wire signed [23:0] raw3,
    input  wire signed [23:0] raw4,
    input  wire signed [23:0] raw5,
    input  wire signed [23:0] raw6,
    input  wire signed [23:0] raw7,

    input  wire [1:0]  gain0,
    input  wire [1:0]  gain1,
    input  wire [1:0]  gain2,
    input  wire [1:0]  gain3,
    input  wire [1:0]  gain4,
    input  wire [1:0]  gain5,
    input  wire [1:0]  gain6,
    input  wire [1:0]  gain7,

    output reg signed [31:0] norm0,
    output reg signed [31:0] norm1,
    output reg signed [31:0] norm2,
    output reg signed [31:0] norm3,
    output reg signed [31:0] norm4,
    output reg signed [31:0] norm5,
    output reg signed [31:0] norm6,
    output reg signed [31:0] norm7
);

    // Q8.24倒数常数：K = round(2^24 / 实际模拟增益)
    localparam signed [31:0] K_GAIN_5116 = 32'sd327936;
    localparam signed [31:0] K_GAIN_351  = 32'sd4779834;
    localparam signed [31:0] K_GAIN_023  = 32'sd72944417;
    localparam signed [79:0] NORM_SAT_MAX = 80'sd2147483647;
    localparam signed [79:0] NORM_SAT_MIN = -80'sd2147483648;

    function signed [31:0] norm_sat32;
        input signed [79:0] value;
        begin
            if (value > NORM_SAT_MAX)
                norm_sat32 = 32'sh7fffffff;
            else if (value < NORM_SAT_MIN)
                norm_sat32 = 32'sh80000000;
            else
                norm_sat32 = value[31:0];
        end
    endfunction

    function signed [31:0] do_norm;
        input signed [23:0] raw;
        input        [1:0]  gs;
        reg signed [47:0] ext;
        reg signed [79:0] prod;
        begin
            ext = {{24{raw[23]}}, raw};
            case (gs)
                2'b00: prod = ext * K_GAIN_5116;
                2'b01: prod = ext * K_GAIN_351;
                2'b10: prod = ext * K_GAIN_023;
                default: prod = ext * K_GAIN_5116;
            endcase
            do_norm = norm_sat32(prod);
        end
    endfunction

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
            norm0 <= do_norm(raw0, gain0);
            norm1 <= do_norm(raw1, gain1);
            norm2 <= do_norm(raw2, gain2);
            norm3 <= do_norm(raw3, gain3);
            norm4 <= do_norm(raw4, gain4);
            norm5 <= do_norm(raw5, gain5);
            norm6 <= do_norm(raw6, gain6);
            norm7 <= do_norm(raw7, gain7);
        end
    end

endmodule
