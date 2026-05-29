`timescale 1ns / 1ps

module tb_normalizer;
    `include "mcp_report.vh"

    parameter CLK_PERIOD = 10;
    reg clk;
    reg rst_n;
    reg data_valid;
    reg signed [23:0] raw0, raw1, raw2, raw3, raw4, raw5, raw6, raw7;
    reg [1:0] gain0, gain1, gain2, gain3, gain4, gain5, gain6, gain7;
    wire signed [31:0] norm0, norm1, norm2, norm3, norm4, norm5, norm6, norm7;

    initial clk = 1'b0;
    always #(CLK_PERIOD/2) clk = ~clk;

    normalizer dut (
        .clk(clk),
        .rst_n(rst_n),
        .data_valid(data_valid),
        .raw0(raw0), .raw1(raw1), .raw2(raw2), .raw3(raw3),
        .raw4(raw4), .raw5(raw5), .raw6(raw6), .raw7(raw7),
        .gain0(gain0), .gain1(gain1), .gain2(gain2), .gain3(gain3),
        .gain4(gain4), .gain5(gain5), .gain6(gain6), .gain7(gain7),
        .norm0(norm0), .norm1(norm1), .norm2(norm2), .norm3(norm3),
        .norm4(norm4), .norm5(norm5), .norm6(norm6), .norm7(norm7)
    );

    task pulse_valid;
        begin
            @(posedge clk);
            data_valid <= 1'b1;
            @(posedge clk);
            data_valid <= 1'b0;
            @(posedge clk);
        end
    endtask

    task check_norm;
        input signed [31:0] actual;
        input signed [31:0] expected;
        input [127:0] label;
        begin
            if (actual !== expected)
                $display("  FAIL: expected %0d (0x%08h), got %0d (0x%08h)",
                         expected, expected, actual, actual);
            `MCP_ASSERT(label, actual === expected)
        end
    endtask

    initial begin
        `MCP_INIT

        rst_n = 1'b0;
        data_valid = 1'b0;
        raw0 = 0; raw1 = 0; raw2 = 0; raw3 = 0;
        raw4 = 0; raw5 = 0; raw6 = 0; raw7 = 0;
        gain0 = 2'b00; gain1 = 2'b00; gain2 = 2'b00; gain3 = 2'b00;
        gain4 = 2'b00; gain5 = 2'b00; gain6 = 2'b00; gain7 = 2'b00;

        #50;
        rst_n = 1'b1;
        @(posedge clk);

        `MCP_GROUP_BEGIN("reset")
        check_norm(norm0, 32'sd0, "reset norm0");
        check_norm(norm7, 32'sd0, "reset norm7");
        `MCP_GROUP_END("group")

        `MCP_GROUP_BEGIN("51.16x")
        raw0 = 24'sd1000;
        gain0 = 2'b00;
        pulse_valid;
        check_norm(norm0, 32'sd327936000, "51.16x +1000");

        raw0 = -24'sd2000;
        pulse_valid;
        check_norm(norm0, -32'sd655872000, "51.16x -2000");
        `MCP_GROUP_END("group")

        `MCP_GROUP_BEGIN("3.51x")
        raw0 = 24'sd300;
        gain0 = 2'b01;
        pulse_valid;
        check_norm(norm0, 32'sd1433950200, "3.51x +300");

        raw0 = -24'sd300;
        pulse_valid;
        check_norm(norm0, -32'sd1433950200, "3.51x -300");
        `MCP_GROUP_END("group")

        `MCP_GROUP_BEGIN("0.23x")
        raw0 = 24'sd20;
        gain0 = 2'b10;
        pulse_valid;
        check_norm(norm0, 32'sd1458888340, "0.23x +20");

        raw0 = -24'sd20;
        pulse_valid;
        check_norm(norm0, -32'sd1458888340, "0.23x -20");
        `MCP_GROUP_END("group")

        `MCP_GROUP_BEGIN("saturation")
        raw0 = 24'sd60000;
        gain0 = 2'b10;
        pulse_valid;
        check_norm(norm0, 32'sh7fffffff, "0.23x +sat");

        raw0 = -24'sd60000;
        pulse_valid;
        check_norm(norm0, 32'sh80000000, "0.23x -sat");
        `MCP_GROUP_END("group")

        `MCP_GROUP_BEGIN("8-lane")
        raw0 = 24'sd10;   gain0 = 2'b00;
        raw1 = -24'sd10;  gain1 = 2'b00;
        raw2 = 24'sd30;   gain2 = 2'b01;
        raw3 = -24'sd30;  gain3 = 2'b01;
        raw4 = 24'sd2;    gain4 = 2'b10;
        raw5 = -24'sd2;   gain5 = 2'b10;
        raw6 = 24'sd7;    gain6 = 2'b11;
        raw7 = 24'sd0;    gain7 = 2'b10;
        pulse_valid;
        check_norm(norm0, 32'sd3279360, "lane0 51.16x");
        check_norm(norm1, -32'sd3279360, "lane1 51.16x");
        check_norm(norm2, 32'sd143395020, "lane2 3.51x");
        check_norm(norm3, -32'sd143395020, "lane3 3.51x");
        check_norm(norm4, 32'sd145888834, "lane4 0.23x");
        check_norm(norm5, -32'sd145888834, "lane5 0.23x");
        check_norm(norm6, 32'sd2295552, "lane6 reserved default");
        check_norm(norm7, 32'sd0, "lane7 zero");
        `MCP_GROUP_END("group")

        `MCP_GROUP_BEGIN("hold")
        raw0 = 24'sd999;
        gain0 = 2'b00;
        @(posedge clk);
        @(posedge clk);
        check_norm(norm0, 32'sd3279360, "hold without valid");
        `MCP_GROUP_END("group")

        `MCP_FINISH
        $finish;
    end

endmodule
