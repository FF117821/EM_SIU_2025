`timescale 1ns / 1ps

module tb_sync_frame_rx;
    reg        clk;
    reg        rst_n;
    reg [7:0]  rx_data;
    reg        rx_valid;
    wire [7:0] coil_id;
    wire [7:0] cycle_cnt;
    wire       trigger_pulse;
    wire       frame_error;
    wire [31:0] good_frame_cnt;
    wire [31:0] bad_frame_cnt;

    reg  [7:0] crc_data;
    reg  [7:0] crc_state;
    wire [7:0] crc_next;

    sync_frame_rx dut (
        .clk(clk),
        .rst_n(rst_n),
        .rx_data(rx_data),
        .rx_valid(rx_valid),
        .coil_id(coil_id),
        .cycle_cnt(cycle_cnt),
        .trigger_pulse(trigger_pulse),
        .frame_error(frame_error),
        .good_frame_cnt(good_frame_cnt),
        .bad_frame_cnt(bad_frame_cnt)
    );

    crc8_byte crc_u (
        .data_in(crc_data),
        .crc_in(crc_state),
        .crc_out(crc_next)
    );

    initial clk = 0;
    always #5 clk = ~clk;

    task feed_byte;
        input [7:0] b;
        begin
            @(posedge clk);
            rx_data  <= b;
            rx_valid <= 1'b1;
            @(posedge clk);
            rx_valid <= 1'b0;
        end
    endtask

    task calc_crc_byte;
        input [7:0] coil;
        input [7:0] cyc;
        output [7:0] out_crc;
        reg [7:0] c0, c1, c2;
        begin
            c0 = 8'h00;
            crc_data = 8'hA5; crc_state = c0; #1; c1 = crc_next;
            crc_data = coil;  crc_state = c1; #1; c2 = crc_next;
            crc_data = cyc;   crc_state = c2; #1; out_crc = crc_next;
        end
    endtask

    reg [7:0] crc_byte;
    initial begin
        rst_n = 0;
        rx_data = 8'h00;
        rx_valid = 1'b0;
        crc_data = 8'h00;
        crc_state = 8'h00;

        #100;
        rst_n = 1;
        #20;

        // RED/GREEN test: 协议层收到 1~8，内部输出必须映射为 0~7。
        calc_crc_byte(8'd1, 8'd9, crc_byte);
        feed_byte(8'hA5);
        feed_byte(8'd1);
        feed_byte(8'd9);
        feed_byte(crc_byte);
        #20;

        if (coil_id !== 8'd0) begin
            $display("FAIL: expected mapped coil_id=0, got %0d", coil_id);
            $finish;
        end
        if (cycle_cnt !== 8'd9) begin
            $display("FAIL: expected cycle_cnt=9, got %0d", cycle_cnt);
            $finish;
        end
        if (good_frame_cnt !== 32'd1) begin
            $display("FAIL: expected good_frame_cnt=1, got %0d", good_frame_cnt);
            $finish;
        end
        $display("PASS: sync_frame_rx maps protocol coil 1 to internal coil 0");
        $finish;
    end
endmodule
