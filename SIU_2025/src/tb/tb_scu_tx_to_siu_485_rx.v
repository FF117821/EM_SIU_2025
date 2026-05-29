`timescale 1ns / 1ps

module tb_scu_tx_to_siu_485_rx;
    reg clk = 0;
    reg rst_n = 0;
    always #5 clk = ~clk;  // 100MHz

    reg  [7:0] tx_data;
    reg        tx_start;
    wire       tx_busy;
    wire       tx_done;
    wire       line;

    wire [7:0] rx_data;
    wire       rx_valid;
    wire       rx_error;

    wire [7:0] coil_id;
    wire [7:0] cycle_cnt;
    wire       trigger_pulse;
    wire       frame_error;
    wire [31:0] good_frame_cnt;
    wire [31:0] bad_frame_cnt;

    reg [7:0] crc_state;
    reg [7:0] crc_data;
    wire [7:0] crc_next;

    uart_tx u_tx (
        .clk(clk), .rst_n(rst_n), .tx_data(tx_data), .tx_start(tx_start),
        .baud_div(16'd100), .tx_out(line), .tx_busy(tx_busy), .tx_done(tx_done)
    );

    uart_rx u_rx (
        .clk(clk), .rst_n(rst_n), .rx_in(line), .baud_div(16'd100),
        .rx_data(rx_data), .rx_valid(rx_valid), .rx_error(rx_error)
    );

    sync_frame_rx u_sync (
        .clk(clk), .rst_n(rst_n), .rx_data(rx_data), .rx_valid(rx_valid),
        .coil_id(coil_id), .cycle_cnt(cycle_cnt), .trigger_pulse(trigger_pulse),
        .frame_error(frame_error), .good_frame_cnt(good_frame_cnt), .bad_frame_cnt(bad_frame_cnt)
    );

    crc8_byte u_crc8 (
        .data_in(crc_data), .crc_in(crc_state), .crc_out(crc_next)
    );

    task send_byte(input [7:0] b);
    begin
        @(posedge clk);
        tx_data  <= b;
        tx_start <= 1'b1;
        @(posedge clk);
        tx_start <= 1'b0;
        wait (tx_done == 1'b1);
        @(posedge clk);
    end
    endtask

    task calc_frame_crc;
        input [7:0] coil;
        input [7:0] cyc;
        output [7:0] out_crc;
        reg [7:0] c0, c1;
    begin
        crc_state = 8'd0; crc_data = 8'hA5; #1; c0 = crc_next;
        crc_state = c0;   crc_data = coil;  #1; c1 = crc_next;
        crc_state = c1;   crc_data = cyc;   #1; out_crc = crc_next;
    end
    endtask

    integer i;
    reg [7:0] coil;
    reg [7:0] cyc;
    reg [7:0] crc;

    initial begin
        tx_data = 0;
        tx_start = 0;
        #100; rst_n = 1;
        #100;

        // Send 32 valid sync frames back-to-back using the current SCU tx and SIU rx pair.
        for (i = 0; i < 32; i = i + 1) begin
            coil = (i % 8) + 1;
            cyc  = i / 8;
            calc_frame_crc(coil, cyc, crc);
            send_byte(8'hA5);
            send_byte(coil);
            send_byte(cyc);
            send_byte(crc);
        end

        #20000;

        if (good_frame_cnt != 32) begin
            $display("FAIL: good_frame_cnt=%0d expected 32", good_frame_cnt);
            $finish_and_return(1);
        end
        if (bad_frame_cnt != 0) begin
            $display("FAIL: bad_frame_cnt=%0d expected 0", bad_frame_cnt);
            $finish_and_return(1);
        end

        $display("PASS: SCU uart_tx and SIU uart_rx interoperate for 32 sync frames");
        $finish;
    end
endmodule
