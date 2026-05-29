`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////
// UART Receiver — 8N1, 16x oversampling, majority vote
// Shared core for RS-485 (1 Mbps) and RS-422 (3 Mbps) channels.
// Clock: 100 MHz (FCLK_CLK0)
//////////////////////////////////////////////////////////////////////////////
module uart_rx (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        rx_in,       // serial input
    input  wire [15:0] baud_div,    // clk_freq / baud_rate
    output reg  [7:0]  rx_data,     // received byte
    output reg         rx_valid,    // 1-clk pulse when byte received
    output reg         rx_error     // framing error (stop bit not HIGH)
);

    // States
    localparam S_IDLE  = 2'd0,
               S_START = 2'd1,
               S_DATA  = 2'd2,
               S_STOP  = 2'd3;

    // 2-stage synchronizer for metastability protection
    reg rx_sync1, rx_sync2;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rx_sync1 <= 1'b1;
            rx_sync2 <= 1'b1;
        end else begin
            rx_sync1 <= rx_in;
            rx_sync2 <= rx_sync1;
        end
    end
    wire rx_s = rx_sync2;

    // Oversample tick divider with fractional remainder handling.
    // Instead of truncating baud_div/16, accumulate the low 4 bits so the
    // average bit period tracks baud_div exactly (e.g. 100 -> 6/6/6/7 pattern).
    wire [15:0] tick_div_int = {4'd0, baud_div[15:4]};
    wire [3:0]  tick_div_rem = baud_div[3:0];

    reg [1:0]  state;
    reg [15:0] tick_cnt;     // oversample tick counter
    reg [4:0]  tick_rem_acc; // fractional remainder accumulator (0..30)
    reg [3:0]  sample_idx;   // 0..15 within one bit period
    reg [2:0]  bit_idx;      // 0..7 data bit index
    reg [7:0]  shift_reg;

    // Majority vote samples (indices 6, 7, 8 of 16)
    reg        samp6, samp7, samp8;
    wire       majority = (samp6 & samp7) | (samp7 & samp8) | (samp6 & samp8);

    // Oversample tick
    wire tick = (tick_cnt == 16'd0);

    // Single always block — avoids multi-driver on tick_cnt
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state      <= S_IDLE;
            rx_data    <= 8'd0;
            rx_valid   <= 1'b0;
            rx_error   <= 1'b0;
            tick_cnt   <= 16'd0;
            tick_rem_acc <= 5'd0;
            sample_idx <= 4'd0;
            bit_idx    <= 3'd0;
            shift_reg  <= 8'd0;
            samp6      <= 1'b0;
            samp7      <= 1'b0;
            samp8      <= 1'b0;
        end else begin
            rx_valid <= 1'b0;  // default: clear pulse
            rx_error <= 1'b0;

            case (state)
                // -------------------------------------------------------
                S_IDLE: begin
                    tick_cnt <= 16'd0;
                    if (rx_s == 1'b0) begin
                        // Potential start bit detected
                        state      <= S_START;
                        tick_cnt   <= tick_div_int - 16'd1;
                        sample_idx <= 4'd0;
                    end
                end

                // -------------------------------------------------------
                S_START: begin
                    if (tick) begin
                        begin
                            if (tick_rem_acc + tick_div_rem >= 5'd16) begin
                                tick_cnt     <= tick_div_int;
                                tick_rem_acc <= tick_rem_acc + tick_div_rem - 5'd16;
                            end else begin
                                tick_cnt     <= tick_div_int - 16'd1;
                                tick_rem_acc <= tick_rem_acc + tick_div_rem;
                            end
                        end

                        if (sample_idx == 4'd6)  samp6 <= rx_s;
                        if (sample_idx == 4'd7)  samp7 <= rx_s;
                        if (sample_idx == 4'd8)  samp8 <= rx_s;

                        if (sample_idx == 4'd15) begin
                            if (majority == 1'b0) begin
                                // Valid start bit confirmed
                                sample_idx <= 4'd0;
                                bit_idx    <= 3'd0;
                                state      <= S_DATA;
                            end else begin
                                // Noise — reject
                                state <= S_IDLE;
                            end
                        end else begin
                            sample_idx <= sample_idx + 4'd1;
                        end
                    end else begin
                        tick_cnt <= tick_cnt - 16'd1;
                    end
                end

                // -------------------------------------------------------
                S_DATA: begin
                    if (tick) begin
                        begin
                            if (tick_rem_acc + tick_div_rem >= 5'd16) begin
                                tick_cnt     <= tick_div_int;
                                tick_rem_acc <= tick_rem_acc + tick_div_rem - 5'd16;
                            end else begin
                                tick_cnt     <= tick_div_int - 16'd1;
                                tick_rem_acc <= tick_rem_acc + tick_div_rem;
                            end
                        end

                        if (sample_idx == 4'd6)  samp6 <= rx_s;
                        if (sample_idx == 4'd7)  samp7 <= rx_s;
                        if (sample_idx == 4'd8)  samp8 <= rx_s;

                        if (sample_idx == 4'd15) begin
                            shift_reg  <= {majority, shift_reg[7:1]}; // LSB first
                            sample_idx <= 4'd0;
                            if (bit_idx == 3'd7) begin
                                state <= S_STOP;
                            end else begin
                                bit_idx <= bit_idx + 3'd1;
                            end
                        end else begin
                            sample_idx <= sample_idx + 4'd1;
                        end
                    end else begin
                        tick_cnt <= tick_cnt - 16'd1;
                    end
                end

                // -------------------------------------------------------
                S_STOP: begin
                    if (tick) begin
                        begin
                            if (tick_rem_acc + tick_div_rem >= 5'd16) begin
                                tick_cnt     <= tick_div_int;
                                tick_rem_acc <= tick_rem_acc + tick_div_rem - 5'd16;
                            end else begin
                                tick_cnt     <= tick_div_int - 16'd1;
                                tick_rem_acc <= tick_rem_acc + tick_div_rem;
                            end
                        end

                        if (sample_idx == 4'd6)  samp6 <= rx_s;
                        if (sample_idx == 4'd7)  samp7 <= rx_s;
                        if (sample_idx == 4'd8)  samp8 <= rx_s;

                        if (sample_idx == 4'd15) begin
                            rx_data  <= shift_reg;
                            rx_valid <= 1'b1;
                            if (majority != 1'b1) begin
                                rx_error <= 1'b1;
                            end
                            state <= S_IDLE;
                        end else begin
                            sample_idx <= sample_idx + 4'd1;
                        end
                    end else begin
                        tick_cnt <= tick_cnt - 16'd1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
