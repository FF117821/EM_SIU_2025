`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////
// UART Transmitter — 8N1, configurable baud rate
// Shared core for RS-485 (1 Mbps) and RS-422 (3 Mbps) interfaces
// Clock: 100 MHz (FCLK_CLK0)
//////////////////////////////////////////////////////////////////////////////
module uart_tx (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [7:0]  tx_data,     // byte to transmit
    input  wire        tx_start,    // pulse to start transmission
    input  wire [15:0] baud_div,    // clk_freq / baud_rate
    output reg         tx_out,      // serial output (idle HIGH)
    output reg         tx_busy,     // high during transmission
    output reg         tx_done      // 1-clk pulse when byte complete
);

    // States
    localparam S_IDLE  = 2'd0;
    localparam S_START = 2'd1;
    localparam S_DATA  = 2'd2;
    localparam S_STOP  = 2'd3;

    reg [1:0]  state;
    reg [15:0] baud_cnt;    // baud tick counter
    reg [2:0]  bit_idx;     // data bit index 0..7
    reg [7:0]  shift_reg;   // latched tx data

    wire baud_tick = (baud_cnt == 16'd0);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state     <= S_IDLE;
            tx_out    <= 1'b1;
            tx_busy   <= 1'b0;
            tx_done   <= 1'b0;
            baud_cnt  <= 16'd0;
            bit_idx   <= 3'd0;
            shift_reg <= 8'd0;
        end else begin
            tx_done <= 1'b0;  // default: clear pulse

            case (state)
                S_IDLE: begin
                    tx_out <= 1'b1;
                    if (tx_start) begin
                        shift_reg <= tx_data;
                        tx_busy   <= 1'b1;
                        baud_cnt  <= baud_div - 16'd1;
                        state     <= S_START;
                        tx_out    <= 1'b0;  // start bit
                    end
                end

                S_START: begin
                    if (baud_tick) begin
                        baud_cnt <= baud_div - 16'd1;
                        tx_out   <= shift_reg[0];
                        shift_reg <= {1'b0, shift_reg[7:1]};
                        bit_idx  <= 3'd0;
                        state    <= S_DATA;
                    end else begin
                        baud_cnt <= baud_cnt - 16'd1;
                    end
                end

                S_DATA: begin
                    if (baud_tick) begin
                        if (bit_idx == 3'd7) begin
                            // all 8 data bits sent, move to stop
                            baud_cnt <= baud_div - 16'd1;
                            tx_out   <= 1'b1;  // stop bit
                            state    <= S_STOP;
                        end else begin
                            baud_cnt <= baud_div - 16'd1;
                            tx_out   <= shift_reg[0];
                            shift_reg <= {1'b0, shift_reg[7:1]};
                            bit_idx  <= bit_idx + 3'd1;
                        end
                    end else begin
                        baud_cnt <= baud_cnt - 16'd1;
                    end
                end

                S_STOP: begin
                    if (baud_tick) begin
                        tx_done  <= 1'b1;
                        tx_busy  <= 1'b0;
                        state    <= S_IDLE;
                    end else begin
                        baud_cnt <= baud_cnt - 16'd1;
                    end
                end

                default: state <= S_IDLE;
            endcase
        end
    end

endmodule
