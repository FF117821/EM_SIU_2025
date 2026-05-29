`timescale 1ns / 1ps
//============================================================================
// sync_frame_rx — Receive and parse SCU 485 sync trigger frames
//
// Frame format: 0xA5 + coil_id[7:0] + cycle_cnt[7:0] + CRC8
// On valid frame: outputs coil_id, cycle_cnt, and 1-clock trigger pulse
// CRC8 uses same polynomial as SCU (CRC-8/MAXIM, x^8+x^5+x^4+1)
//============================================================================
module sync_frame_rx (
    input  wire        clk,
    input  wire        rst_n,
    input  wire [7:0]  rx_data,
    input  wire        rx_valid,
    output reg  [7:0]  coil_id,
    output reg  [7:0]  cycle_cnt,
    output reg         trigger_pulse,
    output reg         frame_error,
    output reg  [31:0] good_frame_cnt,
    output reg  [31:0] bad_frame_cnt
);

    // Incremental CRC8 (byte-at-a-time)
    wire [7:0] crc_next;
    reg  [7:0] crc_state;
    reg  [7:0] crc_data;

    crc8_byte u_crc8 (
        .data_in (crc_data),
        .crc_in  (crc_state),
        .crc_out (crc_next)
    );

    localparam S_IDLE  = 2'd0,
               S_COIL  = 2'd1,
               S_CYCLE = 2'd2,
               S_CRC   = 2'd3;

    reg [1:0] state;
    reg [7:0] lat_coil, lat_cycle;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            coil_id        <= 8'd0;
            cycle_cnt      <= 8'd0;
            trigger_pulse  <= 1'b0;
            frame_error    <= 1'b0;
            good_frame_cnt <= 32'd0;
            bad_frame_cnt  <= 32'd0;
            crc_state      <= 8'd0;
            crc_data       <= 8'd0;
            lat_coil       <= 8'd0;
            lat_cycle      <= 8'd0;
        end else begin
            trigger_pulse <= 1'b0;
            frame_error   <= 1'b0;

            if (rx_valid) begin
                case (state)
                S_IDLE: begin
                    if (rx_data == 8'hA5) begin
                        crc_data  <= 8'hA5;
                        crc_state <= 8'd0;      // init
                        state     <= S_COIL;
                    end
                end
                S_COIL: begin
                    lat_coil  <= rx_data;
                    crc_state <= crc_next;       // CRC(0xA5)
                    crc_data  <= rx_data;
                    state     <= S_CYCLE;
                end
                S_CYCLE: begin
                    lat_cycle <= rx_data;
                    crc_state <= crc_next;       // CRC(0xA5, coil)
                    crc_data  <= rx_data;
                    state     <= S_CRC;
                end
                S_CRC: begin
                    // crc_next now = CRC(0xA5, coil, cycle)
                    if (rx_data == crc_next) begin
                        /* SCU 协议层发送 coil_id=1~8，这里在 SIU 入口统一映射为内部使用的 0~7。 */
                        if (lat_coil >= 8'd1 && lat_coil <= 8'd8) begin
                            coil_id <= lat_coil - 8'd1;
                        end else begin
                            coil_id <= lat_coil;
                        end
                        cycle_cnt      <= lat_cycle;
                        trigger_pulse  <= 1'b1;
                        good_frame_cnt <= good_frame_cnt + 1'b1;
                    end else begin
                        frame_error   <= 1'b1;
                        bad_frame_cnt <= bad_frame_cnt + 1'b1;
                    end
                    state <= S_IDLE;
                end
                default: state <= S_IDLE;
                endcase
            end
        end
    end

endmodule