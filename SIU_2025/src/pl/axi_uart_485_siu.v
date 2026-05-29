`timescale 1ns / 1ps
//============================================================================
// AXI_UART_485 — SIU side: receive SCU sync frames, trigger ADC acquisition
//
// Receives 485 sync frames from SCU: 0xA5 + coil_id + cycle_cnt + CRC8
// Parses frame in PL, generates trigger_pulse for AD4030 acquisition
// Also provides AXI register interface for PS status/config
//
// Register Map (C_S_AXI_ADDR_WIDTH=5, 32 bytes):
//   0x00 CTRL       [0] enable [1] clear_counters
//   0x04 STATUS     [0] frame_error_sticky [7:0] last_coil_id [15:8] last_cycle_cnt
//   0x08 BAUD_DIV   baud rate divider (default 6 for 1Mbps@100MHz: 100M/1M/16≈6)
//   0x0C GOOD_CNT   good frame count (RO)
//   0x10 BAD_CNT    bad frame count (RO)
//   0x14 COIL_ID    latest coil_id (RO)
//   0x18 CYCLE_CNT  latest cycle_cnt (RO)
//============================================================================
module axi_uart_485_siu #(
    parameter C_S_AXI_ADDR_WIDTH = 5
)(
    input  wire        S_AXI_ACLK,
    input  wire        S_AXI_ARESETN,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0] S_AXI_AWADDR,
    input  wire        S_AXI_AWVALID,
    output wire        S_AXI_AWREADY,
    input  wire [31:0] S_AXI_WDATA,
    input  wire [3:0]  S_AXI_WSTRB,
    input  wire        S_AXI_WVALID,
    output wire        S_AXI_WREADY,
    output wire [1:0]  S_AXI_BRESP,
    output wire        S_AXI_BVALID,
    input  wire        S_AXI_BREADY,
    input  wire [C_S_AXI_ADDR_WIDTH-1:0] S_AXI_ARADDR,
    input  wire        S_AXI_ARVALID,
    output wire        S_AXI_ARREADY,
    output wire [31:0] S_AXI_RDATA,
    output wire [1:0]  S_AXI_RRESP,
    output wire        S_AXI_RVALID,
    input  wire        S_AXI_RREADY,
    // 485 physical
    input  wire        uart_rx_in,
    // Trigger output to AD4030 acquisition
    output wire        adc_trigger,
    output wire [7:0]  coil_id,
    output wire [7:0]  cycle_cnt
);

    wire clk   = S_AXI_ACLK;
    wire rst_n = S_AXI_ARESETN;

    // User registers
    reg        reg_enable;
    reg [15:0] reg_baud_div;

    // UART RX
    wire [7:0] rx_data;
    wire       rx_valid;
    wire       rx_error;

    uart_rx u_uart_rx (
        .clk      (clk),
        .rst_n    (rst_n),
        .rx_in    (uart_rx_in),
        .baud_div (reg_baud_div),
        .rx_data  (rx_data),
        .rx_valid (rx_valid),
        .rx_error (rx_error)
    );

    // Sync frame parser
    wire [7:0]  parsed_coil_id, parsed_cycle_cnt;
    wire        trigger_pulse, frame_error;
    wire [31:0] good_frame_cnt, bad_frame_cnt;

    wire       trigger_accept = trigger_pulse;

    sync_frame_rx u_sync_rx (
        .clk            (clk),
        .rst_n          (rst_n),
        .rx_data        (rx_data),
        .rx_valid       (rx_valid),
        .coil_id        (parsed_coil_id),
        .cycle_cnt      (parsed_cycle_cnt),
        .trigger_pulse  (trigger_pulse),
        .frame_error    (frame_error),
        .good_frame_cnt (good_frame_cnt),
        .bad_frame_cnt  (bad_frame_cnt)
    );

    assign adc_trigger = trigger_accept & reg_enable;
    assign coil_id     = parsed_coil_id;
    assign cycle_cnt   = parsed_cycle_cnt;

    // Frame error sticky / UART framing error counter
    reg        frame_error_sticky;
    reg [31:0] rx_error_cnt;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            frame_error_sticky <= 1'b0;
            rx_error_cnt       <= 32'd0;
        end else begin
            if (frame_error || rx_error)
                frame_error_sticky <= 1'b1;
            if (rx_error)
                rx_error_cnt <= rx_error_cnt + 1'b1;
        end
    end

    // ================================================================
    // AXI Write
    // ================================================================
    reg aw_ready, w_ready, b_valid;
    reg [C_S_AXI_ADDR_WIDTH-1:0] aw_addr_lat;

    assign S_AXI_AWREADY = aw_ready;
    assign S_AXI_WREADY  = w_ready;
    assign S_AXI_BRESP   = 2'b00;
    assign S_AXI_BVALID  = b_valid;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin aw_ready<=0; w_ready<=0; b_valid<=0; aw_addr_lat<=0; end
        else begin
            if (!aw_ready && S_AXI_AWVALID && S_AXI_WVALID) begin aw_ready<=1; aw_addr_lat<=S_AXI_AWADDR; end else aw_ready<=0;
            if (!w_ready && S_AXI_WVALID && S_AXI_AWVALID) w_ready<=1; else w_ready<=0;
            if (aw_ready && w_ready && S_AXI_AWVALID && S_AXI_WVALID && !b_valid) b_valid<=1;
            else if (b_valid && S_AXI_BREADY) b_valid<=0;
        end
    end

    wire wr_en = aw_ready && S_AXI_AWVALID && w_ready && S_AXI_WVALID;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_enable   <= 1'b0;
            reg_baud_div <= 16'd100; // 100MHz 下 1Mbps 默认分频
        end else if (wr_en) begin
            case (aw_addr_lat[4:2])
                3'd0: reg_enable   <= S_AXI_WDATA[0];
                3'd2: reg_baud_div <= S_AXI_WDATA[15:0];
                default: ;
            endcase
        end
    end

    // ================================================================
    // AXI Read
    // ================================================================
    reg ar_ready, r_valid;
    reg [C_S_AXI_ADDR_WIDTH-1:0] ar_addr_lat;
    reg [31:0] r_data;

    assign S_AXI_ARREADY = ar_ready;
    assign S_AXI_RDATA   = r_data;
    assign S_AXI_RRESP   = 2'b00;
    assign S_AXI_RVALID  = r_valid;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin ar_ready<=0; r_valid<=0; ar_addr_lat<=0; r_data<=0; end
        else begin
            if (!ar_ready && S_AXI_ARVALID) begin ar_ready<=1; ar_addr_lat<=S_AXI_ARADDR; end else ar_ready<=0;
            if (ar_ready && S_AXI_ARVALID && !r_valid) begin
                r_valid <= 1;
                case (ar_addr_lat[4:2])
                    3'd0: r_data <= {31'd0, reg_enable};
                    3'd1: r_data <= {16'd0, parsed_cycle_cnt, parsed_coil_id[6:0], frame_error_sticky};
                    3'd2: r_data <= {16'd0, reg_baud_div};
                    3'd3: r_data <= good_frame_cnt;
                    3'd4: r_data <= bad_frame_cnt + rx_error_cnt;
                    3'd5: r_data <= {24'd0, parsed_coil_id};
                    3'd6: r_data <= {24'd0, parsed_cycle_cnt};
                    default: r_data <= 32'hDEADBEEF;
                endcase
            end else if (r_valid && S_AXI_RREADY) r_valid <= 0;
        end
    end

endmodule