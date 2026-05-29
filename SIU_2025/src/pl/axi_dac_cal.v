`timescale 1ns / 1ps
//============================================================================
// AXI_DAC_CAL — AD5689 dual 16-bit DAC driver for INA849 offset calibration
//
// 24-bit SPI frame: {cmd[3:0], addr[3:0], data[15:0]}
// SYNC active-low, data sampled on falling SCK edge, MSB first
// 5 MHz SCK from 100 MHz FCLK
//
// Register Map (C_S_AXI_ADDR_WIDTH=6):
//   0x00 CTRL         [0]enable [1]dac_rst_n [4]cal_step_trig [5]cal_ch_sel
//                     [8]dac_a_wr_trig [9]dac_b_wr_trig
//   0x04 STATUS       [0]spi_busy [1]cal_done(W1C)
//   0x08 DAC_A_VAL    [15:0] (default 0x8000)
//   0x0C DAC_B_VAL    [15:0] (default 0x8000)
//   0x10 CAL_TARGET   [15:0] (default 0x8000)
//   0x14 CAL_STEP     [15:0] (default 0x0001)
//   0x18 CAL_ERROR    [31:0] signed (RO)
//   0x1C VM_LATEST    [23:0] (RW)
//   0x20 CAL_ITER_CNT [15:0] (RO)
//============================================================================
module axi_dac_cal #(
    parameter C_S_AXI_ADDR_WIDTH = 6
)(
    input  wire        S_AXI_ACLK,
    input  wire        S_AXI_ARESETN,
    // AXI-Lite Slave Write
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
    // AXI-Lite Slave Read
    input  wire [C_S_AXI_ADDR_WIDTH-1:0] S_AXI_ARADDR,
    input  wire        S_AXI_ARVALID,
    output wire        S_AXI_ARREADY,
    output wire [31:0] S_AXI_RDATA,
    output wire [1:0]  S_AXI_RRESP,
    output wire        S_AXI_RVALID,
    input  wire        S_AXI_RREADY,
    // AD5689 SPI
    output wire        DAC_SYNC,   // CS, active low
    output wire        DAC_SCK,    // SPI clock
    output wire        DAC_SDI,    // MOSI (FPGA->DAC)
    input  wire        DAC_SDO,    // MISO (DAC->FPGA, for readback)
    // AD5689 Control
    output wire        DAC_LDAC,   // Latch DAC output, tied low
    output reg         DAC_RST     // Active-low reset
);

    wire clk   = S_AXI_ACLK;
    wire rst_n = S_AXI_ARESETN;

    // ================================================================
    // Control / status registers
    // ================================================================
    reg        reg_enable;        // CTRL[0]
    reg        reg_dac_rst_n;     // CTRL[1]
    reg        cal_step_trig;     // CTRL[4] W1S, auto-clears
    reg        cal_ch_sel;        // CTRL[5]
    reg        dac_a_wr_trig;     // CTRL[8] W1S, auto-clears
    reg        dac_b_wr_trig;     // CTRL[9] W1S, auto-clears

    reg        spi_busy;          // STATUS[0]
    reg        cal_done;          // STATUS[1] sticky, W1C

    reg [15:0] dac_a_val;         // 0x08, default 0x8000
    reg [15:0] dac_b_val;         // 0x0C, default 0x8000
    reg [15:0] cal_target;        // 0x10, default 0x8000
    reg [15:0] cal_step;          // 0x14, default 0x0001
    reg signed [31:0] cal_error;  // 0x18, RO
    reg [23:0] vm_latest;         // 0x1C, RW
    reg [15:0] cal_iter_cnt;      // 0x20, RO

    // Enable edge detect
    reg reg_enable_prev;
    // ================================================================
    // AXI Write Handshake
    // ================================================================
    reg aw_ready, w_ready, b_valid;
    reg [C_S_AXI_ADDR_WIDTH-1:0] aw_addr_lat;

    assign S_AXI_AWREADY = aw_ready;
    assign S_AXI_WREADY  = w_ready;
    assign S_AXI_BRESP   = 2'b00;
    assign S_AXI_BVALID  = b_valid;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            aw_ready    <= 1'b0;
            w_ready     <= 1'b0;
            b_valid     <= 1'b0;
            aw_addr_lat <= {C_S_AXI_ADDR_WIDTH{1'b0}};
        end else begin
            if (!aw_ready && S_AXI_AWVALID && S_AXI_WVALID) begin
                aw_ready    <= 1'b1;
                aw_addr_lat <= S_AXI_AWADDR;
            end else
                aw_ready <= 1'b0;

            if (!w_ready && S_AXI_WVALID && S_AXI_AWVALID)
                w_ready <= 1'b1;
            else
                w_ready <= 1'b0;

            if (aw_ready && w_ready && S_AXI_AWVALID && S_AXI_WVALID && !b_valid)
                b_valid <= 1'b1;
            else if (b_valid && S_AXI_BREADY)
                b_valid <= 1'b0;
        end
    end

    wire wr_en = aw_ready && S_AXI_AWVALID && w_ready && S_AXI_WVALID;
    // ================================================================
    // AXI Write — Register Updates
    // ================================================================
    // AXI write trigger requests for SPI
    reg axi_wr_req;
    reg [23:0] axi_wr_payload;

    localparam INIT_IDLE   = 4'd0,
               INIT_RST    = 4'd1,
               INIT_SWRST  = 4'd2,
               INIT_WAIT1  = 4'd3,
               INIT_REF    = 4'd4,
               INIT_WAIT2  = 4'd5,
               INIT_DAC_A  = 4'd6,
               INIT_WAIT3  = 4'd7,
               INIT_DAC_B  = 4'd8,
               INIT_WAIT4  = 4'd9,
               INIT_DONE   = 4'd10;

    reg [3:0]  init_fsm;
    reg        init_req;
    reg [23:0] init_payload;
    reg [6:0]  init_rst_cnt;

    localparam CAL_IDLE     = 3'd0,
               CAL_COMPUTE  = 3'd1,
               CAL_ADJUST   = 3'd2,
               CAL_SPI_WAIT = 3'd3,
               CAL_SPI_FIN  = 3'd4,
               CAL_DONE_ST  = 3'd5;

    reg [2:0]  cal_fsm;
    reg        cal_req;
    reg [23:0] cal_payload;
    reg        cal_adjust_wr;
    reg [15:0] cal_adjusted_val;
    reg        cal_done_set;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_enable     <= 1'b0;
            reg_dac_rst_n  <= 1'b0;
            cal_step_trig  <= 1'b0;
            cal_ch_sel     <= 1'b0;
            dac_a_wr_trig  <= 1'b0;
            dac_b_wr_trig  <= 1'b0;
            cal_done       <= 1'b0;
            dac_a_val      <= 16'h8000;
            dac_b_val      <= 16'h8000;
            cal_target     <= 16'h8000;
            cal_step       <= 16'h0001;
            vm_latest      <= 24'd0;
            axi_wr_req     <= 1'b0;
            axi_wr_payload <= 24'd0;
        end else begin
            // Auto-clear W1S triggers once consumed
            if (cal_step_trig && cal_fsm != CAL_IDLE)
                cal_step_trig <= 1'b0;
            if (dac_a_wr_trig && spi_busy)
                dac_a_wr_trig <= 1'b0;
            if (dac_b_wr_trig && spi_busy)
                dac_b_wr_trig <= 1'b0;
            // Auto-clear axi_wr_req once SPI accepts
            if (axi_wr_req && spi_busy)
                axi_wr_req <= 1'b0;

            // Cal FSM writes to dac_a_val / dac_b_val
            if (cal_adjust_wr) begin
                if (!cal_ch_sel)
                    dac_a_val <= cal_adjusted_val;
                else
                    dac_b_val <= cal_adjusted_val;
            end
            // Cal done set from cal FSM
            if (cal_done_set)
                cal_done <= 1'b1;

            if (wr_en) begin
                case (aw_addr_lat[5:2])
                    // 0x00 CTRL
                    4'd0: begin
                        reg_enable    <= S_AXI_WDATA[0];
                        reg_dac_rst_n <= S_AXI_WDATA[1];
                        if (S_AXI_WDATA[4])
                            cal_step_trig <= 1'b1;
                        cal_ch_sel <= S_AXI_WDATA[5];
                        if (S_AXI_WDATA[8] && !spi_busy && !axi_wr_req) begin
                            dac_a_wr_trig  <= 1'b1;
                            axi_wr_req     <= 1'b1;
                            axi_wr_payload <= {4'h3, 4'h1, dac_a_val};
                        end
                        if (S_AXI_WDATA[9] && !spi_busy && !axi_wr_req) begin
                            dac_b_wr_trig  <= 1'b1;
                            axi_wr_req     <= 1'b1;
                            axi_wr_payload <= {4'h3, 4'h8, dac_b_val};
                        end
                    end
                    // 0x04 STATUS — W1C for cal_done
                    4'd1: begin
                        if (S_AXI_WDATA[1])
                            cal_done <= 1'b0;
                    end
                    // 0x08 DAC_A_VAL
                    4'd2: dac_a_val <= S_AXI_WDATA[15:0];
                    // 0x0C DAC_B_VAL
                    4'd3: dac_b_val <= S_AXI_WDATA[15:0];
                    // 0x10 CAL_TARGET
                    4'd4: cal_target <= S_AXI_WDATA[15:0];
                    // 0x14 CAL_STEP
                    4'd5: cal_step <= S_AXI_WDATA[15:0];
                    // 0x1C VM_LATEST
                    4'd7: vm_latest <= S_AXI_WDATA[23:0];
                endcase
            end
        end
    end
    // ================================================================
    // AXI Read Handshake
    // ================================================================
    reg ar_ready, r_valid;
    reg [C_S_AXI_ADDR_WIDTH-1:0] ar_addr_lat;
    reg [31:0] r_data;

    assign S_AXI_ARREADY = ar_ready;
    assign S_AXI_RDATA   = r_data;
    assign S_AXI_RRESP   = 2'b00;
    assign S_AXI_RVALID  = r_valid;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ar_ready    <= 1'b0;
            r_valid     <= 1'b0;
            ar_addr_lat <= {C_S_AXI_ADDR_WIDTH{1'b0}};
            r_data      <= 32'd0;
        end else begin
            if (!ar_ready && S_AXI_ARVALID) begin
                ar_ready    <= 1'b1;
                ar_addr_lat <= S_AXI_ARADDR;
            end else
                ar_ready <= 1'b0;

            if (ar_ready && S_AXI_ARVALID && !r_valid) begin
                r_valid <= 1'b1;
                case (ar_addr_lat[5:2])
                    // 0x00 CTRL
                    4'd0:  r_data <= {22'd0, dac_b_wr_trig, dac_a_wr_trig,
                                      2'd0, cal_ch_sel, cal_step_trig,
                                      2'd0, reg_dac_rst_n, reg_enable};
                    // 0x04 STATUS
                    4'd1:  r_data <= {30'd0, cal_done, spi_busy};
                    // 0x08 DAC_A_VAL
                    4'd2:  r_data <= {16'd0, dac_a_val};
                    // 0x0C DAC_B_VAL
                    4'd3:  r_data <= {16'd0, dac_b_val};
                    // 0x10 CAL_TARGET
                    4'd4:  r_data <= {16'd0, cal_target};
                    // 0x14 CAL_STEP
                    4'd5:  r_data <= {16'd0, cal_step};
                    // 0x18 CAL_ERROR
                    4'd6:  r_data <= cal_error;
                    // 0x1C VM_LATEST
                    4'd7:  r_data <= {8'd0, vm_latest};
                    // 0x20 CAL_ITER_CNT
                    4'd8:  r_data <= {16'd0, cal_iter_cnt};
                    default: r_data <= 32'hDEADBEEF;
                endcase
            end else if (r_valid && S_AXI_RREADY)
                r_valid <= 1'b0;
        end
    end
    // ================================================================
    // AD5689 SPI Engine
    //
    // 5 MHz SCK from 100 MHz CLK: half-period = 10 clocks
    // 24-bit frame: cmd(4) + addr(4) + data(16), MSB first
    // AD5689 samples data on FALLING SCK edge
    //   Rising edge:  shift TX, prepare next bit on SDI
    //   Falling edge: DAC samples SDI, capture MISO
    //
    // Arbiter priority: init_req > cal_req > axi_wr_req
    // ================================================================
    localparam SPI_HALF = 5'd10;

    localparam SPI_IDLE   = 2'd0,
               SPI_ACTIVE = 2'd1,
               SPI_DESEL  = 2'd2;

    reg [1:0]  spi_state;
    reg [23:0] spi_tx_shift;
    reg [23:0] spi_rx_shift;
    reg [4:0]  spi_bit_cnt;    // 0..23
    reg [4:0]  spi_clk_div;
    reg        spi_cs_r;       // maps to DAC_SYNC (active low)
    reg        spi_sck_r;      // maps to DAC_SCK
    reg        spi_si_r;       // maps to DAC_SDI

    reg [23:0] spi_rx_data;    // last received 24-bit frame

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            spi_state    <= SPI_IDLE;
            spi_tx_shift <= 24'd0;
            spi_rx_shift <= 24'd0;
            spi_bit_cnt  <= 5'd0;
            spi_clk_div  <= 5'd0;
            spi_cs_r     <= 1'b1;
            spi_sck_r    <= 1'b0;
            spi_si_r     <= 1'b0;
            spi_busy     <= 1'b0;
            spi_rx_data  <= 24'd0;
        end else begin
            case (spi_state)

            SPI_IDLE: begin
                spi_cs_r  <= 1'b1;
                spi_sck_r <= 1'b0;
                spi_busy  <= 1'b0;
                // Priority arbiter: init_req > cal_req > axi_wr_req
                if (init_req) begin
                    spi_tx_shift <= init_payload;
                    spi_rx_shift <= 24'd0;
                    spi_bit_cnt  <= 5'd0;
                    spi_clk_div  <= SPI_HALF - 1;
                    spi_cs_r     <= 1'b0;
                    spi_si_r     <= init_payload[23];
                    spi_busy     <= 1'b1;
                    spi_state    <= SPI_ACTIVE;
                end else if (cal_req) begin
                    spi_tx_shift <= cal_payload;
                    spi_rx_shift <= 24'd0;
                    spi_bit_cnt  <= 5'd0;
                    spi_clk_div  <= SPI_HALF - 1;
                    spi_cs_r     <= 1'b0;
                    spi_si_r     <= cal_payload[23];
                    spi_busy     <= 1'b1;
                    spi_state    <= SPI_ACTIVE;
                end else if (axi_wr_req) begin
                    spi_tx_shift <= axi_wr_payload;
                    spi_rx_shift <= 24'd0;
                    spi_bit_cnt  <= 5'd0;
                    spi_clk_div  <= SPI_HALF - 1;
                    spi_cs_r     <= 1'b0;
                    spi_si_r     <= axi_wr_payload[23];
                    spi_busy     <= 1'b1;
                    spi_state    <= SPI_ACTIVE;
                end
            end
            SPI_ACTIVE: begin
                if (spi_clk_div == 5'd0) begin
                    if (!spi_sck_r) begin
                        // Rising edge: shift TX, prepare next bit
                        spi_sck_r   <= 1'b1;
                        spi_clk_div <= SPI_HALF - 1;
                        if (spi_bit_cnt != 5'd0) begin
                            spi_tx_shift <= {spi_tx_shift[22:0], 1'b0};
                            spi_si_r     <= spi_tx_shift[22];
                        end
                    end else begin
                        // Falling edge: DAC samples SDI, capture MISO, advance counter
                        spi_sck_r    <= 1'b0;
                        spi_rx_shift <= {spi_rx_shift[22:0], DAC_SDO};
                        if (spi_bit_cnt == 5'd23) begin
                            spi_rx_data <= {spi_rx_shift[22:0], DAC_SDO};
                            spi_state   <= SPI_DESEL;
                            spi_clk_div <= SPI_HALF - 1;
                        end else begin
                            spi_bit_cnt <= spi_bit_cnt + 1'b1;
                            spi_clk_div <= SPI_HALF - 1;
                        end
                    end
                end else begin
                    spi_clk_div <= spi_clk_div - 1'b1;
                end
            end

            SPI_DESEL: begin
                if (spi_clk_div == 5'd0) begin
                    spi_cs_r  <= 1'b1;
                    spi_busy  <= 1'b0;
                    spi_state <= SPI_IDLE;
                end else begin
                    spi_clk_div <= spi_clk_div - 1'b1;
                end
            end

            default: spi_state <= SPI_IDLE;
            endcase
        end
    end

    assign DAC_SYNC = spi_cs_r;
    assign DAC_SCK  = spi_sck_r;
    assign DAC_SDI  = spi_si_r;
    assign DAC_LDAC = 1'b0;
    // ================================================================
    // Init Sequence FSM (on enable rising edge)
    //
    // INIT_IDLE -> INIT_RST -> INIT_SWRST -> INIT_WAIT1 ->
    // INIT_REF -> INIT_WAIT2 -> INIT_DAC_A -> INIT_WAIT3 ->
    // INIT_DAC_B -> INIT_WAIT4 -> INIT_DONE
    // ================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            init_fsm     <= INIT_IDLE;
            init_req     <= 1'b0;
            init_payload <= 24'd0;
            init_rst_cnt <= 7'd0;
            reg_enable_prev <= 1'b0;
            DAC_RST      <= 1'b0;
        end else begin
            reg_enable_prev <= reg_enable;
            init_req <= 1'b0;   // default: no new request
            // DAC_RST controlled by init FSM and dac_rst_n register
            if (init_fsm == INIT_RST)
                DAC_RST <= 1'b0;
            else
                DAC_RST <= reg_dac_rst_n;
            case (init_fsm)

            INIT_IDLE: begin
                if (!reg_enable_prev && reg_enable) begin
                    init_fsm     <= INIT_RST;
                    init_rst_cnt <= 7'd0;
                end
            end

            INIT_RST: begin
                // Assert DAC_RST low for 100 clocks
                if (init_rst_cnt == 7'd99) begin
                    init_fsm <= INIT_SWRST;
                end else begin
                    init_rst_cnt <= init_rst_cnt + 1'b1;
                end
            end

            INIT_SWRST: begin
                // Send software reset: {4'h6, 4'h0, 16'h0000}
                if (!spi_busy && !init_req) begin
                    init_payload <= {4'h6, 4'h0, 16'h0000};
                    init_req     <= 1'b1;
                    init_fsm     <= INIT_WAIT1;
                end
            end

            INIT_WAIT1: begin
                if (spi_busy)
                    init_fsm <= INIT_REF;
            end

            INIT_REF: begin
                // 使能内部参考源：DB0=0 表示开启
                if (!spi_busy && !init_req) begin
                    init_payload <= {4'h7, 4'h0, 16'h0000};
                    init_req     <= 1'b1;
                    init_fsm     <= INIT_WAIT2;
                end
            end

            INIT_WAIT2: begin
                if (spi_busy)
                    init_fsm <= INIT_DAC_A;
            end
            INIT_DAC_A: begin
                // Write & Update DAC A: {4'h3, 4'h1, dac_a_val}
                if (!spi_busy && !init_req) begin
                    init_payload <= {4'h3, 4'h1, dac_a_val};
                    init_req     <= 1'b1;
                    init_fsm     <= INIT_WAIT3;
                end
            end

            INIT_WAIT3: begin
                if (spi_busy)
                    init_fsm <= INIT_DAC_B;
            end

            INIT_DAC_B: begin
                // Write & Update DAC B: {4'h3, 4'h8, dac_b_val}
                if (!spi_busy && !init_req) begin
                    init_payload <= {4'h3, 4'h8, dac_b_val};
                    init_req     <= 1'b1;
                    init_fsm     <= INIT_WAIT4;
                end
            end

            INIT_WAIT4: begin
                if (spi_busy)
                    init_fsm <= INIT_DONE;
            end

            INIT_DONE: begin
                if (!spi_busy)
                    init_fsm <= INIT_IDLE;
            end

            default: init_fsm <= INIT_IDLE;
            endcase
        end
    end
    // ================================================================
    // Calibration Step FSM
    //
    // CAL_IDLE -> CAL_COMPUTE -> CAL_ADJUST -> CAL_SPI_WAIT -> CAL_DONE
    // ================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            cal_fsm         <= CAL_IDLE;
            cal_req         <= 1'b0;
            cal_payload     <= 24'd0;
            cal_error       <= 32'sd0;
            cal_adjust_wr   <= 1'b0;
            cal_adjusted_val <= 16'h8000;
            cal_done_set    <= 1'b0;
            cal_iter_cnt    <= 16'd0;
        end else begin
            cal_req       <= 1'b0;   // default: no new request
            cal_adjust_wr <= 1'b0;
            cal_done_set  <= 1'b0;

            // Clear iter cnt on enable rising edge
            if (!reg_enable_prev && reg_enable)
                cal_iter_cnt <= 16'd0;

            case (cal_fsm)

            CAL_IDLE: begin
                if (cal_step_trig)
                    cal_fsm <= CAL_COMPUTE;
            end

            CAL_COMPUTE: begin
                // cal_error = sign_extend(vm_latest[23:0]) - zero_extend(cal_target[15:0])
                cal_error <= {{8{vm_latest[23]}}, vm_latest} - {16'd0, cal_target};
                cal_fsm   <= CAL_ADJUST;
            end

            CAL_ADJUST: begin
                // Adjust DAC value based on error sign
                if (cal_error > 32'sd0) begin
                    // Error positive: decrease DAC value (clamp to 0)
                    if (!cal_ch_sel) begin
                        if (dac_a_val >= cal_step)
                            cal_adjusted_val <= dac_a_val - cal_step;
                        else
                            cal_adjusted_val <= 16'd0;
                    end else begin
                        if (dac_b_val >= cal_step)
                            cal_adjusted_val <= dac_b_val - cal_step;
                        else
                            cal_adjusted_val <= 16'd0;
                    end
                    cal_adjust_wr <= 1'b1;
                end else if (cal_error < 32'sd0) begin
                    // Error negative: increase DAC value (clamp to 0xFFFF)
                    if (!cal_ch_sel) begin
                        if (dac_a_val <= (16'hFFFF - cal_step))
                            cal_adjusted_val <= dac_a_val + cal_step;
                        else
                            cal_adjusted_val <= 16'hFFFF;
                    end else begin
                        if (dac_b_val <= (16'hFFFF - cal_step))
                            cal_adjusted_val <= dac_b_val + cal_step;
                        else
                            cal_adjusted_val <= 16'hFFFF;
                    end
                    cal_adjust_wr <= 1'b1;
                end
                // If error == 0, no adjustment, just re-write current value
                if (cal_error == 32'sd0) begin
                    if (!cal_ch_sel)
                        cal_adjusted_val <= dac_a_val;
                    else
                        cal_adjusted_val <= dac_b_val;
                end
                cal_fsm <= CAL_SPI_WAIT;
            end
            CAL_SPI_WAIT: begin
                // Request SPI write of adjusted DAC value
                if (!spi_busy && !cal_req) begin
                    if (!cal_ch_sel)
                        cal_payload <= {4'h3, 4'h1, cal_adjusted_val}; // Write & Update DAC A
                    else
                        cal_payload <= {4'h3, 4'h8, cal_adjusted_val}; // Write & Update DAC B
                    cal_req <= 1'b1;
                    cal_fsm <= CAL_SPI_FIN;
                end
            end

            CAL_SPI_FIN: begin
                // Wait for SPI to accept (go busy)
                if (spi_busy)
                    cal_fsm <= CAL_DONE_ST;
            end

            CAL_DONE_ST: begin
                // Wait for SPI to finish, then set done and increment counter
                if (!spi_busy) begin
                    cal_done_set <= 1'b1;
                    cal_iter_cnt <= cal_iter_cnt + 1'b1;
                    cal_fsm      <= CAL_IDLE;
                end
            end

            default: cal_fsm <= CAL_IDLE;
            endcase
        end
    end

endmodule
