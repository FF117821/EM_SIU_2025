`timescale 1ns / 1ps
//============================================================================
// AXI_DATA_PROCESSING — Gain control, normalization, hot-plug detection
//
// Register Map (C_S_AXI_ADDR_WIDTH=8):
//   0x00 CTRL            [0]enable [1]clear [2]gain_auto_en
//   0x04 STATUS          [0]spi_busy
//   0x08 IO_SPI_CMD      PS manual SPI
//   0x0C IO_SPI_RDATA    PS manual SPI read
//   0x10 GAIN_THRESH_HIGH
//   0x14 GAIN_THRESH_LOW
//   0x18 GAIN_HYST
//   0x1C HOT_PLUG_RAW
//   0x20 HOT_PLUG_MASK
//   0x24 IRQ_STATUS       RW1C
//   0x28 IRQ_ENABLE
//   0x2C GAIN_STATE_01
//   0x30 GAIN_STATE_23
//   0x34-0x40 PEAK_01..67
//   0x44-0x60 RAW_SEN0..7
//   0x64-0x80 NORM_SEN0..7
//   0x84 COIL_ID
//============================================================================
module axi_data_processing #(
    parameter C_S_AXI_ADDR_WIDTH = 8,
    parameter HOTPLUG_POLL_CLKS = 100000
)(
    input  wire        S_AXI_ACLK,
    input  wire        S_AXI_ARESETN,
    // AXI-Lite Slave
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
    // Data from axi_ad4030_24
    input  wire        data_valid_pulse,
    input  wire [7:0]  coil_id_in,
    input  wire [23:0] sen_data0,
    input  wire [23:0] sen_data1,
    input  wire [23:0] sen_data2,
    input  wire [23:0] sen_data3,
    input  wire [23:0] sen_data4,
    input  wire [23:0] sen_data5,
    input  wire [23:0] sen_data6,
    input  wire [23:0] sen_data7,
    // MCP23S17 SPI
    output wire        IO_CS,
    output wire        IO_SCK,
    output wire        IO_SI,
    input  wire        IO_SO,
    // Hot-plug interrupt input
    input  wire        IO_INT,
    // 增益切换保护窗口，供 AD4030 slot/VM 标 invalid
    output wire        gain_transition_active,
    // IRQ output to PS
    output wire        hot_plug_irq
);

    wire clk   = S_AXI_ACLK;
    wire rst_n = S_AXI_ARESETN;

    // ================================================================
    // Control / status registers
    // ================================================================
    reg        reg_enable;       // CTRL[0]
    reg        reg_gain_auto_en; // CTRL[2]

    // ================================================================
    // Raw data latches — sign-extended 24->32
    // ================================================================
    reg signed [31:0] raw_sen [0:7];
    reg        [7:0]  last_coil_id;

    // ================================================================
    // Gain state — 2 bits per lane, 8 lanes
    // 2'b00=51.16x  2'b01=3.51x  2'b10=0.23x
    // ================================================================
    reg [1:0] gain_state [0:7];

    localparam [15:0] GAIN_SETTLE_CLKS = 16'd2000;
    localparam [3:0]  GAIN_DWELL_CYCLES = 4'd8;
    localparam [1:0]  GAIN_WARMUP_CYCLES = 2'd1;

    reg        gain_transition_active_r;
    reg        gain_settle_active;
    reg [15:0] gain_settle_cnt;
    reg [7:0]  gain_epoch;
    reg [15:0] gain_snapshot_pack;
    reg        gain_settle_done_pulse;
    reg [1:0]  gain_warmup_cycles;
    reg [7:0]  slot_seen_mask;
    reg        cycle_complete_r;
    reg        adc_complete_r;
    reg        gain_cycle_invalid_r;
    reg [7:0]  valid_epoch_snapshot;

    wire [15:0] gain_state_pack = {gain_state[7], gain_state[6], gain_state[5], gain_state[4],
                                   gain_state[3], gain_state[2], gain_state[1], gain_state[0]};
    wire frame_valid_for_position = cycle_complete_r && adc_complete_r && !gain_cycle_invalid_r;
    wire [31:0] valid_status_pack = {16'd0, valid_epoch_snapshot, 4'd0,
                                     frame_valid_for_position, adc_complete_r,
                                     gain_cycle_invalid_r, cycle_complete_r};

    assign gain_transition_active = gain_transition_active_r;

    // ================================================================
    // Q8.24倒数常数：K = round(2^24 / 实际模拟增益)
    // ================================================================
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

    // ================================================================
    // Normalized sensor values — Q8.24 fixed-point
    // norm_sen[i] = raw * K / 2^24  expressed as Q8.24
    // ================================================================
    reg signed [31:0] norm_sen [0:7];
    reg signed [79:0] norm_prod [0:7];
    reg        norm_prod_valid;

    // ================================================================
    // Raw data latching on data_valid_pulse
    // ================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            raw_sen[0]   <= 32'd0;
            raw_sen[1]   <= 32'd0;
            raw_sen[2]   <= 32'd0;
            raw_sen[3]   <= 32'd0;
            raw_sen[4]   <= 32'd0;
            raw_sen[5]   <= 32'd0;
            raw_sen[6]   <= 32'd0;
            raw_sen[7]   <= 32'd0;
            last_coil_id <= 8'd0;
        end else if (data_valid_pulse) begin
            raw_sen[0]   <= {{8{sen_data0[23]}}, sen_data0};
            raw_sen[1]   <= {{8{sen_data1[23]}}, sen_data1};
            raw_sen[2]   <= {{8{sen_data2[23]}}, sen_data2};
            raw_sen[3]   <= {{8{sen_data3[23]}}, sen_data3};
            raw_sen[4]   <= {{8{sen_data4[23]}}, sen_data4};
            raw_sen[5]   <= {{8{sen_data5[23]}}, sen_data5};
            raw_sen[6]   <= {{8{sen_data6[23]}}, sen_data6};
            raw_sen[7]   <= {{8{sen_data7[23]}}, sen_data7};
            last_coil_id <= coil_id_in;
        end
    end

    // ================================================================
    // Q8.24归一化：每路 raw 乘以当前档位倒数常数
    // 增益编码：2'b00=51.16x，2'b01=3.51x，2'b10=0.23x
    // ================================================================
    reg signed [79:0] norm_tmp;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            norm_sen[0] <= 32'sd0;
            norm_sen[1] <= 32'sd0;
            norm_sen[2] <= 32'sd0;
            norm_sen[3] <= 32'sd0;
            norm_sen[4] <= 32'sd0;
            norm_sen[5] <= 32'sd0;
            norm_sen[6] <= 32'sd0;
            norm_sen[7] <= 32'sd0;
            norm_prod[0] <= 80'sd0;
            norm_prod[1] <= 80'sd0;
            norm_prod[2] <= 80'sd0;
            norm_prod[3] <= 80'sd0;
            norm_prod[4] <= 80'sd0;
            norm_prod[5] <= 80'sd0;
            norm_prod[6] <= 80'sd0;
            norm_prod[7] <= 80'sd0;
            norm_prod_valid <= 1'b0;
        end else begin
            norm_prod_valid <= 1'b0;
            if (norm_prod_valid) begin
                norm_sen[0] <= norm_sat32(norm_prod[0]);
                norm_sen[1] <= norm_sat32(norm_prod[1]);
                norm_sen[2] <= norm_sat32(norm_prod[2]);
                norm_sen[3] <= norm_sat32(norm_prod[3]);
                norm_sen[4] <= norm_sat32(norm_prod[4]);
                norm_sen[5] <= norm_sat32(norm_prod[5]);
                norm_sen[6] <= norm_sat32(norm_prod[6]);
                norm_sen[7] <= norm_sat32(norm_prod[7]);
            end

            if (data_valid_pulse && !gain_transition_active_r) begin
            // --- channel 0 ---
            case (gain_state[0])
                2'b00:   norm_tmp = $signed({{24{sen_data0[23]}}, sen_data0}) * K_GAIN_5116;
                2'b01:   norm_tmp = $signed({{24{sen_data0[23]}}, sen_data0}) * K_GAIN_351;
                2'b10:   norm_tmp = $signed({{24{sen_data0[23]}}, sen_data0}) * K_GAIN_023;
                default: norm_tmp = $signed({{24{sen_data0[23]}}, sen_data0}) * K_GAIN_5116;
            endcase
            norm_prod[0] <= norm_tmp;
            // --- channel 1 ---
            case (gain_state[1])
                2'b00:   norm_tmp = $signed({{24{sen_data1[23]}}, sen_data1}) * K_GAIN_5116;
                2'b01:   norm_tmp = $signed({{24{sen_data1[23]}}, sen_data1}) * K_GAIN_351;
                2'b10:   norm_tmp = $signed({{24{sen_data1[23]}}, sen_data1}) * K_GAIN_023;
                default: norm_tmp = $signed({{24{sen_data1[23]}}, sen_data1}) * K_GAIN_5116;
            endcase
            norm_prod[1] <= norm_tmp;
            // --- channel 2 ---
            case (gain_state[2])
                2'b00:   norm_tmp = $signed({{24{sen_data2[23]}}, sen_data2}) * K_GAIN_5116;
                2'b01:   norm_tmp = $signed({{24{sen_data2[23]}}, sen_data2}) * K_GAIN_351;
                2'b10:   norm_tmp = $signed({{24{sen_data2[23]}}, sen_data2}) * K_GAIN_023;
                default: norm_tmp = $signed({{24{sen_data2[23]}}, sen_data2}) * K_GAIN_5116;
            endcase
            norm_prod[2] <= norm_tmp;
            // --- channel 3 ---
            case (gain_state[3])
                2'b00:   norm_tmp = $signed({{24{sen_data3[23]}}, sen_data3}) * K_GAIN_5116;
                2'b01:   norm_tmp = $signed({{24{sen_data3[23]}}, sen_data3}) * K_GAIN_351;
                2'b10:   norm_tmp = $signed({{24{sen_data3[23]}}, sen_data3}) * K_GAIN_023;
                default: norm_tmp = $signed({{24{sen_data3[23]}}, sen_data3}) * K_GAIN_5116;
            endcase
            norm_prod[3] <= norm_tmp;
            // --- channel 4 ---
            case (gain_state[4])
                2'b00:   norm_tmp = $signed({{24{sen_data4[23]}}, sen_data4}) * K_GAIN_5116;
                2'b01:   norm_tmp = $signed({{24{sen_data4[23]}}, sen_data4}) * K_GAIN_351;
                2'b10:   norm_tmp = $signed({{24{sen_data4[23]}}, sen_data4}) * K_GAIN_023;
                default: norm_tmp = $signed({{24{sen_data4[23]}}, sen_data4}) * K_GAIN_5116;
            endcase
            norm_prod[4] <= norm_tmp;
            // --- channel 5 ---
            case (gain_state[5])
                2'b00:   norm_tmp = $signed({{24{sen_data5[23]}}, sen_data5}) * K_GAIN_5116;
                2'b01:   norm_tmp = $signed({{24{sen_data5[23]}}, sen_data5}) * K_GAIN_351;
                2'b10:   norm_tmp = $signed({{24{sen_data5[23]}}, sen_data5}) * K_GAIN_023;
                default: norm_tmp = $signed({{24{sen_data5[23]}}, sen_data5}) * K_GAIN_5116;
            endcase
            norm_prod[5] <= norm_tmp;
            // --- channel 6 ---
            case (gain_state[6])
                2'b00:   norm_tmp = $signed({{24{sen_data6[23]}}, sen_data6}) * K_GAIN_5116;
                2'b01:   norm_tmp = $signed({{24{sen_data6[23]}}, sen_data6}) * K_GAIN_351;
                2'b10:   norm_tmp = $signed({{24{sen_data6[23]}}, sen_data6}) * K_GAIN_023;
                default: norm_tmp = $signed({{24{sen_data6[23]}}, sen_data6}) * K_GAIN_5116;
            endcase
            norm_prod[6] <= norm_tmp;
            // --- channel 7 ---
            case (gain_state[7])
                2'b00:   norm_tmp = $signed({{24{sen_data7[23]}}, sen_data7}) * K_GAIN_5116;
                2'b01:   norm_tmp = $signed({{24{sen_data7[23]}}, sen_data7}) * K_GAIN_351;
                2'b10:   norm_tmp = $signed({{24{sen_data7[23]}}, sen_data7}) * K_GAIN_023;
                default: norm_tmp = $signed({{24{sen_data7[23]}}, sen_data7}) * K_GAIN_5116;
            endcase
            norm_prod[7] <= norm_tmp;
                norm_prod_valid <= 1'b1;
            end
        end
    end

    // ================================================================
    // 自动增益阈值寄存器，PS启动后会写入当前标定值
    // ================================================================
    reg [23:0] reg_thresh_high;   // 0x10
    reg [23:0] reg_thresh_low;    // 0x14
    reg [23:0] reg_hyst;          // 0x18

    // ================================================================
    // Peak absolute-value tracking — one per lane, reset each 40Hz cycle
    // ================================================================
    reg [23:0] peak_abs [0:7];
    reg [3:0]  gain_dwell [0:7];
    reg [7:0]  prev_coil_id;
    wire       peak_sample_valid = data_valid_pulse && !gain_transition_active_r && (coil_id_in == prev_coil_id);
    reg        cycle_boundary;   // 1-clock pulse when 7->0 transition detected

    // ================================================================
    // Gain-to-hardware encoding for TMUX1104 {A0, EN} per lane
    //   2'b00(51.16x): EN=0,A0=0；2'b01(3.51x): EN=1,A0=0；2'b10(0.23x): EN=1,A0=1
    // ================================================================
    function [1:0] gain_to_hw;
        input [1:0] gs;
        begin
            case (gs)
                2'b00: gain_to_hw = 2'b00;
                2'b01: gain_to_hw = 2'b01;
                2'b10: gain_to_hw = 2'b11;
                default: gain_to_hw = 2'b00;
            endcase
        end
    endfunction

    // GPA byte packing: 2 bits per lane, 4 lanes per device
    wire [7:0] dev1_gpa = {gain_to_hw(gain_state[3]), gain_to_hw(gain_state[2]),
                            gain_to_hw(gain_state[1]), gain_to_hw(gain_state[0])};
    wire [7:0] dev2_gpa = {gain_to_hw(gain_state[7]), gain_to_hw(gain_state[6]),
                            gain_to_hw(gain_state[5]), gain_to_hw(gain_state[4])};

    // ================================================================
    // 自动增益状态迁移：只用 HIGH/LOW/HYST 直接比较，保持 8 lane 独立。
    // ================================================================
    function [1:0] next_gain_state;
        input [1:0]  cur;
        input [23:0] peak;
        input [23:0] high_cmp;
        input [23:0] low_cmp;
        begin
            case (cur)
                2'b00: begin
                    if (peak > high_cmp)
                        next_gain_state = 2'b01;
                    else
                        next_gain_state = 2'b00;
                end
                2'b01: begin
                    if (peak > high_cmp)
                        next_gain_state = 2'b10;
                    else if (peak < low_cmp)
                        next_gain_state = 2'b00;
                    else
                        next_gain_state = 2'b01;
                end
                2'b10: begin
                    if (peak < low_cmp)
                        next_gain_state = 2'b01;
                    else
                        next_gain_state = 2'b10;
                end
                default: next_gain_state = 2'b00;
            endcase
        end
    endfunction

    function [1:0] dwell_guarded_gain_state;
        input [1:0]  cur;
        input [23:0] peak;
        input [23:0] high_cmp;
        input [23:0] low_cmp;
        input [3:0]  dwell;
        reg [1:0] nxt;
        begin
            nxt = next_gain_state(cur, peak, high_cmp, low_cmp);
            if ((nxt < cur) && (dwell != 4'd0))
                dwell_guarded_gain_state = cur;
            else
                dwell_guarded_gain_state = nxt;
        end
    endfunction

    function [3:0] next_gain_dwell;
        input [1:0] cur;
        input [1:0] applied;
        input [3:0] dwell;
        begin
            if (applied != cur)
                next_gain_dwell = GAIN_DWELL_CYCLES;
            else if (dwell != 4'd0)
                next_gain_dwell = dwell - 1'b1;
            else
                next_gain_dwell = 4'd0;
        end
    endfunction

    // ================================================================
    // Peak tracker + cycle-boundary detect + gain FSM
    // ================================================================
    integer i;
    reg [23:0] abs_raw_tmp;
    reg [23:0] high_cmp_r, low_cmp_r;
    reg        gain_eval_pending;
    reg        gain_eval_done;
    reg        gain_eval_changed;
    reg [1:0]  gain_next [0:7];

    reg [15:0] dbg_eval_count;
    reg [23:0] dbg_eval_peak0;
    reg [23:0] dbg_eval_peak1;
    reg [23:0] dbg_eval_low_cmp;
    reg [23:0] dbg_eval_high_cmp;
    reg [3:0]  dbg_eval_dwell0;
    reg [3:0]  dbg_eval_dwell1;
    reg [1:0]  dbg_eval_cur0;
    reg [1:0]  dbg_eval_cur1;
    reg [1:0]  dbg_eval_next0;
    reg [1:0]  dbg_eval_next1;
    reg        dbg_eval_changed;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (i = 0; i < 8; i = i + 1) begin
                gain_state[i] <= 2'b00;
                peak_abs[i]   <= 24'd0;
                gain_dwell[i] <= 4'd0;
            end
            prev_coil_id         <= 8'hFF;
            cycle_boundary       <= 1'b0;
            gain_eval_pending    <= 1'b0;
            gain_eval_done       <= 1'b0;
            gain_eval_changed    <= 1'b0;
            high_cmp_r           <= 24'd0;
            low_cmp_r            <= 24'd0;
            dbg_eval_count       <= 16'd0;
            dbg_eval_peak0       <= 24'd0;
            dbg_eval_peak1       <= 24'd0;
            dbg_eval_low_cmp     <= 24'd0;
            dbg_eval_high_cmp    <= 24'd0;
            dbg_eval_dwell0      <= 4'd0;
            dbg_eval_dwell1      <= 4'd0;
            dbg_eval_cur0        <= 2'd0;
            dbg_eval_cur1        <= 2'd0;
            dbg_eval_next0       <= 2'd0;
            dbg_eval_next1       <= 2'd0;
            dbg_eval_changed     <= 1'b0;
            gain_warmup_cycles   <= 2'd0;
            slot_seen_mask       <= 8'd0;
            cycle_complete_r     <= 1'b0;
            adc_complete_r       <= 1'b0;
            gain_cycle_invalid_r <= 1'b1;
            valid_epoch_snapshot <= 8'd0;
        end else begin
            // Default: boundary is a 1-clock pulse
            cycle_boundary <= 1'b0;
            gain_eval_done <= 1'b0;

            if (data_valid_pulse) begin
                if (peak_sample_valid) begin
                    // Update peak absolute values for each lane
                    // Lane 0
                    abs_raw_tmp = sen_data0[23] ? (~sen_data0[23:0] + 1'b1) : sen_data0[23:0];
                    if (abs_raw_tmp > peak_abs[0]) peak_abs[0] <= abs_raw_tmp;
                    // Lane 1
                    abs_raw_tmp = sen_data1[23] ? (~sen_data1[23:0] + 1'b1) : sen_data1[23:0];
                    if (abs_raw_tmp > peak_abs[1]) peak_abs[1] <= abs_raw_tmp;
                    // Lane 2
                    abs_raw_tmp = sen_data2[23] ? (~sen_data2[23:0] + 1'b1) : sen_data2[23:0];
                    if (abs_raw_tmp > peak_abs[2]) peak_abs[2] <= abs_raw_tmp;
                    // Lane 3
                    abs_raw_tmp = sen_data3[23] ? (~sen_data3[23:0] + 1'b1) : sen_data3[23:0];
                    if (abs_raw_tmp > peak_abs[3]) peak_abs[3] <= abs_raw_tmp;
                    // Lane 4
                    abs_raw_tmp = sen_data4[23] ? (~sen_data4[23:0] + 1'b1) : sen_data4[23:0];
                    if (abs_raw_tmp > peak_abs[4]) peak_abs[4] <= abs_raw_tmp;
                    // Lane 5
                    abs_raw_tmp = sen_data5[23] ? (~sen_data5[23:0] + 1'b1) : sen_data5[23:0];
                    if (abs_raw_tmp > peak_abs[5]) peak_abs[5] <= abs_raw_tmp;
                    // Lane 6
                    abs_raw_tmp = sen_data6[23] ? (~sen_data6[23:0] + 1'b1) : sen_data6[23:0];
                    if (abs_raw_tmp > peak_abs[6]) peak_abs[6] <= abs_raw_tmp;
                    // Lane 7
                    abs_raw_tmp = sen_data7[23] ? (~sen_data7[23:0] + 1'b1) : sen_data7[23:0];
                    if (abs_raw_tmp > peak_abs[7]) peak_abs[7] <= abs_raw_tmp;
                end

                // Boundary detection: prev coil_id was 7 and current is 0
                if ((prev_coil_id == 8'd7) && (coil_id_in == 8'd0)) begin
                    cycle_boundary        <= 1'b1;
                    cycle_complete_r      <= &slot_seen_mask;
                    adc_complete_r        <= &slot_seen_mask;
                    gain_cycle_invalid_r  <= gain_transition_active_r || gain_settle_active || (gain_warmup_cycles != 2'd0) || !(&slot_seen_mask);
                    valid_epoch_snapshot  <= gain_epoch;
                    slot_seen_mask        <= 8'b0000_0001;
                end else begin
                    slot_seen_mask <= slot_seen_mask | (8'b0000_0001 << coil_id_in[2:0]);
                end
                prev_coil_id <= coil_id_in;
            end

            if (gain_settle_done_pulse)
                gain_warmup_cycles <= GAIN_WARMUP_CYCLES;
            else if (cycle_boundary && (gain_warmup_cycles != 2'd0))
                gain_warmup_cycles <= gain_warmup_cycles - 1'b1;

            if (gain_eval_pending) begin
                gain_eval_changed = 1'b0;
                for (i = 0; i < 8; i = i + 1) begin
                    gain_next[i] = dwell_guarded_gain_state(gain_state[i], peak_abs[i], high_cmp_r, low_cmp_r, gain_dwell[i]);
                    if (gain_next[i] != gain_state[i])
                        gain_eval_changed = 1'b1;
                end

                dbg_eval_count    <= dbg_eval_count + 1'b1;
                dbg_eval_peak0    <= peak_abs[0];
                dbg_eval_peak1    <= peak_abs[1];
                dbg_eval_low_cmp  <= low_cmp_r;
                dbg_eval_high_cmp <= high_cmp_r;
                dbg_eval_dwell0   <= gain_dwell[0];
                dbg_eval_dwell1   <= gain_dwell[1];
                dbg_eval_cur0     <= gain_state[0];
                dbg_eval_cur1     <= gain_state[1];
                dbg_eval_next0    <= gain_next[0];
                dbg_eval_next1    <= gain_next[1];
                dbg_eval_changed  <= gain_eval_changed;

                for (i = 0; i < 8; i = i + 1) begin
                    gain_state[i] <= gain_next[i];
                    gain_dwell[i] <= next_gain_dwell(gain_state[i], gain_next[i], gain_dwell[i]);
                    peak_abs[i]   <= 24'd0;
                end
                if (gain_eval_changed)
                    gain_cycle_invalid_r <= 1'b1;
                gain_eval_pending <= 1'b0;
                gain_eval_done    <= 1'b1;
            end

            if (cycle_boundary && reg_gain_auto_en) begin
                high_cmp_r <= (reg_thresh_high > (24'hFFFFFF - reg_hyst)) ?
                              24'hFFFFFF : (reg_thresh_high + reg_hyst);
                low_cmp_r <= (reg_thresh_low < reg_hyst) ?
                             24'h000000 : (reg_thresh_low - reg_hyst);
                gain_eval_pending <= 1'b1;
            end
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

    // PS manual SPI command latch — driven only from AXI write block.
    // The SPI arbiter reads axi_spi_cmd_req and clears it when consumed.
    // No other always block may drive these two registers.
    reg        axi_spi_cmd_req;
    reg [23:0] axi_spi_cmd_payload;

    reg [3:0] hot_plug_raw;
    reg [3:0] hot_plug_mask;
    reg [3:0] hot_plug_prev;
    reg [7:0] hp_gpb_dev1;

    reg [1:0] irq_status;
    reg [1:0] irq_enable;
    reg       gain_init_done_pulse;

    reg        spi_busy;
    reg [23:0] spi_rx_data;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_enable          <= 1'b0;
            reg_gain_auto_en    <= 1'b0;
            reg_thresh_high     <= 24'h420000;
            reg_thresh_low      <= 24'h140000;
            reg_hyst            <= 24'h020000;
            hot_plug_mask       <= 4'd0;
            axi_spi_cmd_req     <= 1'b0;
            axi_spi_cmd_payload <= 24'd0;
        end else begin
            // Auto-clear request once SPI arbiter has accepted it
            if (axi_spi_cmd_req && spi_busy)
                axi_spi_cmd_req <= 1'b0;

            if (wr_en) begin
                case (aw_addr_lat[7:2])
                    // 0x00 CTRL
                    6'd0: begin
                        reg_enable       <= S_AXI_WDATA[0];
                        reg_gain_auto_en <= S_AXI_WDATA[2];
                    end
                    // 0x08 IO_SPI_CMD — start PS manual SPI transaction
                    // [31]=start, [30:28]=dev_addr, [27]=rw, [23:16]=reg_addr, [7:0]=data
                    6'd2: begin
                        if (S_AXI_WDATA[31] && !spi_busy && !axi_spi_cmd_req) begin
                            // Build 24-bit MCP23S17 frame:
                            // opcode = {4'b0100, dev_addr[2:0], rw}
                            axi_spi_cmd_payload <= {4'b0100, S_AXI_WDATA[30:28],
                                                    S_AXI_WDATA[27],
                                                    S_AXI_WDATA[23:16],
                                                    S_AXI_WDATA[7:0]};
                            axi_spi_cmd_req     <= 1'b1;
                        end
                    end
                    // 0x10 GAIN_THRESH_HIGH
                    6'd4: reg_thresh_high <= S_AXI_WDATA[23:0];
                    // 0x14 GAIN_THRESH_LOW
                    6'd5: reg_thresh_low  <= S_AXI_WDATA[23:0];
                    // 0x18 GAIN_HYST
                    6'd6: reg_hyst        <= S_AXI_WDATA[23:0];
                    // 0x20 HOT_PLUG_MASK RW
                    6'd8: hot_plug_mask   <= S_AXI_WDATA[3:0];
                    // 0x24 IRQ_STATUS (W1C) and 0x28 IRQ_ENABLE are handled
                    // in the dedicated IRQ always block to avoid multi-driver.
                endcase
            end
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
                case (ar_addr_lat[7:2])
                    // 0x00 CTRL
                    6'd0:  r_data <= {29'd0, reg_gain_auto_en, 1'b0, reg_enable};
                    // 0x04 STATUS: [0]=spi_busy
                    6'd1:  r_data <= {31'd0, spi_busy};
                    // 0x0C IO_SPI_RDATA
                    6'd3:  r_data <= {8'd0, spi_rx_data};
                    // 0x10 GAIN_THRESH_HIGH
                    6'd4:  r_data <= {8'd0, reg_thresh_high};
                    // 0x14 GAIN_THRESH_LOW
                    6'd5:  r_data <= {8'd0, reg_thresh_low};
                    // 0x18 GAIN_HYST
                    6'd6:  r_data <= {8'd0, reg_hyst};
                    // 0x1C HOT_PLUG_RAW
                    6'd7:  r_data <= {28'd0, hot_plug_raw};
                    // 0x20 HOT_PLUG_MASK RW
                    6'd8:  r_data <= {28'd0, hot_plug_mask};
                    // 0x24 IRQ_STATUS (RW1C)
                    6'd9:  r_data <= {30'd0, irq_status};
                    // 0x28 IRQ_ENABLE
                    6'd10: r_data <= {30'd0, irq_enable};
                    // 0x2C GAIN_STATE_01  — lanes 0..3, 4-bit fields each
                    6'd11: r_data <= {16'd0,
                                      2'd0, gain_state[3],
                                      2'd0, gain_state[2],
                                      2'd0, gain_state[1],
                                      2'd0, gain_state[0]};
                    // 0x30 GAIN_STATE_23  — lanes 4..7
                    6'd12: r_data <= {16'd0,
                                      2'd0, gain_state[7],
                                      2'd0, gain_state[6],
                                      2'd0, gain_state[5],
                                      2'd0, gain_state[4]};
                    // 0x34 PEAK_01: [23:0]=peak_abs[0], [31:24]=peak_abs[1][23:16]
                    6'd13: r_data <= {peak_abs[1][23:16], peak_abs[0]};
                    // 0x38 PEAK_23: [23:0]=peak_abs[2], [31:24]=peak_abs[3][23:16]
                    6'd14: r_data <= {peak_abs[3][23:16], peak_abs[2]};
                    // 0x3C PEAK_45: [23:0]=peak_abs[4], [31:24]=peak_abs[5][23:16]
                    6'd15: r_data <= {peak_abs[5][23:16], peak_abs[4]};
                    // 0x40 PEAK_67: [23:0]=peak_abs[6], [31:24]=peak_abs[7][23:16]
                    6'd16: r_data <= {peak_abs[7][23:16], peak_abs[6]};
                    // 0x44..0x60 RAW_SEN0..7
                    6'd17: r_data <= raw_sen[0];
                    6'd18: r_data <= raw_sen[1];
                    6'd19: r_data <= raw_sen[2];
                    6'd20: r_data <= raw_sen[3];
                    6'd21: r_data <= raw_sen[4];
                    6'd22: r_data <= raw_sen[5];
                    6'd23: r_data <= raw_sen[6];
                    6'd24: r_data <= raw_sen[7];
                    // 0x64..0x80 NORM_SEN0..7
                    6'd25: r_data <= norm_sen[0];
                    6'd26: r_data <= norm_sen[1];
                    6'd27: r_data <= norm_sen[2];
                    6'd28: r_data <= norm_sen[3];
                    6'd29: r_data <= norm_sen[4];
                    6'd30: r_data <= norm_sen[5];
                    6'd31: r_data <= norm_sen[6];
                    6'd32: r_data <= norm_sen[7];
                    // 0x84 COIL_ID
                    6'd33: r_data <= {24'd0, last_coil_id};
                    // 0x88 GAIN_STATUS
                    6'd34: r_data <= {16'd0, gain_epoch, 6'd0, gain_settle_active, gain_transition_active_r};
                    // 0x8C GAIN_SNAPSHOT_01
                    6'd35: r_data <= {16'd0,
                                      2'd0, gain_snapshot_pack[7:6],
                                      2'd0, gain_snapshot_pack[5:4],
                                      2'd0, gain_snapshot_pack[3:2],
                                      2'd0, gain_snapshot_pack[1:0]};
                    // 0x90 GAIN_SNAPSHOT_23
                    6'd36: r_data <= {16'd0,
                                      2'd0, gain_snapshot_pack[15:14],
                                      2'd0, gain_snapshot_pack[13:12],
                                      2'd0, gain_snapshot_pack[11:10],
                                      2'd0, gain_snapshot_pack[9:8]};
                    // 0x94 GAIN_EPOCH
                    6'd37: r_data <= {24'd0, gain_epoch};
                    // 0x98 VALID_STATUS
                    6'd38: r_data <= valid_status_pack;
                    // 0x9C 调试：最近一次增益评估计数/状态
                    6'd39: r_data <= {7'd0, dbg_eval_changed, 8'd0, dbg_eval_count};
                    // 0xA0 调试：lane0/lane1 当前档、目标档、dwell
                    6'd40: r_data <= {12'd0,
                                      dbg_eval_dwell1, dbg_eval_next1, dbg_eval_cur1,
                                      dbg_eval_dwell0, dbg_eval_next0, dbg_eval_cur0};
                    // 0xA4 调试：最近一次评估 lane0 peak
                    6'd41: r_data <= {8'd0, dbg_eval_peak0};
                    // 0xA8 调试：最近一次评估 lane1 peak
                    6'd42: r_data <= {8'd0, dbg_eval_peak1};
                    // 0xAC 调试：最近一次评估 low_cmp
                    6'd43: r_data <= {8'd0, dbg_eval_low_cmp};
                    // 0xB0 调试：最近一次评估 high_cmp
                    6'd44: r_data <= {8'd0, dbg_eval_high_cmp};
                    // 0xB4 调试：当前 dwell[7:0]
                    6'd45: r_data <= {gain_dwell[7], gain_dwell[6], gain_dwell[5], gain_dwell[4],
                                      gain_dwell[3], gain_dwell[2], gain_dwell[1], gain_dwell[0]};
                    // Unimplemented
                    default: r_data <= 32'hDEADBEEF;
                endcase
            end else if (r_valid && S_AXI_RREADY)
                r_valid <= 1'b0;
        end
    end

    // ================================================================
    // IO_INT 3-stage synchronizer + falling-edge detector
    //
    // MCP23S17 INT pin is active-low open-drain.
    // Idle state is 3'b111; falling edge = sync[2]=1, sync[1]=0.
    // ================================================================
    reg [2:0] io_int_sync;
    wire io_int_fall = io_int_sync[2] && !io_int_sync[1]; // falling edge
    reg [31:0] hotplug_poll_cnt;
    wire hotplug_poll_due = (HOTPLUG_POLL_CLKS > 0) && (hotplug_poll_cnt >= HOTPLUG_POLL_CLKS - 1);

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            io_int_sync <= 3'b111;  // idle high
        else
            io_int_sync <= {io_int_sync[1:0], IO_INT};
    end

    // ================================================================
    // 热插拔 GPB 解码：CH_EN 默认上拉为 1，插入传感器后被拉低为 0。
    // 第 1 片 GPB: bit0=CH1_EN, bit4=CH2_EN
    // 第 2 片 GPB: bit0=CH3_EN, bit4=CH4_EN
    // hot_plug_raw = {CH4, CH3, CH2, CH1}，1 表示已插入
    // ================================================================
    // 当前状态寄存器声明位于 AXI 写逻辑之前。

    // hot_plug_irq output: status AND enable (replaces the stub below)
    assign hot_plug_irq = irq_status[0] & irq_enable[0];

    // ================================================================
    // Hot-plug SPI FSM
    //
    // On IO_INT falling edge, read GPB (0x13) from Dev1 then Dev2.
    // MCP23S17 read opcode: {4'b0100, dev_addr[2:0], 1'b1}
    //   Dev1 (addr=000): 0x41   Dev2 (addr=001): 0x43
    //
    // HP FSM has HIGHEST priority in the SPI arbiter.
    //
    // States: HP_IDLE -> HP_RD_DEV1 -> HP_WAIT1 ->
    //         HP_RD_DEV2 -> HP_WAIT2 -> HP_UPDATE -> HP_DONE
    // ================================================================
    localparam HP_IDLE    = 3'd0,
               HP_RD_DEV1 = 3'd1,
               HP_WAIT1   = 3'd2,
               HP_RD_DEV2 = 3'd3,
               HP_WAIT2   = 3'd4,
               HP_UPDATE  = 3'd5,
               HP_DONE    = 3'd6;

    reg [2:0]  hp_fsm;
    reg        hp_req;        // request SPI transaction
    reg [23:0] hp_payload;   // {opcode, reg_addr, dummy_data}
    reg [23:0] hp_rx_dev1;  // captured RX from device 1 read
    reg [23:0] hp_rx_dev2;  // captured RX from device 2 read

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            hp_fsm           <= HP_IDLE;
            hp_req           <= 1'b0;
            hp_payload       <= 24'd0;
            hp_rx_dev1       <= 24'd0;
            hp_rx_dev2       <= 24'd0;
            hp_gpb_dev1      <= 8'd0;
            hot_plug_raw     <= 4'd0;
            hotplug_poll_cnt <= 32'd0;
        end else begin
            hp_req <= 1'b0; // default: no new request

            if (hp_fsm == HP_IDLE && irq_enable[0] && !spi_busy) begin
                if (hotplug_poll_due)
                    hotplug_poll_cnt <= 32'd0;
                else
                    hotplug_poll_cnt <= hotplug_poll_cnt + 1'b1;
            end else begin
                hotplug_poll_cnt <= 32'd0;
            end

            case (hp_fsm)

            HP_IDLE: begin
                if (io_int_fall || gain_init_done_pulse || hotplug_poll_due) begin
                    hp_fsm <= HP_RD_DEV1;
                end
            end

            HP_RD_DEV1: begin
                // Read GPIOB (0x13) on Device 1 (addr=000, rw=1 -> opcode 0x41)
                if (!spi_busy && !hp_req) begin
                    hp_payload <= {8'h41, 8'h13, 8'h00}; // read, reg=GPIOB, dummy
                    hp_req     <= 1'b1;
                    hp_fsm     <= HP_WAIT1;
                end
            end

            HP_WAIT1: begin
                // Wait for SPI master to start (go busy), then wait for it to finish
                if (spi_busy)
                    hp_fsm <= HP_RD_DEV2;
            end

            HP_RD_DEV2: begin
                // SPI finished dev1 read — capture RX data, now read dev2
                if (!spi_busy && !hp_req) begin
                    hp_rx_dev1 <= spi_rx_data;
                    hp_payload <= {8'h43, 8'h13, 8'h00}; // addr=001, rw=1, GPIOB
                    hp_req     <= 1'b1;
                    hp_fsm     <= HP_WAIT2;
                end
            end

            HP_WAIT2: begin
                // Wait for dev2 read to start
                if (spi_busy)
                    hp_fsm <= HP_UPDATE;
            end

            HP_UPDATE: begin
                // Wait for dev2 read to finish, then decode GPB bytes
                if (!spi_busy) begin
                    hp_rx_dev2 <= spi_rx_data;
                    // GPB 末字节为 CH_EN 原始值，低电平表示已插入。
                    hot_plug_raw <= {~spi_rx_data[4],
                                     ~spi_rx_data[0],
                                     ~hp_rx_dev1[4],
                                     ~hp_rx_dev1[0]};
                    hp_fsm <= HP_DONE;
                end
            end

            HP_DONE: begin
                // Return to idle (ready for next interrupt)
                hp_fsm <= HP_IDLE;
            end

            default: hp_fsm <= HP_IDLE;
            endcase
        end
    end

    // ================================================================
    // IRQ registers + hot_plug_prev tracking
    //
    // irq_status[0] = hot_plug  (RW1C)
    // irq_status[1] = gain_changed (RW1C, Task 9)
    // irq_enable[0/1] = mask bits
    //
    // All writes to irq_status / irq_enable in ONE always block to
    // avoid multi-driver conflicts with the AXI write handler.
    //
    // Priority when both set and W1C happen simultaneously:
    //   set wins (OR semantics) then clear applied, so: set & ~clear
    // ================================================================
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            irq_status    <= 2'b00;
            irq_enable    <= 2'b00;
            hot_plug_prev <= 4'd0;
        end else begin
            // ---- W1C clear (from AXI write to 0x24 IRQ_STATUS) ----
            if (wr_en && aw_addr_lat[7:2] == 6'd9)
                irq_status <= irq_status & ~S_AXI_WDATA[1:0];

            // ---- IRQ_ENABLE write (0x28) ----
            if (wr_en && aw_addr_lat[7:2] == 6'd10)
                irq_enable <= S_AXI_WDATA[1:0];

            // ---- Set hot_plug IRQ when HP_UPDATE sees a change ----
            // HP_UPDATE state: hot_plug_raw was just written (non-blocking),
            // so compare using the pre-update hot_plug_prev still held here.
            if (hp_fsm == HP_UPDATE && !spi_busy) begin
                hot_plug_prev <= hot_plug_raw; // latch current as previous
                // Check if any bit differs (compare against pre-update prev)
                // hot_plug_raw is being written in HP FSM block this same cycle —
                // but since that's a different always block, we read the OLD value
                // here.  The change detection fires in HP_DONE (next cycle).
            end
            if (hp_fsm == HP_DONE) begin
                // hot_plug_raw now holds the new value; hot_plug_prev holds old
                if (hot_plug_raw !== hot_plug_prev)
                    irq_status[0] <= 1'b1;
                // Snap prev to match new for next cycle
                hot_plug_prev <= hot_plug_raw;
            end
        end
    end

    // ================================================================
    // 增益 SPI FSM：检测 gain_state 变化后写两片 MCP23S17 的 GPIOA。
    // MCP23S17 在 BANK=0 模式下 GPIOA 地址为 0x12。
    // ================================================================


    // Snapshot of GPA bytes captured one cycle after boundary
    reg [7:0] gain_snap_dev1;
    reg [7:0] gain_snap_dev2;

    // reg_enable edge detect
    reg reg_enable_prev;

    // 增益 SPI 初始化/同步状态
    localparam GAIN_SPI_IDLE      = 4'd0,
               GAIN_SPI_INIT_CFG  = 4'd1,
               GAIN_SPI_INIT_WAIT = 4'd2,
               GAIN_SPI_WR_DEV1   = 4'd3,
               GAIN_SPI_WAIT1     = 4'd4,
               GAIN_SPI_WR_DEV2   = 4'd5,
               GAIN_SPI_WAIT2     = 4'd6,
               GAIN_SPI_DONE      = 4'd7,
               GAIN_SPI_SETTLE    = 4'd8;

    reg [3:0]  gain_fsm;
    reg [3:0]  gain_init_idx;
    reg        gain_spi_req;
    reg [23:0] gain_spi_payload;
    reg        gain_init_active;

    function [23:0] gain_init_payload;
        input [3:0] index;
        begin
            case (index)
            4'd0:  gain_init_payload = 24'h400A08;
            4'd1:  gain_init_payload = 24'h4001FF;
            4'd2:  gain_init_payload = 24'h4201FF;
            4'd3:  gain_init_payload = 24'h400D11;
            4'd4:  gain_init_payload = 24'h420D11;
            4'd5:  gain_init_payload = 24'h400511;
            4'd6:  gain_init_payload = 24'h420511;
            4'd7:  gain_init_payload = 24'h400900;
            4'd8:  gain_init_payload = 24'h420900;
            4'd9:  gain_init_payload = 24'h400000;
            4'd10: gain_init_payload = 24'h420000;
            default: gain_init_payload = 24'h400A08;
            endcase
        end
    endfunction

    // Previous gain state snapshot (all 8 lanes packed, 16 bits)
    reg [15:0] gain_state_prev;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            gain_fsm         <= GAIN_SPI_IDLE;
            gain_init_idx    <= 4'd0;
            gain_spi_req     <= 1'b0;
            gain_spi_payload <= 24'd0;
            gain_init_active <= 1'b0;
            gain_init_done_pulse <= 1'b0;
            gain_snap_dev1   <= 8'd0;
            gain_snap_dev2   <= 8'd0;
            gain_state_prev  <= 16'd0;
            gain_transition_active_r <= 1'b0;
            gain_settle_active       <= 1'b0;
            gain_settle_cnt          <= 16'd0;
            gain_epoch               <= 8'd0;
            gain_snapshot_pack       <= 16'd0;
            gain_settle_done_pulse   <= 1'b0;
            reg_enable_prev  <= 1'b0;
        end else begin
            reg_enable_prev <= reg_enable;
            gain_spi_req    <= 1'b0;   // default: no new request
            gain_init_done_pulse <= 1'b0;
            gain_settle_done_pulse <= 1'b0;

            case (gain_fsm)

            GAIN_SPI_IDLE: begin
                // 触发条件：增益评估完成后状态变化，或 enable 上升沿做首次同步。
                if (gain_eval_done && (gain_state_pack !== gain_state_prev)) begin
                    gain_snap_dev1  <= dev1_gpa;
                    gain_snap_dev2  <= dev2_gpa;
                    gain_state_prev <= gain_state_pack;
                    gain_transition_active_r <= 1'b1;
                    gain_settle_active       <= 1'b0;
                    gain_settle_cnt          <= 16'd0;
                    gain_fsm <= GAIN_SPI_WR_DEV1;
                end else if (!reg_enable_prev && reg_enable) begin
                    // 使能上升沿先初始化两片 MCP23S17，再同步当前增益状态。
                    gain_snap_dev1  <= dev1_gpa;
                    gain_snap_dev2  <= dev2_gpa;
                    gain_state_prev <= gain_state_pack;
                    gain_transition_active_r <= 1'b1;
                    gain_settle_active       <= 1'b0;
                    gain_settle_cnt          <= 16'd0;
                    gain_init_idx    <= 4'd0;
                    gain_init_active <= 1'b1;
                    gain_fsm         <= GAIN_SPI_INIT_CFG;
                end
            end

            GAIN_SPI_INIT_CFG: begin
                if (!spi_busy && !gain_spi_req) begin
                    gain_spi_payload <= gain_init_payload(gain_init_idx);
                    gain_spi_req     <= 1'b1;
                    gain_fsm         <= GAIN_SPI_INIT_WAIT;
                end
            end

            GAIN_SPI_INIT_WAIT: begin
                if (spi_busy) begin
                    if (gain_init_idx == 4'd10) begin
                        gain_fsm <= GAIN_SPI_WR_DEV1;
                    end else begin
                        gain_init_idx <= gain_init_idx + 1'b1;
                        gain_fsm      <= GAIN_SPI_INIT_CFG;
                    end
                end
            end

            GAIN_SPI_WR_DEV1: begin
                // Write GPIOA (0x12) on Device 1 (addr=000, rw=0 -> opcode 0x40)
                if (!spi_busy && !gain_spi_req) begin
                    gain_spi_payload <= {8'h40, 8'h12, gain_snap_dev1};
                    gain_spi_req     <= 1'b1;
                    gain_fsm         <= GAIN_SPI_WAIT1;
                end
            end

            GAIN_SPI_WAIT1: begin
                // Wait for SPI master to accept and go busy
                if (spi_busy)
                    gain_fsm <= GAIN_SPI_WR_DEV2;
            end

            GAIN_SPI_WR_DEV2: begin
                // Write GPIOA (0x12) on Device 2 (addr=001, rw=0 -> opcode 0x42)
                if (!spi_busy && !gain_spi_req) begin
                    gain_spi_payload <= {8'h42, 8'h12, gain_snap_dev2};
                    gain_spi_req     <= 1'b1;
                    gain_fsm         <= GAIN_SPI_WAIT2;
                end
            end

            GAIN_SPI_WAIT2: begin
                // Wait for second transaction to complete
                if (spi_busy)
                    gain_fsm <= GAIN_SPI_DONE;
            end

            GAIN_SPI_DONE: begin
                // Wait for SPI to return idle before analog settle holdoff.
                if (!spi_busy) begin
                    gain_settle_active <= 1'b1;
                    gain_settle_cnt    <= 16'd0;
                    gain_fsm           <= GAIN_SPI_SETTLE;
                end
            end

            GAIN_SPI_SETTLE: begin
                if (gain_settle_cnt >= GAIN_SETTLE_CLKS - 1) begin
                    gain_settle_active       <= 1'b0;
                    gain_transition_active_r <= 1'b0;
                    gain_snapshot_pack       <= gain_state_prev;
                    gain_epoch               <= gain_epoch + 1'b1;
                    gain_settle_done_pulse   <= 1'b1;
                    if (gain_init_active) begin
                        gain_init_done_pulse <= 1'b1;
                        gain_init_active     <= 1'b0;
                    end
                    gain_fsm <= GAIN_SPI_IDLE;
                end else begin
                    gain_settle_cnt <= gain_settle_cnt + 1'b1;
                end
            end

            default: gain_fsm <= GAIN_SPI_IDLE;
            endcase
        end
    end

    // ================================================================
    // MCP23S17 SPI Master
    //
    // 5 MHz SCK from 100 MHz CLK: half-period = 10 clocks
    // 24-bit frame: opcode(8) + reg_addr(8) + data(8)
    // Mode 0,0: CS low -> SCK low->high for each bit (sample on rising) -> CS high
    // TX: send tx_data[23] first (MSB-first)
    // RX: capture IO_SO on rising SCK edge into rx_shift
    //
    // Arbiter priority: hp_req > gain_spi_req > axi_spi_cmd_req (PS manual)
    // ================================================================

    // SPI clock divider: 100MHz / (2*10) = 5 MHz
    localparam SPI_HALF = 5'd10;

    // SPI state machine
    localparam SPI_IDLE   = 2'd0,
               SPI_ACTIVE = 2'd1,
               SPI_DESEL  = 2'd2;

    reg [1:0]  spi_state;
    reg [23:0] spi_tx_shift;   // shift register, MSB goes out first
    reg [23:0] spi_rx_shift;   // captured bits from IO_SO
    reg [4:0]  spi_bit_cnt;    // 0..23 (24 bits total)
    reg [4:0]  spi_clk_div;    // countdown to next SCK edge

    reg        spi_cs_r;
    reg        spi_sck_r;
    reg        spi_si_r;

    // axi_spi_cmd_req / axi_spi_cmd_payload are driven by the AXI write block.
    // spi_rx_data holds the last received 24-bit frame.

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

                // Priority arbiter: hp_req (hot-plug) > gain_spi > axi_spi_cmd (PS manual)
                if (hp_req) begin
                    spi_tx_shift <= hp_payload;
                    spi_rx_shift <= 24'd0;
                    spi_bit_cnt  <= 5'd0;
                    spi_clk_div  <= SPI_HALF - 1;
                    spi_cs_r     <= 1'b0;
                    spi_si_r     <= hp_payload[23];
                    spi_busy     <= 1'b1;
                    spi_state    <= SPI_ACTIVE;
                end else if (gain_spi_req) begin
                    spi_tx_shift <= gain_spi_payload;
                    spi_rx_shift <= 24'd0;
                    spi_bit_cnt  <= 5'd0;
                    spi_clk_div  <= SPI_HALF - 1;
                    spi_cs_r     <= 1'b0;
                    spi_si_r     <= gain_spi_payload[23];
                    spi_busy     <= 1'b1;
                    spi_state    <= SPI_ACTIVE;
                end else if (axi_spi_cmd_req) begin
                    spi_tx_shift <= axi_spi_cmd_payload;
                    spi_rx_shift <= 24'd0;
                    spi_bit_cnt  <= 5'd0;
                    spi_clk_div  <= SPI_HALF - 1;
                    spi_cs_r     <= 1'b0;              // CS assert
                    spi_si_r     <= axi_spi_cmd_payload[23]; // pre-load MSB
                    spi_busy     <= 1'b1;
                    spi_state    <= SPI_ACTIVE;
                end
            end

            SPI_ACTIVE: begin
                if (spi_clk_div == 5'd0) begin
                    if (!spi_sck_r) begin
                        // Rising edge: drive SCK high, sample MISO
                        spi_sck_r    <= 1'b1;
                        spi_rx_shift <= {spi_rx_shift[22:0], IO_SO};
                        spi_clk_div  <= SPI_HALF - 1;
                    end else begin
                        // Falling edge: drive SCK low, advance bit counter
                        spi_sck_r <= 1'b0;
                        if (spi_bit_cnt == 5'd23) begin
                            // 最后一位已在上升沿采样完成，这里只锁存完整移位结果。
                            spi_rx_data <= spi_rx_shift;
                            spi_state   <= SPI_DESEL;
                            spi_clk_div <= SPI_HALF - 1;
                        end else begin
                            spi_bit_cnt  <= spi_bit_cnt + 1'b1;
                            spi_tx_shift <= {spi_tx_shift[22:0], 1'b0};
                            spi_si_r     <= spi_tx_shift[22]; // next bit
                            spi_clk_div  <= SPI_HALF - 1;
                        end
                    end
                end else begin
                    spi_clk_div <= spi_clk_div - 1'b1;
                end
            end

            SPI_DESEL: begin
                // One half-period hold, then deassert CS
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

    assign IO_CS       = spi_cs_r;
    assign IO_SCK      = spi_sck_r;
    assign IO_SI       = spi_si_r;

endmodule
