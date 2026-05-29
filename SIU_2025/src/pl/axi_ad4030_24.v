`timescale 1ns / 1ps
//============================================================================
// AXI_AD4030_24 — Dual AD4030-24 ADC driver, 4-lane SPI, TMUX1108 mux
//
// Supports two modes:
//   Legacy (cont_enable=0): single-shot per trigger, with oversampling
//   Continuous (cont_enable=1): auto-repeat scan after trigger, AXI-Stream out
//
// 4-lane mode: 6 SCLK cycles read 24 bits (4 bits per clock)
// Per trigger (legacy): sweep 4 SEN mux channels with configurable oversampling
// Per trigger (continuous): repeatedly sweep 4 SEN channels, stream to DMA
// VM acquisition: EN1 slot only, channels S5-S8, always uses oversampling
//
// Register Map (C_S_AXI_ADDR_WIDTH=9):
//   0x00 CTRL        [0] enable [1] clear
//   0x04 STATUS      [0] busy [7:4] current_mux_ch
//   0x08 MUX_SETTLE  mux settling clocks (default 200)
//   0x0C CNV_WIDTH   CNV pulse width clocks (default 2)
//   0x10 VM_CONFIG   [0] vm_enable [7:4] vm_sample_count_log2
//   0x14 OVERSAMPLE  [3:0] SEN oversample_log2 (default 2 = 4x)
//   0x18 SAMPLE_CNT  total samples (RO)
//   0x1C COIL_ID     current coil_id (RO)
//   0x20-0x2C ADC1_SEN[0..3]  (RO)
//   0x30-0x3C ADC2_SEN[0..3]  (RO)
//   0x40-0x4C ADC1_VM[0..3]   (RO)
//   0x50-0x5C ADC2_VM[0..3]   (RO)
//   0x60 TRIG_CNT    (RO)
//   0x68 CONT_CTRL   [0] cont_enable [1] cont_running(RO)
//   0x6C CONT_INTERVAL  CNV周期clk；寄存器复位50，写0时运行期按100处理
//   0x70 CONT_COUNT  rounds completed this slot (RO)
//   0x74 CONT_LIMIT  max rounds per slot (0=unlimited)
//   0x78 MUX_SETTLE_FAST  fast settle for continuous mode (default 20)
//   0x7C LAST_CONT_COUNT  previous slot final continuous round count (RO)
//   0x80 DBG_CTRL    [1:0]SDO读取模式：0=4lane SDO0..3，1=4lane SDO3..0，2=单线SDO0
//   0x84 DBG_STATUS  [4:0]acq_state [9:5]bit_cnt [12:10]mux_ch
//                    [13]A_BUSY [14]B_BUSY [15]cont_mode [16]cont_running
//                    [17]vm_phase [19:18]cfg_sck_phase [24:20]cfg_bit_cnt
//                    [26:25]cfg_cmd_idx [27]cfg_done [29:28]sdo_mode
//   0x88 DBG_SHIFT_A  latest ADC1 24-bit shift register (RO)
//   0x8C DBG_SHIFT_B  latest ADC2 24-bit shift register (RO)
//   0x90 VM_START_DELAY      EN1起点到VM开始的延迟，单位clk (RW)
//   0x94 VM_SAMPLE_INTERVAL  VM连续样本间隔，单位clk (RW)
//   0x98 VM_SAMPLE_COUNT     每个VM通道采样点数，0按1处理 (RW)
//   0x9C VM_MUX_SETTLE       VM S5-S8 mux settle，单位clk (RW)
//   0xA0 SEN_START_DELAY     slot起点到SEN开始的延迟，单位clk (RW)
//   0xA4 SEN_STOP_MARGIN     slot结束前停止保护，单位clk (RW)
//   0xA8 SLOT_TICKS          slot长度，默认312500clk (RW)
//   0xAC SLOT_STATUS         [0]vm_valid [1]vm_overrun [2]round_short
//                            [3]slot_overrun [4]stream_backpressure
//                            [5]packet_done [6]cfg_done (RO/W1C lower bits)
//   0xB0 EXPECTED_ROUNDS     当前slot锁存expected_rounds (RO)
//   0xD4 CH4_SEN1_MIN        当前slot signed raw24最小值 (RO)
//   0xD8 CH4_SEN1_MAX        当前slot signed raw24最大值 (RO)
//   0xDC CH4_SEN1_NEG_COUNT  当前slot bit23=1样本数 (RO)
//   0xE0 CH4_SEN2_MIN        当前slot signed raw24最小值 (RO)
//   0xE4 CH4_SEN2_MAX        当前slot signed raw24最大值 (RO)
//   0xE8 CH4_SEN2_NEG_COUNT  当前slot bit23=1样本数 (RO)
//============================================================================
module axi_ad4030_24 #(
    parameter C_S_AXI_ADDR_WIDTH = 9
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
    // Trigger
    input  wire        adc_trigger,
    input  wire [7:0]  coil_id_in,
    input  wire        gain_transition_active,
    // AD4030 control
    output reg         RST_ADC,
    output reg         CNV_ADC,
    output reg         CS_ADC,
    output reg         SDI_ADC,
    output wire        SCK_ADC,
    // AD4030 data — 4 lanes per ADC
    input  wire        A_BUSY_SCKOUT,
    input  wire        B_BUSY_SCKOUT,
    input  wire        A_SDO0, A_SDO1, A_SDO2, A_SDO3,
    input  wire        B_SDO0, B_SDO1, B_SDO2, B_SDO3,
    // TMUX1108 mux address
    output reg  [2:0]  SW8_ADDR,
    // Data output
    output reg         data_valid_pulse,
    output reg  [7:0]  data_coil_id,
    // SEN data direct output for PL interconnect
    output wire [23:0] sen_data0,
    output wire [23:0] sen_data1,
    output wire [23:0] sen_data2,
    output wire [23:0] sen_data3,
    output wire [23:0] sen_data4,
    output wire [23:0] sen_data5,
    output wire [23:0] sen_data6,
    output wire [23:0] sen_data7,
    // AXI-Stream Master — raw continuous data to DMA
    output wire [31:0] M_AXIS_TDATA,
    output wire        M_AXIS_TVALID,
    input  wire        M_AXIS_TREADY,
    output wire        M_AXIS_TLAST
);

    wire clk   = S_AXI_ACLK;
    wire rst_n = S_AXI_ARESETN;

    reg sck_adc_r;
    reg ad4002_fast_read_en;
    reg ad4002_fast_read_done;
    reg [4:0] ad4002_fast_bit_cnt;
    reg [23:0] ad4002_fast_shift_a;
    reg [23:0] ad4002_fast_shift_b;

    assign SCK_ADC = sck_adc_r;

    // ================================================================
    // Registers
    // ================================================================
    reg        reg_enable;
    reg [15:0] reg_mux_settle;
    reg [7:0]  reg_cnv_width;
    reg        reg_vm_enable;
    reg [3:0]  reg_vm_samples_log2;
    reg [3:0]  reg_oversample_log2;

    // Continuous mode registers
    reg        reg_cont_enable;
    reg [15:0] reg_cont_interval;
    reg [15:0] reg_cont_limit;
    reg [15:0] reg_mux_settle_fast;

    // window/slot 配置寄存器
    reg [31:0] reg_vm_start_delay;
    reg [15:0] reg_vm_sample_interval;
    reg [15:0] reg_vm_sample_count;
    reg [15:0] reg_vm_mux_settle;
    reg [31:0] reg_sen_start_delay;
    reg [31:0] reg_sen_stop_margin;
    reg [31:0] reg_slot_ticks;
    reg [1:0]  reg_sdo_mode;

    // slot packet 状态
    reg [15:0] expected_rounds_latched;
    reg [7:0]  slot_status_latched;
    reg [31:0] slot_timer;
    reg [15:0] vm_total_samples;
    reg [15:0] vm_avg_divisor;
    reg        slot_status_w1c_pulse;
    reg [7:0]  slot_status_w1c_mask;

    localparam [31:0] VM_WINDOW_TICKS = 32'd31250;

    reg        busy;
    reg [31:0] sample_cnt, trig_cnt;
    reg [7:0]  current_coil_id;
    reg [23:0] ch4_sen1_min, ch4_sen1_max;
    reg [23:0] ch4_sen2_min, ch4_sen2_max;
    reg [31:0] ch4_sen1_neg_count, ch4_sen2_neg_count;
    reg        ch4_stats_valid;

    // Continuous mode status
    reg [15:0] cont_count;
    reg [15:0] last_cont_count;
    reg [15:0] slot_last_count [0:7];
    reg [7:0]  slot_done_status [0:7];
    reg        cont_running;

    // SEN data: 4 channels × 2 ADCs
    reg [23:0] adc1_sen [0:3];
    reg [23:0] adc2_sen [0:3];
    // VM data: 4 channels × 2 ADCs
    reg [23:0] adc1_vm [0:3];
    reg [23:0] adc2_vm [0:3];

    function [23:0] adc_correct_code;
        input [23:0] code;
        begin
            adc_correct_code = (~code) + 24'd1;
        end
    endfunction

    function [17:0] ad4002_align_raw18;
        input [17:0] raw18;
        begin
            ad4002_align_raw18 = raw18;
        end
    endfunction

    function [23:0] ad4002_raw18_to_ad4030_code;
        input [17:0] raw18;
        reg [17:0] aligned18;
        reg signed [24:0] centered25;
        reg signed [30:0] scaled31;
        begin
            aligned18 = ad4002_align_raw18(raw18);
            centered25 = $signed({1'b0, aligned18}) - 25'sd131072;
            scaled31 = centered25 <<< 6;
            ad4002_raw18_to_ad4030_code = adc_correct_code(scaled31[23:0]);
        end
    endfunction

    // 对外 lane 顺序按接法 B 物理走线：
    //   mux1→ADC1 接 CH1_SEN1/CH1_SEN2/CH2_SEN1/CH2_SEN2 (S1..S4)
    //   mux2→ADC2 接 CH3_SEN1/CH3_SEN2/CH4_SEN1/CH4_SEN2 (S1..S4)
    // 一轮扫 SW8=0..3，先把 ADC1 4 个 word 给出来，再给 ADC2 4 个 word
    assign sen_data0 = adc1_sen[0]; // CH1_SEN1
    assign sen_data1 = adc1_sen[1]; // CH1_SEN2
    assign sen_data2 = adc1_sen[2]; // CH2_SEN1
    assign sen_data3 = adc1_sen[3]; // CH2_SEN2
    assign sen_data4 = adc2_sen[0]; // CH3_SEN1
    assign sen_data5 = adc2_sen[1]; // CH3_SEN2
    assign sen_data6 = adc2_sen[2]; // CH4_SEN1
    assign sen_data7 = adc2_sen[3]; // CH4_SEN2

    reg        vm_status_valid;
    reg        vm_status_overrun;
    reg        vm_status_gain_invalid;
    reg        gain_transition_pending;

    wire       gain_transition_slot_seed = gain_transition_pending | (reg_cont_enable & gain_transition_active);

    // ================================================================
    // AXI-Stream output registers
    // ================================================================
    reg [31:0] axis_tdata_r;
    reg        axis_tvalid_r;
    reg        axis_tlast_r;
    reg [2:0]  stream_idx;
    reg [7:0]  axis_stall_count;
    reg [7:0]  axis_stall_max;
    reg [31:0] frame_drop_count;

    localparam integer FRAME_FIFO_DEPTH = 2048;
    wire [256:0] frame_fifo_wr_data;
    wire [256:0] frame_fifo_rd_data;
    reg [256:0] stream_frame;
    reg        stream_load_pending;
    reg [10:0] frame_fifo_wr_ptr;
    reg [10:0] frame_fifo_rd_ptr;
    reg [11:0] frame_fifo_count;

    wire axis_frame_pop = axis_tvalid_r && M_AXIS_TREADY && (stream_idx == 3'd7);
    wire frame_fifo_empty = (frame_fifo_count == 12'd0);
    wire frame_fifo_can_push = (frame_fifo_count < FRAME_FIFO_DEPTH) || axis_frame_pop;
    wire frame_fifo_read_start = S_AXI_ARESETN && !axis_tvalid_r && !stream_load_pending && !frame_fifo_empty;
    wire ctrl_clear_pulse;

    assign M_AXIS_TDATA  = axis_tdata_r;
    assign M_AXIS_TVALID = axis_tvalid_r;
    assign M_AXIS_TLAST  = axis_tlast_r;

    localparam [15:0] ADC_CNV_MIN_WAIT = 16'd26;
    localparam [15:0] ADC_CNV_TIMEOUT  = 16'd200;
    localparam [15:0] ADC_RESET_HOLD_CYCLES = 16'd64;
    localparam [15:0] ADC_CFG_GAP_CYCLES = 16'd8;
    localparam [15:0] ADC_CS_SETUP_CYCLES = 16'd2;

    // ================================================================
    // Bit reorder: 4-lane shift → 24-bit data
    // ================================================================
    reg [23:0] shift_a;
    reg [23:0] shift_b;
    reg [4:0]  bit_cnt;
    reg        sck_phase;

    // ================================================================
    // Trigger edge detect (for stopping continuous mode)
    // new_trigger is a 1-clock pulse on rising edge of adc_trigger.
    // trigger_pending latches a new trigger that arrives while continuous
    // acquisition is running, so CONT_CHECK can see it even if the pulse
    // happened during CONT_ROUND or CONT_WAIT.
    // ================================================================
    reg adc_trigger_d;
    wire new_trigger = adc_trigger && !adc_trigger_d;
    reg trigger_pending;
    reg [7:0] pending_coil_id;
    wire pending_slot_request = new_trigger || trigger_pending;
    wire [7:0] pending_slot_coil = new_trigger ? coil_id_in : pending_coil_id;

    // ================================================================
    // Acquisition state machine
    // ================================================================
    localparam [4:0]
        ACQ_IDLE        = 5'd0,
        ACQ_MUX_SET     = 5'd1,
        ACQ_MUX_WAIT    = 5'd2,
        ACQ_CNV_HIGH    = 5'd3,
        ACQ_CNV_WAIT    = 5'd4,
        ACQ_READ_SETUP  = 5'd24,
        ACQ_READ        = 5'd5,
        ACQ_STORE       = 5'd6,
        ACQ_NEXT_OS     = 5'd7,
        ACQ_AVG_STORE   = 5'd8,
        ACQ_NEXT_CH     = 5'd9,
        ACQ_DONE_LEGACY = 5'd10,
        // Continuous mode states
        CONT_START      = 5'd11,
        CONT_STREAM     = 5'd12,
        CONT_WAIT       = 5'd13,
        CONT_CHECK      = 5'd14,
        CONT_CNV_WAIT   = 5'd27,
        AD4002_FAST_READ = 5'd15,
        CFG_SHIFT       = 5'd16,
        CFG_NEXT        = 5'd17,
        ADC_RESET_HOLD  = 5'd18,
        VM_START_WAIT   = 5'd19,
        VM_SAMPLE_WAIT  = 5'd20,
        SEN_START_WAIT  = 5'd21,
        VM_DIV_STEP     = 5'd22,
        VM_DIV_STORE    = 5'd23,
        PROBE_SHIFT     = 5'd25,
        PROBE_NEXT      = 5'd26,
        AD4002_CFG_SHIFT    = 5'd28,
        AD4002_CFG_CNV_HIGH = 5'd29,
        AD4002_CFG_QUIET    = 5'd30,
        AD4002_CFG_NEXT     = 5'd31;

    reg [4:0]  acq_state;
    reg [15:0] wait_cnt;
    reg [2:0]  mux_ch;
    reg [2:0]  ch_count;
    reg [2:0]  ch_limit;
    reg [2:0]  ch_base;
    reg        vm_phase;
    reg [15:0] os_count;
    reg [15:0] os_limit;
    reg [3:0]  os_shift;
    reg [31:0] accum_a, accum_b;
    reg [31:0] vm_div_rem_a, vm_div_rem_b;
    reg [23:0] vm_div_quot_a, vm_div_quot_b;
    reg [4:0]  vm_div_bit;

    // Continuous mode internal state
    reg        cont_mode;
    reg [1:0]  cont_dummy_count;
    reg        cont_mux_presettled;
    reg [15:0] interval_cnt;
    reg [15:0] cnv_period_cnt;
    reg        cnv_period_started;
    reg        cont_sen_switch_pending;
    reg [2:0]  cont_sen_switch_target;
    reg        vm_mux_presettled;
    reg        vm_switch_pending;
    reg [2:0]  vm_switch_target;
    reg [31:0] cnv_missed_count;
    reg [31:0] actual_cnv_min;
    reg [31:0] actual_cnv_max;

    localparam [15:0] AD4002_CNV_HIGH_CYCLES = 16'd19;
    localparam [15:0] AD4002_QUIET_CYCLES    = 16'd1;
    localparam [15:0] AD4002_TQUIET2_CYCLES  = 16'd6;
    localparam [15:0] AD4002_FAST_CYCLE_CYCLES = 16'd100;
    localparam [15:0] AD4002_FAST_READ_START   = 16'd38;
    localparam [15:0] AD4002_FAST_READ_LAST    = 16'd72;
    localparam [15:0] AD4002_FAST_CNV_LOW_AT   = 16'd82;

    wire expected_round_done = (expected_rounds_latched != 16'd0) &&
                               ((cont_count + 16'd1) >= expected_rounds_latched);
    wire slot_time_done = (reg_slot_ticks != 32'd0) && (slot_timer >= reg_slot_ticks);
    wire close_slot_now = expected_round_done || slot_time_done;
    wire slot_round_short_now = (expected_rounds_latched != 16'd0) &&
                                (cont_count < expected_rounds_latched) && slot_time_done;
    wire [7:0] slot_start_status = {gain_transition_slot_seed, 7'd0};
    wire [7:0] slot_done_status_next = slot_status_latched |
                                       (slot_round_short_now ? 8'h04 : 8'd0);
    wire [15:0] active_mux_settle = cont_mode ? reg_mux_settle_fast :
                                    (vm_phase ? reg_vm_mux_settle : reg_mux_settle);
    wire [2:0] active_mux_target = ch_base + ch_count;
    wire [2:0] active_sample_index = ch_count;
    wire [2:0] cont_next_mux_ch = ((ch_count + 3'd1) < ch_limit) ?
                                  (ch_base + ch_count + 3'd1) : ch_base;
    wire [2:0] vm_next_mux_ch = ((ch_count + 3'd1) < ch_limit) ?
                                (ch_base + ch_count + 3'd1) : 3'd0;
    wire vm_last_sample_for_channel = ((os_count + 16'd1) >= os_limit);
    wire [31:0] sen_stop_tick = (reg_sen_stop_margin >= reg_slot_ticks) ?
                                32'd0 : (reg_slot_ticks - reg_sen_stop_margin);
    wire vm_interval_due = (reg_vm_sample_interval != 16'd0) &&
                           (wait_cnt >= reg_vm_sample_interval - 1'b1);
    wire mux_settle_done = (active_mux_settle == 16'd0) ||
                           (wait_cnt >= active_mux_settle - 1'b1);
    wire adc_busy_low = !A_BUSY_SCKOUT && !B_BUSY_SCKOUT;
    wire busy_cnv_wait_done = (wait_cnt >= ADC_CNV_MIN_WAIT) &&
                              (adc_busy_low || (wait_cnt >= ADC_CNV_TIMEOUT));
    wire single_cnv_wait_done = busy_cnv_wait_done;
    wire cont_cnv_wait_done = busy_cnv_wait_done;
    wire fixed_rate_phase = cont_mode || (vm_phase && reg_cont_enable);
    wire [15:0] cont_period_target = (reg_cont_interval == 16'd0) ? 16'd100 : reg_cont_interval;
    wire [31:0] cnv_period_sample = {16'd0, cnv_period_cnt} + 32'd1;
    wire [15:0] cont_due_threshold = (cont_period_target <= 16'd2) ?
                                     16'd0 : (cont_period_target - 16'd2);
    wire [15:0] fixed_due_threshold = cont_due_threshold;
    wire cont_cnv_due = !cnv_period_started ||
                        (cnv_period_cnt >= cont_due_threshold);
    wire fixed_cnv_due = !cnv_period_started ||
                         (cnv_period_cnt >= fixed_due_threshold);
    wire fixed_vm_sample_due = (reg_vm_sample_interval == 16'd0) ? fixed_cnv_due : vm_interval_due;
    wire legacy_vm_sample_due = (reg_vm_sample_interval == 16'd0) || vm_interval_due;
    wire vm_sample_due = fixed_rate_phase ? fixed_vm_sample_due : legacy_vm_sample_due;
    wire cont_cnv_launch = (acq_state == ACQ_CNV_HIGH) && !CNV_ADC && cont_mode;
    wire cont_frame_push_now = (acq_state == ACQ_NEXT_CH) && (ch_count >= ch_limit) &&
                               !vm_phase && cont_mode;
    wire frame_fifo_push_accept = cont_frame_push_now && frame_fifo_can_push;

    assign frame_fifo_wr_data = {
        close_slot_now,
        {8'd0, adc2_sen[3]},
        {8'd0, adc2_sen[2]},
        {8'd0, adc2_sen[1]},
        {8'd0, adc2_sen[0]},
        {8'd0, adc1_sen[3]},
        {8'd0, adc1_sen[2]},
        {8'd0, adc1_sen[1]},
        {8'd0, adc1_sen[0]}
    };

    axi_ad4030_frame_fifo_ram frame_fifo_ram_inst (
        .clk(S_AXI_ACLK),
        .wr_en(S_AXI_ARESETN && frame_fifo_push_accept),
        .wr_addr(frame_fifo_wr_ptr),
        .wr_data(frame_fifo_wr_data),
        .rd_en(frame_fifo_read_start),
        .rd_addr(frame_fifo_rd_ptr),
        .rd_data(frame_fifo_rd_data)
    );

    wire signed [23:0] ch4_sen1_signed = adc2_sen[2];
    wire signed [23:0] ch4_sen2_signed = adc2_sen[3];
    wire signed [23:0] ch4_sen1_min_signed = ch4_sen1_min;
    wire signed [23:0] ch4_sen1_max_signed = ch4_sen1_max;
    wire signed [23:0] ch4_sen2_min_signed = ch4_sen2_min;
    wire signed [23:0] ch4_sen2_max_signed = ch4_sen2_max;
    // AD4030 配置状态：上电默认 1-lane，需要先切到 4-lane 再按 4-bit/SCLK 读取。
    reg        cfg_done;
    reg [1:0]  cfg_cmd_idx;
    reg [23:0] cfg_shift_reg;
    reg [4:0]  cfg_bit_cnt;
    reg [1:0]  cfg_sck_phase;

    localparam [23:0] ADC_CFG_ENTER = 24'hBFFF00;
    localparam [7:0]  ADC_MODES_4LANE = 8'h80;
    localparam [23:0] ADC_CFG_MODES = {16'h0020, ADC_MODES_4LANE};
    localparam [23:0] ADC_CFG_EXIT  = 24'h001401;
    localparam [15:0] AD4002_CFG_WRITE_WORD = 16'h1403;
    localparam [15:0] AD4002_CFG_READ_WORD  = 16'h5400;
    localparam [7:0]  AD4002_CFG_BYTE = 8'h03;
    localparam [7:0]  AD4002_CFG_MASK = 8'hFE;
    localparam [15:0] AD4002_CFG_CNV_HIGH_CYCLES = AD4002_CNV_HIGH_CYCLES;
    localparam [15:0] AD4002_CFG_QUIET_CYCLES = AD4002_QUIET_CYCLES;

    localparam [1:0]
        ADC_TYPE_UNKNOWN = 2'd0,
        ADC_TYPE_AD4030  = 2'd1,
        ADC_TYPE_AD4002  = 2'd2,
        ADC_TYPE_NONE    = 2'd3;

    reg        adc_force_en;
    reg        adc_force_type;
    reg [1:0]  adc_detected_type;
    reg        adc_probe_busy;
    reg        adc_probe_done;
    reg        ad4030_id_ok;
    reg        ad4002_candidate;
    reg        ad4002_cfg_ok;
    reg        adc_open_input;
    reg [31:0] adc_mode_err;
    reg [3:0]  probe_cmd_idx;
    reg        ad4002_cfg_phase;
    reg [15:0] ad4002_cfg_rx_a;
    reg [15:0] ad4002_cfg_rx_b;
    reg [7:0]  ad4002_cfg_readback_a;
    reg [7:0]  ad4002_cfg_readback_b;
    reg [23:0] probe_rx_shift;
    reg [7:0]  probe_reg03;
    reg [7:0]  probe_reg04;
    reg [7:0]  probe_reg05;
    reg [7:0]  probe_reg06;
    reg [7:0]  probe_reg0a;
    reg [7:0]  probe_reg0b;
    reg [7:0]  probe_reg0c;
    reg [7:0]  probe_reg0d;

    wire [1:0] adc_effective_type = adc_force_en ?
                                     (adc_force_type ? ADC_TYPE_AD4002 : ADC_TYPE_AD4030) :
                                     adc_detected_type;
    wire       adc_mode_ad4030 = (adc_effective_type == ADC_TYPE_AD4030);
    wire       adc_mode_ad4002 = (adc_effective_type == ADC_TYPE_AD4002);
    wire       adc_mode_ad4002_ready = adc_mode_ad4002 && (cfg_done || adc_force_en);
    wire       adc_acq_ready = adc_mode_ad4030 || adc_mode_ad4002_ready;
    wire       ad4002_trigger_rephase = adc_mode_ad4002 && reg_cont_enable && new_trigger && cont_running;
    wire       ad4002_trigger_short = (expected_rounds_latched != 16'd0) && (cont_count < expected_rounds_latched);
    wire [15:0] active_cnv_width = adc_mode_ad4002 ? AD4002_CNV_HIGH_CYCLES : {8'd0, reg_cnv_width};
    wire        cnv_wait_done = adc_mode_ad4002 ? (wait_cnt >= AD4002_QUIET_CYCLES - 1'b1) :
                                (fixed_rate_phase ? cont_cnv_wait_done : single_cnv_wait_done);
    wire [4:0] read_bit_limit = adc_mode_ad4002 ? 5'd18 :
                                ((reg_sdo_mode == 2'd2) ? 5'd24 : 5'd6);
    wire       ad4002_fast_sample_edge = (wait_cnt >= AD4002_FAST_READ_START) &&
                                         (wait_cnt <= AD4002_FAST_READ_LAST) &&
                                         (wait_cnt[0] == 1'b0);
    wire       ad4002_fast_sck_low_edge = (wait_cnt > AD4002_FAST_READ_START) &&
                                          (wait_cnt <= AD4002_FAST_READ_LAST + 16'd1) &&
                                          (wait_cnt[0] != 1'b0);
    wire       ad4002_cfg_match = ((ad4002_cfg_rx_a[7:0] & AD4002_CFG_MASK) == (AD4002_CFG_BYTE & AD4002_CFG_MASK)) &&
                                  ((ad4002_cfg_rx_b[7:0] & AD4002_CFG_MASK) == (AD4002_CFG_BYTE & AD4002_CFG_MASK));
    wire [23:0] probe_rx_next = {probe_rx_shift[22:0], A_SDO0};
    wire       probe_ad4030_match = (probe_reg03 == 8'h07) && (probe_reg04 == 8'h00) &&
                                    (probe_reg05 == 8'h20) && (probe_reg0b == 8'h81) &&
                                    (probe_reg0c == 8'h56) && (probe_reg0d == 8'h04);
    wire       probe_all_ff = (probe_reg03 == 8'hFF) && (probe_reg04 == 8'hFF) &&
                              (probe_reg05 == 8'hFF) && (probe_reg0b == 8'hFF) &&
                              (probe_reg0c == 8'hFF) && (probe_reg0d == 8'hFF);
    wire [31:0] adc_mode_status = {17'd0,
                                   ad4002_cfg_ok,
                                   adc_open_input,
                                   adc_force_en,
                                   ad4002_candidate,
                                   ad4030_id_ok,
                                   adc_probe_done,
                                   adc_probe_busy,
                                   6'd0,
                                   adc_effective_type};
    wire adc_probe_restart_pulse;

    function [23:0] ad4030_read_cmd;
        input [7:0] addr;
        begin
            ad4030_read_cmd = {8'h80, addr, 8'h00};
        end
    endfunction

    always @(negedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ad4002_fast_read_done <= 1'b0;
            ad4002_fast_bit_cnt <= 5'd0;
            ad4002_fast_shift_a <= 24'd0;
            ad4002_fast_shift_b <= 24'd0;
        end else if (!ad4002_fast_read_en) begin
            ad4002_fast_read_done <= 1'b0;
            ad4002_fast_bit_cnt <= 5'd0;
            ad4002_fast_shift_a <= 24'd0;
            ad4002_fast_shift_b <= 24'd0;
        end else if (!ad4002_fast_read_done) begin
            ad4002_fast_shift_a <= {ad4002_fast_shift_a[22:0], A_SDO0};
            ad4002_fast_shift_b <= {ad4002_fast_shift_b[22:0], B_SDO0};
            if (ad4002_fast_bit_cnt == 5'd17)
                ad4002_fast_read_done <= 1'b1;
            else
                ad4002_fast_bit_cnt <= ad4002_fast_bit_cnt + 1'b1;
        end
    end

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            acq_state  <= ADC_RESET_HOLD;
            busy       <= 1'b0;
            RST_ADC    <= 1'b0;
            CNV_ADC    <= 1'b0;
            CS_ADC     <= 1'b1;
            SDI_ADC    <= 1'b0;
            sck_adc_r  <= 1'b0;
            ad4002_fast_read_en <= 1'b0;
            SW8_ADDR   <= 3'd0;
            wait_cnt   <= 16'd0;
            mux_ch     <= 3'd0;
            ch_count   <= 3'd0;
            ch_limit   <= 3'd4;
            ch_base    <= 3'd0;
            vm_phase   <= 1'b0;
            bit_cnt    <= 3'd0;
            sck_phase  <= 1'b0;
            shift_a    <= 24'd0;
            shift_b    <= 24'd0;
            os_count   <= 16'd0;
            os_limit   <= 16'd4;
            os_shift   <= 4'd2;
            accum_a    <= 32'd0;
            accum_b    <= 32'd0;
            vm_div_rem_a  <= 32'd0;
            vm_div_rem_b  <= 32'd0;
            vm_div_quot_a <= 24'd0;
            vm_div_quot_b <= 24'd0;
            vm_div_bit    <= 5'd0;
            sample_cnt <= 32'd0;
            trig_cnt   <= 32'd0;
            current_coil_id  <= 8'd0;
            ch4_sen1_min <= 24'd0;
            ch4_sen1_max <= 24'd0;
            ch4_sen2_min <= 24'd0;
            ch4_sen2_max <= 24'd0;
            ch4_sen1_neg_count <= 32'd0;
            ch4_sen2_neg_count <= 32'd0;
            ch4_stats_valid <= 1'b0;
            data_valid_pulse <= 1'b0;
            data_coil_id     <= 8'd0;
            // Continuous mode
            cont_count      <= 16'd0;
            last_cont_count <= 16'd0;
            slot_last_count[0] <= 16'd0;
            slot_last_count[1] <= 16'd0;
            slot_last_count[2] <= 16'd0;
            slot_last_count[3] <= 16'd0;
            slot_last_count[4] <= 16'd0;
            slot_last_count[5] <= 16'd0;
            slot_last_count[6] <= 16'd0;
            slot_last_count[7] <= 16'd0;
            slot_done_status[0] <= 8'd0;
            slot_done_status[1] <= 8'd0;
            slot_done_status[2] <= 8'd0;
            slot_done_status[3] <= 8'd0;
            slot_done_status[4] <= 8'd0;
            slot_done_status[5] <= 8'd0;
            slot_done_status[6] <= 8'd0;
            slot_done_status[7] <= 8'd0;
            cont_running    <= 1'b0;
            cont_mode       <= 1'b0;
            cont_dummy_count <= 2'd0;
            cont_mux_presettled <= 1'b0;
            interval_cnt    <= 16'd0;
            cnv_period_cnt <= 16'd0;
            cnv_period_started <= 1'b0;
            cont_sen_switch_pending <= 1'b0;
            cont_sen_switch_target <= 3'd0;
            vm_mux_presettled <= 1'b0;
            vm_switch_pending <= 1'b0;
            vm_switch_target <= 3'd0;
            cnv_missed_count <= 32'd0;
            actual_cnv_min <= 32'd0;
            actual_cnv_max <= 32'd0;
            cfg_done        <= 1'b0;
            cfg_cmd_idx     <= 2'd0;
            cfg_shift_reg   <= 24'd0;
            cfg_bit_cnt     <= 5'd0;
            cfg_sck_phase   <= 1'b0;
            adc_detected_type <= ADC_TYPE_UNKNOWN;
            adc_probe_busy  <= 1'b0;
            adc_probe_done  <= 1'b0;
            ad4030_id_ok    <= 1'b0;
            ad4002_candidate <= 1'b0;
            ad4002_cfg_ok   <= 1'b0;
            adc_open_input  <= 1'b0;
            adc_mode_err    <= 32'd0;
            probe_cmd_idx   <= 4'd0;
            ad4002_cfg_phase <= 1'b0;
            ad4002_cfg_rx_a <= 16'd0;
            ad4002_cfg_rx_b <= 16'd0;
            ad4002_cfg_readback_a <= 8'd0;
            ad4002_cfg_readback_b <= 8'd0;
            probe_rx_shift  <= 24'd0;
            probe_reg03     <= 8'd0;
            probe_reg04     <= 8'd0;
            probe_reg05     <= 8'd0;
            probe_reg06     <= 8'd0;
            probe_reg0a     <= 8'd0;
            probe_reg0b     <= 8'd0;
            probe_reg0c     <= 8'd0;
            probe_reg0d     <= 8'd0;
            expected_rounds_latched <= 16'd0;
            slot_status_latched     <= 8'd0;
            vm_status_valid         <= 1'b0;
            vm_status_overrun       <= 1'b0;
            vm_status_gain_invalid  <= 1'b0;
            gain_transition_pending <= 1'b0;
            slot_timer              <= 32'd0;
            vm_total_samples        <= 16'd1;
            vm_avg_divisor          <= 16'd1;
            // AXI-Stream
            axis_tdata_r  <= 32'd0;
            axis_tvalid_r <= 1'b0;
            axis_tlast_r  <= 1'b0;
            stream_idx    <= 3'd0;
            axis_stall_count <= 8'd0;
            axis_stall_max <= 8'd0;
            frame_drop_count <= 32'd0;
            stream_frame <= 257'd0;
            stream_load_pending <= 1'b0;
            frame_fifo_wr_ptr <= 11'd0;
            frame_fifo_rd_ptr <= 11'd0;
            frame_fifo_count <= 12'd0;
            adc_trigger_d <= 1'b0;
            trigger_pending <= 1'b0;
            pending_coil_id <= 8'd0;
        end else begin
            data_valid_pulse <= 1'b0;
            adc_trigger_d <= adc_trigger;
            if (new_trigger && cont_running) begin
                if (!adc_mode_ad4002 || !reg_cont_enable) begin
                    trigger_pending <= 1'b1;
                    pending_coil_id <= coil_id_in;
                end
                trig_cnt <= trig_cnt + 1'b1;
            end

            if (cont_running && slot_timer < reg_slot_ticks)
                slot_timer <= slot_timer + 1'b1;

            if (slot_status_w1c_pulse) begin
                slot_status_latched <= slot_status_latched & ~slot_status_w1c_mask;
                if (slot_status_w1c_mask[7])
                    vm_status_gain_invalid <= 1'b0;
            end
            if (reg_cont_enable && gain_transition_active && !cont_running)
                gain_transition_pending <= 1'b1;
            if (cont_running && gain_transition_active) begin
                slot_status_latched[7] <= 1'b1;
                if (vm_phase)
                    vm_status_gain_invalid <= 1'b1;
            end

            if (axis_tvalid_r && !M_AXIS_TREADY) begin
                slot_status_latched[4] <= 1'b1;
                if (axis_stall_count != 8'hFF)
                    axis_stall_count <= axis_stall_count + 1'b1;
                if (axis_stall_count > axis_stall_max)
                    axis_stall_max <= axis_stall_count;
            end else begin
                axis_stall_count <= 8'd0;
            end

            if (axis_frame_pop && !frame_fifo_push_accept)
                frame_fifo_count <= frame_fifo_count - 1'b1;
            else if (!axis_frame_pop && frame_fifo_push_accept)
                frame_fifo_count <= frame_fifo_count + 1'b1;

            if (stream_load_pending) begin
                stream_frame <= frame_fifo_rd_data;
                axis_tdata_r <= frame_fifo_rd_data[31:0];
                axis_tlast_r <= 1'b0;
                axis_tvalid_r <= 1'b1;
                stream_idx <= 3'd0;
                stream_load_pending <= 1'b0;
            end else if (axis_tvalid_r && M_AXIS_TREADY) begin
                if (stream_idx == 3'd7) begin
                    axis_tvalid_r <= 1'b0;
                    axis_tlast_r <= 1'b0;
                    stream_idx <= 3'd0;
                    frame_fifo_rd_ptr <= frame_fifo_rd_ptr + 1'b1;
                end else begin
                    stream_idx <= stream_idx + 1'b1;
                    case (stream_idx + 1'b1)
                        3'd1: axis_tdata_r <= stream_frame[63:32];
                        3'd2: axis_tdata_r <= stream_frame[95:64];
                        3'd3: axis_tdata_r <= stream_frame[127:96];
                        3'd4: axis_tdata_r <= stream_frame[159:128];
                        3'd5: axis_tdata_r <= stream_frame[191:160];
                        3'd6: axis_tdata_r <= stream_frame[223:192];
                        default: axis_tdata_r <= stream_frame[255:224];
                    endcase
                    axis_tlast_r <= stream_frame[256] && (stream_idx == 3'd6);
                end
            end else if (frame_fifo_read_start) begin
                stream_load_pending <= 1'b1;
            end

            if (fixed_rate_phase && cnv_period_started && cnv_period_cnt != 16'hFFFF)
                cnv_period_cnt <= cnv_period_cnt + 1'b1;
            if (cont_mode && cnv_period_started && !close_slot_now && cnv_period_cnt > cont_period_target && !cont_cnv_launch)
                cnv_missed_count <= cnv_missed_count + 1'b1;

            if (acq_state == ADC_RESET_HOLD) begin
                RST_ADC <= 1'b0;
                if (wait_cnt >= ADC_RESET_HOLD_CYCLES - 1'b1) begin
                    wait_cnt <= 16'd0;
                    RST_ADC  <= 1'b1;
                    acq_state <= ACQ_IDLE;
                end else begin
                    wait_cnt <= wait_cnt + 1'b1;
                end
            end else if (ad4002_trigger_rephase) begin
                slot_done_status[current_coil_id[2:0]] <= slot_status_latched | (ad4002_trigger_short ? 8'h04 : 8'd0);
                last_cont_count <= cont_count;
                slot_last_count[current_coil_id[2:0]] <= cont_count;
                current_coil_id <= coil_id_in;
                trigger_pending <= 1'b0;
                slot_timer <= 32'd0;
                expected_rounds_latched <= reg_cont_limit;
                slot_status_latched <= slot_start_status;
                gain_transition_pending <= 1'b0;
                ch4_sen1_min <= 24'd0;
                ch4_sen1_max <= 24'd0;
                ch4_sen2_min <= 24'd0;
                ch4_sen2_max <= 24'd0;
                ch4_sen1_neg_count <= 32'd0;
                ch4_sen2_neg_count <= 32'd0;
                ch4_stats_valid <= 1'b0;
                vm_phase <= 1'b0;
                cont_running <= 1'b1;
                cont_mode <= 1'b0;
                ch_base <= 3'd0;
                ch_limit <= 3'd4;
                ch_count <= 3'd0;
                mux_ch <= 3'd0;
                SW8_ADDR <= 3'd0;
                wait_cnt <= 16'd0;
                interval_cnt <= 16'd0;
                cnv_period_cnt <= 16'd0;
                cnv_period_started <= 1'b0;
                actual_cnv_min <= 32'd0;
                actual_cnv_max <= 32'd0;
                cont_mux_presettled <= 1'b0;
                cont_sen_switch_pending <= 1'b0;
                cont_sen_switch_target <= 3'd0;
                vm_mux_presettled <= 1'b0;
                vm_switch_pending <= 1'b0;
                vm_switch_target <= 3'd0;
                CS_ADC <= 1'b1;
                CNV_ADC <= 1'b0;
                sck_adc_r <= 1'b0;
                SDI_ADC <= 1'b1;
                bit_cnt <= 5'd0;
                sck_phase <= 1'b0;
                shift_a <= 24'd0;
                shift_b <= 24'd0;
                ad4002_fast_read_en <= 1'b0;
                acq_state <= CONT_START;
            end else if (cont_running && vm_phase && slot_timer >= VM_WINDOW_TICKS) begin
                slot_status_latched[1] <= 1'b1;
                vm_status_overrun <= 1'b1;
                vm_phase <= 1'b0;
                wait_cnt <= 16'd0;
                acq_state <= SEN_START_WAIT;
            end else begin
                case (acq_state)

            // ============================================================
            // IDLE — wait for trigger
            // ============================================================
            ACQ_IDLE: begin
                busy         <= 1'b0;
                cont_running <= 1'b0;
                cont_mode    <= 1'b0;
                CS_ADC       <= 1'b1;
                CNV_ADC      <= 1'b0;
                sck_adc_r    <= 1'b0;
                ad4002_fast_read_en <= 1'b0;

                if (reg_enable && !adc_force_en && !adc_probe_done) begin
                    adc_probe_busy <= 1'b1;
                    probe_cmd_idx  <= 4'd0;
                    cfg_shift_reg  <= ADC_CFG_ENTER;
                    probe_rx_shift <= 24'd0;
                    cfg_bit_cnt    <= 5'd0;
                    cfg_sck_phase  <= 1'b0;
                    CS_ADC         <= 1'b0;
                    sck_adc_r      <= 1'b0;
                    SDI_ADC        <= ADC_CFG_ENTER[23];
                    acq_state      <= PROBE_SHIFT;
                end else if (reg_enable && adc_mode_ad4030 && !cfg_done) begin
                    cfg_cmd_idx   <= 2'd0;
                    cfg_shift_reg <= ADC_CFG_ENTER;
                    cfg_bit_cnt   <= 5'd0;
                    cfg_sck_phase <= 1'b0;
                    CS_ADC        <= 1'b0;
                    sck_adc_r     <= 1'b0;
                    SDI_ADC       <= ADC_CFG_ENTER[23];
                    acq_state     <= CFG_SHIFT;
                end else if (new_trigger && reg_enable && adc_acq_ready) begin
                    busy            <= 1'b1;
                    current_coil_id <= coil_id_in;
                    trig_cnt        <= trig_cnt + 1'b1;
                    trigger_pending <= 1'b0;

                    if (reg_cont_enable) begin
                        // --- Continuous mode ---
                        slot_timer              <= 32'd0;
                        expected_rounds_latched <= reg_cont_limit;
                        slot_status_latched     <= slot_start_status;
                        gain_transition_pending <= 1'b0;
                        ch4_sen1_min <= 24'd0;
                        ch4_sen1_max <= 24'd0;
                        ch4_sen2_min <= 24'd0;
                        ch4_sen2_max <= 24'd0;
                        ch4_sen1_neg_count <= 32'd0;
                        ch4_sen2_neg_count <= 32'd0;
                        ch4_stats_valid <= 1'b0;
                        vm_phase                <= reg_vm_enable && adc_mode_ad4030 && (coil_id_in == 8'd0);
                        cnv_period_cnt          <= 16'd0;
                        cnv_period_started      <= 1'b0;
                        actual_cnv_min          <= 32'd0;
                        actual_cnv_max          <= 32'd0;
                        cont_mux_presettled     <= 1'b0;
                        cont_sen_switch_pending    <= 1'b0;
                        cont_sen_switch_target    <= 3'd0;
                        acq_state               <= CONT_START;
                    end else begin
                        // --- Legacy single-shot mode ---
                        if (coil_id_in == 8'd0 && reg_vm_enable && adc_mode_ad4030) begin
                            vm_phase <= 1'b1;
                            ch_base  <= 3'd4;
                            ch_limit <= 3'd4;
                            os_limit <= (16'd1 << reg_vm_samples_log2);
                            os_shift <= reg_vm_samples_log2;
                        end else begin
                            vm_phase <= 1'b0;
                            ch_base  <= 3'd0;
                            ch_limit <= 3'd4;
                            os_limit <= (16'd1 << reg_oversample_log2);
                            os_shift <= reg_oversample_log2;
                        end
                        ch_count  <= 3'd0;
                        acq_state <= ACQ_MUX_SET;
                    end
                end
            end

            // ============================================================
            // PROBE_SHIFT / PROBE_NEXT — 上电识别 AD4030 / AD4002 / 空载
            // ============================================================
            PROBE_SHIFT: begin
                case (cfg_sck_phase)
                    2'd0: begin
                        SDI_ADC        <= cfg_shift_reg[23];
                        sck_adc_r      <= 1'b0;
                        cfg_sck_phase  <= 2'd1;
                    end
                    2'd1: begin
                        sck_adc_r      <= 1'b1;
                        cfg_sck_phase  <= 2'd2;
                    end
                    default: begin
                        sck_adc_r      <= 1'b0;
                        probe_rx_shift <= probe_rx_next;
                        cfg_shift_reg  <= {cfg_shift_reg[22:0], 1'b0};
                        cfg_bit_cnt    <= cfg_bit_cnt + 1'b1;
                        cfg_sck_phase  <= 2'd0;
                        if (cfg_bit_cnt == 5'd23) begin
                            case (probe_cmd_idx)
                                4'd1: probe_reg03 <= probe_rx_next[7:0];
                                4'd2: probe_reg04 <= probe_rx_next[7:0];
                                4'd3: probe_reg05 <= probe_rx_next[7:0];
                                4'd4: probe_reg06 <= probe_rx_next[7:0];
                                4'd5: probe_reg0a <= probe_rx_next[7:0];
                                4'd6: probe_reg0b <= probe_rx_next[7:0];
                                4'd7: probe_reg0c <= probe_rx_next[7:0];
                                4'd8: probe_reg0d <= probe_rx_next[7:0];
                                default: ;
                            endcase
                            CS_ADC    <= 1'b1;
                            acq_state <= PROBE_NEXT;
                        end
                    end
                endcase
            end

            PROBE_NEXT: begin
                sck_adc_r <= 1'b0;
                SDI_ADC <= 1'b0;
                if (wait_cnt < ADC_CFG_GAP_CYCLES) begin
                    wait_cnt <= wait_cnt + 1'b1;
                end else begin
                    wait_cnt <= 16'd0;
                    case (probe_cmd_idx)
                        4'd0: begin probe_cmd_idx <= 4'd1; cfg_shift_reg <= ad4030_read_cmd(8'h03); end
                        4'd1: begin probe_cmd_idx <= 4'd2; cfg_shift_reg <= ad4030_read_cmd(8'h04); end
                        4'd2: begin probe_cmd_idx <= 4'd3; cfg_shift_reg <= ad4030_read_cmd(8'h05); end
                        4'd3: begin probe_cmd_idx <= 4'd4; cfg_shift_reg <= ad4030_read_cmd(8'h06); end
                        4'd4: begin probe_cmd_idx <= 4'd5; cfg_shift_reg <= ad4030_read_cmd(8'h0A); end
                        4'd5: begin probe_cmd_idx <= 4'd6; cfg_shift_reg <= ad4030_read_cmd(8'h0B); end
                        4'd6: begin probe_cmd_idx <= 4'd7; cfg_shift_reg <= ad4030_read_cmd(8'h0C); end
                        4'd7: begin probe_cmd_idx <= 4'd8; cfg_shift_reg <= ad4030_read_cmd(8'h0D); end
                        4'd8: begin probe_cmd_idx <= 4'd9; cfg_shift_reg <= ADC_CFG_EXIT; end
                        default: begin
                            if (!probe_ad4030_match && !probe_all_ff) begin
                                ad4002_candidate <= 1'b1;
                                ad4002_cfg_phase <= 1'b0;
                                ad4002_cfg_rx_a <= 16'd0;
                                ad4002_cfg_rx_b <= 16'd0;
                                cfg_shift_reg <= {AD4002_CFG_WRITE_WORD, 8'd0};
                                cfg_bit_cnt <= 5'd0;
                                cfg_sck_phase <= 2'd0;
                                wait_cnt <= 16'd0;
                                CNV_ADC <= 1'b0;
                                CS_ADC <= 1'b1;
                                sck_adc_r <= 1'b0;
                                SDI_ADC <= AD4002_CFG_WRITE_WORD[15];
                                acq_state <= AD4002_CFG_SHIFT;
                            end else begin
                                adc_probe_busy <= 1'b0;
                                adc_probe_done <= 1'b1;
                                ad4030_id_ok <= probe_ad4030_match;
                                ad4002_candidate <= 1'b0;
                                ad4002_cfg_ok <= 1'b0;
                                adc_open_input <= probe_all_ff;
                                adc_mode_err <= probe_all_ff ? 32'h00000001 : 32'd0;
                                adc_detected_type <= probe_ad4030_match ? ADC_TYPE_AD4030 : ADC_TYPE_NONE;
                                CS_ADC    <= 1'b1;
                                sck_adc_r <= 1'b0;
                                SDI_ADC   <= 1'b0;
                                acq_state <= ACQ_IDLE;
                            end
                        end
                    endcase
                    if (probe_cmd_idx < 4'd9) begin
                        probe_rx_shift <= 24'd0;
                        cfg_bit_cnt    <= 5'd0;
                        cfg_sck_phase  <= 1'b0;
                        CS_ADC         <= 1'b0;
                        SDI_ADC        <= (probe_cmd_idx == 4'd8) ? ADC_CFG_EXIT[23] : 1'b1;
                        acq_state      <= PROBE_SHIFT;
                    end
                end
            end

            AD4002_CFG_SHIFT: begin
                case (cfg_sck_phase)
                    2'd0: begin
                        SDI_ADC       <= cfg_shift_reg[23];
                        sck_adc_r     <= 1'b0;
                        cfg_sck_phase <= 2'd1;
                    end
                    2'd1: begin
                        sck_adc_r     <= 1'b1;
                        cfg_sck_phase <= 2'd2;
                    end
                    default: begin
                        sck_adc_r <= 1'b0;
                        ad4002_cfg_rx_a <= {ad4002_cfg_rx_a[14:0], A_SDO0};
                        ad4002_cfg_rx_b <= {ad4002_cfg_rx_b[14:0], B_SDO0};
                        cfg_shift_reg <= {cfg_shift_reg[22:0], 1'b0};
                        cfg_bit_cnt <= cfg_bit_cnt + 1'b1;
                        cfg_sck_phase <= 2'd0;
                        if (cfg_bit_cnt == 5'd15) begin
                            CNV_ADC <= 1'b1;
                            sck_adc_r <= 1'b0;
                            SDI_ADC <= 1'b1;
                            wait_cnt <= 16'd0;
                            acq_state <= AD4002_CFG_CNV_HIGH;
                        end
                    end
                endcase
            end

            AD4002_CFG_CNV_HIGH: begin
                CNV_ADC <= 1'b1;
                CS_ADC  <= 1'b1;
                sck_adc_r <= 1'b0;
                SDI_ADC <= 1'b1;
                if (wait_cnt >= AD4002_CFG_CNV_HIGH_CYCLES - 1'b1) begin
                    wait_cnt <= 16'd0;
                    CNV_ADC <= 1'b0;
                    acq_state <= AD4002_CFG_QUIET;
                end else begin
                    wait_cnt <= wait_cnt + 1'b1;
                end
            end

            AD4002_CFG_QUIET: begin
                CNV_ADC <= 1'b0;
                CS_ADC  <= 1'b1;
                sck_adc_r <= 1'b0;
                SDI_ADC <= 1'b1;
                if (wait_cnt >= AD4002_CFG_QUIET_CYCLES - 1'b1) begin
                    wait_cnt <= 16'd0;
                    acq_state <= AD4002_CFG_NEXT;
                end else begin
                    wait_cnt <= wait_cnt + 1'b1;
                end
            end

            AD4002_CFG_NEXT: begin
                CNV_ADC <= 1'b0;
                CS_ADC  <= 1'b1;
                sck_adc_r <= 1'b0;
                if (!ad4002_cfg_phase) begin
                    ad4002_cfg_phase <= 1'b1;
                    ad4002_cfg_rx_a <= 16'd0;
                    ad4002_cfg_rx_b <= 16'd0;
                    cfg_shift_reg <= {AD4002_CFG_READ_WORD, 8'd0};
                    cfg_bit_cnt <= 5'd0;
                    cfg_sck_phase <= 2'd0;
                    SDI_ADC <= AD4002_CFG_READ_WORD[15];
                    acq_state <= AD4002_CFG_SHIFT;
                end else begin
                    adc_probe_busy <= 1'b0;
                    adc_probe_done <= 1'b1;
                    ad4030_id_ok <= 1'b0;
                    ad4002_candidate <= 1'b1;
                    ad4002_cfg_ok <= ad4002_cfg_match;
                    cfg_done <= 1'b1;
                    adc_open_input <= 1'b0;
                    adc_mode_err <= 32'd0;
                    adc_detected_type <= ADC_TYPE_AD4002;
                    ad4002_cfg_readback_a <= ad4002_cfg_rx_a[7:0];
                    ad4002_cfg_readback_b <= ad4002_cfg_rx_b[7:0];
                    SDI_ADC <= 1'b0;
                    acq_state <= ACQ_IDLE;
                end
            end

            // ============================================================
            // CFG_SHIFT / CFG_NEXT — 发送 AD4030 模式配置序列
            // ============================================================
            CFG_SHIFT: begin
                case (cfg_sck_phase)
                    2'd0: begin
                        SDI_ADC       <= cfg_shift_reg[23];
                        sck_adc_r     <= 1'b0;
                        cfg_sck_phase <= 2'd1;
                    end
                    2'd1: begin
                        sck_adc_r     <= 1'b1;
                        cfg_sck_phase <= 2'd2;
                    end
                    default: begin
                        sck_adc_r     <= 1'b0;
                        cfg_shift_reg <= {cfg_shift_reg[22:0], 1'b0};
                        cfg_bit_cnt   <= cfg_bit_cnt + 1'b1;
                        cfg_sck_phase <= 2'd0;
                        if (cfg_bit_cnt == 5'd23) begin
                            CS_ADC    <= 1'b1;
                            acq_state <= CFG_NEXT;
                        end
                    end
                endcase
            end

            CFG_NEXT: begin
                sck_adc_r <= 1'b0;
                SDI_ADC <= 1'b0;
                if (wait_cnt < ADC_CFG_GAP_CYCLES) begin
                    wait_cnt <= wait_cnt + 1'b1;
                end else begin
                    wait_cnt <= 16'd0;
                    case (cfg_cmd_idx)
                        2'd0: begin
                            cfg_cmd_idx   <= 2'd1;
                            cfg_shift_reg <= ADC_CFG_MODES;
                            cfg_bit_cnt   <= 5'd0;
                            cfg_sck_phase <= 1'b0;
                            CS_ADC        <= 1'b0;
                            SDI_ADC       <= ADC_CFG_MODES[23];
                            acq_state     <= CFG_SHIFT;
                        end
                        2'd1: begin
                            cfg_cmd_idx   <= 2'd2;
                            cfg_shift_reg <= ADC_CFG_EXIT;
                            cfg_bit_cnt   <= 5'd0;
                            cfg_sck_phase <= 1'b0;
                            CS_ADC        <= 1'b0;
                            SDI_ADC       <= ADC_CFG_EXIT[23];
                            acq_state     <= CFG_SHIFT;
                        end
                        default: begin
                            cfg_done   <= 1'b1;
                            CS_ADC     <= 1'b1;
                            sck_adc_r    <= 1'b0;
                            SDI_ADC    <= 1'b0;
                            acq_state  <= ACQ_IDLE;
                        end
                    endcase
                end
            end

            // ============================================================
            // CONT_START — init continuous acquisition
            // ============================================================
            CONT_START: begin
                cont_count   <= 16'd0;
                cont_running <= 1'b1;
                cnv_period_cnt <= 16'd0;
                cnv_period_started <= 1'b0;
                actual_cnv_min <= 32'd0;
                actual_cnv_max <= 32'd0;
                cont_mux_presettled <= 1'b0;
                cont_sen_switch_pending <= 1'b0;
                cont_sen_switch_target <= 3'd0;
                vm_mux_presettled <= 1'b0;
                vm_switch_pending <= 1'b0;
                vm_switch_target <= 3'd0;
                if (vm_phase) begin
                    ch_count         <= 3'd0;
                    wait_cnt         <= 16'd0;
                    vm_status_valid        <= 1'b0;
                    vm_status_overrun      <= 1'b0;
                    vm_status_gain_invalid <= vm_status_gain_invalid | slot_status_latched[7];
                    vm_total_samples <= ((reg_vm_sample_count == 16'd0) ? 16'd1 : reg_vm_sample_count) << reg_vm_samples_log2;
                    vm_avg_divisor   <= ((reg_vm_sample_count == 16'd0) ? 16'd1 : reg_vm_sample_count) << reg_vm_samples_log2;
                    acq_state        <= VM_START_WAIT;
                end else begin
                    wait_cnt  <= 16'd0;
                    acq_state <= SEN_START_WAIT;
                end
            end

            // ============================================================
            // VM_START_WAIT / VM_SAMPLE_WAIT / SEN_START_WAIT — window调度
            // ============================================================
            VM_START_WAIT: begin
                if (slot_timer >= reg_vm_start_delay) begin
                    ch_base   <= 3'd4;
                    ch_limit  <= 3'd4;
                    os_limit  <= vm_total_samples;
                    os_shift  <= reg_vm_samples_log2;
                    ch_count  <= 3'd0;
                    wait_cnt  <= 16'd0;
                    acq_state <= ACQ_MUX_SET;
                end
            end

            VM_SAMPLE_WAIT: begin
                if (vm_sample_due) begin
                    wait_cnt  <= 16'd0;
                    acq_state <= ACQ_CNV_HIGH;
                end else begin
                    wait_cnt <= wait_cnt + 1'b1;
                end
            end

            SEN_START_WAIT: begin
                if (slot_timer >= reg_sen_start_delay) begin
                    cont_mode <= 1'b1;
                    ch_base   <= 3'd0;
                    ch_limit  <= 3'd4;
                    ch_count  <= 3'd0;
                    cnv_period_cnt <= 16'd0;
                    cnv_period_started <= 1'b0;
                    wait_cnt  <= 16'd0;
                    acq_state <= ACQ_MUX_SET;
                end else if (slot_timer >= sen_stop_tick) begin
                    slot_status_latched[2] <= 1'b1;
                    slot_done_status[current_coil_id[2:0]] <= slot_status_latched | 8'h04;
                    last_cont_count <= cont_count;
                    slot_last_count[current_coil_id[2:0]] <= cont_count;
                    cont_running    <= 1'b0;
                    cont_mode       <= 1'b0;
                    acq_state       <= ACQ_IDLE;
                end
            end

            // ============================================================
            // MUX_SET — select mux channel, clear accumulators
            // ============================================================
            ACQ_MUX_SET: begin
                if (cont_mode && cont_mux_presettled && (SW8_ADDR == active_mux_target)) begin
                    mux_ch   <= active_mux_target;
                    wait_cnt <= active_mux_settle;
                end else if (vm_phase && vm_mux_presettled && (SW8_ADDR == active_mux_target)) begin
                    mux_ch   <= active_mux_target;
                    wait_cnt <= active_mux_settle;
                end else begin
                    mux_ch   <= active_mux_target;
                    SW8_ADDR <= active_mux_target;
                    wait_cnt <= 16'd0;
                end
                os_count  <= 16'd0;
                accum_a   <= 32'd0;
                accum_b   <= 32'd0;
                cont_dummy_count <= 2'd0;
                cont_mux_presettled <= 1'b0;
                vm_mux_presettled <= 1'b0;
                acq_state <= ACQ_MUX_WAIT;
            end

            // ============================================================
            // MUX_WAIT — wait for mux to settle
            // ============================================================
            ACQ_MUX_WAIT: begin
                if (mux_settle_done && (!fixed_rate_phase || fixed_cnv_due)) begin
                    wait_cnt  <= 16'd0;
                    if (adc_mode_ad4002) begin
                        CS_ADC    <= 1'b1;
                        CNV_ADC   <= 1'b0;
                        SDI_ADC   <= 1'b1;
                        sck_adc_r <= 1'b0;
                        bit_cnt   <= 5'd0;
                        sck_phase <= 1'b0;
                        shift_a   <= 24'd0;
                        shift_b   <= 24'd0;
                        if (fixed_rate_phase) begin
                            if (cnv_period_started) begin
                                if (actual_cnv_min == 32'd0 || cnv_period_sample < actual_cnv_min)
                                    actual_cnv_min <= cnv_period_sample;
                                if (cnv_period_sample > actual_cnv_max)
                                    actual_cnv_max <= cnv_period_sample;
                            end
                            cnv_period_cnt <= 16'd0;
                            cnv_period_started <= 1'b1;
                        end
                        if (cont_mode) begin
                            cont_mux_presettled <= 1'b0;
                            cont_sen_switch_pending <= 1'b1;
                            cont_sen_switch_target <= cont_next_mux_ch;
                        end else if (vm_phase && vm_last_sample_for_channel) begin
                            vm_mux_presettled <= 1'b0;
                            vm_switch_pending <= 1'b1;
                            vm_switch_target <= vm_next_mux_ch;
                        end
                        acq_state <= AD4002_FAST_READ;
                    end else begin
                        acq_state <= ACQ_CNV_HIGH;
                    end
                end else
                    wait_cnt <= wait_cnt + 1'b1;
            end

            // ============================================================
            // CNV_HIGH — assert CNV pulse
            // ============================================================
            ACQ_CNV_HIGH: begin
                CNV_ADC <= 1'b1;
                if (!CNV_ADC && fixed_rate_phase) begin
                    if (cnv_period_started) begin
                        if (actual_cnv_min == 32'd0 || cnv_period_sample < actual_cnv_min)
                            actual_cnv_min <= cnv_period_sample;
                        if (cnv_period_sample > actual_cnv_max)
                            actual_cnv_max <= cnv_period_sample;
                    end
                    cnv_period_cnt <= 16'd0;
                    cnv_period_started <= 1'b1;
                end
                if (wait_cnt >= active_cnv_width - 1'b1) begin
                    CNV_ADC   <= adc_mode_ad4002 ? 1'b1 : 1'b0;
                    wait_cnt  <= 16'd0;
                    if (cont_mode) begin
                        cont_mux_presettled <= 1'b0;
                        cont_sen_switch_pending <= 1'b1;
                        cont_sen_switch_target <= cont_next_mux_ch;
                    end else if (vm_phase && vm_last_sample_for_channel) begin
                        vm_mux_presettled <= 1'b0;
                        vm_switch_pending <= 1'b1;
                        vm_switch_target <= vm_next_mux_ch;
                    end
                    acq_state <= ACQ_CNV_WAIT;
                end else
                    wait_cnt <= wait_cnt + 1'b1;
            end

            // ============================================================
            // CNV_WAIT — wait for conversion to complete
            // 连续模式在 CNV 下降后延迟 2clk 切下一路 SEN，读数仍等 BUSY 低。
            // ============================================================
            ACQ_CNV_WAIT: begin
                if (adc_mode_ad4002) begin
                    CNV_ADC <= 1'b1;
                    CS_ADC  <= 1'b1;
                    sck_adc_r <= 1'b0;
                    SDI_ADC <= 1'b1;
                end
                if (cont_mode && cont_sen_switch_pending && wait_cnt >= 16'd1) begin
                    mux_ch <= cont_sen_switch_target;
                    SW8_ADDR <= cont_sen_switch_target;
                    cont_mux_presettled <= 1'b1;
                    cont_sen_switch_pending <= 1'b0;
                end
                if (vm_phase && vm_switch_pending && wait_cnt >= 16'd1) begin
                    mux_ch <= vm_switch_target;
                    SW8_ADDR <= vm_switch_target;
                    vm_mux_presettled <= 1'b1;
                    vm_switch_pending <= 1'b0;
                end
                if (cnv_wait_done) begin
                    CS_ADC    <= adc_mode_ad4002 ? 1'b1 : 1'b0;
                    bit_cnt   <= 5'd0;
                    sck_phase <= 1'b0;
                    shift_a   <= 24'd0;
                    shift_b   <= 24'd0;
                    wait_cnt  <= 16'd0;
                    if (adc_mode_ad4002)
                        SDI_ADC <= 1'b0;
                    acq_state <= ACQ_READ_SETUP;
                end else
                    wait_cnt <= wait_cnt + 1'b1;
            end

            ACQ_READ_SETUP: begin
                if (wait_cnt >= ADC_CS_SETUP_CYCLES) begin
                    wait_cnt  <= 16'd0;
                    ad4002_fast_read_en <= 1'b0;
                    acq_state <= ACQ_READ;
                end else begin
                    wait_cnt <= wait_cnt + 1'b1;
                end
            end

            AD4002_FAST_READ: begin
                CS_ADC <= 1'b1;
                ad4002_fast_read_en <= 1'b0;

                if (cont_mode && cont_sen_switch_pending && wait_cnt >= 16'd1) begin
                    mux_ch <= cont_sen_switch_target;
                    SW8_ADDR <= cont_sen_switch_target;
                    cont_mux_presettled <= 1'b1;
                    cont_sen_switch_pending <= 1'b0;
                end
                if (vm_phase && vm_switch_pending && wait_cnt >= 16'd1) begin
                    mux_ch <= vm_switch_target;
                    SW8_ADDR <= vm_switch_target;
                    vm_mux_presettled <= 1'b1;
                    vm_switch_pending <= 1'b0;
                end

                if (wait_cnt == 16'd0) begin
                    CNV_ADC <= 1'b1;
                    sck_adc_r <= 1'b0;
                    SDI_ADC <= 1'b1;
                    bit_cnt <= 5'd0;
                    shift_a <= 24'd0;
                    shift_b <= 24'd0;
                end else if (wait_cnt == AD4002_FAST_READ_START - 16'd1) begin
                    SDI_ADC <= 1'b0;
                end else if (ad4002_fast_sample_edge) begin
                    sck_adc_r <= 1'b1;
                    shift_a <= {shift_a[22:0], A_SDO0};
                    shift_b <= {shift_b[22:0], B_SDO0};
                    bit_cnt <= bit_cnt + 1'b1;
                end else if (ad4002_fast_sck_low_edge) begin
                    sck_adc_r <= 1'b0;
                end else if (wait_cnt == AD4002_FAST_READ_LAST + 16'd2) begin
                    sck_adc_r <= 1'b0;
                    SDI_ADC <= 1'b1;
                end else if (wait_cnt == AD4002_FAST_CNV_LOW_AT) begin
                    CNV_ADC <= 1'b0;
                end

                if (wait_cnt >= AD4002_FAST_CYCLE_CYCLES - 16'd1) begin
                    wait_cnt <= 16'd0;
                    bit_cnt <= 5'd18;
                    CS_ADC <= 1'b1;
                    CNV_ADC <= 1'b0;
                    sck_adc_r <= 1'b0;
                    SDI_ADC <= 1'b1;
                    acq_state <= ACQ_STORE;
                end else begin
                    wait_cnt <= wait_cnt + 1'b1;
                end
            end

            // ============================================================
            // READ — 4-lane SPI read (6 SCLK cycles)
            // ============================================================
            ACQ_READ: begin
                if (bit_cnt < read_bit_limit) begin
                    if (!sck_phase) begin
                        sck_adc_r <= 1'b1;
                        sck_phase <= 1'b1;
                    end else begin
                        if (adc_mode_ad4002) begin
                            shift_a <= {shift_a[22:0], A_SDO0};
                            shift_b <= {shift_b[22:0], B_SDO0};
                        end else begin
                            case (reg_sdo_mode)
                                2'd1: begin
                                    shift_a <= {shift_a[19:0], A_SDO3, A_SDO2, A_SDO1, A_SDO0};
                                    shift_b <= {shift_b[19:0], B_SDO3, B_SDO2, B_SDO1, B_SDO0};
                                end
                                2'd2: begin
                                    shift_a <= {shift_a[22:0], A_SDO0};
                                    shift_b <= {shift_b[22:0], B_SDO0};
                                end
                                default: begin
                                    shift_a <= {shift_a[19:0], A_SDO0, A_SDO1, A_SDO2, A_SDO3};
                                    shift_b <= {shift_b[19:0], B_SDO0, B_SDO1, B_SDO2, B_SDO3};
                                end
                            endcase
                        end
                        sck_adc_r <= 1'b0;
                        bit_cnt   <= bit_cnt + 1'b1;
                        sck_phase <= 1'b0;
                    end
                end else begin
                    CS_ADC    <= 1'b1;
                    sck_adc_r <= 1'b0;
                    if (adc_mode_ad4002) begin
                        CNV_ADC <= 1'b0;
                        SDI_ADC <= 1'b1;
                    end
                    acq_state <= ACQ_STORE;
                end
            end

            // ============================================================
            // STORE — branch: continuous (direct) vs legacy (accumulate)
            // ============================================================
            ACQ_STORE: begin
                sample_cnt <= sample_cnt + 1'b1;
                if (cont_mode) begin
                    if (cont_dummy_count != 2'd0) begin
                        cont_dummy_count <= cont_dummy_count - 1'b1;
                        wait_cnt <= 16'd0;
                        acq_state <= cont_cnv_due ? ACQ_CNV_HIGH : CONT_CNV_WAIT;
                    end else begin
                        // 连续模式直接保存，不做过采样
                        adc1_sen[active_sample_index] <= adc_mode_ad4002 ? adc_correct_code(ad4002_raw18_to_ad4030_code(shift_a[17:0])) : adc_correct_code(shift_a);
                        adc2_sen[active_sample_index] <= adc_mode_ad4002 ? adc_correct_code(ad4002_raw18_to_ad4030_code(shift_b[17:0])) : adc_correct_code(shift_b);
                        if (((ch_count + 3'd1) < ch_limit) && cont_mux_presettled && (SW8_ADDR == cont_next_mux_ch)) begin
                            ch_count <= ch_count + 1'b1;
                            mux_ch <= cont_next_mux_ch;
                            wait_cnt <= active_mux_settle;
                            os_count <= 16'd0;
                            accum_a <= 32'd0;
                            accum_b <= 32'd0;
                            cont_dummy_count <= 2'd0;
                            cont_mux_presettled <= 1'b0;
                            acq_state <= ACQ_MUX_WAIT;
                        end else begin
                            ch_count  <= ch_count + 1'b1;
                            acq_state <= ACQ_NEXT_CH;
                        end
                    end
                end else if (vm_phase && fixed_rate_phase && (vm_total_samples == 16'd1)) begin
                    adc1_vm[ch_count] <= adc_correct_code(shift_a);
                    adc2_vm[ch_count] <= adc_correct_code(shift_b);
                    if (gain_transition_active)
                        vm_status_gain_invalid <= 1'b1;
                    if (((ch_count + 3'd1) < ch_limit) && vm_mux_presettled && (SW8_ADDR == vm_next_mux_ch)) begin
                        ch_count <= ch_count + 1'b1;
                        mux_ch <= vm_next_mux_ch;
                        wait_cnt <= fixed_cnv_due ? 16'd0 : active_mux_settle;
                        os_count <= 16'd0;
                        accum_a <= 32'd0;
                        accum_b <= 32'd0;
                        vm_mux_presettled <= 1'b0;
                        acq_state <= fixed_cnv_due ? ACQ_CNV_HIGH : ACQ_MUX_WAIT;
                    end else begin
                        ch_count <= ch_count + 1'b1;
                        acq_state <= ACQ_NEXT_CH;
                    end
                end else begin
                    accum_a  <= accum_a + {8'd0, shift_a};
                    accum_b  <= accum_b + {8'd0, shift_b};
                    os_count <= os_count + 1'b1;
                    acq_state <= ACQ_NEXT_OS;
                end
            end

            // ============================================================
            // NEXT_OS — legacy: more oversamples or average?
            // ============================================================
            ACQ_NEXT_OS: begin
                if (os_count < os_limit) begin
                    wait_cnt <= 16'd0;
                    if (vm_phase)
                        acq_state <= VM_SAMPLE_WAIT;
                    else
                        acq_state <= ACQ_CNV_HIGH;
                end else begin
                    acq_state <= ACQ_AVG_STORE;
                end
            end

            // ============================================================
            // AVG_STORE — legacy: average and store
            // ============================================================
            ACQ_AVG_STORE: begin
                if (vm_phase) begin
                    if (reg_vm_sample_count == 16'd1) begin
                        adc1_vm[ch_count] <= adc_correct_code(accum_a[23+os_shift -: 24]);
                        adc2_vm[ch_count] <= adc_correct_code(accum_b[23+os_shift -: 24]);
                        if (gain_transition_active)
                            vm_status_gain_invalid <= 1'b1;
                        ch_count  <= ch_count + 1'b1;
                        acq_state <= ACQ_NEXT_CH;
                    end else begin
                        vm_div_rem_a  <= 32'd0;
                        vm_div_rem_b  <= 32'd0;
                        vm_div_quot_a <= 24'd0;
                        vm_div_quot_b <= 24'd0;
                        vm_div_bit    <= 5'd31;
                        acq_state     <= VM_DIV_STEP;
                    end
                end else begin
                    adc1_sen[active_sample_index] <= adc_mode_ad4002 ?
                                          adc_correct_code(ad4002_raw18_to_ad4030_code(accum_a[17+os_shift -: 18])) :
                                          adc_correct_code(accum_a[23+os_shift -: 24]);
                    adc2_sen[active_sample_index] <= adc_mode_ad4002 ?
                                          adc_correct_code(ad4002_raw18_to_ad4030_code(accum_b[17+os_shift -: 18])) :
                                          adc_correct_code(accum_b[23+os_shift -: 24]);
                    ch_count  <= ch_count + 1'b1;
                    acq_state <= ACQ_NEXT_CH;
                end
            end

            // ============================================================
            // NEXT_CH — next channel or phase transition
            // ============================================================
            VM_DIV_STEP: begin
                if (vm_avg_divisor == 16'd0) begin
                    vm_div_quot_a <= accum_a[23:0];
                    vm_div_quot_b <= accum_b[23:0];
                    acq_state <= VM_DIV_STORE;
                end else begin
                    vm_div_rem_a <= {vm_div_rem_a[30:0], accum_a[vm_div_bit]};
                    vm_div_rem_b <= {vm_div_rem_b[30:0], accum_b[vm_div_bit]};
                    if ({vm_div_rem_a[30:0], accum_a[vm_div_bit]} >= {16'd0, vm_avg_divisor}) begin
                        vm_div_rem_a <= {vm_div_rem_a[30:0], accum_a[vm_div_bit]} - {16'd0, vm_avg_divisor};
                        if (vm_div_bit < 5'd24)
                            vm_div_quot_a[vm_div_bit] <= 1'b1;
                    end
                    if ({vm_div_rem_b[30:0], accum_b[vm_div_bit]} >= {16'd0, vm_avg_divisor}) begin
                        vm_div_rem_b <= {vm_div_rem_b[30:0], accum_b[vm_div_bit]} - {16'd0, vm_avg_divisor};
                        if (vm_div_bit < 5'd24)
                            vm_div_quot_b[vm_div_bit] <= 1'b1;
                    end
                    if (vm_div_bit == 5'd0)
                        acq_state <= VM_DIV_STORE;
                    else
                        vm_div_bit <= vm_div_bit - 1'b1;
                end
            end

            VM_DIV_STORE: begin
                adc1_vm[ch_count] <= adc_correct_code(vm_div_quot_a);
                adc2_vm[ch_count] <= adc_correct_code(vm_div_quot_b);
                if (gain_transition_active)
                    vm_status_gain_invalid <= 1'b1;
                ch_count  <= ch_count + 1'b1;
                acq_state <= ACQ_NEXT_CH;
            end

            ACQ_NEXT_CH: begin
                if (ch_count < ch_limit) begin
                    acq_state <= ACQ_MUX_SET;
                end else if (vm_phase) begin
                    // VM done → switch to SEN
                    vm_phase <= 1'b0;
                    if (reg_cont_enable) begin
                        slot_status_latched[0] <= 1'b1;
                        vm_status_valid <= 1'b1;
                        ch_base   <= 3'd0;
                        ch_limit  <= 3'd4;
                        ch_count  <= 3'd0;
                        mux_ch    <= 3'd0;
                        SW8_ADDR  <= 3'd0;
                        cont_mux_presettled <= 1'b1;
                        cont_sen_switch_pending <= 1'b0;
                        cont_sen_switch_target <= 3'd0;
                        vm_mux_presettled <= 1'b0;
                        vm_switch_pending <= 1'b0;
                        vm_switch_target <= 3'd0;
                        wait_cnt  <= 16'd0;
                        acq_state <= SEN_START_WAIT;
                    end else begin
                        // Legacy: SEN single-shot with oversampling
                        ch_base   <= 3'd0;
                        ch_limit  <= 3'd4;
                        ch_count  <= 3'd0;
                        os_limit  <= (16'd1 << reg_oversample_log2);
                        os_shift  <= reg_oversample_log2;
                        acq_state <= ACQ_MUX_SET;
                    end
                end else if (cont_mode) begin
                    if (frame_fifo_push_accept) begin
                        frame_fifo_wr_ptr <= frame_fifo_wr_ptr + 1'b1;
                    end else begin
                        frame_drop_count <= frame_drop_count + 1'b1;
                        slot_status_latched[4] <= 1'b1;
                    end

                    data_valid_pulse <= 1'b1;
                    data_coil_id     <= current_coil_id;
                    if (!ch4_stats_valid) begin
                        ch4_sen1_min <= adc2_sen[2];
                        ch4_sen1_max <= adc2_sen[2];
                        ch4_sen2_min <= adc2_sen[3];
                        ch4_sen2_max <= adc2_sen[3];
                        ch4_stats_valid <= 1'b1;
                    end else begin
                        if (ch4_sen1_signed < ch4_sen1_min_signed)
                            ch4_sen1_min <= adc2_sen[2];
                        if (ch4_sen1_signed > ch4_sen1_max_signed)
                            ch4_sen1_max <= adc2_sen[2];
                        if (ch4_sen2_signed < ch4_sen2_min_signed)
                            ch4_sen2_min <= adc2_sen[3];
                        if (ch4_sen2_signed > ch4_sen2_max_signed)
                            ch4_sen2_max <= adc2_sen[3];
                    end
                    if (adc2_sen[2][23])
                        ch4_sen1_neg_count <= ch4_sen1_neg_count + 1'b1;
                    if (adc2_sen[3][23])
                        ch4_sen2_neg_count <= ch4_sen2_neg_count + 1'b1;
                    cont_count <= cont_count + 1'b1;
                    interval_cnt <= 16'd0;
                    if (close_slot_now) begin
                        slot_status_latched[5] <= 1'b1;
                        last_cont_count <= cont_count + 1'b1;
                        slot_last_count[current_coil_id[2:0]] <= cont_count + 1'b1;
                        acq_state <= CONT_WAIT;
                    end else begin
                        ch_count <= 3'd0;
                        mux_ch <= ch_base;
                        SW8_ADDR <= ch_base;
                        wait_cnt <= active_mux_settle;
                        os_count <= 16'd0;
                        accum_a <= 32'd0;
                        accum_b <= 32'd0;
                        cont_dummy_count <= 2'd0;
                        cont_mux_presettled <= 1'b0;
                        acq_state <= ACQ_MUX_WAIT;
                    end
                end else begin
                    acq_state <= ACQ_DONE_LEGACY;
                end
            end

            // ============================================================
            // DONE_LEGACY — single-shot complete
            // ============================================================
            ACQ_DONE_LEGACY: begin
                data_valid_pulse <= 1'b1;
                data_coil_id     <= current_coil_id;
                acq_state        <= ACQ_IDLE;
            end

            // ============================================================
            // CONT_STREAM — push 8 values to AXI-Stream
            // ============================================================
            CONT_STREAM: begin
                if (axis_tvalid_r && !M_AXIS_TREADY && axis_stall_count < 8'd32) begin
                    axis_stall_count <= axis_stall_count + 1'b1;
                end else if (axis_tvalid_r && !M_AXIS_TREADY) begin
                    slot_status_latched[4] <= 1'b1;
                    axis_tvalid_r <= 1'b0;
                    axis_tlast_r  <= 1'b0;
                    stream_idx <= 3'd0;
                    interval_cnt <= 16'd0;
                    acq_state <= CONT_WAIT;
                end else if (!axis_tvalid_r || M_AXIS_TREADY) begin
                    axis_stall_count <= 8'd0;
                    case (stream_idx)
                        3'd0: axis_tdata_r <= {8'd0, adc1_sen[0]};
                        3'd1: axis_tdata_r <= {8'd0, adc1_sen[1]};
                        3'd2: axis_tdata_r <= {8'd0, adc1_sen[2]};
                        3'd3: axis_tdata_r <= {8'd0, adc1_sen[3]};
                        3'd4: axis_tdata_r <= {8'd0, adc2_sen[0]};
                        3'd5: axis_tdata_r <= {8'd0, adc2_sen[1]};
                        3'd6: axis_tdata_r <= {8'd0, adc2_sen[2]};
                        3'd7: axis_tdata_r <= {8'd0, adc2_sen[3]};
                    endcase
                    axis_tvalid_r <= 1'b1;
                    axis_tlast_r  <= (stream_idx == 3'd7) && close_slot_now;

                    if (stream_idx == 3'd7) begin
                        stream_idx       <= 3'd0;
                        data_valid_pulse <= 1'b1;
                        data_coil_id     <= current_coil_id;
                        if (!ch4_stats_valid) begin
                            ch4_sen1_min <= adc2_sen[2];
                            ch4_sen1_max <= adc2_sen[2];
                            ch4_sen2_min <= adc2_sen[3];
                            ch4_sen2_max <= adc2_sen[3];
                            ch4_stats_valid <= 1'b1;
                        end else begin
                            if (ch4_sen1_signed < ch4_sen1_min_signed)
                                ch4_sen1_min <= adc2_sen[2];
                            if (ch4_sen1_signed > ch4_sen1_max_signed)
                                ch4_sen1_max <= adc2_sen[2];
                            if (ch4_sen2_signed < ch4_sen2_min_signed)
                                ch4_sen2_min <= adc2_sen[3];
                            if (ch4_sen2_signed > ch4_sen2_max_signed)
                                ch4_sen2_max <= adc2_sen[3];
                        end
                        if (adc2_sen[2][23])
                            ch4_sen1_neg_count <= ch4_sen1_neg_count + 1'b1;
                        if (adc2_sen[3][23])
                            ch4_sen2_neg_count <= ch4_sen2_neg_count + 1'b1;
                        cont_count       <= cont_count + 1'b1;
                        if (close_slot_now) begin
                            slot_status_latched[5] <= 1'b1;
                            last_cont_count <= cont_count + 1'b1;
                            slot_last_count[current_coil_id[2:0]] <= cont_count + 1'b1;
                        end
                        interval_cnt     <= 16'd0;
                        acq_state        <= CONT_WAIT;
                    end else begin
                        stream_idx <= stream_idx + 1'b1;
                    end
                end
            end

            CONT_CNV_WAIT: begin
                CS_ADC  <= 1'b1;
                CNV_ADC <= 1'b0;
                sck_adc_r <= 1'b0;
                if (cont_cnv_due)
                    acq_state <= ACQ_CNV_HIGH;
            end

            // ============================================================
            // CONT_WAIT — wait for interval timer
            // ============================================================
            CONT_WAIT: begin
                if (interval_cnt == 16'd0) begin
                    acq_state <= CONT_CHECK;
                end else begin
                    interval_cnt <= interval_cnt - 1'b1;
                end
            end

            // ============================================================
            // CONT_CHECK — continue or stop?
            // ============================================================
            CONT_CHECK: begin
                if ((expected_rounds_latched != 16'd0 && cont_count >= expected_rounds_latched) ||
                    slot_time_done ||
                    ((expected_rounds_latched == 16'd0) && (slot_timer >= sen_stop_tick))) begin
                    if (slot_round_short_now)
                        slot_status_latched[2] <= 1'b1;
                    slot_done_status[current_coil_id[2:0]] <= slot_done_status_next;
                    last_cont_count <= cont_count;
                    slot_last_count[current_coil_id[2:0]] <= cont_count;
                    if (pending_slot_request) begin
                        current_coil_id <= pending_slot_coil;
                        trig_cnt <= trig_cnt + (new_trigger ? 1'b1 : 1'b0);
                        trigger_pending <= 1'b0;
                        slot_timer <= 32'd0;
                        expected_rounds_latched <= reg_cont_limit;
                        slot_status_latched <= slot_start_status;
                        gain_transition_pending <= 1'b0;
                        ch4_sen1_min <= 24'd0;
                        ch4_sen1_max <= 24'd0;
                        ch4_sen2_min <= 24'd0;
                        ch4_sen2_max <= 24'd0;
                        ch4_sen1_neg_count <= 32'd0;
                        ch4_sen2_neg_count <= 32'd0;
                        ch4_stats_valid <= 1'b0;
                        vm_phase <= reg_vm_enable && adc_mode_ad4030 && (pending_slot_coil == 8'd0);
                        cont_running <= 1'b1;
                        cont_mode <= 1'b0;
                        acq_state <= CONT_START;
                    end else if (expected_rounds_latched == 16'd0) begin
                        slot_timer <= 32'd0;
                        expected_rounds_latched <= reg_cont_limit;
                        ch4_sen1_min <= 24'd0;
                        ch4_sen1_max <= 24'd0;
                        ch4_sen2_min <= 24'd0;
                        ch4_sen2_max <= 24'd0;
                        ch4_sen1_neg_count <= 32'd0;
                        ch4_sen2_neg_count <= 32'd0;
                        ch4_stats_valid <= 1'b0;
                        vm_phase <= reg_vm_enable && adc_mode_ad4030 && (current_coil_id == 8'd0);
                        cont_running <= 1'b1;
                        cont_mode <= 1'b0;
                        acq_state <= CONT_START;
                    end else begin
                        cont_running <= 1'b0;
                        cont_mode    <= 1'b0;
                        acq_state    <= ACQ_IDLE;
                    end
                end else begin
                    ch_count  <= 3'd0;
                    acq_state <= ACQ_MUX_SET;
                end
            end

            default: acq_state <= ACQ_IDLE;
                endcase

                if (ctrl_clear_pulse) begin
                    axis_stall_count <= 8'd0;
                    axis_stall_max <= 8'd0;
                    frame_drop_count <= 32'd0;
                end

                if (adc_probe_restart_pulse) begin
                    adc_detected_type <= ADC_TYPE_UNKNOWN;
                    adc_probe_busy <= 1'b0;
                    adc_probe_done <= 1'b0;
                    ad4030_id_ok <= 1'b0;
                    ad4002_candidate <= 1'b0;
                    ad4002_cfg_ok <= 1'b0;
                    adc_open_input <= 1'b0;
                    adc_mode_err <= 32'd0;
                    ad4002_cfg_phase <= 1'b0;
                    ad4002_cfg_rx_a <= 16'd0;
                    ad4002_cfg_rx_b <= 16'd0;
                    ad4002_cfg_readback_a <= 8'd0;
                    ad4002_cfg_readback_b <= 8'd0;
                    cfg_done <= 1'b0;
                    CS_ADC <= 1'b1;
                    sck_adc_r <= 1'b0;
                    SDI_ADC <= 1'b0;
                    acq_state <= ACQ_IDLE;
                end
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
        if (!rst_n) begin aw_ready<=0; w_ready<=0; b_valid<=0; aw_addr_lat<=0; end
        else begin
            if (!aw_ready && S_AXI_AWVALID && S_AXI_WVALID) begin aw_ready<=1; aw_addr_lat<=S_AXI_AWADDR; end else aw_ready<=0;
            if (!w_ready && S_AXI_WVALID && S_AXI_AWVALID) w_ready<=1; else w_ready<=0;
            if (aw_ready && w_ready && S_AXI_AWVALID && S_AXI_WVALID && !b_valid) b_valid<=1;
            else if (b_valid && S_AXI_BREADY) b_valid<=0;
        end
    end

    wire wr_en = aw_ready && S_AXI_AWVALID && w_ready && S_AXI_WVALID;
    assign ctrl_clear_pulse = wr_en && (aw_addr_lat[C_S_AXI_ADDR_WIDTH-1:2] == 6'd0) && S_AXI_WDATA[1];
    assign adc_probe_restart_pulse = wr_en && (aw_addr_lat[C_S_AXI_ADDR_WIDTH-1:2] == 7'd96) && S_AXI_WDATA[2];
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            reg_enable          <= 1'b0;
            reg_mux_settle      <= 16'd200;
            reg_cnv_width       <= 8'd2;
            reg_vm_enable       <= 1'b0;
            reg_vm_samples_log2 <= 4'd4;
            reg_oversample_log2 <= 4'd2;
            // 连续采集默认值
            reg_cont_enable     <= 1'b0;
            reg_cont_interval   <= 16'd50;
            reg_cont_limit      <= 16'd0;
            reg_mux_settle_fast <= 16'd20;
            reg_vm_start_delay     <= 32'd0;
            reg_vm_sample_interval <= 16'd50;
            reg_vm_sample_count    <= 16'd1;
            reg_vm_mux_settle      <= 16'd200;
            reg_sen_start_delay    <= 32'd0;
            reg_sen_stop_margin    <= 32'd0;
            reg_slot_ticks         <= 32'd312500;
            reg_sdo_mode        <= 2'd0;
            adc_force_en        <= 1'b0;
            adc_force_type      <= 1'b0;
            slot_status_w1c_pulse  <= 1'b0;
            slot_status_w1c_mask   <= 8'd0;
        end else begin
            slot_status_w1c_pulse <= 1'b0;
            if (wr_en) begin
                case (aw_addr_lat[C_S_AXI_ADDR_WIDTH-1:2])
                6'd0: reg_enable          <= S_AXI_WDATA[0];
                6'd2: reg_mux_settle      <= S_AXI_WDATA[15:0];
                6'd3: reg_cnv_width       <= S_AXI_WDATA[7:0];
                6'd4: begin reg_vm_enable <= S_AXI_WDATA[0]; reg_vm_samples_log2 <= S_AXI_WDATA[7:4]; end
                6'd5: reg_oversample_log2 <= S_AXI_WDATA[3:0];
                // 0x68 CONT_CTRL
                6'd26: reg_cont_enable    <= S_AXI_WDATA[0];
                // 0x6C CONT_INTERVAL
                6'd27: reg_cont_interval  <= S_AXI_WDATA[15:0];
                // 0x74 CONT_LIMIT
                6'd29: reg_cont_limit     <= S_AXI_WDATA[15:0];
                    // 0x78 MUX_SETTLE_FAST
                    6'd30: reg_mux_settle_fast <= S_AXI_WDATA[15:0];
                    // 0x80 DBG_CTRL
                    6'd32: reg_sdo_mode <= S_AXI_WDATA[1:0];
                    // 0x90 VM_START_DELAY
                    6'd36: reg_vm_start_delay     <= S_AXI_WDATA;
                    // 0x94 VM_SAMPLE_INTERVAL
                    6'd37: reg_vm_sample_interval <= S_AXI_WDATA[15:0];
                    // 0x98 VM_SAMPLE_COUNT
                    6'd38: reg_vm_sample_count    <= S_AXI_WDATA[15:0];
                    // 0x9C VM_MUX_SETTLE
                    6'd39: reg_vm_mux_settle      <= S_AXI_WDATA[15:0];
                    // 0xA0 SEN_START_DELAY
                    6'd40: reg_sen_start_delay    <= S_AXI_WDATA;
                    // 0xA4 SEN_STOP_MARGIN
                    6'd41: reg_sen_stop_margin    <= S_AXI_WDATA;
                    // 0xA8 SLOT_TICKS
                    6'd42: reg_slot_ticks         <= S_AXI_WDATA;
                    // 0xAC SLOT_STATUS lower latched bits W1C；cfg_done为动态只读位
                    6'd43: begin
                        slot_status_w1c_pulse <= 1'b1;
                        slot_status_w1c_mask  <= S_AXI_WDATA[7:0];
                    end
                    // 0x180 ADC_MODE_CTRL
                    7'd96: begin
                        adc_force_en   <= S_AXI_WDATA[0];
                        adc_force_type <= S_AXI_WDATA[1];
                    end
                    default: ;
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
        if (!rst_n) begin ar_ready<=0; r_valid<=0; ar_addr_lat<=0; r_data<=0; end
        else begin
            if (!ar_ready && S_AXI_ARVALID) begin ar_ready<=1; ar_addr_lat<=S_AXI_ARADDR; end else ar_ready<=0;
            if (ar_ready && S_AXI_ARVALID && !r_valid) begin
                r_valid <= 1;
                case (ar_addr_lat[C_S_AXI_ADDR_WIDTH-1:2])
                    6'd0:  r_data <= {31'd0, reg_enable};
                    6'd1:  r_data <= {24'd0, mux_ch[2:0], busy, 3'd0, busy};
                    6'd2:  r_data <= {16'd0, reg_mux_settle};
                    6'd3:  r_data <= {24'd0, reg_cnv_width};
                    6'd4:  r_data <= {24'd0, reg_vm_samples_log2, 3'd0, reg_vm_enable};
                    6'd5:  r_data <= {28'd0, reg_oversample_log2};
                    6'd6:  r_data <= sample_cnt;
                    6'd7:  r_data <= {24'd0, current_coil_id};
                    // 0x20-0x2C: ADC1 SEN
                    6'd8:  r_data <= {8'd0, adc1_sen[0]};
                    6'd9:  r_data <= {8'd0, adc1_sen[1]};
                    6'd10: r_data <= {8'd0, adc1_sen[2]};
                    6'd11: r_data <= {8'd0, adc1_sen[3]};
                    // 0x30-0x3C: ADC2 SEN
                    6'd12: r_data <= {8'd0, adc2_sen[0]};
                    6'd13: r_data <= {8'd0, adc2_sen[1]};
                    6'd14: r_data <= {8'd0, adc2_sen[2]};
                    6'd15: r_data <= {8'd0, adc2_sen[3]};
                    // 0x40-0x4C: ADC1 VM
                    6'd16: r_data <= {8'd0, adc1_vm[0]};
                    6'd17: r_data <= {8'd0, adc1_vm[1]};
                    6'd18: r_data <= {8'd0, adc1_vm[2]};
                    6'd19: r_data <= {8'd0, adc1_vm[3]};
                    // 0x50-0x5C: ADC2 VM
                    6'd20: r_data <= {8'd0, adc2_vm[0]};
                    6'd21: r_data <= {8'd0, adc2_vm[1]};
                    6'd22: r_data <= {8'd0, adc2_vm[2]};
                    6'd23: r_data <= {8'd0, adc2_vm[3]};
                    6'd24: r_data <= trig_cnt;
                    // 0x68 CONT_CTRL
                    6'd26: r_data <= {30'd0, cont_running, reg_cont_enable};
                    // 0x6C CONT_INTERVAL
                    6'd27: r_data <= {16'd0, reg_cont_interval};
                    // 0x70 CONT_COUNT
                    6'd28: r_data <= {16'd0, cont_count};
                    // 0x74 CONT_LIMIT
                    6'd29: r_data <= {16'd0, reg_cont_limit};
                    // 0x78 MUX_SETTLE_FAST
                    6'd30: r_data <= {16'd0, reg_mux_settle_fast};
                    // 0x7C LAST_CONT_COUNT
                    6'd31: r_data <= {16'd0, last_cont_count};
                    // 0x80 DBG_CTRL
                    6'd32: r_data <= {30'd0, reg_sdo_mode};
                    // 0x84 DBG_STATUS
                    // [4:0]acq_state [9:5]bit_cnt [12:10]mux_ch
                    // [13]A_BUSY [14]B_BUSY [15]cont_mode [16]cont_running
                    // [17]vm_phase [19:18]cfg_sck_phase [24:20]cfg_bit_cnt
                    // [26:25]cfg_cmd_idx [27]cfg_done [29:28]sdo_mode
                    6'd33: r_data <= {2'd0,
                                      reg_sdo_mode,
                                      cfg_done,
                                      cfg_cmd_idx,
                                      cfg_bit_cnt,
                                      cfg_sck_phase,
                                      vm_phase,
                                      cont_running,
                                      cont_mode,
                                      B_BUSY_SCKOUT,
                                      A_BUSY_SCKOUT,
                                      mux_ch,
                                      bit_cnt,
                                      acq_state};
                    // 0x88 DBG_SHIFT_A
                    6'd34: r_data <= {8'd0, shift_a};
                    // 0x8C DBG_SHIFT_B
                    6'd35: r_data <= {8'd0, shift_b};
                    // 0x90 VM_START_DELAY
                    6'd36: r_data <= reg_vm_start_delay;
                    // 0x94 VM_SAMPLE_INTERVAL
                    6'd37: r_data <= {16'd0, reg_vm_sample_interval};
                    // 0x98 VM_SAMPLE_COUNT
                    6'd38: r_data <= {16'd0, reg_vm_sample_count};
                    // 0x9C VM_MUX_SETTLE
                    6'd39: r_data <= {16'd0, reg_vm_mux_settle};
                    // 0xA0 SEN_START_DELAY
                    6'd40: r_data <= reg_sen_start_delay;
                    // 0xA4 SEN_STOP_MARGIN
                    6'd41: r_data <= reg_sen_stop_margin;
                    // 0xA8 SLOT_TICKS
                    6'd42: r_data <= reg_slot_ticks;
                    // 0xAC SLOT_STATUS
                    6'd43: r_data <= {23'd0, cfg_done, slot_status_latched};
                    // 0xB0 EXPECTED_ROUNDS
                    6'd44: r_data <= {16'd0, expected_rounds_latched};
                    // 0xB4-0xD0: 每个slot最终round数
                    6'd45: r_data <= {16'd0, slot_last_count[0]};
                    6'd46: r_data <= {16'd0, slot_last_count[1]};
                    6'd47: r_data <= {16'd0, slot_last_count[2]};
                    6'd48: r_data <= {16'd0, slot_last_count[3]};
                    6'd49: r_data <= {16'd0, slot_last_count[4]};
                    6'd50: r_data <= {16'd0, slot_last_count[5]};
                    6'd51: r_data <= {16'd0, slot_last_count[6]};
                    6'd52: r_data <= {16'd0, slot_last_count[7]};
                    6'd53: r_data <= {8'd0, ch4_sen1_min};
                    6'd54: r_data <= {8'd0, ch4_sen1_max};
                    6'd55: r_data <= ch4_sen1_neg_count;
                    6'd56: r_data <= {8'd0, ch4_sen2_min};
                    6'd57: r_data <= {8'd0, ch4_sen2_max};
                    6'd58: r_data <= ch4_sen2_neg_count;
                    // 0xEC AD4030_ACTUAL_CNV_MIN
                    6'd59: r_data <= actual_cnv_min;
                    // 0xF0 AD4030_ACTUAL_CNV_MAX
                    6'd60: r_data <= actual_cnv_max;
                    // 0xF4 CNV_MISSED_CNT
                    6'd61: r_data <= cnv_missed_count;
                    // 0xF8 FRAME_DROP_CNT
                    6'd62: r_data <= frame_drop_count;
                    // 0xFC AXIS_STALL_MAX
                    6'd63: r_data <= {24'd0, axis_stall_max};
                    // 0x100 VM_STATUS
                    7'd64: r_data <= {29'd0, vm_status_gain_invalid, vm_status_overrun, vm_status_valid};
                    // 0x104-0x110 VM_DATA0..3: ADC1 S5..S8
                    7'd65: r_data <= {8'd0, adc1_vm[0]};
                    7'd66: r_data <= {8'd0, adc1_vm[1]};
                    7'd67: r_data <= {8'd0, adc1_vm[2]};
                    7'd68: r_data <= {8'd0, adc1_vm[3]};
                    // 0x114-0x120 VM_DATA4..7: ADC2 S5..S8
                    7'd69: r_data <= {8'd0, adc2_vm[0]};
                    7'd70: r_data <= {8'd0, adc2_vm[1]};
                    7'd71: r_data <= {8'd0, adc2_vm[2]};
                    7'd72: r_data <= {8'd0, adc2_vm[3]};
                    // 0x124-0x140: 每个slot完成时锁存的低8位状态
                    7'd73: r_data <= {24'd0, slot_done_status[0]};
                    7'd74: r_data <= {24'd0, slot_done_status[1]};
                    7'd75: r_data <= {24'd0, slot_done_status[2]};
                    7'd76: r_data <= {24'd0, slot_done_status[3]};
                    7'd77: r_data <= {24'd0, slot_done_status[4]};
                    7'd78: r_data <= {24'd0, slot_done_status[5]};
                    7'd79: r_data <= {24'd0, slot_done_status[6]};
                    7'd80: r_data <= {24'd0, slot_done_status[7]};
                    // 0x180 ADC_MODE_CTRL
                    7'd96: r_data <= {30'd0, adc_force_type, adc_force_en};
                    // 0x184 ADC_MODE_STATUS
                    7'd97: r_data <= adc_mode_status;
                    // 0x188 ADC_MODE_ID0: AD4030 {reg06,reg05,reg04,reg03}; AD4002 {A_read,B_read,expected,mask}
                    7'd98: r_data <= (adc_detected_type == ADC_TYPE_AD4002) ?
                                      {ad4002_cfg_readback_a, ad4002_cfg_readback_b, AD4002_CFG_BYTE, AD4002_CFG_MASK} :
                                      {probe_reg06, probe_reg05, probe_reg04, probe_reg03};
                    // 0x18C ADC_MODE_ID1: AD4030 {reg0D,reg0C,reg0B,reg0A}; AD4002 raw 16-bit read shifts
                    7'd99: r_data <= (adc_detected_type == ADC_TYPE_AD4002) ?
                                      {ad4002_cfg_rx_a, ad4002_cfg_rx_b} :
                                      {probe_reg0d, probe_reg0c, probe_reg0b, probe_reg0a};
                    // 0x190 ADC_MODE_ERR
                    7'd100: r_data <= adc_mode_err;
                    default: r_data <= 32'hDEADBEEF;
                endcase
            end else if (r_valid && S_AXI_RREADY) r_valid <= 0;
        end
    end

endmodule

module axi_ad4030_frame_fifo_ram (
    input  wire         clk,
    input  wire         wr_en,
    input  wire [10:0]  wr_addr,
    input  wire [256:0] wr_data,
    input  wire         rd_en,
    input  wire [10:0]  rd_addr,
    output reg  [256:0] rd_data
);
    (* ram_style = "block" *) reg [256:0] mem [0:2047];

    always @(posedge clk) begin
        if (wr_en)
            mem[wr_addr] <= wr_data;
        if (rd_en)
            rd_data <= mem[rd_addr];
    end
endmodule
