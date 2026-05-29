`timescale 1ns/1ps

module tb_ad4030_continuous_window;
    reg clk = 1'b0;
    reg rst_n = 1'b0;
    always #5 clk = ~clk;

    reg [8:0] awaddr;
    reg awvalid;
    wire awready;
    reg [31:0] wdata;
    reg [3:0] wstrb;
    reg wvalid;
    wire wready;
    wire [1:0] bresp;
    wire bvalid;
    reg bready;
    reg [8:0] araddr;
    reg arvalid;
    wire arready;
    wire [31:0] rdata;
    wire [1:0] rresp;
    wire rvalid;
    reg rready;

    reg adc_trigger;
    reg [7:0] coil_id_in;
    reg gain_transition_active;
    wire RST_ADC, CNV_ADC, CS_ADC, SDI_ADC, SCK_ADC;
    reg A_BUSY_SCKOUT, B_BUSY_SCKOUT;
    reg A_SDO0, A_SDO1, A_SDO2, A_SDO3;
    reg B_SDO0, B_SDO1, B_SDO2, B_SDO3;
    wire [2:0] SW8_ADDR;
    wire data_valid_pulse;
    wire [7:0] data_coil_id;
    wire [23:0] sen_data0, sen_data1, sen_data2, sen_data3;
    wire [23:0] sen_data4, sen_data5, sen_data6, sen_data7;
    wire [31:0] M_AXIS_TDATA;
    wire M_AXIS_TVALID;
    reg M_AXIS_TREADY;
    wire M_AXIS_TLAST;

    integer axis_words;
    integer tlast_count;
    reg [31:0] last_word;
    integer sdi_setup_violations;
    integer cfg_gap_min;
    integer cfg_gap_len;
    integer cfg_gap_checks;
    integer cfg_low_segments;
    integer cnv_to_cs_len;
    integer cnv_to_cs_min;
    integer cnv_to_cs_checks;
    integer cnv_edge_count;
    integer cnv_gap_len;
    integer cnv_gap_max;
    integer cs_to_first_sck_len;
    integer cs_to_first_sck_min;
    integer cs_to_first_sck_checks;
    reg cnv_to_cs_active;
    reg cs_to_first_sck_active;
    reg cnv_gap_d;
    reg cs_gap_d;
    reg sck_gap_d;
    time last_sdi_change_time;
    reg delayed_sdo_mode;
    reg [23:0] adc_a_word;
    reg [23:0] adc_b_word;
    integer sdo_bit_idx;
    reg capture_axis_packet;
    integer axis_capture_idx;
    reg [31:0] axis_capture [0:7];
    reg sdo_reverse_model;
    reg sdo_single_model;
    reg sdo_launch_after_sck;
    reg mux_stale_sdo_model;
    reg mux_multi_stale_sdo_model;
    reg custom_sdo_model;
    reg hold_busy_during_cont;
    reg [15:0] busy_hold_cycles;
    reg [2:0] adc_read_mux;
    reg [2:0] sw8_addr_d;
    reg [15:0] mux_age;
    reg adc_read_stale;
    reg cnv_adc_d;
    reg [7:0] mux_stale_seen;
    reg [1:0] mux_stale_count [0:7];
    reg [23:0] adc_a_words [0:7];
    reg [23:0] adc_b_words [0:7];
    reg busy_phase_active;
    reg [2:0] busy_phase_mux;
    reg vm_clean_phase_active;
    reg vm_clean_seen;
    reg [2:0] vm_clean_current_mux;
    reg [2:0] vm_clean_expected_mux;
    reg [7:0] vm_clean_guard;
    integer vm_clean_len;
    integer vm_clean_len_checks;

    axi_ad4030_24 #(.C_S_AXI_ADDR_WIDTH(9)) dut (
        .S_AXI_ACLK(clk), .S_AXI_ARESETN(rst_n),
        .S_AXI_AWADDR(awaddr), .S_AXI_AWVALID(awvalid), .S_AXI_AWREADY(awready),
        .S_AXI_WDATA(wdata), .S_AXI_WSTRB(wstrb), .S_AXI_WVALID(wvalid), .S_AXI_WREADY(wready),
        .S_AXI_BRESP(bresp), .S_AXI_BVALID(bvalid), .S_AXI_BREADY(bready),
        .S_AXI_ARADDR(araddr), .S_AXI_ARVALID(arvalid), .S_AXI_ARREADY(arready),
        .S_AXI_RDATA(rdata), .S_AXI_RRESP(rresp), .S_AXI_RVALID(rvalid), .S_AXI_RREADY(rready),
        .adc_trigger(adc_trigger), .coil_id_in(coil_id_in), .gain_transition_active(gain_transition_active),
        .RST_ADC(RST_ADC), .CNV_ADC(CNV_ADC), .CS_ADC(CS_ADC), .SDI_ADC(SDI_ADC), .SCK_ADC(SCK_ADC),
        .A_BUSY_SCKOUT(A_BUSY_SCKOUT), .B_BUSY_SCKOUT(B_BUSY_SCKOUT),
        .A_SDO0(A_SDO0), .A_SDO1(A_SDO1), .A_SDO2(A_SDO2), .A_SDO3(A_SDO3),
        .B_SDO0(B_SDO0), .B_SDO1(B_SDO1), .B_SDO2(B_SDO2), .B_SDO3(B_SDO3),
        .SW8_ADDR(SW8_ADDR),
        .data_valid_pulse(data_valid_pulse), .data_coil_id(data_coil_id),
        .sen_data0(sen_data0), .sen_data1(sen_data1), .sen_data2(sen_data2), .sen_data3(sen_data3),
        .sen_data4(sen_data4), .sen_data5(sen_data5), .sen_data6(sen_data6), .sen_data7(sen_data7),
        .M_AXIS_TDATA(M_AXIS_TDATA), .M_AXIS_TVALID(M_AXIS_TVALID),
        .M_AXIS_TREADY(M_AXIS_TREADY), .M_AXIS_TLAST(M_AXIS_TLAST)
    );

    task axi_write;
        input [8:0] addr;
        input [31:0] data;
        begin
            @(posedge clk);
            awaddr <= addr; wdata <= data; wstrb <= 4'hF; awvalid <= 1'b1; wvalid <= 1'b1; bready <= 1'b1;
            wait (awready && wready);
            @(posedge clk);
            awvalid <= 1'b0; wvalid <= 1'b0;
            wait (bvalid);
            @(posedge clk);
            bready <= 1'b0;
        end
    endtask

    task axi_read;
        input [8:0] addr;
        output [31:0] data;
        begin
            @(posedge clk);
            araddr <= addr; arvalid <= 1'b1; rready <= 1'b1;
            wait (arready);
            @(posedge clk);
            arvalid <= 1'b0;
            wait (rvalid);
            data = rdata;
            @(posedge clk);
            rready <= 1'b0;
        end
    endtask

    task expect_eq;
        input [31:0] got;
        input [31:0] exp;
        input [255:0] name;
        begin
            if (got !== exp) begin
                $display("ERROR %0s got=0x%08x exp=0x%08x", name, got, exp);
                $fatal;
            end
        end
    endtask

    task pulse_trigger;
        input [7:0] coil;
        begin
            @(posedge clk);
            coil_id_in <= coil;
            adc_trigger <= 1'b1;
            @(posedge clk);
            adc_trigger <= 1'b0;
        end
    endtask

    task wait_cfg_done;
        reg [31:0] rd;
        integer i;
        begin
            rd = 32'd0;
            for (i = 0; i < 200 && rd[27] == 1'b0; i = i + 1) begin
                axi_read(8'h84, rd);
            end
            if (rd[27] == 1'b0) begin
                $display("ERROR cfg_done timeout dbg=0x%08x", rd);
                $fatal;
            end
        end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            axis_words <= 0;
            tlast_count <= 0;
            last_word <= 32'd0;
        end else if (M_AXIS_TVALID && M_AXIS_TREADY) begin
            axis_words <= axis_words + 1;
            last_word <= M_AXIS_TDATA;
            if (capture_axis_packet && axis_capture_idx < 8) begin
                axis_capture[axis_capture_idx] <= M_AXIS_TDATA;
                axis_capture_idx <= axis_capture_idx + 1;
            end
            if (M_AXIS_TLAST)
                tlast_count <= tlast_count + 1;
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            cs_gap_d <= 1'b1;
            cfg_gap_len <= 0;
            cfg_gap_min <= 9999;
            cfg_gap_checks <= 0;
            cfg_low_segments <= 0;
            cnv_to_cs_len <= 0;
            cnv_to_cs_min <= 9999;
            cnv_to_cs_checks <= 0;
            cnv_edge_count <= 0;
            cnv_gap_len <= 0;
            cnv_gap_max <= 0;
            cs_to_first_sck_len <= 0;
            cs_to_first_sck_min <= 9999;
            cs_to_first_sck_checks <= 0;
            cnv_to_cs_active <= 1'b0;
            cs_to_first_sck_active <= 1'b0;
            cnv_gap_d <= 1'b0;
            sck_gap_d <= 1'b0;
        end else begin
            cnv_gap_d <= CNV_ADC;
            cs_gap_d <= CS_ADC;
            sck_gap_d <= SCK_ADC;
            if (!CS_ADC && cs_gap_d && (dut.acq_state == dut.ACQ_READ_SETUP || dut.acq_state == dut.ACQ_READ)) begin
                cs_to_first_sck_active <= 1'b1;
                cs_to_first_sck_len <= 0;
            end else if (cs_to_first_sck_active && !SCK_ADC) begin
                cs_to_first_sck_len <= cs_to_first_sck_len + 1;
            end
            if (cs_to_first_sck_active && SCK_ADC && !sck_gap_d) begin
                cs_to_first_sck_checks <= cs_to_first_sck_checks + 1;
                if (cs_to_first_sck_len < cs_to_first_sck_min)
                    cs_to_first_sck_min <= cs_to_first_sck_len;
                cs_to_first_sck_active <= 1'b0;
            end
            if (CNV_ADC && !cnv_gap_d) begin
                if (cnv_edge_count != 0 && cnv_gap_len > cnv_gap_max)
                    cnv_gap_max <= cnv_gap_len;
                cnv_edge_count <= cnv_edge_count + 1;
                cnv_gap_len <= 0;
            end else begin
                cnv_gap_len <= cnv_gap_len + 1;
            end
            if (dut.acq_state == dut.ACQ_CNV_WAIT && !cnv_to_cs_active) begin
                cnv_to_cs_active <= 1'b1;
                cnv_to_cs_len <= 0;
            end else if (cnv_to_cs_active && CS_ADC) begin
                cnv_to_cs_len <= cnv_to_cs_len + 1;
            end
            if (cnv_to_cs_active && !CS_ADC && cs_gap_d) begin
                cnv_to_cs_checks <= cnv_to_cs_checks + 1;
                if (cnv_to_cs_len < cnv_to_cs_min)
                    cnv_to_cs_min <= cnv_to_cs_len;
                cnv_to_cs_active <= 1'b0;
            end
            if (dut.acq_state == dut.CFG_SHIFT || dut.acq_state == dut.CFG_NEXT) begin
                if (!CS_ADC && cs_gap_d) begin
                    cfg_low_segments <= cfg_low_segments + 1;
                    if (cfg_low_segments != 0) begin
                        cfg_gap_checks <= cfg_gap_checks + 1;
                        if (cfg_gap_len < cfg_gap_min)
                            cfg_gap_min <= cfg_gap_len;
                    end
                end
                if (CS_ADC)
                    cfg_gap_len <= cfg_gap_len + 1;
                else
                    cfg_gap_len <= 0;
            end
        end
    end

    always @(*) begin
        A_BUSY_SCKOUT = hold_busy_during_cont && (dut.cont_mode || dut.vm_phase) && (dut.acq_state == dut.ACQ_CNV_WAIT) && (dut.wait_cnt < busy_hold_cycles);
        B_BUSY_SCKOUT = A_BUSY_SCKOUT;
        if (!delayed_sdo_mode) begin
            {A_SDO3,A_SDO2,A_SDO1,A_SDO0} = 4'hA ^ {1'b0, SW8_ADDR};
            {B_SDO3,B_SDO2,B_SDO1,B_SDO0} = 4'h5 ^ {1'b0, SW8_ADDR};
        end
    end

    task update_delayed_sdo;
        reg [3:0] a_nibble;
        reg [3:0] b_nibble;
        begin
            if (sdo_single_model) begin
                A_SDO0 = adc_a_word[23 - sdo_bit_idx];
                B_SDO0 = adc_b_word[23 - sdo_bit_idx];
                {A_SDO3,A_SDO2,A_SDO1} = 3'd0;
                {B_SDO3,B_SDO2,B_SDO1} = 3'd0;
                sdo_bit_idx = sdo_bit_idx + 1;
            end else begin
                a_nibble = adc_a_word[23 - sdo_bit_idx -: 4];
                b_nibble = adc_b_word[23 - sdo_bit_idx -: 4];
                if (sdo_reverse_model) begin
                    {A_SDO3,A_SDO2,A_SDO1,A_SDO0} = a_nibble;
                    {B_SDO3,B_SDO2,B_SDO1,B_SDO0} = b_nibble;
                end else begin
                    {A_SDO0,A_SDO1,A_SDO2,A_SDO3} = a_nibble;
                    {B_SDO0,B_SDO1,B_SDO2,B_SDO3} = b_nibble;
                end
                sdo_bit_idx = sdo_bit_idx + 4;
            end
        end
    endtask

    task set_adc_word_pair;
        input [2:0] mux;
        input [23:0] adc1_word;
        input [23:0] adc2_word;
        begin
            adc_a_words[mux] = adc1_word;
            adc_b_words[mux] = adc2_word;
        end
    endtask

    task clear_custom_adc_words;
        integer i;
        begin
            for (i = 0; i < 8; i = i + 1) begin
                adc_a_words[i] = 24'h123456 + {21'd0, i[2:0]};
                adc_b_words[i] = 24'hABCDEF - {21'd0, i[2:0]};
            end
        end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            adc_read_mux <= 3'd0;
            sw8_addr_d <= 3'd0;
            mux_age <= 16'd0;
            adc_read_stale <= 1'b0;
            cnv_adc_d <= 1'b0;
            busy_phase_active <= 1'b0;
            busy_phase_mux <= 3'd0;
            vm_clean_phase_active <= 1'b0;
            vm_clean_seen <= 1'b0;
            vm_clean_current_mux <= 3'd0;
            vm_clean_expected_mux <= 3'd0;
            vm_clean_guard <= 8'd0;
            vm_clean_len <= 0;
            vm_clean_len_checks <= 0;
        end else begin
            cnv_adc_d <= CNV_ADC;
            if (SW8_ADDR != sw8_addr_d) begin
                sw8_addr_d <= SW8_ADDR;
                mux_age <= 16'd0;
            end else if (mux_age != 16'hFFFF) begin
                mux_age <= mux_age + 1'b1;
            end
            if (CNV_ADC && !cnv_adc_d) begin
                adc_read_mux <= SW8_ADDR;
                adc_read_stale <= (mux_age < 16'd10);
            end
            if (hold_busy_during_cont && dut.cont_mode && dut.acq_state == dut.ACQ_CNV_WAIT && dut.wait_cnt == 16'd0) begin
                busy_phase_active <= 1'b1;
                busy_phase_mux <= adc_read_mux;
                vm_clean_expected_mux <= (adc_read_mux == 3'd3) ? 3'd0 : (adc_read_mux + 3'd1);
            end else if (!A_BUSY_SCKOUT && !B_BUSY_SCKOUT) begin
                busy_phase_active <= 1'b0;
            end
            if (busy_phase_active && (A_BUSY_SCKOUT || B_BUSY_SCKOUT)) begin
                if (!CS_ADC) begin
                    $display("ERROR AD4030 read started before BUSY low wait=%0d", dut.wait_cnt);
                    $fatal;
                end
                if (dut.wait_cnt < 16'd2 && SW8_ADDR != busy_phase_mux) begin
                    $display("ERROR SW8_ADDR switched before 2clk delay sw=%0d current=%0d wait=%0d", SW8_ADDR, busy_phase_mux, dut.wait_cnt);
                    $fatal;
                end
                if (dut.wait_cnt >= 16'd2 && SW8_ADDR != vm_clean_expected_mux) begin
                    $display("ERROR SW8_ADDR did not switch to next SEN after 2clk sw=%0d next=%0d wait=%0d", SW8_ADDR, vm_clean_expected_mux, dut.wait_cnt);
                    $fatal;
                end
                if (SW8_ADDR >= 3'd4) begin
                    $display("ERROR SW8_ADDR visited VM during SEN loop sw=%0d", SW8_ADDR);
                    $fatal;
                end
            end
        end
    end

    always @(negedge CS_ADC or posedge CS_ADC) begin
        if (CS_ADC) begin
            sdo_bit_idx = 0;
        end else if (delayed_sdo_mode) begin
            if (custom_sdo_model) begin
                adc_a_word = adc_a_words[adc_read_mux];
                adc_b_word = adc_b_words[adc_read_mux];
            end else if (mux_multi_stale_sdo_model && adc_read_stale && mux_stale_count[adc_read_mux] < 2'd2) begin
                adc_a_word = 24'h550000 + {21'd0, adc_read_mux};
                adc_b_word = 24'h660000 + {21'd0, adc_read_mux};
                mux_stale_count[adc_read_mux] = mux_stale_count[adc_read_mux] + 1'b1;
            end else if (mux_stale_sdo_model && adc_read_stale && !mux_stale_seen[adc_read_mux]) begin
                adc_a_word = 24'h550000 + {21'd0, adc_read_mux};
                adc_b_word = 24'h660000 + {21'd0, adc_read_mux};
                mux_stale_seen[adc_read_mux] = 1'b1;
            end else if (mux_stale_sdo_model || mux_multi_stale_sdo_model) begin
                adc_a_word = 24'h220000 + {21'd0, adc_read_mux};
                adc_b_word = 24'h330000 + {21'd0, adc_read_mux};
            end else begin
                adc_a_word = 24'h123456 + {21'd0, adc_read_mux};
                adc_b_word = 24'hABCDEF - {21'd0, adc_read_mux};
            end
            sdo_bit_idx = 0;
            if (!sdo_launch_after_sck)
                #1 update_delayed_sdo;
        end
    end

    always @(SDI_ADC) begin
        last_sdi_change_time = $time;
    end

    always @(posedge SCK_ADC) begin
        if (!CS_ADC && $time > 1000 && last_sdi_change_time == $time)
            sdi_setup_violations = sdi_setup_violations + 1;
        if (delayed_sdo_mode && !CS_ADC && sdo_launch_after_sck) begin
            #1 update_delayed_sdo;
        end
    end

    always @(negedge SCK_ADC) begin
        if (delayed_sdo_mode && !CS_ADC && !sdo_launch_after_sck) begin
            #1 update_delayed_sdo;
        end
    end

    task run_register_case;
        reg [31:0] rd;
        begin
            axi_write(8'h90, 32'd11);
            axi_write(8'h94, 32'd22);
            axi_write(8'h98, 32'd3);
            axi_write(8'h9C, 32'd44);
            axi_write(8'hA0, 32'd55);
            axi_write(8'hA4, 32'd66);
            axi_write(8'hA8, 32'd312500);
            axi_read(8'h90, rd); expect_eq(rd, 32'd11, "VM_START_DELAY");
            axi_read(8'h94, rd); expect_eq(rd, 32'd22, "VM_SAMPLE_INTERVAL");
            axi_read(8'h98, rd); expect_eq(rd, 32'd3, "VM_SAMPLE_COUNT");
            axi_read(8'h9C, rd); expect_eq(rd, 32'd44, "VM_MUX_SETTLE");
            axi_read(8'hA0, rd); expect_eq(rd, 32'd55, "SEN_START_DELAY");
            axi_read(8'hA4, rd); expect_eq(rd, 32'd66, "SEN_STOP_MARGIN");
            axi_read(8'hA8, rd); expect_eq(rd, 32'd312500, "SLOT_TICKS");
            axi_write(8'h80, 32'd0);
            axi_read(8'h80, rd); expect_eq(rd, 32'd0, "DBG_CTRL SDO0");
            axi_read(8'h84, rd);
            if (rd[29:28] != 2'd0 || rd[27] != 1'b1) begin
                $display("ERROR DBG_STATUS SDO0/cfg_done mismatch dbg=0x%08x", rd);
                $fatal;
            end
            axi_write(8'h80, 32'd1);
            axi_read(8'h80, rd); expect_eq(rd, 32'd1, "DBG_CTRL SDO1");
            axi_read(8'h84, rd);
            if (rd[29:28] != 2'd1 || rd[27] != 1'b1) begin
                $display("ERROR DBG_STATUS SDO1/cfg_done mismatch dbg=0x%08x", rd);
                $fatal;
            end
            axi_write(8'h80, 32'd2);
            axi_read(8'h80, rd); expect_eq(rd, 32'd2, "DBG_CTRL single SDO0");
            axi_read(8'h84, rd);
            if (rd[29:28] != 2'd2 || rd[27] != 1'b1) begin
                $display("ERROR DBG_STATUS single/cfg_done mismatch dbg=0x%08x", rd);
                $fatal;
            end
        end
    endtask

    task run_en2_packet_case;
        reg [31:0] rd;
        begin
            axis_words = 0;
            tlast_count = 0;
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h6C, 32'd2);
            axi_write(8'h74, 32'd5);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hAC, 32'hFFFFFFFF);
            axi_write(8'h68, 32'd1);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            pulse_trigger(8'd1);
            wait (tlast_count == 1);
            repeat (5) @(posedge clk);
            expect_eq(axis_words, 32'd40, "EN2 words");
            expect_eq(tlast_count, 32'd1, "EN2 TLAST count");
            axi_read(8'hB0, rd); expect_eq(rd, 32'd5, "EXPECTED_ROUNDS");
            axi_read(8'hB8, rd); expect_eq(rd, 32'd5, "SLOT1_LAST_COUNT");
            axi_read(8'hAC, rd);
            if ((rd & (1 << 5)) == 0) begin
                $display("ERROR packet_done not set");
                $fatal;
            end
        end
    endtask

    task run_en1_vm_case;
        reg [31:0] rd;
        begin
            delayed_sdo_mode = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            axis_words = 0;
            tlast_count = 0;
            capture_axis_packet = 1'b0;
            axis_capture_idx = 0;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h90, 32'd4);
            axi_write(8'h94, 32'd2);
            axi_write(8'h98, 32'd1);
            axi_write(8'h9C, 32'd2);
            axi_write(8'hA0, 32'd0);
            axi_write(8'h74, 32'd3);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd0);
            wait (tlast_count == 1);
            capture_axis_packet = 1'b0;
            repeat (5) @(posedge clk);
            axi_read(8'hB4, rd); expect_eq(rd, 32'd3, "SLOT0_LAST_COUNT");
            axi_read(8'hAC, rd);
            if ((rd & 32'h1) != 0) begin
                $display("ERROR vm_valid should stay reserved in free-run mode");
                $fatal;
            end
            expect_eq(sen_data0, 32'h00EDCBAA, "EN1 reserved VM still stores SEN CH1_SEN1");
            expect_eq(sen_data7, 32'h00543214, "EN1 reserved VM still stores SEN CH4_SEN2");
            delayed_sdo_mode = 1'b0;
        end
    endtask

    task run_vm_window_s5_s8_case;
        reg [31:0] rd;
        reg cnv_d;
        reg [2:0] current_mux;
        reg [2:0] next_mux;
        integer guard;
        integer vm_fall_count;
        integer t_s5;
        integer t_s6;
        integer t_s7;
        integer t_s8;
        integer t_sen;
        integer t_vm0;
        integer t_vm1;
        integer t_vm2;
        integer t_vm3;
        reg [2:0] vm_last_sw;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            set_adc_word_pair(3'd0, 24'h111001, 24'h333001);
            set_adc_word_pair(3'd1, 24'h111002, 24'h333002);
            set_adc_word_pair(3'd2, 24'h222001, 24'h444001);
            set_adc_word_pair(3'd3, 24'h222002, 24'h800123);
            set_adc_word_pair(3'd4, 24'h511001, 24'h533001);
            set_adc_word_pair(3'd5, 24'h511002, 24'h533002);
            set_adc_word_pair(3'd6, 24'h522001, 24'h544001);
            set_adc_word_pair(3'd7, 24'h522002, 24'h544002);
            axis_words = 0;
            tlast_count = 0;
            capture_axis_packet = 1'b1;
            axis_capture_idx = 0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h080, 32'd0);
            axi_write(9'h010, 32'h00000001);
            axi_write(9'h068, 32'd1);
            axi_write(9'h06C, 32'd50);
            axi_write(9'h074, 32'd0);
            axi_write(9'h078, 32'd10);
            axi_write(9'h090, 32'd20);
            axi_write(9'h094, 32'd0);
            axi_write(9'h098, 32'd1);
            axi_write(9'h09C, 32'd46);
            axi_write(9'h0A0, 32'd0);
            axi_write(9'h0A4, 32'd0);
            axi_write(9'h0A8, 32'd100000);
            axi_write(9'h0AC, 32'hFFFFFFFF);
            hold_busy_during_cont = 1'b1;
            busy_hold_cycles = 16'd30;
            pulse_trigger(8'd0);

            cnv_d = CNV_ADC;
            vm_fall_count = 0;
            t_s5 = -1;
            t_s6 = -1;
            t_s7 = -1;
            t_s8 = -1;
            t_sen = -1;
            t_vm0 = -1;
            t_vm1 = -1;
            t_vm2 = -1;
            t_vm3 = -1;
            vm_last_sw = SW8_ADDR;
            for (guard = 0; guard < 20000 && (vm_fall_count < 4 || t_sen < 0); guard = guard + 1) begin
                @(posedge clk);
                if (dut.vm_phase && dut.fixed_rate_phase && dut.fixed_due_threshold != dut.cont_due_threshold) begin
                    $display("ERROR VM fixed-rate threshold differs from SEN threshold vm=%0d sen=%0d", dut.fixed_due_threshold, dut.cont_due_threshold);
                    $fatal;
                end
                if ((dut.vm_phase || vm_last_sw >= 3'd4) && SW8_ADDR !== vm_last_sw) begin
                    if (SW8_ADDR == 3'd4 && t_s5 < 0) t_s5 = $time / 10;
                    if (SW8_ADDR == 3'd5 && t_s6 < 0) t_s6 = $time / 10;
                    if (SW8_ADDR == 3'd6 && t_s7 < 0) t_s7 = $time / 10;
                    if (SW8_ADDR == 3'd7 && t_s8 < 0) t_s8 = $time / 10;
                    if (vm_last_sw == 3'd7 && SW8_ADDR == 3'd0 && t_sen < 0) t_sen = $time / 10;
                    vm_last_sw = SW8_ADDR;
                end
                if (dut.vm_phase && cnv_d && !CNV_ADC) begin
                    #1;
                    current_mux = SW8_ADDR;
                    if (current_mux < 3'd4) begin
                        $display("ERROR VM CNV used SEN address current=%0d", current_mux);
                        $fatal;
                    end
                    if (vm_fall_count == 0) t_vm0 = $time / 10;
                    if (vm_fall_count == 1) t_vm1 = $time / 10;
                    if (vm_fall_count == 2) t_vm2 = $time / 10;
                    if (vm_fall_count == 3) t_vm3 = $time / 10;
                    vm_fall_count = vm_fall_count + 1;
                end
                cnv_d = CNV_ADC;
            end
            if (vm_fall_count != 4) begin
                $display("ERROR VM did not observe 4 CNV falling edges count=%0d", vm_fall_count);
                $fatal;
            end
            if ((t_vm1 - t_vm0) != 50) begin
                $display("ERROR VM CNV0->CNV1 period not 50clk: %0d", t_vm1 - t_vm0);
                $fatal;
            end
            if ((t_vm2 - t_vm1) != 50) begin
                $display("ERROR VM CNV1->CNV2 period not 50clk: %0d", t_vm2 - t_vm1);
                $fatal;
            end
            if ((t_vm3 - t_vm2) != 50) begin
                $display("ERROR VM CNV2->CNV3 period not 50clk: %0d", t_vm3 - t_vm2);
                $fatal;
            end
            if (t_s5 < 0 || t_s6 < 0 || t_s7 < 0 || t_s8 < 0 || t_sen < 0) begin
                $display("ERROR VM did not observe S5-S8/SEN address sequence t=%0d,%0d,%0d,%0d,%0d", t_s5, t_s6, t_s7, t_s8, t_sen);
                $fatal;
            end
            if ((t_s6 - t_s5) != 50) begin
                $display("ERROR VM S5 address period not 50clk: %0d", t_s6 - t_s5);
                $fatal;
            end
            if ((t_s7 - t_s6) != 50) begin
                $display("ERROR VM S6 address period not 50clk: %0d", t_s7 - t_s6);
                $fatal;
            end
            if ((t_s8 - t_s7) != 50) begin
                $display("ERROR VM S7 address period not 50clk: %0d", t_s8 - t_s7);
                $fatal;
            end
            if ((t_sen - t_s8) != 50) begin
                $display("ERROR VM S8 address period not 50clk: %0d", t_sen - t_s8);
                $fatal;
            end
            if ((t_sen - t_s5) != 200) begin
                $display("ERROR VM total address window not 200clk: %0d", t_sen - t_s5);
                $fatal;
            end
            wait_axis_words(8);
            capture_axis_packet = 1'b0;

            axi_read(9'h100, rd);
            if ((rd & 32'd1) == 0) begin
                $display("ERROR VM status valid not set status=0x%08x", rd);
                $fatal;
            end
            axi_read(9'h104, rd); expect_eq(rd, 32'h00AEEFFF, "VM_DATA0 ADC1 S5");
            axi_read(9'h108, rd); expect_eq(rd, 32'h00AEEFFE, "VM_DATA1 ADC1 S6");
            axi_read(9'h10C, rd); expect_eq(rd, 32'h00ADDFFF, "VM_DATA2 ADC1 S7");
            axi_read(9'h110, rd); expect_eq(rd, 32'h00ADDFFE, "VM_DATA3 ADC1 S8");
            axi_read(9'h114, rd); expect_eq(rd, 32'h00ACCFFF, "VM_DATA4 ADC2 S5");
            axi_read(9'h118, rd); expect_eq(rd, 32'h00ACCFFE, "VM_DATA5 ADC2 S6");
            axi_read(9'h11C, rd); expect_eq(rd, 32'h00ABBFFF, "VM_DATA6 ADC2 S7");
            axi_read(9'h120, rd); expect_eq(rd, 32'h00ABBFFE, "VM_DATA7 ADC2 S8");
            expect_eq(axis_capture[0], 32'h00EEEFFF, "VM case SEN word0 not VM");
            expect_eq(axis_capture[7], 32'h007FFEDD, "VM case SEN word7 not VM");
            axi_read(9'h0AC, rd);
            if ((rd & 32'd1) == 0) begin
                $display("ERROR slot status VM valid bit not set status=0x%08x", rd);
                $fatal;
            end

            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h068, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
            hold_busy_during_cont = 1'b0;
        end
    endtask

    task run_chained_vm_slot_case;
        reg [31:0] rd;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            set_adc_word_pair(3'd0, 24'h111001, 24'h333001);
            set_adc_word_pair(3'd1, 24'h111002, 24'h333002);
            set_adc_word_pair(3'd2, 24'h222001, 24'h444001);
            set_adc_word_pair(3'd3, 24'h222002, 24'h800123);
            set_adc_word_pair(3'd4, 24'h511001, 24'h533001);
            set_adc_word_pair(3'd5, 24'h511002, 24'h533002);
            set_adc_word_pair(3'd6, 24'h522001, 24'h544001);
            set_adc_word_pair(3'd7, 24'h522002, 24'h544002);
            axis_words = 0;
            tlast_count = 0;
            capture_axis_packet = 1'b0;
            axis_capture_idx = 0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h080, 32'd0);
            axi_write(9'h010, 32'h00000001);
            axi_write(9'h068, 32'd1);
            axi_write(9'h06C, 32'd100);
            axi_write(9'h074, 32'd2);
            axi_write(9'h078, 32'd10);
            axi_write(9'h090, 32'd0);
            axi_write(9'h094, 32'd100);
            axi_write(9'h098, 32'd1);
            axi_write(9'h09C, 32'd10);
            axi_write(9'h0A0, 32'd0);
            axi_write(9'h0A4, 32'd0);
            axi_write(9'h0A8, 32'd50000);
            axi_write(9'h0AC, 32'hFFFFFFFF);
            pulse_trigger(8'd1);
            wait_data_valid_for_coil(8'd1, 20000);
            pulse_trigger(8'd0);
            wait_data_valid_for_coil(8'd0, 40000);

            axi_read(9'h100, rd);
            if ((rd & 32'd1) == 0) begin
                $display("ERROR chained VM slot did not set VM valid status=0x%08x", rd);
                $fatal;
            end
            axi_read(9'h104, rd); expect_eq(rd, 32'h00AEEFFF, "chained VM_DATA0 ADC1 S5");
            axi_read(9'h120, rd); expect_eq(rd, 32'h00ABBFFE, "chained VM_DATA7 ADC2 S8");
            pulse_trigger(8'd2);
            wait_data_valid_for_coil(8'd2, 40000);
            axi_read(9'h100, rd);
            if ((rd & 32'd1) == 0) begin
                $display("ERROR VM status should persist after later SEN slot status=0x%08x", rd);
                $fatal;
            end
            axi_read(9'h104, rd); expect_eq(rd, 32'h00AEEFFF, "persistent VM_DATA0 ADC1 S5");
            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h068, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_compressed_vm_unified_sen_start_case;
        reg [31:0] rd;
        integer guard;
        integer vm_done_tick;
        integer first_sen_cnv_tick;
        integer s1_precut_tick;
        integer gap_cnv_count;
        integer s1_hold_violation;
        integer vm_cnv_count;
        integer vm_addr_mask;
        integer saw_vm_mux_slot1;
        reg cnv_d;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            set_adc_word_pair(3'd0, 24'h111001, 24'h333001);
            set_adc_word_pair(3'd1, 24'h111002, 24'h333002);
            set_adc_word_pair(3'd2, 24'h222001, 24'h444001);
            set_adc_word_pair(3'd3, 24'h222002, 24'h800123);
            set_adc_word_pair(3'd4, 24'h511001, 24'h533001);
            set_adc_word_pair(3'd5, 24'h511002, 24'h533002);
            set_adc_word_pair(3'd6, 24'h522001, 24'h544001);
            set_adc_word_pair(3'd7, 24'h522002, 24'h544002);
            axis_words = 0;
            tlast_count = 0;
            capture_axis_packet = 1'b0;
            axis_capture_idx = 0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h080, 32'd0);
            axi_write(9'h010, 32'h00000001);
            axi_write(9'h068, 32'd1);
            axi_write(9'h06C, 32'd50);
            axi_write(9'h074, 32'd1516);
            axi_write(9'h078, 32'd10);
            axi_write(9'h090, 32'd4000);
            axi_write(9'h094, 32'd0);
            axi_write(9'h098, 32'd1);
            axi_write(9'h09C, 32'd0);
            axi_write(9'h0A0, 32'd8200);
            axi_write(9'h0A4, 32'd1000);
            axi_write(9'h0A8, 32'd312500);
            axi_write(9'h0AC, 32'hFFFFFFFF);
            hold_busy_during_cont = 1'b1;
            busy_hold_cycles = 16'd28;

            vm_done_tick = -1;
            first_sen_cnv_tick = -1;
            s1_precut_tick = -1;
            gap_cnv_count = 0;
            s1_hold_violation = 0;
            vm_cnv_count = 0;
            vm_addr_mask = 0;
            cnv_d = CNV_ADC;
            pulse_trigger(8'd0);
            for (guard = 0; guard < 20000 && first_sen_cnv_tick < 0; guard = guard + 1) begin
                @(posedge clk);
                if (dut.vm_status_valid && vm_done_tick < 0)
                    vm_done_tick = dut.slot_timer;
                if (vm_done_tick >= 0 && s1_precut_tick < 0 && !dut.cont_mode && SW8_ADDR == 3'd0)
                    s1_precut_tick = dut.slot_timer;
                if (dut.vm_phase && CNV_ADC && !cnv_d) begin
                    vm_cnv_count = vm_cnv_count + 1;
                    vm_addr_mask = vm_addr_mask | (1 << SW8_ADDR);
                    if (SW8_ADDR < 3'd4) begin
                        $display("ERROR slot0 VM CNV used SEN address sw8=%0d tick=%0d", SW8_ADDR, dut.slot_timer);
                        $fatal;
                    end
                end
                if (vm_done_tick >= 0 && dut.slot_timer < 32'd8200 && CNV_ADC && !cnv_d)
                    gap_cnv_count = gap_cnv_count + 1;
                if (s1_precut_tick >= 0 && dut.slot_timer < 32'd8200 && SW8_ADDR != 3'd0)
                    s1_hold_violation = s1_hold_violation + 1;
                if (dut.cont_mode && SW8_ADDR < 3'd4 && CNV_ADC && !cnv_d && first_sen_cnv_tick < 0)
                    first_sen_cnv_tick = dut.slot_timer;
                cnv_d = CNV_ADC;
            end
            if (vm_cnv_count != 4 || vm_addr_mask != 240) begin
                $display("ERROR slot0 VM did not scan S5-S8 cnv_count=%0d addr_mask=0x%0x", vm_cnv_count, vm_addr_mask);
                $fatal;
            end
            if (vm_done_tick < 0) begin
                $display("ERROR compressed VM did not finish before SEN start");
                $fatal;
            end
            if (vm_done_tick < 4180 || vm_done_tick > 4220) begin
                $display("ERROR compressed VM done tick=%0d expected 4180..4220", vm_done_tick);
                $fatal;
            end
            if (s1_precut_tick < vm_done_tick || s1_precut_tick > vm_done_tick + 8) begin
                $display("ERROR VM-to-SEN gap did not pre-switch mux to S1 vm_done=%0d s1_tick=%0d sw8=%0d", vm_done_tick, s1_precut_tick, SW8_ADDR);
                $fatal;
            end
            if (gap_cnv_count != 0) begin
                $display("ERROR AD4030 launched CNV during VM-to-SEN gap count=%0d", gap_cnv_count);
                $fatal;
            end
            if (s1_hold_violation != 0) begin
                $display("ERROR VM-to-SEN gap did not hold mux at S1 count=%0d", s1_hold_violation);
                $fatal;
            end
            if (first_sen_cnv_tick < 8200 || first_sen_cnv_tick > 8220) begin
                $display("ERROR slot0 first SEN CNV tick=%0d expected 8200..8220", first_sen_cnv_tick);
                $fatal;
            end
            if (first_sen_cnv_tick < 8200) begin
                $display("ERROR AD4030 launched SEN CNV before SEN_START_DELAY vm_done=%0d first_sen=%0d", vm_done_tick, first_sen_cnv_tick);
                $fatal;
            end

            guard = 0;
            while (tlast_count == 0 && guard < 400000) begin
                guard = guard + 1;
                @(posedge clk);
            end
            if (tlast_count == 0) begin
                $display("ERROR slot0 compressed VM run did not finish cont_count=%0d slot_timer=%0d last=%0d axis_words=%0d state=%0d", dut.cont_count, dut.slot_timer, dut.slot_last_count[0], axis_words, dut.acq_state);
                $fatal;
            end
            if (dut.slot_last_count[0] !== 16'd1516) begin
                $display("ERROR slot0 compressed VM last_count=%0d expected 1516", dut.slot_last_count[0]);
                $fatal;
            end
            axi_read(9'h0AC, rd);
            if ((rd & 32'h04) != 0) begin
                $display("ERROR slot0 compressed VM marked ROUND_SHORT status=0x%08x", rd);
                $fatal;
            end
            axi_read(9'h0F4, rd);
            if (rd != 32'd0) begin
                $display("ERROR slot0 compressed VM false missed count=%0d", rd);
                $fatal;
            end
            axi_read(9'h100, rd);
            if ((rd & 32'd1) == 0) begin
                $display("ERROR compressed VM did not set VM valid status=0x%08x", rd);
                $fatal;
            end

            axis_words = 0;
            tlast_count = 0;
            first_sen_cnv_tick = -1;
            saw_vm_mux_slot1 = 1'b0;
            cnv_d = CNV_ADC;
            pulse_trigger(8'd1);
            for (guard = 0; guard < 20000 && first_sen_cnv_tick < 0; guard = guard + 1) begin
                @(posedge clk);
                if (SW8_ADDR >= 3'd4)
                    saw_vm_mux_slot1 = 1'b1;
                if (dut.cont_mode && SW8_ADDR < 3'd4 && CNV_ADC && !cnv_d && first_sen_cnv_tick < 0)
                    first_sen_cnv_tick = dut.slot_timer;
                cnv_d = CNV_ADC;
            end
            if (saw_vm_mux_slot1) begin
                $display("ERROR slot1 should not visit VM mux before SEN start");
                $fatal;
            end
            if (first_sen_cnv_tick < 8200 || first_sen_cnv_tick > 8220) begin
                $display("ERROR slot1 first SEN CNV tick=%0d expected 8200..8220", first_sen_cnv_tick);
                $fatal;
            end

            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h068, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
            hold_busy_during_cont = 1'b0;
        end
    endtask

    task run_sen_switch_after_cnv_fall_case;
        integer guard;
        integer seen_fall;
        integer settle_cycles;
        integer seen_next_cnv;
        reg cnv_d;
        reg [2:0] current_mux;
        reg [2:0] next_mux;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h080, 32'd0);
            axi_write(9'h010, 32'h00000040);
            axi_write(9'h068, 32'd1);
            axi_write(9'h06C, 32'd50);
            axi_write(9'h074, 32'd0);
            axi_write(9'h078, 32'd10);
            axi_write(9'h0A0, 32'd0);
            axi_write(9'h0A4, 32'd0);
            axi_write(9'h0A8, 32'd100000);
            axi_write(9'h0AC, 32'hFFFFFFFF);
            hold_busy_during_cont = 1'b1;
            busy_hold_cycles = 16'd26;
            pulse_trigger(8'd0);

            cnv_d = CNV_ADC;
            seen_fall = 0;
            for (guard = 0; guard < 4000 && !seen_fall; guard = guard + 1) begin
                @(posedge clk);
                if (dut.cont_mode && cnv_d && !CNV_ADC) begin
                    current_mux = adc_read_mux;
                    next_mux = (current_mux == 3'd3) ? 3'd0 : (current_mux + 3'd1);
                    seen_fall = 1;
                    #1;
                    if (SW8_ADDR !== current_mux) begin
                        $display("ERROR SW8_ADDR did not hold current SEN for first clk after CNV falling current=%0d sw=%0d", current_mux, SW8_ADDR);
                        $fatal;
                    end
                    @(posedge clk); #1;
                    if (SW8_ADDR !== next_mux) begin
                        $display("ERROR SW8_ADDR did not switch to next SEN after 2clk current=%0d next=%0d sw=%0d", current_mux, next_mux, SW8_ADDR);
                        $fatal;
                    end
                    settle_cycles = 0;
                    while (A_BUSY_SCKOUT || B_BUSY_SCKOUT) begin
                        if (!CS_ADC) begin
                            $display("ERROR AD4030 read started before BUSY low wait=%0d", dut.wait_cnt);
                            $fatal;
                        end
                        if (SW8_ADDR !== next_mux || SW8_ADDR >= 3'd4) begin
                            $display("ERROR SW8_ADDR did not hold next SEN during BUSY current=%0d next=%0d sw=%0d", current_mux, next_mux, SW8_ADDR);
                            $fatal;
                        end
                        settle_cycles = settle_cycles + 1;
                        @(posedge clk);
                    end
                    seen_next_cnv = 0;
                    cnv_d = CNV_ADC;
                    while (!seen_next_cnv && settle_cycles < 80) begin
                        @(posedge clk);
                        #1;
                        settle_cycles = settle_cycles + 1;
                        if (CNV_ADC && !cnv_d)
                            seen_next_cnv = 1;
                        cnv_d = CNV_ADC;
                    end
                    if (!seen_next_cnv || settle_cycles < 40 || settle_cycles > 50) begin
                        $display("ERROR next SEN settle cycles=%0d expected 40..50 seen=%0d", settle_cycles, seen_next_cnv);
                        $fatal;
                    end
                end
                cnv_d = CNV_ADC;
            end
            if (!seen_fall) begin
                $display("ERROR continuous CNV falling edge not observed");
                $fatal;
            end
            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h068, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
            hold_busy_during_cont = 1'b0;
        end
    endtask

    task run_backpressure_case;
        reg [31:0] rd;
        begin
            axis_words = 0;
            tlast_count = 0;
            axi_write(8'h74, 32'd2);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd2);
            wait (M_AXIS_TVALID);
            M_AXIS_TREADY = 1'b0;
            repeat (4) @(posedge clk);
            M_AXIS_TREADY = 1'b1;
            wait (tlast_count == 1);
            axi_read(8'hAC, rd);
            if ((rd & (1 << 4)) == 0) begin
                $display("ERROR stream_backpressure not set");
                $fatal;
            end
        end
    endtask

    task run_last_word_backpressure_case;
        reg [31:0] rd;
        integer guard;
        begin
            axis_words = 0;
            tlast_count = 0;
            axi_write(8'h74, 32'd1);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd4);
            wait (axis_words == 7);
            M_AXIS_TREADY = 1'b0;
            guard = 0;
            while (!(M_AXIS_TVALID && M_AXIS_TLAST) && guard < 20) begin
                guard = guard + 1;
                @(posedge clk);
            end
            if (!(M_AXIS_TVALID && M_AXIS_TLAST)) begin
                $display("ERROR TLAST word not presented before timeout");
                $fatal;
            end
            repeat (4) @(posedge clk);
            expect_eq(axis_words, 32'd7, "last word stalls while not ready");
            if (!M_AXIS_TVALID || !M_AXIS_TLAST) begin
                $display("ERROR TLAST word not held during backpressure");
                $fatal;
            end
            M_AXIS_TREADY = 1'b1;
            guard = 0;
            while (tlast_count == 0 && guard < 20) begin
                guard = guard + 1;
                @(posedge clk);
            end
            if (tlast_count != 1) begin
                $display("ERROR TLAST word not transferred after ready");
                $fatal;
            end
            expect_eq(axis_words, 32'd8, "last word transfers exactly once");
            axi_read(8'hAC, rd);
            if ((rd & (1 << 4)) == 0) begin
                $display("ERROR final-word backpressure not recorded");
                $fatal;
            end
        end
    endtask

    task run_round_limit_50clk_case;
        integer guard;
        integer pulse_count;
        integer cycles_since_pulse;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd50);
            axi_write(8'h74, 32'd0);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd100000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd1);

            pulse_count = 0;
            cycles_since_pulse = 0;
            for (guard = 0; guard < 5000 && pulse_count < 6; guard = guard + 1) begin
                @(posedge clk);
                if (data_valid_pulse) begin
                    if (pulse_count != 0 && cycles_since_pulse != 199) begin
                        $display("ERROR 50clk round period got=%0d exp_count=199 pulse=%0d state=%0d cnt=%0d", cycles_since_pulse, pulse_count, dut.acq_state, dut.cnv_period_cnt);
                        $fatal;
                    end
                    pulse_count = pulse_count + 1;
                    cycles_since_pulse = 0;
                end else begin
                    cycles_since_pulse = cycles_since_pulse + 1;
                end
            end
            if (pulse_count < 6) begin
                $display("ERROR 50clk round period insufficient pulses=%0d", pulse_count);
                $fatal;
            end

            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h68, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_fixed_cnv_period_case;
        integer guard;
        integer edge_count;
        integer cycles_since_edge;
        reg cnv_d;
        reg [31:0] rd;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd100);
            axi_write(8'h74, 32'd0);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd100000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd0);

            edge_count = 0;
            cycles_since_edge = 0;
            cnv_d = CNV_ADC;
            for (guard = 0; guard < 20000 && edge_count < 33; guard = guard + 1) begin
                @(posedge clk);
                if (CNV_ADC && !cnv_d) begin
                    if (edge_count != 0 && cycles_since_edge != 99) begin
                        $display("ERROR fixed CNV period got=%0d exp_count=99 edge=%0d sw=%0d state=%0d stream=%0d cnt=%0d", cycles_since_edge, edge_count, SW8_ADDR, dut.acq_state, dut.stream_idx, dut.cnv_period_cnt);
                        $fatal;
                    end
                    edge_count = edge_count + 1;
                    cycles_since_edge = 0;
                end else begin
                    cycles_since_edge = cycles_since_edge + 1;
                end
                cnv_d = CNV_ADC;
            end
            if (edge_count < 33) begin
                $display("ERROR fixed CNV period insufficient edges=%0d", edge_count);
                $fatal;
            end
            axi_read(8'hEC, rd);
            if (rd != 32'd100) begin
                $display("ERROR AD4030_ACTUAL_CNV_MIN got=%0d exp=100", rd);
                $fatal;
            end
            axi_read(8'hF0, rd);
            if (rd != 32'd100) begin
                $display("ERROR AD4030_ACTUAL_CNV_MAX got=%0d exp=100", rd);
                $fatal;
            end
            axi_read(8'hF4, rd);
            if (rd != 32'd0) begin
                $display("ERROR fixed CNV false missed count=%0d", rd);
                $fatal;
            end

            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h68, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_fixed_cnv_50_period_case;
        integer guard;
        integer edge_count;
        integer cycles_since_edge;
        reg cnv_d;
        reg [31:0] rd;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd50);
            axi_write(8'h74, 32'd0);
            axi_write(8'h78, 32'd1);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd100000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            hold_busy_during_cont = 1'b1;
            busy_hold_cycles = 16'd26;
            pulse_trigger(8'd0);

            edge_count = 0;
            cycles_since_edge = 0;
            cnv_d = CNV_ADC;
            for (guard = 0; guard < 12000 && edge_count < 33; guard = guard + 1) begin
                @(posedge clk);
                if (CNV_ADC && !cnv_d) begin
                    if (edge_count != 0 && cycles_since_edge != 49) begin
                        $display("ERROR 50clk CNV period got=%0d exp_count=49 edge=%0d sw=%0d state=%0d stream=%0d cnt=%0d", cycles_since_edge, edge_count, SW8_ADDR, dut.acq_state, dut.stream_idx, dut.cnv_period_cnt);
                        $fatal;
                    end
                    edge_count = edge_count + 1;
                    cycles_since_edge = 0;
                end else begin
                    cycles_since_edge = cycles_since_edge + 1;
                end
                cnv_d = CNV_ADC;
            end
            if (edge_count < 33) begin
                $display("ERROR 50clk CNV insufficient edges=%0d", edge_count);
                $fatal;
            end
            axi_read(8'hEC, rd);
            if (rd != 32'd50) begin
                $display("ERROR AD4030_ACTUAL_CNV_MIN 50clk got=%0d exp=50", rd);
                $fatal;
            end
            axi_read(8'hF0, rd);
            if (rd != 32'd50) begin
                $display("ERROR AD4030_ACTUAL_CNV_MAX 50clk got=%0d exp=50", rd);
                $fatal;
            end
            axi_read(8'hF4, rd);
            if (rd != 32'd0) begin
                $display("ERROR 50clk CNV missed count=%0d", rd);
                $fatal;
            end

            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h68, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
            hold_busy_during_cont = 1'b0;
        end
    endtask

    task run_fixed_cnv_50_fast_settle_case;
        integer guard;
        integer edge_count;
        integer cycles_since_edge;
        reg cnv_d;
        reg [31:0] rd;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd50);
            axi_write(8'h74, 32'd0);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd100000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            hold_busy_during_cont = 1'b1;
            busy_hold_cycles = 16'd26;
            pulse_trigger(8'd0);

            edge_count = 0;
            cycles_since_edge = 0;
            cnv_d = CNV_ADC;
            for (guard = 0; guard < 12000 && edge_count < 33; guard = guard + 1) begin
                @(posedge clk);
                if (CNV_ADC && !cnv_d) begin
                    if (edge_count != 0 && cycles_since_edge != 49) begin
                        $display("ERROR 50clk fast-settle CNV period got=%0d exp_count=49 edge=%0d sw=%0d state=%0d stream=%0d cnt=%0d", cycles_since_edge, edge_count, SW8_ADDR, dut.acq_state, dut.stream_idx, dut.cnv_period_cnt);
                        $fatal;
                    end
                    edge_count = edge_count + 1;
                    cycles_since_edge = 0;
                end else begin
                    cycles_since_edge = cycles_since_edge + 1;
                end
                cnv_d = CNV_ADC;
            end
            if (edge_count < 33) begin
                $display("ERROR 50clk fast-settle CNV insufficient edges=%0d", edge_count);
                $fatal;
            end
            axi_read(8'hEC, rd);
            if (rd != 32'd50) begin
                $display("ERROR AD4030_ACTUAL_CNV_MIN 50clk fast-settle got=%0d exp=50", rd);
                $fatal;
            end
            axi_read(8'hF0, rd);
            if (rd != 32'd50) begin
                $display("ERROR AD4030_ACTUAL_CNV_MAX 50clk fast-settle got=%0d exp=50", rd);
                $fatal;
            end
            axi_read(8'hF4, rd);
            if (rd != 32'd0) begin
                $display("ERROR 50clk fast-settle CNV missed count=%0d", rd);
                $fatal;
            end

            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h68, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
            hold_busy_during_cont = 1'b0;
        end
    endtask

    task run_cnv_missed_when_period_too_short_case;
        reg [31:0] rd;
        integer guard;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd20);
            axi_write(8'h74, 32'd0);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd100000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd0);

            for (guard = 0; guard < 5000; guard = guard + 1)
                @(posedge clk);

            axi_read(8'hF4, rd);
            if (rd == 32'hDEADBEEF || rd == 32'd0) begin
                $display("ERROR CNV missed counter not exposed or not incremented value=0x%08x", rd);
                $fatal;
            end

            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h68, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_backpressure_no_frame_drop_for_cycles;
        input integer hold_cycles;
        reg [31:0] rd;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            axis_words = 0;
            tlast_count = 0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd100);
            axi_write(8'h74, 32'd0);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd100000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd4);
            wait (M_AXIS_TVALID);
            M_AXIS_TREADY = 1'b0;
            repeat (hold_cycles) @(posedge clk);
            M_AXIS_TREADY = 1'b1;
            repeat (2000) @(posedge clk);
            axi_read(8'hF8, rd);
            if (rd != 32'd0) begin
                $display("ERROR finite AXIS backpressure dropped frames count=%0d hold_cycles=%0d", rd, hold_cycles);
                $fatal;
            end
            axi_read(8'hFC, rd);
            if (rd == 32'd0) begin
                $display("ERROR finite AXIS backpressure did not record stall");
                $fatal;
            end

            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h68, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_diag_counter_clear_case;
        reg [31:0] rd_drop;
        reg [31:0] rd_stall;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h080, 32'd0);
            axi_write(9'h010, 32'h00000040);
            dut.frame_drop_count = 32'd5;
            dut.axis_stall_max = 8'd7;
            repeat (2) @(posedge clk);

            axi_read(9'h0F8, rd_drop);
            axi_read(9'h0FC, rd_stall);
            if (rd_drop != 32'd5 || rd_stall != 32'd7) begin
                $display("ERROR diagnostic counter setup failed drop=%0d stall=%0d", rd_drop, rd_stall);
                $fatal;
            end

            axi_write(9'h000, 32'd3);
            repeat (5) @(posedge clk);
            axi_read(9'h0F8, rd_drop);
            axi_read(9'h0FC, rd_stall);
            if (rd_drop != 32'd0 || rd_stall != 32'd0) begin
                $display("ERROR CTRL clear did not reset diagnostic counters drop=%0d stall=%0d", rd_drop, rd_stall);
                $fatal;
            end

            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h068, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_short_backpressure_no_frame_drop_case;
        begin
            run_backpressure_no_frame_drop_for_cycles(3000);
        end
    endtask

    task run_dma_rearm_gap_no_frame_drop_case;
        begin
            run_backpressure_no_frame_drop_for_cycles(300000);
        end
    endtask

    task run_backpressure_keeps_fixed_cnv_case;
        reg [31:0] rd;
        integer guard;
        integer edge_count;
        integer cycles_since_edge;
        reg cnv_d;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd100);
            axi_write(8'h74, 32'd0);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd100000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd4);
            wait (M_AXIS_TVALID);
            M_AXIS_TREADY = 1'b0;

            edge_count = 0;
            cycles_since_edge = 0;
            cnv_d = CNV_ADC;
            for (guard = 0; guard < 12000 && edge_count < 40; guard = guard + 1) begin
                @(posedge clk);
                if (CNV_ADC && !cnv_d) begin
                    if (edge_count != 0 && cycles_since_edge != 99) begin
                        $display("ERROR backpressure CNV period got=%0d exp_count=99 edge=%0d", cycles_since_edge, edge_count);
                        $fatal;
                    end
                    edge_count = edge_count + 1;
                    cycles_since_edge = 0;
                end else begin
                    cycles_since_edge = cycles_since_edge + 1;
                end
                cnv_d = CNV_ADC;
            end
            if (edge_count < 40) begin
                $display("ERROR backpressure fixed CNV insufficient edges=%0d", edge_count);
                $fatal;
            end
            axi_read(8'hF8, rd);
            if (rd != 32'd0) begin
                $display("ERROR finite AXIS backpressure during fixed CNV dropped frames count=%0d", rd);
                $fatal;
            end
            axi_read(8'hFC, rd);
            if (rd == 32'hDEADBEEF || rd == 32'd0) begin
                $display("ERROR AXIS stall max not exposed or not incremented value=0x%08x", rd);
                $fatal;
            end

            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h68, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_backpressure_does_not_stop_cnv_case;
        reg [31:0] rd;
        integer guard;
        integer cnv_edges;
        reg cnv_d;
        begin
            rst_n = 1'b0;
            M_AXIS_TREADY = 1'b1;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd0);
            axi_write(8'h74, 32'd20);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd100000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd3);
            wait (M_AXIS_TVALID);
            M_AXIS_TREADY = 1'b0;
            cnv_edges = 0;
            cnv_d = CNV_ADC;
            for (guard = 0; guard < 3000; guard = guard + 1) begin
                @(posedge clk);
                if (CNV_ADC && !cnv_d)
                    cnv_edges = cnv_edges + 1;
                cnv_d = CNV_ADC;
            end
            if (cnv_edges == 0) begin
                $display("ERROR AXIS backpressure stopped CNV");
                $fatal;
            end
            M_AXIS_TREADY = 1'b1;
            repeat (20) @(posedge clk);
            axi_read(8'hAC, rd);
            if ((rd & (1 << 4)) == 0) begin
                $display("ERROR stream_backpressure not set while dropping blocked packet");
                $fatal;
            end
            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h68, 32'd1);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_vm_overrun_case;
        reg [31:0] rd;
        begin
            axis_words = 0;
            tlast_count = 0;
            axi_write(8'h90, 32'd40000);
            axi_write(8'h74, 32'd1);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd0);
            wait (tlast_count == 1);
            axi_read(8'hAC, rd);
            if ((rd & (1 << 1)) != 0) begin
                $display("ERROR VM overrun should stay reserved in free-run mode");
                $fatal;
            end
        end
    endtask

    task run_mux_dummy_conversion_case;
        begin
            delayed_sdo_mode = 1'b1;
            mux_stale_sdo_model = 1'b1;
            mux_stale_seen = 8'd0;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            axis_words = 0;
            tlast_count = 0;
            capture_axis_packet = 1'b1;
            axis_capture_idx = 0;
            axi_write(8'h80, 32'd0);
            axi_write(8'h74, 32'd1);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd5);
            wait (tlast_count == 1);
            capture_axis_packet = 1'b0;
            repeat (5) @(posedge clk);
            expect_eq(axis_words, 32'd8, "mux dummy word count");
            expect_eq(sen_data0, 32'h00DE0000, "mux dummy CH1_SEN1");
            expect_eq(sen_data4, 32'h00CD0000, "mux dummy CH3_SEN1");
            expect_eq(sen_data3, 32'h00DDFFFD, "mux dummy CH2_SEN2");
            expect_eq(sen_data7, 32'h00CCFFFD, "mux dummy CH4_SEN2");
            expect_eq(axis_capture[0], 32'h00DE0000, "AXIS mux dummy CH1_SEN1");
            expect_eq(axis_capture[4], 32'h00CD0000, "AXIS mux dummy CH3_SEN1");
            expect_eq(axis_capture[3], 32'h00DDFFFD, "AXIS mux dummy CH2_SEN2");
            expect_eq(axis_capture[7], 32'h00CCFFFD, "AXIS mux dummy CH4_SEN2");
            delayed_sdo_mode = 1'b0;
            mux_stale_sdo_model = 1'b0;
            mux_stale_seen = 8'd0;
        end
    endtask

    task clear_mux_stale_count;
        integer i;
        begin
            for (i = 0; i < 8; i = i + 1)
                mux_stale_count[i] = 2'd0;
        end
    endtask

    task run_multi_dummy_conversion_case;
        begin
            delayed_sdo_mode = 1'b1;
            mux_multi_stale_sdo_model = 1'b1;
            mux_stale_sdo_model = 1'b0;
            mux_stale_seen = 8'd0;
            clear_mux_stale_count;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            axis_words = 0;
            tlast_count = 0;
            capture_axis_packet = 1'b1;
            axis_capture_idx = 0;
            axi_write(8'h80, 32'd0);
            axi_write(8'h74, 32'd1);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd6);
            wait (tlast_count == 1);
            capture_axis_packet = 1'b0;
            repeat (5) @(posedge clk);
            expect_eq(axis_words, 32'd8, "multi dummy word count");
            expect_eq(sen_data0, 32'h00DE0000, "multi dummy CH1_SEN1");
            expect_eq(sen_data4, 32'h00CD0000, "multi dummy CH3_SEN1");
            expect_eq(sen_data3, 32'h00DDFFFD, "multi dummy CH2_SEN2");
            expect_eq(sen_data7, 32'h00CCFFFD, "multi dummy CH4_SEN2");
            expect_eq(axis_capture[0], 32'h00DE0000, "AXIS multi dummy CH1_SEN1");
            expect_eq(axis_capture[4], 32'h00CD0000, "AXIS multi dummy CH3_SEN1");
            expect_eq(axis_capture[3], 32'h00DDFFFD, "AXIS multi dummy CH2_SEN2");
            expect_eq(axis_capture[7], 32'h00CCFFFD, "AXIS multi dummy CH4_SEN2");
            delayed_sdo_mode = 1'b0;
            mux_multi_stale_sdo_model = 1'b0;
            clear_mux_stale_count;
        end
    endtask

    task wait_axis_words;
        input integer target_count;
        integer guard;
        begin
            guard = 0;
            while (axis_capture_idx < target_count && guard < 20000) begin
                guard = guard + 1;
                @(posedge clk);
            end
            if (axis_capture_idx < target_count) begin
                $display("ERROR wait_axis_words timeout got=%0d target=%0d", axis_capture_idx, target_count);
                $fatal;
            end
        end
    endtask

    task wait_data_valid_for_coil;
        input [7:0] coil;
        input integer guard_limit;
        integer guard;
        begin
            guard = 0;
            while (!(data_valid_pulse && data_coil_id == coil) && guard < guard_limit) begin
                guard = guard + 1;
                @(posedge clk);
            end
            if (!(data_valid_pulse && data_coil_id == coil)) begin
                $display("ERROR data_valid timeout coil=%0d got=%0d", coil, data_coil_id);
                $fatal;
            end
        end
    endtask

    task run_free_run_continues_without_next_trigger_case;
        integer guard;
        integer valid_after_slot;
        integer cnv_after_slot;
        reg cnv_d;
        reg [31:0] rd;
        begin
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd0);
            axi_write(8'h74, 32'd0);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd3000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd0);
            wait_data_valid_for_coil(8'd0, 20000);
            repeat (4500) @(posedge clk);
            axi_read(8'h68, rd);
            if (rd[1] != 1'b1) begin
                $display("ERROR free-run cont_running dropped after slot boundary CONT_CTRL=0x%08x", rd);
                $fatal;
            end
            valid_after_slot = 0;
            cnv_after_slot = 0;
            cnv_d = CNV_ADC;
            for (guard = 0; guard < 6000; guard = guard + 1) begin
                @(posedge clk);
                if (data_valid_pulse)
                    valid_after_slot = valid_after_slot + 1;
                if (CNV_ADC && !cnv_d)
                    cnv_after_slot = cnv_after_slot + 1;
                cnv_d = CNV_ADC;
            end
            if (valid_after_slot == 0 || cnv_after_slot == 0) begin
                $display("ERROR free-run stopped without next trigger valid=%0d cnv=%0d", valid_after_slot, cnv_after_slot);
                $fatal;
            end
            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_pending_trigger_chains_slot_case;
        begin
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd0);
            axi_write(8'h74, 32'd0);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd3000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd0);
            wait_data_valid_for_coil(8'd0, 20000);
            pulse_trigger(8'd1);
            wait_data_valid_for_coil(8'd1, 20000);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_early_trigger_does_not_truncate_slot_case;
        integer guard;
        reg saw_next_slot_early;
        begin
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd0);
            axi_write(8'h74, 32'd0);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd3000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd0);
            wait_data_valid_for_coil(8'd0, 20000);
            pulse_trigger(8'd1);
            saw_next_slot_early = 1'b0;
            for (guard = 0; guard < 1500; guard = guard + 1) begin
                @(posedge clk);
                if (data_valid_pulse && data_coil_id == 8'd1)
                    saw_next_slot_early = 1'b1;
            end
            if (saw_next_slot_early) begin
                $display("ERROR early trigger truncated current slot before SLOT_TICKS elapsed");
                $fatal;
            end
            wait_data_valid_for_coil(8'd1, 20000);
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_early_trigger_expected_rounds_status_case;
        reg saw_round_short;
        begin
            rst_n = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            axis_words = 0;
            tlast_count = 0;
            clear_custom_adc_words;
            axi_write(8'h00, 32'd1);
            wait_cfg_done;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd0);
            axi_write(8'h74, 32'd3);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd100000);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd0);
            wait_data_valid_for_coil(8'd0, 20000);
            pulse_trigger(8'd1);
            saw_round_short = 1'b0;
            while (tlast_count == 0) begin
                @(posedge clk);
                if (dut.slot_status_latched[2])
                    saw_round_short = 1'b1;
            end
            if (saw_round_short) begin
                $display("ERROR early trigger marked ROUND_SHORT before expected rounds reached");
                $fatal;
            end
            if (dut.slot_last_count[0] !== 16'd3) begin
                $display("ERROR early trigger slot0 last_count=%0d", dut.slot_last_count[0]);
                $fatal;
            end
            if (dut.slot_status_latched[2]) begin
                $display("ERROR early trigger marked ROUND_SHORT despite expected rounds reached status=0x%02x", dut.slot_status_latched);
                $fatal;
            end
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_free_run_negative_code_case;
        reg [31:0] rd;
        integer guard;
        reg saw_vm_mux;
        begin
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            clear_custom_adc_words;
            set_adc_word_pair(3'd0, 24'h000101, 24'h000201);
            set_adc_word_pair(3'd1, 24'h000102, 24'h000202);
            set_adc_word_pair(3'd2, 24'h000103, 24'hF00000);
            set_adc_word_pair(3'd3, 24'h000104, 24'h800123);
            set_adc_word_pair(3'd4, 24'hBAD001, 24'hBAD101);
            set_adc_word_pair(3'd5, 24'hBAD002, 24'hBAD102);
            set_adc_word_pair(3'd6, 24'hBAD003, 24'hBAD103);
            set_adc_word_pair(3'd7, 24'hBAD004, 24'hBAD104);
            axis_words = 0;
            tlast_count = 0;
            cnv_edge_count = 0;
            cnv_gap_len = 0;
            cnv_gap_max = 0;
            capture_axis_packet = 1'b1;
            axis_capture_idx = 0;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd50);
            axi_write(8'h74, 32'd0);
            axi_write(8'h78, 32'd10);
            axi_write(8'h90, 32'd0);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hA8, 32'd312500);
            axi_write(8'hAC, 32'hFFFFFFFF);
            saw_vm_mux = 1'b0;
            pulse_trigger(8'd0);
            for (guard = 0; guard < 2000 && axis_capture_idx < 8; guard = guard + 1) begin
                if (cnv_edge_count == 0 && SW8_ADDR >= 3'd4)
                    saw_vm_mux = 1'b1;
                @(posedge clk);
            end
            if (saw_vm_mux) begin
                $display("ERROR free-run trigger should start first SEN CNV from S1-S4, saw VM mux address");
                $fatal;
            end
            wait_axis_words(8);
            capture_axis_packet = 1'b0;
            for (guard = 0; guard < 20000 && cnv_edge_count < 9; guard = guard + 1)
                @(posedge clk);
            if (cnv_edge_count < 9 || cnv_gap_max > 130) begin
                $display("ERROR free-run CNV gap too large edges=%0d max_gap=%0d", cnv_edge_count, cnv_gap_max);
                $fatal;
            end
            repeat (5) @(posedge clk);
            expect_eq(axis_capture[0], 32'h00FFFEFF, "free-run word0 CH1_SEN1");
            expect_eq(axis_capture[1], 32'h00FFFEFE, "free-run word1 CH1_SEN2");
            expect_eq(axis_capture[2], 32'h00FFFEFD, "free-run word2 CH2_SEN1");
            expect_eq(axis_capture[3], 32'h00FFFEFC, "free-run word3 CH2_SEN2");
            expect_eq(axis_capture[4], 32'h00FFFDFF, "free-run word4 CH3_SEN1");
            expect_eq(axis_capture[5], 32'h00FFFDFE, "free-run word5 CH3_SEN2");
            expect_eq(axis_capture[6], 32'h00100000, "free-run word6 CH4_SEN1 keeps sign bit");
            expect_eq(axis_capture[7], 32'h007FFEDD, "free-run word7 CH4_SEN2 keeps sign bit");
            expect_eq(sen_data6, 32'h00100000, "free-run sen_data6 keeps negative raw24");
            expect_eq(sen_data7, 32'h007FFEDD, "free-run sen_data7 keeps negative raw24");
            axi_read(8'h84, rd);
            if (rd[17]) begin
                $display("ERROR VM phase should be reserved during free-run SEN path dbg=0x%08x", rd);
                $fatal;
            end
            axi_read(8'hD4, rd); expect_eq(rd, 32'h00100000, "CH4_SEN1_MIN keeps negative raw24");
            axi_read(8'hD8, rd); expect_eq(rd, 32'h00100000, "CH4_SEN1_MAX keeps negative raw24");
            axi_read(8'hDC, rd);
            if (rd != 32'd0) begin
                $display("ERROR CH4_SEN1_NEG_COUNT incremented after polarity correction count=%0d", rd);
                $fatal;
            end
            axi_read(8'hE0, rd); expect_eq(rd, 32'h007FFEDD, "CH4_SEN2_MIN keeps negative raw24");
            axi_read(8'hE4, rd); expect_eq(rd, 32'h007FFEDD, "CH4_SEN2_MAX keeps negative raw24");
            axi_read(8'hE8, rd);
            if (rd != 32'd0) begin
                $display("ERROR CH4_SEN2_NEG_COUNT incremented after polarity correction count=%0d", rd);
                $fatal;
            end
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_sck_launched_sdo_case;
        begin
            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            sdo_launch_after_sck = 1'b1;
            clear_custom_adc_words;
            set_adc_word_pair(3'd0, 24'h000101, 24'h000201);
            set_adc_word_pair(3'd1, 24'h000102, 24'h000202);
            set_adc_word_pair(3'd2, 24'h000103, 24'hF00000);
            set_adc_word_pair(3'd3, 24'h000104, 24'h800123);
            axis_words = 0;
            tlast_count = 0;
            capture_axis_packet = 1'b1;
            axis_capture_idx = 0;
            axi_write(8'h80, 32'd0);
            axi_write(8'h10, 32'h00000040);
            axi_write(8'h68, 32'd1);
            axi_write(8'h6C, 32'd50);
            axi_write(8'h74, 32'd1);
            axi_write(8'h78, 32'd10);
            axi_write(8'hA0, 32'd0);
            axi_write(8'hA4, 32'd0);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd7);
            wait (tlast_count == 1);
            capture_axis_packet = 1'b0;
            repeat (5) @(posedge clk);
            expect_eq(axis_capture[6], 32'h00100000, "SCK-launched word6 CH4_SEN1 keeps first nibble");
            expect_eq(axis_capture[7], 32'h007FFEDD, "SCK-launched word7 CH4_SEN2 keeps first nibble");
            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
            sdo_launch_after_sck = 1'b0;
        end
    endtask

    task run_gain_transition_pending_next_slot_case;
        reg [31:0] rd;
        begin
            rst_n = 1'b0;
            gain_transition_active = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);

            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            axis_words = 0;
            tlast_count = 0;
            clear_custom_adc_words;

            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h080, 32'd0);
            axi_write(9'h010, 32'h00000001);
            axi_write(9'h068, 32'd1);
            axi_write(9'h06C, 32'd0);
            axi_write(9'h074, 32'd3);
            axi_write(9'h078, 32'd10);
            axi_write(9'h090, 32'd0);
            axi_write(9'h094, 32'd20);
            axi_write(9'h098, 32'd1);
            axi_write(9'h09C, 32'd10);
            axi_write(9'h0A0, 32'd0);
            axi_write(9'h0A4, 32'd0);
            axi_write(9'h0A8, 32'd100000);
            axi_write(9'h0AC, 32'hFFFFFFFF);

            gain_transition_active = 1'b1;
            repeat (200) @(posedge clk);
            gain_transition_active = 1'b0;
            repeat (10) @(posedge clk);

            pulse_trigger(8'd1);
            wait_data_valid_for_coil(8'd1, 40000);
            axi_read(9'h0AC, rd);
            if (rd[7] !== 1'b1) begin
                $display("ERROR pending gain transition did not mark next slot invalid status=0x%08x", rd);
                $fatal;
            end

            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_gain_transition_invalid_status_case;
        reg [31:0] rd;
        begin
            rst_n = 1'b0;
            gain_transition_active = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);

            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            axis_words = 0;
            tlast_count = 0;
            clear_custom_adc_words;

            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h080, 32'd0);
            axi_write(9'h010, 32'h00000001);
            axi_write(9'h068, 32'd1);
            axi_write(9'h06C, 32'd0);
            axi_write(9'h074, 32'd3);
            axi_write(9'h078, 32'd10);
            axi_write(9'h090, 32'd0);
            axi_write(9'h094, 32'd20);
            axi_write(9'h098, 32'd1);
            axi_write(9'h09C, 32'd10);
            axi_write(9'h0A0, 32'd0);
            axi_write(9'h0A4, 32'd0);
            axi_write(9'h0A8, 32'd100000);
            axi_write(9'h0AC, 32'hFFFFFFFF);

            pulse_trigger(8'd0);
            repeat (80) @(posedge clk);
            gain_transition_active = 1'b1;
            repeat (200) @(posedge clk);
            gain_transition_active = 1'b0;

            wait_data_valid_for_coil(8'd0, 40000);
            axi_read(9'h0AC, rd);
            if (rd[7] !== 1'b1) begin
                $display("ERROR gain transition did not mark SLOT_GAIN_INVALID status=0x%08x", rd);
                $fatal;
            end
            axi_read(9'h100, rd);
            if (rd[2] !== 1'b1) begin
                $display("ERROR gain transition did not mark VM gain invalid vm_status=0x%08x", rd);
                $fatal;
            end

            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_gain_transition_sticky_until_w1c_case;
        reg [31:0] rd;
        begin
            rst_n = 1'b0;
            gain_transition_active = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);

            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            axis_words = 0;
            tlast_count = 0;
            clear_custom_adc_words;

            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h080, 32'd0);
            axi_write(9'h010, 32'h00000001);
            axi_write(9'h068, 32'd1);
            axi_write(9'h06C, 32'd0);
            axi_write(9'h074, 32'd3);
            axi_write(9'h078, 32'd10);
            axi_write(9'h090, 32'd0);
            axi_write(9'h094, 32'd20);
            axi_write(9'h098, 32'd1);
            axi_write(9'h09C, 32'd10);
            axi_write(9'h0A0, 32'd0);
            axi_write(9'h0A4, 32'd0);
            axi_write(9'h0A8, 32'd100000);
            axi_write(9'h0AC, 32'hFFFFFFFF);

            pulse_trigger(8'd0);
            repeat (80) @(posedge clk);
            gain_transition_active = 1'b1;
            repeat (200) @(posedge clk);
            gain_transition_active = 1'b0;
            wait_data_valid_for_coil(8'd0, 40000);

            axi_read(9'h0AC, rd);
            if (rd[7] !== 1'b1) begin
                $display("ERROR gain invalid should remain sticky until W1C status=0x%08x", rd);
                $fatal;
            end
            axi_write(9'h0AC, 32'h00000080);
            repeat (5) @(posedge clk);
            axi_read(9'h0AC, rd);
            if (rd[7] !== 1'b0) begin
                $display("ERROR gain invalid W1C did not clear status=0x%08x", rd);
                $fatal;
            end

            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_gain_transition_completed_slot_status_case;
        reg [31:0] rd0;
        reg [31:0] rd1;
        begin
            rst_n = 1'b0;
            gain_transition_active = 1'b0;
            repeat (10) @(posedge clk);
            rst_n = 1'b1;
            repeat (70) @(posedge clk);

            delayed_sdo_mode = 1'b1;
            custom_sdo_model = 1'b1;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
            axis_words = 0;
            tlast_count = 0;
            clear_custom_adc_words;

            axi_write(9'h000, 32'd1);
            wait_cfg_done;
            axi_write(9'h080, 32'd0);
            axi_write(9'h010, 32'h00000001);
            axi_write(9'h068, 32'd1);
            axi_write(9'h06C, 32'd0);
            axi_write(9'h074, 32'd3);
            axi_write(9'h078, 32'd10);
            axi_write(9'h090, 32'd0);
            axi_write(9'h094, 32'd20);
            axi_write(9'h098, 32'd1);
            axi_write(9'h09C, 32'd10);
            axi_write(9'h0A0, 32'd0);
            axi_write(9'h0A4, 32'd0);
            axi_write(9'h0A8, 32'd100000);
            axi_write(9'h0AC, 32'hFFFFFFFF);

            pulse_trigger(8'd0);
            repeat (80) @(posedge clk);
            gain_transition_active = 1'b1;
            repeat (200) @(posedge clk);
            gain_transition_active = 1'b0;
            wait (tlast_count == 1);

            pulse_trigger(8'd1);
            wait (tlast_count == 2);

            axi_read(9'h124, rd0);
            axi_read(9'h128, rd1);
            if (rd0[7] !== 1'b1 || rd0[5] !== 1'b1) begin
                $display("ERROR slot0 completed status should record gain_invalid+packet_done status=0x%08x", rd0);
                $fatal;
            end
            if (rd1[7] !== 1'b0 || rd1[5] !== 1'b1) begin
                $display("ERROR slot1 completed status should not inherit gain_invalid status=0x%08x", rd1);
                $fatal;
            end

            delayed_sdo_mode = 1'b0;
            custom_sdo_model = 1'b0;
        end
    endtask

    task run_delayed_sdo_case;
        begin
            delayed_sdo_mode = 1'b1;
            sdo_reverse_model = 1'b0;
            axis_words = 0;
            tlast_count = 0;
            axi_write(8'h80, 32'd0);
            axi_write(8'h74, 32'd1);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd3);
            capture_axis_packet = 1'b1;
            axis_capture_idx = 0;
            wait (tlast_count == 1);
            capture_axis_packet = 1'b0;
            repeat (5) @(posedge clk);
            expect_eq(sen_data0, 32'h00EDCBAA, "delayed SDO CH1_SEN1");
            expect_eq(sen_data4, 32'h00543211, "delayed SDO CH3_SEN1");
            expect_eq(sen_data3, 32'h00EDCBA7, "delayed SDO CH2_SEN2");
            expect_eq(sen_data7, 32'h00543214, "delayed SDO CH4_SEN2");
            expect_eq(axis_capture[0], 32'h00EDCBAA, "AXIS CH1_SEN1");
            expect_eq(axis_capture[4], 32'h00543211, "AXIS CH3_SEN1");
            expect_eq(axis_capture[3], 32'h00EDCBA7, "AXIS CH2_SEN2");
            expect_eq(axis_capture[7], 32'h00543214, "AXIS CH4_SEN2");
            sdo_reverse_model = 1'b1;
            axis_words = 0;
            tlast_count = 0;
            capture_axis_packet = 1'b1;
            axis_capture_idx = 0;
            axi_write(8'h80, 32'd1);
            axi_write(8'h74, 32'd1);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd3);
            wait (tlast_count == 1);
            capture_axis_packet = 1'b0;
            repeat (5) @(posedge clk);
            expect_eq(axis_capture[0], 32'h00EDCBAA, "AXIS reverse CH1_SEN1");
            expect_eq(axis_capture[4], 32'h00543211, "AXIS reverse CH3_SEN1");
            expect_eq(axis_capture[3], 32'h00EDCBA7, "AXIS reverse CH2_SEN2");
            expect_eq(axis_capture[7], 32'h00543214, "AXIS reverse CH4_SEN2");
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b1;
            axis_words = 0;
            tlast_count = 0;
            capture_axis_packet = 1'b1;
            axis_capture_idx = 0;
            axi_write(8'h80, 32'd2);
            axi_write(8'h74, 32'd1);
            axi_write(8'hAC, 32'hFFFFFFFF);
            pulse_trigger(8'd3);
            wait (tlast_count == 1);
            capture_axis_packet = 1'b0;
            repeat (5) @(posedge clk);
            expect_eq(axis_capture[0], 32'h00EDCBAA, "AXIS single CH1_SEN1");
            expect_eq(axis_capture[4], 32'h00543211, "AXIS single CH3_SEN1");
            expect_eq(axis_capture[3], 32'h00EDCBA7, "AXIS single CH2_SEN2");
            expect_eq(axis_capture[7], 32'h00543214, "AXIS single CH4_SEN2");
            delayed_sdo_mode = 1'b0;
            sdo_reverse_model = 1'b0;
            sdo_single_model = 1'b0;
        end
    endtask

    initial begin
        #100000000;
        $display("ERROR simulation timeout");
        $fatal;
    end

    initial begin
        awaddr=0; awvalid=0; wdata=0; wstrb=4'hF; wvalid=0; bready=0;
        araddr=0; arvalid=0; rready=0;
        adc_trigger=0; coil_id_in=0; gain_transition_active=0; M_AXIS_TREADY=1;
        delayed_sdo_mode=0; sdo_reverse_model=0; sdo_single_model=0; sdo_launch_after_sck=0; mux_stale_sdo_model=0; mux_multi_stale_sdo_model=0; custom_sdo_model=0; hold_busy_during_cont=0; busy_hold_cycles=16'd26; adc_read_mux=0; sw8_addr_d=0; mux_age=0; adc_read_stale=0; cnv_adc_d=0; mux_stale_seen=0; vm_clean_phase_active=0; vm_clean_seen=0; vm_clean_current_mux=0; vm_clean_expected_mux=0; vm_clean_guard=0;
        clear_mux_stale_count;
        clear_custom_adc_words;
        adc_a_word=0; adc_b_word=0; sdo_bit_idx=0;
        capture_axis_packet=0; axis_capture_idx=0;
        sdi_setup_violations=0; last_sdi_change_time=0;
        repeat (10) @(posedge clk);
        rst_n=1;
        repeat (10) @(posedge clk);
        if (RST_ADC !== 1'b0) begin
            $display("ERROR RST_ADC should stay low before AD4030 reset hold completes");
            $fatal;
        end
        repeat (70) @(posedge clk);
        if (RST_ADC !== 1'b1) begin
            $display("ERROR RST_ADC should release high after reset hold");
            $fatal;
        end

        axi_write(8'h00, 32'd1);
        wait_cfg_done;
        if (sdi_setup_violations != 0) begin
            $display("ERROR SDI changed on SCK rising edge count=%0d", sdi_setup_violations);
            $fatal;
        end
        if (cfg_gap_checks != 2 || cfg_gap_min < 8) begin
            $display("ERROR AD4030 config CS high gap too short checks=%0d min=%0d", cfg_gap_checks, cfg_gap_min);
            $fatal;
        end

        if ($test$plusargs("SCK_LAUNCHED_ONLY")) begin
            $display("RUN sck_launched_sdo_case");
            run_sck_launched_sdo_case;
            $display("tb_ad4030_continuous_window sck_launched_only completed");
            $finish;
        end
        if ($test$plusargs("CNV50_FAST_ONLY")) begin
            $display("RUN fixed_cnv_50_fast_settle_case");
            run_fixed_cnv_50_fast_settle_case;
            $display("tb_ad4030_continuous_window cnv50_fast_only completed");
            $finish;
        end
        if ($test$plusargs("ROUND50_ONLY")) begin
            $display("RUN round_limit_50clk_case");
            run_round_limit_50clk_case;
            $display("tb_ad4030_continuous_window round50_only completed");
            $finish;
        end
        if ($test$plusargs("COMPRESSED_VM_ONLY")) begin
            $display("RUN compressed_vm_unified_sen_start_case");
            run_compressed_vm_unified_sen_start_case;
            $display("tb_ad4030_continuous_window compressed_vm_only completed");
            $finish;
        end
        if ($test$plusargs("GAIN_SLOT_STATUS_ONLY")) begin
            $display("RUN gain_transition_completed_slot_status_case");
            run_gain_transition_completed_slot_status_case;
            $display("tb_ad4030_continuous_window gain_slot_status_only completed");
            $finish;
        end

        $display("RUN register_case");
        run_register_case;
        $display("RUN en2_packet_case");
        run_en2_packet_case;
        if (cnv_to_cs_checks == 0 || cnv_to_cs_min < 26) begin
            $display("ERROR AD4030 CNV-to-CS wait too short checks=%0d min=%0d", cnv_to_cs_checks, cnv_to_cs_min);
            $fatal;
        end
        if (cs_to_first_sck_checks == 0 || cs_to_first_sck_min < 2) begin
            $display("ERROR AD4030 CS-to-first-SCK gap too short checks=%0d min=%0d", cs_to_first_sck_checks, cs_to_first_sck_min);
            $fatal;
        end
        $display("RUN en1_vm_case");
        run_en1_vm_case;
        $display("RUN vm_window_s5_s8_case");
        run_vm_window_s5_s8_case;
        $display("RUN chained_vm_slot_case");
        run_chained_vm_slot_case;
        $display("RUN compressed_vm_unified_sen_start_case");
        run_compressed_vm_unified_sen_start_case;
        $display("RUN sen_switch_after_cnv_fall_case");
        run_sen_switch_after_cnv_fall_case;
        $display("RUN backpressure_case");
        run_backpressure_case;
        $display("RUN last_word_backpressure_case");
        run_last_word_backpressure_case;
        $display("RUN backpressure_does_not_stop_cnv_case");
        run_backpressure_does_not_stop_cnv_case;
        $display("RUN diag_counter_clear_case");
        run_diag_counter_clear_case;
        $display("RUN short_backpressure_no_frame_drop_case");
        run_short_backpressure_no_frame_drop_case;
        $display("RUN dma_rearm_gap_no_frame_drop_case");
        run_dma_rearm_gap_no_frame_drop_case;
        $display("RUN backpressure_keeps_fixed_cnv_case");
        run_backpressure_keeps_fixed_cnv_case;
        $display("RUN round_limit_50clk_case");
        run_round_limit_50clk_case;
        $display("RUN fixed_cnv_period_case");
        run_fixed_cnv_period_case;
        $display("RUN fixed_cnv_50_period_case");
        run_fixed_cnv_50_period_case;
        $display("RUN fixed_cnv_50_fast_settle_case");
        run_fixed_cnv_50_fast_settle_case;
        $display("RUN cnv_missed_when_period_too_short_case");
        run_cnv_missed_when_period_too_short_case;
        $display("RUN vm_overrun_case");
        run_vm_overrun_case;
        $display("RUN mux_dummy_conversion_case");
        run_mux_dummy_conversion_case;
        $display("RUN delayed_sdo_case");
        run_delayed_sdo_case;
        $display("RUN sck_launched_sdo_case");
        run_sck_launched_sdo_case;
        $display("RUN free_run_continues_without_next_trigger_case");
        run_free_run_continues_without_next_trigger_case;
        $display("RUN free_run_negative_code_case");
        run_free_run_negative_code_case;
        $display("RUN pending_trigger_chains_slot_case");
        run_pending_trigger_chains_slot_case;
        $display("RUN early_trigger_does_not_truncate_slot_case");
        run_early_trigger_does_not_truncate_slot_case;
        $display("RUN early_trigger_expected_rounds_status_case");
        run_early_trigger_expected_rounds_status_case;
        $display("RUN gain_transition_pending_next_slot_case");
        run_gain_transition_pending_next_slot_case;
        $display("RUN gain_transition_invalid_status_case");
        run_gain_transition_invalid_status_case;
        $display("RUN gain_transition_sticky_until_w1c_case");
        run_gain_transition_sticky_until_w1c_case;
        $display("RUN gain_transition_completed_slot_status_case");
        run_gain_transition_completed_slot_status_case;

        $display("tb_ad4030_continuous_window completed");
        $finish;
    end
endmodule
