`timescale 1ns / 1ps
//============================================================================
// Testbench for axi_ad4030_24 continuous acquisition mode
//
// Tests:
//   1. Continuous mode with limit=5 → verify 5 rounds, 40 stream words, 5 TLAST
//   2. Unlimited mode stopped by new trigger
//   3. Legacy single-shot mode still works
//============================================================================
module tb_ad4030_continuous;

    reg clk, rst_n;
    always #5 clk = ~clk;  // 100MHz

    // AXI-Lite signals
    reg  [7:0]  awaddr;
    reg         awvalid, wvalid;
    reg  [31:0] wdata;
    reg  [3:0]  wstrb;
    wire        awready, wready, bvalid;
    wire [1:0]  bresp;
    reg         bready;
    reg  [7:0]  araddr;
    reg         arvalid;
    wire        arready;
    wire [31:0] rdata;
    wire [1:0]  rresp;
    wire        rvalid;
    reg         rready;

    // Trigger
    reg        adc_trigger;
    reg  [7:0] coil_id_in;

    // ADC pins
    wire       RST_ADC, CNV_ADC, CS_ADC, SDI_ADC, SCK_ADC;
    reg        A_BUSY_SCKOUT, B_BUSY_SCKOUT;
    reg        A_SDO0, A_SDO1, A_SDO2, A_SDO3;
    reg        B_SDO0, B_SDO1, B_SDO2, B_SDO3;
    wire [2:0] SW8_ADDR;

    // Data output
    wire       data_valid_pulse;
    wire [7:0] data_coil_id;
    wire [23:0] sen_data0, sen_data1, sen_data2, sen_data3;
    wire [23:0] sen_data4, sen_data5, sen_data6, sen_data7;

    // AXI-Stream
    wire [31:0] m_axis_tdata;
    wire        m_axis_tvalid, m_axis_tlast;
    reg         m_axis_tready;

    axi_ad4030_24 #(.C_S_AXI_ADDR_WIDTH(8)) uut (
        .S_AXI_ACLK(clk), .S_AXI_ARESETN(rst_n),
        .S_AXI_AWADDR(awaddr), .S_AXI_AWVALID(awvalid), .S_AXI_AWREADY(awready),
        .S_AXI_WDATA(wdata), .S_AXI_WSTRB(wstrb), .S_AXI_WVALID(wvalid), .S_AXI_WREADY(wready),
        .S_AXI_BRESP(bresp), .S_AXI_BVALID(bvalid), .S_AXI_BREADY(bready),
        .S_AXI_ARADDR(araddr), .S_AXI_ARVALID(arvalid), .S_AXI_ARREADY(arready),
        .S_AXI_RDATA(rdata), .S_AXI_RRESP(rresp), .S_AXI_RVALID(rvalid), .S_AXI_RREADY(rready),
        .adc_trigger(adc_trigger), .coil_id_in(coil_id_in),
        .RST_ADC(RST_ADC), .CNV_ADC(CNV_ADC), .CS_ADC(CS_ADC),
        .SDI_ADC(SDI_ADC), .SCK_ADC(SCK_ADC),
        .A_BUSY_SCKOUT(A_BUSY_SCKOUT), .B_BUSY_SCKOUT(B_BUSY_SCKOUT),
        .A_SDO0(A_SDO0), .A_SDO1(A_SDO1), .A_SDO2(A_SDO2), .A_SDO3(A_SDO3),
        .B_SDO0(B_SDO0), .B_SDO1(B_SDO1), .B_SDO2(B_SDO2), .B_SDO3(B_SDO3),
        .SW8_ADDR(SW8_ADDR),
        .data_valid_pulse(data_valid_pulse), .data_coil_id(data_coil_id),
        .sen_data0(sen_data0), .sen_data1(sen_data1),
        .sen_data2(sen_data2), .sen_data3(sen_data3),
        .sen_data4(sen_data4), .sen_data5(sen_data5),
        .sen_data6(sen_data6), .sen_data7(sen_data7),
        .M_AXIS_TDATA(m_axis_tdata), .M_AXIS_TVALID(m_axis_tvalid),
        .M_AXIS_TREADY(m_axis_tready), .M_AXIS_TLAST(m_axis_tlast)
    );

    // --- AXI-Lite write task ---
    task axi_write(input [7:0] addr, input [31:0] d);
    begin
        @(posedge clk);
        awaddr  <= addr; awvalid <= 1; wdata <= d; wstrb <= 4'hF; wvalid <= 1;
        @(posedge clk);
        wait (awready && wready);
        @(posedge clk);
        awvalid <= 0; wvalid <= 0;
        wait (bvalid);
        @(posedge clk);
        bready <= 1; @(posedge clk); bready <= 0;
    end
    endtask

    // --- AXI-Lite read task ---
    reg [31:0] read_result;
    task axi_read(input [7:0] addr);
    begin
        @(posedge clk);
        araddr <= addr; arvalid <= 1;
        @(posedge clk);
        wait (arready);
        @(posedge clk);
        arvalid <= 0;
        wait (rvalid);
        read_result = rdata;
        @(posedge clk);
        rready <= 1; @(posedge clk); rready <= 0;
    end
    endtask

    // --- AXI-Stream capture ---
    integer stream_cnt;
    integer tlast_cnt;
    always @(posedge clk) begin
        if (!rst_n) begin
            stream_cnt <= 0;
            tlast_cnt  <= 0;
        end else if (m_axis_tvalid && m_axis_tready) begin
            stream_cnt <= stream_cnt + 1;
            if (m_axis_tlast) tlast_cnt <= tlast_cnt + 1;
        end
    end

    // --- data_valid_pulse counter ---
    integer dvp_cnt;
    always @(posedge clk) begin
        if (!rst_n) dvp_cnt <= 0;
        else if (data_valid_pulse) dvp_cnt <= dvp_cnt + 1;
    end

    // --- Simple ADC model: SDO lines driven to fixed pattern ---
    // All SDO high (all-ones data = 0xFFFFFF) for simplicity
    always @(*) begin
        A_SDO0 = 1'b1; A_SDO1 = 1'b1; A_SDO2 = 1'b1; A_SDO3 = 1'b1;
        B_SDO0 = 1'b1; B_SDO1 = 1'b1; B_SDO2 = 1'b1; B_SDO3 = 1'b1;
    end

    // --- Test sequence ---
    integer errors;
    initial begin
        clk = 0; rst_n = 0;
        awaddr = 0; awvalid = 0; wdata = 0; wstrb = 0; wvalid = 0; bready = 0;
        araddr = 0; arvalid = 0; rready = 0;
        adc_trigger = 0; coil_id_in = 0;
        A_BUSY_SCKOUT = 0; B_BUSY_SCKOUT = 0;
        m_axis_tready = 1;
        errors = 0;

        #100; rst_n = 1;
        #100;

        // =========================================================
        // Test 1: Continuous mode, limit=5
        // =========================================================
        $display("=== Test 1: Continuous mode, limit=5 ===");
        axi_write(8'h00, 32'h0001);      // CTRL: enable
        axi_write(8'h08, 32'd5);         // MUX_SETTLE: 5 clocks
        axi_write(8'h78, 32'd3);         // MUX_SETTLE_FAST: 3 clocks
        axi_write(8'h0C, 32'd2);         // CNV_WIDTH: 2
        axi_write(8'h68, 32'h0001);      // CONT_CTRL: enable
        axi_write(8'h6C, 32'd10);        // CONT_INTERVAL: 10 clocks
        axi_write(8'h74, 32'd5);         // CONT_LIMIT: 5 rounds

        coil_id_in = 8'd3;
        @(posedge clk); adc_trigger = 1;
        @(posedge clk); adc_trigger = 0;

        // Wait for completion (5 rounds × ~300 clks each + margins)
        #200000;

        axi_read(8'h70);  // CONT_COUNT
        if (read_result[15:0] != 16'd5) begin
            $display("FAIL: CONT_COUNT = %0d, expected 5", read_result[15:0]);
            errors = errors + 1;
        end else $display("PASS: CONT_COUNT = 5");

        if (stream_cnt != 40) begin
            $display("FAIL: stream_cnt = %0d, expected 40", stream_cnt);
            errors = errors + 1;
        end else $display("PASS: stream_cnt = 40");

        if (tlast_cnt != 1) begin
            $display("FAIL: tlast_cnt = %0d, expected 1", tlast_cnt);
            errors = errors + 1;
        end else $display("PASS: tlast_cnt = 1");

        if (dvp_cnt != 5) begin
            $display("FAIL: dvp_cnt = %0d, expected 5", dvp_cnt);
            errors = errors + 1;
        end else $display("PASS: dvp_cnt = 5");

        // =========================================================
        // Test 2: New trigger stops continuous
        // =========================================================
        $display("\n=== Test 2: Trigger stops continuous ===");
        // Reset counters by toggling reset
        rst_n = 0; #20; rst_n = 1; #100;

        axi_write(8'h00, 32'h0001);
        axi_write(8'h08, 32'd5);
        axi_write(8'h78, 32'd3);
        axi_write(8'h0C, 32'd2);
        axi_write(8'h68, 32'h0001);      // cont_enable
        axi_write(8'h6C, 32'd10);
        axi_write(8'h74, 32'd0);         // limit=0 (unlimited)

        coil_id_in = 8'd4;
        @(posedge clk); adc_trigger = 1;
        @(posedge clk); adc_trigger = 0;

        // Let it run
        #50000;

        // Verify it's running
        axi_read(8'h68);
        if (read_result[1] != 1'b1) begin
            $display("FAIL: cont_running not set during acquisition");
            errors = errors + 1;
        end else $display("PASS: cont_running set during acquisition");

        // Send new trigger to stop
        coil_id_in = 8'd5;
        @(posedge clk); adc_trigger = 1;
        @(posedge clk); adc_trigger = 0;

        #10000;

        axi_read(8'h68);
        if (read_result[1] != 1'b0) begin
            $display("FAIL: cont_running still set after new trigger");
            errors = errors + 1;
        end else $display("PASS: cont_running cleared by new trigger");

        // Verify some rounds were captured
        axi_read(8'h70);
        $display("INFO: rounds captured before stop = %0d", read_result[15:0]);
        if (read_result[15:0] == 0) begin
            $display("FAIL: no rounds captured");
            errors = errors + 1;
        end else $display("PASS: rounds > 0");

        // Test 2b: 停止后下一次触发必须能重新启动 continuous。
        coil_id_in = 8'd6;
        @(posedge clk); adc_trigger = 1;
        @(posedge clk); adc_trigger = 0;
        #50000;

        axi_read(8'h68);
        if (read_result[1] != 1'b1) begin
            $display("FAIL: continuous mode did not restart after stop");
            errors = errors + 1;
        end else $display("PASS: continuous mode restarted");

        axi_read(8'h70);
        if (read_result[15:0] == 0) begin
            $display("FAIL: CONT_COUNT stayed zero after restart");
            errors = errors + 1;
        end else $display("PASS: CONT_COUNT restarted to %0d", read_result[15:0]);

        // =========================================================
        // Test 3: Legacy mode still works
        // =========================================================
        $display("\n=== Test 3: Legacy single-shot mode ===");
        rst_n = 0; #20; rst_n = 1; #100;

        axi_write(8'h00, 32'h0001);      // enable
        axi_write(8'h08, 32'd5);         // MUX_SETTLE
        axi_write(8'h0C, 32'd2);         // CNV_WIDTH
        axi_write(8'h14, 32'd1);         // OVERSAMPLE: 2x (log2=1)
        axi_write(8'h68, 32'h0000);      // CONT_CTRL: disabled (legacy)

        coil_id_in = 8'd2;
        @(posedge clk); adc_trigger = 1;
        @(posedge clk); adc_trigger = 0;

        #100000;

        if (dvp_cnt != 1) begin
            $display("FAIL: legacy dvp_cnt = %0d, expected 1", dvp_cnt);
            errors = errors + 1;
        end else $display("PASS: legacy data_valid_pulse = 1");

        // Stream should be 0 (no AXI-Stream in legacy mode)
        if (stream_cnt != 0) begin
            $display("FAIL: legacy stream_cnt = %0d, expected 0", stream_cnt);
            errors = errors + 1;
        end else $display("PASS: no AXI-Stream in legacy mode");

        // =========================================================
        // Summary
        // =========================================================
        $display("\n========================================");
        if (errors == 0) $display("ALL TESTS PASSED (%0d/8)", 8);
        else $display("FAILED: %0d errors", errors);
        $display("========================================");
        $finish;
    end

    // Timeout watchdog
    initial begin
        #5000000;
        $display("TIMEOUT: simulation exceeded 5ms");
        $finish;
    end

endmodule
