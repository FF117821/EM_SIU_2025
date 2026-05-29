`timescale 1ns / 1ps
//============================================================================
// tb_axi_dac_cal — Smoke testbench for axi_dac_cal
//
// Instantiates DUT, generates clock/reset, provides AXI-Lite write/read
// tasks, and runs test sections for AD5689 DAC calibration module.
//============================================================================
module tb_axi_dac_cal;

    parameter CLK_PERIOD = 10; // 100 MHz

    //------------------------------------------------------------------------
    // Clock & Reset
    //------------------------------------------------------------------------
    reg clk;
    reg rst_n;

    initial clk = 0;
    always #(CLK_PERIOD/2) clk = ~clk;

    //------------------------------------------------------------------------
    // AXI-Lite signals
    //------------------------------------------------------------------------
    reg  [5:0]  awaddr;
    reg         awvalid;
    wire        awready;

    reg  [31:0] wdata;
    reg  [3:0]  wstrb;
    reg         wvalid;
    wire        wready;

    wire [1:0]  bresp;
    wire        bvalid;
    reg         bready;

    reg  [5:0]  araddr;
    reg         arvalid;
    wire        arready;

    wire [31:0] rdata;
    wire [1:0]  rresp;
    wire        rvalid;
    reg         rready;

    //------------------------------------------------------------------------
    // DAC SPI signals
    //------------------------------------------------------------------------
    wire        dac_sync;
    wire        dac_sck;
    wire        dac_sdi;
    reg         dac_sdo;
    wire        dac_ldac;
    wire        dac_rst;

    //------------------------------------------------------------------------
    // SPI capture — record 24-bit frames from DAC_SYNC falling to rising
    //------------------------------------------------------------------------
    reg [23:0] spi_captured;
    reg [4:0]  spi_cap_cnt;
    reg        spi_capturing;
    reg [23:0] spi_frame_log [0:15];
    integer    spi_frame_count;

    always @(negedge dac_sync) begin
        spi_capturing <= 1'b1;
        spi_cap_cnt   <= 5'd0;
        spi_captured  <= 24'd0;
    end

    always @(negedge dac_sck) begin
        if (spi_capturing) begin
            spi_captured <= {spi_captured[22:0], dac_sdi};
            spi_cap_cnt  <= spi_cap_cnt + 1;
        end
    end

    always @(posedge dac_sync) begin
        spi_capturing <= 1'b0;
        if (spi_frame_count < 16) begin
            spi_frame_log[spi_frame_count] <= spi_captured;
            spi_frame_count = spi_frame_count + 1;
        end
    end

    //------------------------------------------------------------------------
    // SYNC falling-edge counter
    //------------------------------------------------------------------------
    reg [7:0] sync_fall_count;
    initial sync_fall_count = 8'd0;
    always @(negedge dac_sync) sync_fall_count <= sync_fall_count + 1;

    //------------------------------------------------------------------------
    // DUT Instantiation
    //------------------------------------------------------------------------
    axi_dac_cal #(
        .C_S_AXI_ADDR_WIDTH(6)
    ) dut (
        .S_AXI_ACLK    (clk),
        .S_AXI_ARESETN  (rst_n),
        .S_AXI_AWADDR   (awaddr),
        .S_AXI_AWVALID  (awvalid),
        .S_AXI_AWREADY  (awready),
        .S_AXI_WDATA    (wdata),
        .S_AXI_WSTRB    (wstrb),
        .S_AXI_WVALID   (wvalid),
        .S_AXI_WREADY   (wready),
        .S_AXI_BRESP    (bresp),
        .S_AXI_BVALID   (bvalid),
        .S_AXI_BREADY   (bready),
        .S_AXI_ARADDR   (araddr),
        .S_AXI_ARVALID  (arvalid),
        .S_AXI_ARREADY  (arready),
        .S_AXI_RDATA    (rdata),
        .S_AXI_RRESP    (rresp),
        .S_AXI_RVALID   (rvalid),
        .S_AXI_RREADY   (rready),
        .DAC_SYNC       (dac_sync),
        .DAC_SCK        (dac_sck),
        .DAC_SDI        (dac_sdi),
        .DAC_SDO        (dac_sdo),
        .DAC_LDAC       (dac_ldac),
        .DAC_RST        (dac_rst)
    );

    //------------------------------------------------------------------------
    // AXI-Lite Write Task
    //------------------------------------------------------------------------
    task axi_write;
        input [5:0]  addr;
        input [31:0] data;
        integer timeout;
        begin
            @(posedge clk);
            awaddr  <= addr;
            awvalid <= 1'b1;
            wdata   <= data;
            wstrb   <= 4'hF;
            wvalid  <= 1'b1;
            bready  <= 1'b1;

            timeout = 0;
            @(posedge clk);
            while (!awready && timeout < 100) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            awvalid <= 1'b0;

            timeout = 0;
            while (!wready && timeout < 100) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            wvalid <= 1'b0;

            timeout = 0;
            while (!bvalid && timeout < 100) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            @(posedge clk);
            bready <= 1'b0;
        end
    endtask

    //------------------------------------------------------------------------
    // AXI-Lite Read Task
    //------------------------------------------------------------------------
    task axi_read;
        input  [5:0]  addr;
        output [31:0] data;
        integer timeout;
        begin
            @(posedge clk);
            araddr  <= addr;
            arvalid <= 1'b1;
            rready  <= 1'b1;

            timeout = 0;
            @(posedge clk);
            while (!arready && timeout < 100) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            arvalid <= 1'b0;

            timeout = 0;
            while (!rvalid && timeout < 100) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            data   = rdata;
            @(posedge clk);
            rready <= 1'b0;
        end
    endtask

    //------------------------------------------------------------------------
    // Wait for SPI transaction to complete (SYNC goes high)
    //------------------------------------------------------------------------
    task wait_spi_done;
        integer timeout;
        begin
            timeout = 0;
            while (dac_sync == 1'b0 && timeout < 10000) begin
                @(posedge clk);
                timeout = timeout + 1;
            end
            // Wait a few more clocks for spi_busy to clear
            repeat (30) @(posedge clk);
        end
    endtask

    //------------------------------------------------------------------------
    // Stimulus & Test Sections
    //------------------------------------------------------------------------
    reg [31:0] rd_data;
    integer    pass_count;
    integer    fail_count;
    integer    spi_idx;
    reg        ref_on_seen;
    reg        ref_off_seen;

    initial begin
        // Initialise all inputs
        rst_n    = 0;
        awaddr   = 0;
        awvalid  = 0;
        wdata    = 0;
        wstrb    = 0;
        wvalid   = 0;
        bready   = 0;
        araddr   = 0;
        arvalid  = 0;
        rready   = 0;
        dac_sdo  = 0;
        spi_capturing = 0;
        spi_frame_count = 0;
        pass_count = 0;
        fail_count = 0;

        // Reset
        repeat (20) @(posedge clk);
        rst_n = 1;
        repeat (10) @(posedge clk);

        // ============================================================
        // Test 1: Read default register values
        // ============================================================
        $display("=== Test 1: Default register values ===");

        axi_read(6'h08, rd_data);
        if (rd_data[15:0] == 16'h8000) begin
            $display("  PASS: DAC_A_VAL default = 0x%04h", rd_data[15:0]);
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: DAC_A_VAL default = 0x%04h, expected 0x8000", rd_data[15:0]);
            fail_count = fail_count + 1;
        end

        axi_read(6'h0C, rd_data);
        if (rd_data[15:0] == 16'h8000) begin
            $display("  PASS: DAC_B_VAL default = 0x%04h", rd_data[15:0]);
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: DAC_B_VAL default = 0x%04h, expected 0x8000", rd_data[15:0]);
            fail_count = fail_count + 1;
        end

        axi_read(6'h10, rd_data);
        if (rd_data[15:0] == 16'h8000) begin
            $display("  PASS: CAL_TARGET default = 0x%04h", rd_data[15:0]);
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: CAL_TARGET default = 0x%04h, expected 0x8000", rd_data[15:0]);
            fail_count = fail_count + 1;
        end

        axi_read(6'h14, rd_data);
        if (rd_data[15:0] == 16'h0001) begin
            $display("  PASS: CAL_STEP default = 0x%04h", rd_data[15:0]);
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: CAL_STEP default = 0x%04h, expected 0x0001", rd_data[15:0]);
            fail_count = fail_count + 1;
        end

        // ============================================================
        // Test 2: Enable module — verify init sequence fires
        // ============================================================
        $display("=== Test 2: Init sequence on enable ===");
        axi_write(6'h00, 32'h0000_0003); // enable=1, dac_rst_n=1
        repeat (5000) @(posedge clk);

        if (sync_fall_count >= 4) begin
            $display("  PASS: Init sent %0d SPI frames (>=4)", sync_fall_count);
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: Init sent %0d SPI frames (expected >=4)", sync_fall_count);
            fail_count = fail_count + 1;
        end

        if (dac_ldac == 1'b0) begin
            $display("  PASS: DAC_LDAC tied low");
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: DAC_LDAC = %b", dac_ldac);
            fail_count = fail_count + 1;
        end

        ref_on_seen  = 1'b0;
        ref_off_seen = 1'b0;
        for (spi_idx = 0; spi_idx < spi_frame_count; spi_idx = spi_idx + 1) begin
            if (spi_frame_log[spi_idx] == 24'h700000)
                ref_on_seen = 1'b1;
            if (spi_frame_log[spi_idx] == 24'h700001)
                ref_off_seen = 1'b1;
        end
        if (ref_on_seen && !ref_off_seen) begin
            $display("  PASS: internal reference remains enabled");
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: internal reference on=%0d off=%0d, expected on=1 off=0", ref_on_seen, ref_off_seen);
            fail_count = fail_count + 1;
        end

        // ============================================================
        // Test 3: Manual DAC write
        // ============================================================
        $display("=== Test 3: Manual DAC A write ===");
        sync_fall_count = 0;
        axi_write(6'h08, 32'h0000_C000); // DAC_A_VAL = 0xC000
        repeat (5) @(posedge clk);
        axi_write(6'h00, 32'h0000_0103); // dac_a_wr_trig=1
        repeat (1500) @(posedge clk);

        if (sync_fall_count >= 1) begin
            $display("  PASS: DAC A write triggered SPI");
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: No SPI after DAC A trigger");
            fail_count = fail_count + 1;
        end

        axi_read(6'h08, rd_data);
        if (rd_data[15:0] == 16'hC000) begin
            $display("  PASS: DAC_A_VAL = 0x%04h", rd_data[15:0]);
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: DAC_A_VAL = 0x%04h, expected 0xC000", rd_data[15:0]);
            fail_count = fail_count + 1;
        end

        // ============================================================
        // Test 4: Cal step — positive error decreases DAC
        // ============================================================
        $display("=== Test 4: Cal step (positive error) ===");
        axi_write(6'h08, 32'h0000_8000); // DAC_A_VAL = 0x8000
        axi_write(6'h10, 32'h0000_8000); // CAL_TARGET = 0x8000
        axi_write(6'h14, 32'h0000_0010); // CAL_STEP = 16
        axi_write(6'h1C, 32'h0000_9000); // VM_LATEST = 0x9000 (> target)
        axi_write(6'h00, 32'h0000_0013); // cal_step_trig=1, ch_sel=A
        repeat (2000) @(posedge clk);

        axi_read(6'h18, rd_data);
        if ($signed(rd_data) > 0) begin
            $display("  PASS: CAL_ERROR positive (%0d)", $signed(rd_data));
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: CAL_ERROR = %0d, expected positive", $signed(rd_data));
            fail_count = fail_count + 1;
        end

        axi_read(6'h08, rd_data);
        if (rd_data[15:0] == 16'h7FF0) begin
            $display("  PASS: DAC_A_VAL = 0x%04h (decreased)", rd_data[15:0]);
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: DAC_A_VAL = 0x%04h, expected 0x7FF0", rd_data[15:0]);
            fail_count = fail_count + 1;
        end

        axi_read(6'h20, rd_data);
        if (rd_data[15:0] == 16'h0001) begin
            $display("  PASS: CAL_ITER_CNT = %0d", rd_data[15:0]);
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: CAL_ITER_CNT = %0d, expected 1", rd_data[15:0]);
            fail_count = fail_count + 1;
        end

        // Check and clear cal_done
        axi_read(6'h04, rd_data);
        if (rd_data[1]) begin
            $display("  PASS: cal_done set");
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: cal_done not set");
            fail_count = fail_count + 1;
        end
        axi_write(6'h04, 32'h0000_0002); // W1C
        axi_read(6'h04, rd_data);
        if (!rd_data[1]) begin
            $display("  PASS: cal_done cleared");
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: cal_done not cleared");
            fail_count = fail_count + 1;
        end

        // ============================================================
        // Test 5: Cal step — negative error increases DAC
        // ============================================================
        $display("=== Test 5: Cal step (negative error) ===");
        axi_write(6'h1C, 32'h0000_7000); // VM < target
        axi_write(6'h00, 32'h0000_0013);
        repeat (2000) @(posedge clk);

        axi_read(6'h18, rd_data);
        if ($signed(rd_data) < 0) begin
            $display("  PASS: CAL_ERROR negative");
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: CAL_ERROR should be negative");
            fail_count = fail_count + 1;
        end

        axi_read(6'h08, rd_data);
        if (rd_data[15:0] == 16'h8000) begin
            $display("  PASS: DAC_A_VAL = 0x%04h (increased)", rd_data[15:0]);
            pass_count = pass_count + 1;
        end else begin
            $display("  FAIL: DAC_A_VAL = 0x%04h, expected 0x8000", rd_data[15:0]);
            fail_count = fail_count + 1;
        end

        // ============================================================
        // Summary
        // ============================================================
        $display("");
        $display("========================================");
        $display("  PASS: %0d  FAIL: %0d", pass_count, fail_count);
        if (fail_count == 0)
            $display("  ALL TESTS PASSED");
        else
            $display("  SOME TESTS FAILED");
        $display("========================================");
        $finish;
    end

endmodule
