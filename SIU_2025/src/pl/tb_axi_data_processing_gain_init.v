`timescale 1ns / 1ps

module tb_axi_data_processing_gain_init;

    reg clk;
    reg rst_n;

    reg  [7:0]  awaddr;
    reg         awvalid;
    wire        awready;
    reg  [31:0] wdata;
    reg  [3:0]  wstrb;
    reg         wvalid;
    wire        wready;
    wire [1:0]  bresp;
    wire        bvalid;
    reg         bready;

    reg  [7:0]  araddr;
    reg         arvalid;
    wire        arready;
    wire [31:0] rdata;
    wire [1:0]  rresp;
    wire        rvalid;
    reg         rready;

    reg         data_valid_pulse;
    reg  [7:0]  coil_id_in;
    reg  [23:0] sen_data0;
    reg  [23:0] sen_data1;
    reg  [23:0] sen_data2;
    reg  [23:0] sen_data3;
    reg  [23:0] sen_data4;
    reg  [23:0] sen_data5;
    reg  [23:0] sen_data6;
    reg  [23:0] sen_data7;

    wire io_cs;
    wire io_sck;
    wire io_si;
    reg  io_so;
    reg  io_int;
    wire hot_plug_irq;

    axi_data_processing #(
        .C_S_AXI_ADDR_WIDTH(8)
    ) dut (
        .S_AXI_ACLK(clk),
        .S_AXI_ARESETN(rst_n),
        .S_AXI_AWADDR(awaddr),
        .S_AXI_AWVALID(awvalid),
        .S_AXI_AWREADY(awready),
        .S_AXI_WDATA(wdata),
        .S_AXI_WSTRB(wstrb),
        .S_AXI_WVALID(wvalid),
        .S_AXI_WREADY(wready),
        .S_AXI_BRESP(bresp),
        .S_AXI_BVALID(bvalid),
        .S_AXI_BREADY(bready),
        .S_AXI_ARADDR(araddr),
        .S_AXI_ARVALID(arvalid),
        .S_AXI_ARREADY(arready),
        .S_AXI_RDATA(rdata),
        .S_AXI_RRESP(rresp),
        .S_AXI_RVALID(rvalid),
        .S_AXI_RREADY(rready),
        .data_valid_pulse(data_valid_pulse),
        .coil_id_in(coil_id_in),
        .sen_data0(sen_data0),
        .sen_data1(sen_data1),
        .sen_data2(sen_data2),
        .sen_data3(sen_data3),
        .sen_data4(sen_data4),
        .sen_data5(sen_data5),
        .sen_data6(sen_data6),
        .sen_data7(sen_data7),
        .IO_CS(io_cs),
        .IO_SCK(io_sck),
        .IO_SI(io_si),
        .IO_SO(io_so),
        .IO_INT(io_int),
        .hot_plug_irq(hot_plug_irq)
    );

    initial clk = 1'b0;
    always #5 clk = ~clk;

    task axi_write;
        input [7:0] addr;
        input [31:0] data;
        begin
            @(posedge clk);
            awaddr  <= addr;
            awvalid <= 1'b1;
            wdata   <= data;
            wstrb   <= 4'hF;
            wvalid  <= 1'b1;
            bready  <= 1'b1;
            @(posedge clk);
            while (!awready) @(posedge clk);
            awvalid <= 1'b0;
            while (!wready) @(posedge clk);
            wvalid <= 1'b0;
            while (!bvalid) @(posedge clk);
            @(posedge clk);
            bready <= 1'b0;
        end
    endtask

    reg        io_sck_d;
    reg [4:0]  spi_bit_count;
    reg [23:0] spi_shift;
    reg [23:0] spi_log [0:15];
    integer    spi_tx_count;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            io_sck_d      <= 1'b0;
            spi_bit_count <= 5'd0;
            spi_shift     <= 24'd0;
            spi_tx_count  <= 0;
        end else begin
            io_sck_d <= io_sck;
            if (io_cs) begin
                spi_bit_count <= 5'd0;
                spi_shift     <= 24'd0;
            end else if (!io_sck_d && io_sck) begin
                spi_shift <= {spi_shift[22:0], io_si};
                if (spi_bit_count == 5'd23) begin
                    if (spi_tx_count < 16)
                        spi_log[spi_tx_count] <= {spi_shift[22:0], io_si};
                    spi_tx_count  <= spi_tx_count + 1;
                    spi_bit_count <= 5'd0;
                    spi_shift     <= 24'd0;
                end else begin
                    spi_bit_count <= spi_bit_count + 1'b1;
                end
            end
        end
    end

    integer fail_cnt;

    task expect_spi;
        input integer index;
        input [23:0] expected;
        input [255:0] name;
        begin
            if (spi_log[index] === expected) begin
                $display("[PASS] %0s = 0x%06h", name, spi_log[index]);
            end else begin
                $display("[FAIL] %0s expected 0x%06h got 0x%06h", name, expected, spi_log[index]);
                fail_cnt = fail_cnt + 1;
            end
        end
    endtask

    initial begin
        rst_n = 1'b0;
        awaddr = 8'd0;
        awvalid = 1'b0;
        wdata = 32'd0;
        wstrb = 4'd0;
        wvalid = 1'b0;
        bready = 1'b0;
        araddr = 8'd0;
        arvalid = 1'b0;
        rready = 1'b0;
        data_valid_pulse = 1'b0;
        coil_id_in = 8'd0;
        sen_data0 = 24'd0;
        sen_data1 = 24'd0;
        sen_data2 = 24'd0;
        sen_data3 = 24'd0;
        sen_data4 = 24'd0;
        sen_data5 = 24'd0;
        sen_data6 = 24'd0;
        sen_data7 = 24'd0;
        io_so = 1'b0;
        io_int = 1'b1;
        fail_cnt = 0;

        repeat (10) @(posedge clk);
        rst_n = 1'b1;
        repeat (10) @(posedge clk);

        $display("=== 自动增益 MCP23S17 初始化测试 ===");
        axi_write(8'h00, 32'h00000007);

        repeat (9000) @(posedge clk);

        if (spi_tx_count >= 13) begin
            $display("[PASS] enable 后发出至少 13 个 SPI 初始化/同步事务: %0d", spi_tx_count);
        end else begin
            $display("[FAIL] enable 后应配置 HAEN/GPB 热插拔/IODIRA/GPIOA，期望 >=13 个事务，实际 %0d", spi_tx_count);
            fail_cnt = fail_cnt + 1;
        end

        expect_spi(0, 24'h400A08, "两片 IOCON.HAEN 地址使能");
        expect_spi(1, 24'h4001FF, "Dev1 IODIRB 全输入");
        expect_spi(2, 24'h4201FF, "Dev2 IODIRB 全输入");
        expect_spi(3, 24'h400D11, "Dev1 GPB0/4 上拉");
        expect_spi(4, 24'h420D11, "Dev2 GPB0/4 上拉");
        expect_spi(5, 24'h400511, "Dev1 GPB0/4 中断使能");
        expect_spi(6, 24'h420511, "Dev2 GPB0/4 中断使能");
        expect_spi(7, 24'h400900, "Dev1 GPB 按变化触发中断");
        expect_spi(8, 24'h420900, "Dev2 GPB 按变化触发中断");
        expect_spi(9, 24'h400000, "Dev1 IODIRA 输出方向");
        expect_spi(10, 24'h420000, "Dev2 IODIRA 输出方向");
        expect_spi(11, 24'h401200, "Dev1 GPIOA 初始增益");
        expect_spi(12, 24'h421200, "Dev2 GPIOA 初始增益");

        if (fail_cnt != 0) begin
            $display("[FAIL] 自动增益初始化缺少 IODIRA 配置，fail_cnt=%0d", fail_cnt);
            $finish;
        end

        $display("[PASS] 自动增益初始化序列正确");
        $finish;
    end

endmodule
