`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////
// CRC-8/MAXIM — Combinational CRC calculator
// Polynomial: x^8 + x^5 + x^4 + 1 (0x31, init = 0x00)
// Input:  24 bits (3 bytes: header, coil_id, cycle_cnt)
// Output: 8-bit CRC, MSB-first processing
//
// Used by sync_frame_gen for RS-485 sync frame integrity check.
//////////////////////////////////////////////////////////////////////////////
module crc8 (
    input  wire [23:0] data_in,  // 3 bytes: {header, coil_id, cycle_cnt}
    output wire [7:0]  crc_out
);

    // Process all 24 bits MSB-first through CRC-8/MAXIM polynomial.
    // Bit-serial algorithm unrolled into combinational logic:
    //   for each bit (MSB first):
    //     if (crc[7] XOR data_bit) then crc = (crc << 1) XOR 0x31
    //     else                          crc = (crc << 1)

    // Use intermediate CRC values: crc[0] = init (0x00), crc[i+1] after bit i
    wire [7:0] c [0:24];
    assign c[0] = 8'h00;  // init value

    genvar i;
    generate
        for (i = 0; i < 24; i = i + 1) begin : crc_step
            wire feedback = c[i][7] ^ data_in[23 - i];  // MSB-first
            assign c[i+1][7] = c[i][6];
            assign c[i+1][6] = c[i][5];
            assign c[i+1][5] = c[i][4] ^ feedback;      // x^5
            assign c[i+1][4] = c[i][3] ^ feedback;      // x^4
            assign c[i+1][3] = c[i][2];
            assign c[i+1][2] = c[i][1];
            assign c[i+1][1] = c[i][0];
            assign c[i+1][0] = feedback;                 // x^0
        end
    endgenerate

    assign crc_out = c[24];

endmodule
