`timescale 1ns / 1ps
//////////////////////////////////////////////////////////////////////////////
// CRC-8/MAXIM — Incremental (byte-at-a-time) combinational CRC calculator
// Polynomial: x^8 + x^5 + x^4 + 1 (0x31)
// Processes one byte per call, takes previous CRC state as input
//////////////////////////////////////////////////////////////////////////////
module crc8_byte (
    input  wire [7:0] data_in,   // 1 byte input
    input  wire [7:0] crc_in,    // previous CRC state (init = 0x00)
    output wire [7:0] crc_out    // updated CRC
);

    wire [7:0] c [0:8];
    assign c[0] = crc_in;

    genvar i;
    generate
        for (i = 0; i < 8; i = i + 1) begin : crc_step
            wire feedback = c[i][7] ^ data_in[7 - i]; // MSB-first
            assign c[i+1][7] = c[i][6];
            assign c[i+1][6] = c[i][5];
            assign c[i+1][5] = c[i][4] ^ feedback;    // x^5
            assign c[i+1][4] = c[i][3] ^ feedback;    // x^4
            assign c[i+1][3] = c[i][2];
            assign c[i+1][2] = c[i][1];
            assign c[i+1][1] = c[i][0];
            assign c[i+1][0] = feedback;               // x^0
        end
    endgenerate

    assign crc_out = c[8];

endmodule