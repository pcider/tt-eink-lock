/*
 * Copyright (c) 2026 cider
 * SPDX-License-Identifier: Apache-2.0
 *
 * Combinational 7-bit ASCII to 7-segment glyph lookup.
 * Exact mapping from .ref/ascii_glyphs.csv:
 *   seg[0] = a, seg[1] = b, seg[2] = c, seg[3] = d,
 *   seg[4] = e, seg[5] = f, seg[6] = g, seg[7] = error dot ("no glyph").
 */

`default_nettype none
`timescale 1ns / 1ps

module ascii_7seg (
    input  wire [6:0] ascii,
    output reg  [7:0] seg
);

    always @(*) begin
        case (ascii)
            7'h20: seg = 8'b0000_0000; // ' '
            7'h22: seg = 8'b0010_0010; // '"'
            7'h27: seg = 8'b0000_0010; // '''
            7'h2d: seg = 8'b0100_0000; // '-'
            7'h30: seg = 8'b0011_1111; // '0'
            7'h31: seg = 8'b0000_0110; // '1'
            7'h32: seg = 8'b0101_1011; // '2'
            7'h33: seg = 8'b0100_1111; // '3'
            7'h34: seg = 8'b0110_0110; // '4'
            7'h35: seg = 8'b0110_1101; // '5'
            7'h36: seg = 8'b0111_1101; // '6'
            7'h37: seg = 8'b0000_0111; // '7'
            7'h38: seg = 8'b0111_1111; // '8'
            7'h39: seg = 8'b0110_1111; // '9'
            7'h3d: seg = 8'b0100_1000; // '='
            7'h41, 7'h61: seg = 8'b0111_0111; // 'A', 'a'
            7'h42, 7'h62: seg = 8'b0111_1100; // 'B', 'b'
            7'h43, 7'h63: seg = 8'b0011_1001; // 'C', 'c'
            7'h44, 7'h64: seg = 8'b0101_1110; // 'D', 'd'
            7'h45, 7'h65: seg = 8'b0111_1001; // 'E', 'e'
            7'h46, 7'h66: seg = 8'b0111_0001; // 'F', 'f'
            7'h47, 7'h67: seg = 8'b0011_1101; // 'G', 'g'
            7'h48, 7'h68: seg = 8'b0111_0110; // 'H', 'h'
            7'h49, 7'h69: seg = 8'b0011_0000; // 'I', 'i'
            7'h4a, 7'h6a: seg = 8'b0001_1110; // 'J', 'j'
            7'h4b, 7'h6b: seg = 8'b0111_0101; // 'K', 'k'
            7'h4c, 7'h6c: seg = 8'b0011_1000; // 'L', 'l'
            7'h4d, 7'h6d: seg = 8'b0101_0101; // 'M', 'm'
            7'h4e, 7'h6e: seg = 8'b0101_0100; // 'N', 'n'
            7'h4f, 7'h6f: seg = 8'b0101_1100; // 'O', 'o'
            7'h50, 7'h70: seg = 8'b0111_0011; // 'P', 'p'
            7'h51, 7'h71: seg = 8'b0110_0111; // 'Q', 'q'
            7'h52, 7'h72: seg = 8'b0101_0000; // 'R', 'r'
            7'h53, 7'h73: seg = 8'b0110_1101; // 'S', 's'
            7'h54, 7'h74: seg = 8'b0111_1000; // 'T', 't'
            7'h55, 7'h75: seg = 8'b0011_1110; // 'U', 'u'
            7'h56, 7'h76: seg = 8'b0001_1100; // 'V', 'v'
            7'h57, 7'h77: seg = 8'b0010_1010; // 'W', 'w'
            7'h58, 7'h78: seg = 8'b0100_1001; // 'X', 'x'
            7'h59, 7'h79: seg = 8'b0110_1110; // 'Y', 'y'
            7'h5a, 7'h7a: seg = 8'b0101_1011; // 'Z', 'z'
            7'h5b: seg = 8'b0011_1001; // '['
            7'h5d: seg = 8'b0000_1111; // ']'
            7'h5f: seg = 8'b0000_1000; // '_'
            default: seg = 8'b1000_0000; // no glyph -> error dot
        endcase
    end

endmodule
