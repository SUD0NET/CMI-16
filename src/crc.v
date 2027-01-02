`default_nettype none

//      _~^~^~_
// (\)_/  o o  \_(/)   Ferris Labs - CMI/16 CRC module
//    \_   w   _/
//   ///'-----'\\\
//   \\\       ///
// 32-bit, MSB first, any polynomial.
// CRCs < 32b live in top bits (CRC_POLY! / CRC_INIT! clear low half).

module crc (
    input  wire        clk,
    input  wire        run,        // low: back to CRC-16/CCITT, state all ones
    input  wire        set_poly,   // CRC_POLY!   poly  = {wdata, 0}
    input  wire        set_init,   // CRC_INIT!   state = {wdata, 0}
    input  wire        set_polyl,  // CRC_POLYL!  low half of poly
    input  wire        set_initl,  // CRC_INITL!  low half of state
    input  wire        do_bit,     // CRC_BIT     one step with bit_in
    input  wire        do_byte,    // CRC_BYTE    eight steps with byte_in, bit 7 first
    input  wire [15:0] wdata,
    input  wire        bit_in,
    input  wire [7:0]  byte_in,
    output reg  [31:0] crc
);
  reg [31:0] poly;

  function [31:0] step(input [31:0] s, input b, input [31:0] p);
    step = {s[30:0], 1'b0} ^ (p & {32{s[31] ^ b}});
  endfunction

  // eight steps in one cycle; all inputs come from flip-flops
  reg [31:0] by_byte;
  integer k;
  always @* begin
    by_byte = crc;
    for (k = 7; k >= 0; k = k - 1) by_byte = step(by_byte, byte_in[k], poly);
  end

  always @(posedge clk) begin
    if (!run) begin
      crc  <= 32'hFFFF0000;
      poly <= 32'h10210000;
    end else begin
      if (set_poly)  poly       <= {wdata, 16'd0};
      if (set_polyl) poly[15:0] <= wdata;
      if (set_init)       crc       <= {wdata, 16'd0};
      else if (set_initl) crc[15:0] <= wdata;
      else if (do_byte)   crc       <= by_byte;
      else if (do_bit)    crc       <= step(crc, bit_in, poly);
    end
  end
endmodule
`default_nettype wire