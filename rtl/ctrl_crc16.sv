// WMAS M2 CRC-16-CCITT-FALSE serial engine (D §2, M2-CTRL-1).
// Bit-exact target: wmas_ref/codec_decode.py::crc_bits as used by
// wmas_ref/ctrl_plane.py::dl_control_crc (poly 0x1021, init 0xFFFF, xorout 0,
// refin/refout false, MSB-first). Check value over "123456789" = 0x29B1.
// Usage: pulse crc_init for one cycle, then shift the 58 covered bits
// (24-bit header + 34 reserved, transmission order; CRC field and tail excluded)
// with crc_en=1, one bit per clock. crc holds the result after the last bit.
// ASSUMPTION A8: reset loads INIT so a payload may start immediately after reset.
`default_nettype none
module ctrl_crc16 (
    input  wire        clk,
    input  wire        rst_n,      // synchronous, active-low
    input  wire        crc_init,   // synchronous reload of INIT (priority over crc_en)
    input  wire        crc_en,     // shift one payload bit
    input  wire        crc_bit,    // MSB-first payload bit
    output wire [15:0] crc
);
  localparam [15:0] POLY   = 16'h1021;
  localparam [15:0] INIT   = 16'hFFFF;
  localparam [15:0] XOROUT = 16'h0000;

  reg [15:0] r;
  always @(posedge clk) begin
    if (!rst_n)        r <= INIT;
    else if (crc_init) r <= INIT;
    else if (crc_en) begin
      // mirrors crc_bits: msb=reg[15]; reg<<=1; if (msb^bit) reg^=poly
      if (r[15] ^ crc_bit) r <= {r[14:0], 1'b0} ^ POLY;
      else                 r <= {r[14:0], 1'b0};
    end
  end
  assign crc = r ^ XOROUT;
endmodule
`default_nettype wire
