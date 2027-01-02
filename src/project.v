/*
 * Template Copyright (c) 2026 Tiny Tapeout B.V.
 * SPDX-License-Identifier: Apache-2.0
 */

`default_nettype none

//      _~^~^~_
// (\)_/  o o  \_(/)   Ferris Labs - CMI/16
//    \_   w   _/
//   ///'-----'\\\
//   \\\       ///
// One core, 512-word I-SRAM, 512-word D-SRAM.
// Boot via ui[0] (sampled 1st cycle post-reset):
// 0: SPI mode 0 @ clk/2 (cs=uio[0], mosi=uio[1], miso=uio[2], sck=uio[3]; uio[6]=1)
// 1: Host clocks MSB-first on ui[2] via ui[1] (<= clk/6); uio untouched, lower ui[0] to run.
// All pins belong to program after boot.


module tt_um_cmi16 (
    input  wire [7:0] ui_in,    // Dedicated inputs
    output wire [7:0] uo_out,   // Dedicated outputs
    input  wire [7:0] uio_in,   // IOs: Input path
    output wire [7:0] uio_out,  // IOs: Output path
    output wire [7:0] uio_oe,   // IOs: Enable path (active high: 0=input, 1=output)
    input  wire       ena,      // always 1 when the design is powered, so you can ignore it
    input  wire       clk,      // clock
    input  wire       rst_n     // reset_n - low to reset
);

  // boot sel
  localparam FLASH_BITS = 14'd8224;   // 32 command/address bits + 512 * 16 data bits

  reg [2:0]  s0, s1;
  reg started, host, sck_q, loading, loaded, run, load_we;
  reg fsck, fcs_n;
  reg [13:0] fbit;
  reg [15:0] shreg;
  reg [3:0]  nbits;
  reg [8:0]  load_addr;

  wire sel = s1[0], sck = s1[1], sdi = s1[2];
  wire fmiso = uio_in[2];             // sck times this, so no synchroniser
  wire fmosi = fbit == 14'd6 || fbit == 14'd7;   // command 0x03, address 0

  always @(posedge clk) begin
    s0 <= ui_in[2:0];
    s1 <= s0;
    sck_q <= sck;
    load_we <= 0;
    if (load_we) load_addr <= load_addr + 9'd1;
    if (!rst_n) begin
      started <= 0; host <= 0; loading <= 0; loaded <= 0; run <= 0;
      fsck <= 0; fcs_n <= 1; fbit <= 0;
      nbits <= 0; load_addr <= 0; shreg <= 0;
    end else if (!started) begin
      started <= 1;
      host <= sel;
    end else if (loaded) begin
      run <= 1;
    end else if (host) begin
      if (sel) begin
        loading <= 1;
        if (loading && sck && !sck_q) begin
          shreg <= {shreg[14:0], sdi};
          nbits <= nbits + 4'd1;
          load_we <= nbits == 4'd15;
        end
      end else begin
        loaded <= 1;
      end
    end else if (fcs_n) begin
      if (fbit == 0) fcs_n <= 0;      // select flash
      else loaded <= 1;               // last word written
    end else if (!fsck) begin
      fsck <= 1;                      // rising edge: flash takes mosi, we take miso
      if (fbit >= 14'd32) begin
        shreg <= {shreg[14:0], fmiso};
        nbits <= nbits + 4'd1;
        load_we <= nbits == 4'd15;
      end
    end else begin
      fsck <= 0;
      fbit <= fbit + 14'd1;
      if (fbit == FLASH_BITS - 14'd1) fcs_n <= 1;
    end
  end

  wire booting = rst_n && started && !host && !loaded;

  // core & memories
  wire [8:0]  i_addr, d_addr;
  wire [15:0] i_data, d_rdata, d_wdata, pins_out;
  wire d_we;
  wire [7:0] cpu_oe;

  core cpu (
      .clk(clk), .run(run), .pins_in({uio_in, ui_in}), .pins_out(pins_out), .pins_oe(cpu_oe),
      .i_addr(i_addr), .i_data(i_data),
      .d_addr(d_addr), .d_we(d_we), .d_wdata(d_wdata), .d_rdata(d_rdata)
  );

  // The instance names are referenced by MACROS and PDN_MACRO_CONNECTIONS in src/config.json
  wire [8:0] imem_addr = loaded ? i_addr : load_addr;

  RM_IHPSG13_1P_512x16_c2_bm_bist imem (
      .A_CLK(clk), .A_MEN(rst_n), .A_WEN(load_we), .A_REN(~(load_we)), .A_ADDR(imem_addr),
      .A_DIN(shreg), .A_DLY(1'b1), .A_DOUT(i_data), .A_BM(16'hFFFF),
      .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
      .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
  );

  RM_IHPSG13_1P_512x16_c2_bm_bist dmem (
      .A_CLK(clk), .A_MEN(rst_n), .A_WEN(d_we), .A_REN(~(d_we)), .A_ADDR(d_addr),
      .A_DIN(d_wdata), .A_DLY(1'b1), .A_DOUT(d_rdata), .A_BM(16'hFFFF),
      .A_BIST_CLK(1'b0), .A_BIST_EN(1'b0), .A_BIST_MEN(1'b0), .A_BIST_WEN(1'b0),
      .A_BIST_REN(1'b0), .A_BIST_ADDR(9'd0), .A_BIST_DIN(16'd0), .A_BIST_BM(16'd0)
  );

  assign uo_out  = pins_out[7:0];
  // flash uio only when booting from it
  assign uio_out = booting ? {1'b0, 1'b1, 2'b00, fsck, 1'b0, fmosi, fcs_n} : pins_out[15:8];
  assign uio_oe = booting ? 8'h4B : cpu_oe;

  // List all unused inputs to prevent warnings
  wire _unused = &{ena, 1'b0};

endmodule
`default_nettype wire