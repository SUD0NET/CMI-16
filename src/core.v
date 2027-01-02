`default_nettype none

//      _~^~^~_
// (\)_/  o o  \_(/)   Ferris Labs - CMI/16 core
//    \_   w   _/
//   ///'-----'\\\
//   \\\       ///
// 16-bit stack CPU with side-set and predication.
// One word takes one cycle, two words take two (duh).
// SYS instructions: OUT! OE! IN@ >R R> DMEM_ADDR! DMEM_WR! DMEM_RD@ SWAPB OVER
//                   CRC_POLY! CRC_INIT! CRC@ CRC_POLYL! CRC_INITL! CRCL@
// CRC ops (see crc.v): CRC_BIT CRC_BYTE
// Everything else (float, timers, shifter, etc.) is NOP.

module core (
    input  wire        clk,
    input  wire        run,      // low: held in reset
    input  wire [15:0] pins_in,  // {uio_in, ui_in}
    output reg  [15:0] pins_out, // {uio_out, uo_out}
    output reg  [7:0]  pins_oe,
    output wire [8:0]  i_addr,   // instruction SRAM
    input  wire [15:0] i_data,
    output wire [8:0]  d_addr,   // data SRAM
    output wire        d_we,
    output wire [15:0] d_wdata,
    input  wire [15:0] d_rdata
);
  localparam S_PRIME = 2'd0, S_EX = 2'd1, S_IMM = 2'd2, S_STALL = 2'd3;

  reg [1:0]  state;
  reg [8:0]  pc, dptr;
  reg [15:0] ir, stall;
  reg [15:0] ds [0:11];   // dstack, ds[0] is top
  reg [15:0] rs [0:11];   // rstack
  reg        c, wrote;
  reg        has_imm;      // execute with imm on i_data

  reg [15:0] sync1, sync2;
  always @(posedge clk) begin
    sync1 <= pins_in;
    sync2 <= sync1;
  end

  // decode
  wire [15:0] w0   = (state == S_IMM) ? ir : i_data;
  wire        len  = w0[15];
  wire [1:0]  pred = w0[14:13];
  wire [3:0]  op   = w0[12:9];
  wire [2:0]  flow = w0[8:6];
  wire [2:0]  sval = w0[5:3];
  wire [2:0]  bank = w0[2:0];

  // these ops use length bit to pick a function, not to take an imm
  wire no_imm = op == 4'h6 || op == 4'h7 || (op >= 4'hA && op <= 4'hE) ||
                (op == 4'hF && bank == 3'd2 && sval == 3'd7);
  wire wide = len && !no_imm;

  wire pred_ok = pred == 2'd0 || (pred == 2'd1 && c) || (pred == 2'd2 && !c) ||
                 (pred == 2'd3 && ds[0] == 16'd0);

  wire exec_cycle = (state == S_EX && !wide) || state == S_IMM;
  // DMEM_RD@ straight after DMEM_WR!: wait one cycle for single-port SRAM
  wire hazard = exec_cycle && wrote && pred_ok && !wide &&
                op == 4'hF && bank == 3'd1 && sval == 3'd2;
  wire go = exec_cycle && !hazard && pred_ok;

  wire flow_target = flow == 3'd2 || flow == 3'd5 || flow == 3'd7; // JMP CALL DELAY
  wire op_skipped  = flow == 3'd3 || flow == 3'd4 || flow == 3'd6 ||
                     (flow_target && (!wide || op == 4'h0));

  // exec
  wire [15:0] a = ds[0], b = ds[1];
  wire [15:0] x = has_imm ? i_data : a;     // right operand / SYS value
  wire [15:0] l = has_imm ? a : b;          // left operand
  wire [1:0]  binpop = wide ? 2'd1 : 2'd2;
  // Parallel-prefix adder and subtractor. Neither waits for op, which
  // only picks between the results at the end.
  wire [15:0] ap0 = l ^ x;
  wire [15:0] ag0 = (l & x) | {15'd0, ap0[0] & 1'b0};
  wire [15:0] ag1 = ag0 | (ap0 & {ag0[14:0], 1'b0});
  wire [15:0] ap1 = ap0 & {ap0[14:0], 1'b1};
  wire [15:0] ag2 = ag1 | (ap1 & {ag1[13:0], 2'b0});
  wire [15:0] ap2 = ap1 & {ap1[13:0], 2'b11};
  wire [15:0] ag3 = ag2 | (ap2 & {ag2[11:0], 4'b0});
  wire [15:0] ap3 = ap2 & {ap2[11:0], 4'hF};
  wire [15:0] ag4 = ag3 | (ap3 & {ag3[7:0], 8'b0});
  wire [15:0] ar  = ap0 ^ {ag4[14:0], 1'b0};
  wire [15:0] sp0 = l ^ ~x;
  wire [15:0] sg0 = (l & ~x) | {15'd0, sp0[0] & 1'b1};
  wire [15:0] sg1 = sg0 | (sp0 & {sg0[14:0], 1'b0});
  wire [15:0] sp1 = sp0 & {sp0[14:0], 1'b1};
  wire [15:0] sg2 = sg1 | (sp1 & {sg1[13:0], 2'b0});
  wire [15:0] sp2 = sp1 & {sp1[13:0], 2'b11};
  wire [15:0] sg3 = sg2 | (sp2 & {sg2[11:0], 4'b0});
  wire [15:0] sp3 = sp2 & {sp2[11:0], 4'hF};
  wire [15:0] sg4 = sg3 | (sp3 & {sg3[7:0], 8'b0});
  wire [15:0] sr  = sp0 ^ {sg4[14:0], 1'b1};
  wire        add_carry = ag4[15];
  wire        sub_borrow = ~sg4[15];

  wire [15:0] brev;
  genvar g;
  generate for (g = 0; g < 16; g = g + 1) begin : rev
    assign brev[g] = a[15-g];
  end endgenerate

  localparam R_ADD = 0,  R_SUB = 1,  R_AND = 2,   R_OR = 3,   R_XOR = 4,  R_SHL = 5;
  localparam R_SHR = 6,  R_CMP = 7,  R_DUP = 8,   R_BREV = 9, R_B = 10,   R_LIT = 11;
  localparam R_DEC = 12, R_PIN = 13, R_RS = 14,   R_DMEM = 15, R_SWAPB = 16;
  localparam R_CRC = 17, R_CRCL = 18;
  reg [18:0] rsel;               // one-hot: where new top comes from

  reg [1:0]  npop, npush;
  reg [15:0] v1;                        // new second
  reg        rpop, rpush, nc, nwrote, dwe, waiting;
  reg [15:0] rval, nstall, nout;
  reg [7:0]  noe;
  reg [8:0]  nptr, npc;
  // CRC unit commands, raised by decoder below
  reg         set_poly, set_init, set_polyl, set_initl, crc_do_bit, crc_do_byte;
  wire [31:0] crc;

  crc crc_unit (
      .clk(clk), .run(run),
      .set_poly(set_poly), .set_init(set_init), .set_polyl(set_polyl), .set_initl(set_initl),
      .do_bit(crc_do_bit), .do_byte(crc_do_byte),
      .wdata(x), .bit_in(c), .byte_in(a[7:0]), .crc(crc));

  always @* begin
    npop = 0; npush = 0; rsel = 0; v1 = 0; rpop = 0; rpush = 0; rval = 0;
    nc = c; nwrote = 0; dwe = 0; waiting = 0; nstall = 0;
    nout = pins_out; noe = pins_oe; nptr = dptr;
    set_poly = 0; set_init = 0; set_polyl = 0; set_initl = 0; crc_do_bit = 0; crc_do_byte = 0;
    npc = pc + (wide ? 9'd2 : 9'd1);

    if (go) begin
      // side-set reaches uo[2:0]
      if (op != 4'hF) nout[2:0] = (pins_out[2:0] & ~bank) | (sval & bank);

      if (!op_skipped) case (op)
        4'h0: if (wide) begin npush = 1; rsel[R_LIT] = 1; end             // LIT
        4'h1: begin npop = binpop; npush = 1; rsel[R_ADD] = 1; nc = add_carry; end
        4'h2: begin npop = binpop; npush = 1; rsel[R_SUB] = 1; nc = sub_borrow; end
        4'h3: begin npop = binpop; npush = 1; rsel[R_AND] = 1; end
        4'h4: begin npop = binpop; npush = 1; rsel[R_OR] = 1; end
        4'h5: begin npop = binpop; npush = 1; rsel[R_XOR] = 1; end
        4'h6: begin npop = 1; npush = 1; rsel[R_SHL] = 1; nc = a[15]; end
        4'h7: begin npop = 1; npush = 1; rsel[R_SHR] = 1; nc = a[0]; end
        4'h8: if (len) nc = |(a & i_data);                                // TST
              else begin npop = 2; npush = 1; rsel[R_CMP] = 1; end        // CMP
        4'h9: begin npush = 1; rsel[R_DUP] = 1; end                       // DUP
        4'hA: npop = len ? 2'd2 : 2'd1;                                   // DROP
        4'hB: if (len) begin npop = 1; npush = 1; rsel[R_BREV] = 1; end   // BITREV
              else begin npop = 2; npush = 2; rsel[R_B] = 1; v1 = a; end  // SWAP
        4'hE: if (len) crc_do_byte = 1; else crc_do_bit = 1;              // CRC_BYTE CRC_BIT
        4'hF: case ({bank, sval})
          {3'd0, 3'd2}: begin if (!wide) npop = 1; set_poly = 1; end                // CRC_POLY!
          {3'd0, 3'd3}: begin if (!wide) npop = 1; set_init = 1; end                // CRC_INIT!
          {3'd0, 3'd5}: if (!len) begin npush = 1; rsel[R_CRC] = 1; end             // CRC@
          {3'd0, 3'd0}: begin if (!wide) npop = 1; nout = x; end                    // OUT!
          {3'd0, 3'd1}: begin if (!wide) npop = 1; noe = x[7:0]; end                // OE!
          {3'd0, 3'd4}: if (!len) begin npush = 1; rsel[R_PIN] = 1; end             // IN@
          {3'd0, 3'd6}: begin npop = 1; rpush = 1; rval = a; end                    // >R
          {3'd0, 3'd7}: begin npush = 1; rsel[R_RS] = 1; rpop = 1; end              // R>
          {3'd1, 3'd0}: begin if (!wide) npop = 1; nptr = x[8:0]; end               // DMEM_ADDR!
          {3'd1, 3'd1}: begin if (!wide) npop = 1; dwe = 1; nwrote = 1; nptr = dptr + 9'd1; end
          {3'd1, 3'd2}: if (!wide) begin npush = 1; rsel[R_DMEM] = 1; nptr = dptr + 9'd1; end
          {3'd3, 3'd2}: begin npop = 1; npush = 1; rsel[R_SWAPB] = 1; end           // SWAPB
          {3'd3, 3'd3}: begin npush = 1; rsel[R_B] = 1; end                         // OVER
          {3'd3, 3'd4}: begin if (!wide) npop = 1; set_polyl = 1; end               // CRC_POLYL!
          {3'd3, 3'd5}: begin if (!wide) npop = 1; set_initl = 1; end               // CRC_INITL!
          {3'd3, 3'd6}: begin npush = 1; rsel[R_CRCL] = 1; end                      // CRCL@
          default: ;
        endcase
        default: ;
      endcase

      case (flow)
        3'd1: begin                                                       // RET
          npc = rpush ? rval[8:0] : rs[0][8:0];
          rpop = !rpush; rpush = 0;
        end
        3'd2: begin if (!wide) npop = 1; npc = x[8:0]; end                // JMP
        3'd3: begin                                                       // JZ
          npop = binpop;
          if (a == 16'd0) npc = wide ? i_data[8:0] : b[8:0];
        end
        3'd4: begin                                                       // DJNZ
          npop = 1;
          if (a != 16'd1) begin npush = 1; rsel[R_DEC] = 1; npc = wide ? i_data[8:0] : rs[0][8:0]; end
          else if (!wide) rpop = 1;
        end
        3'd5: begin                                                       // CALL
          if (!wide) npop = 1;
          rpush = 1; rval = {7'd0, npc}; npc = x[8:0];
        end
        3'd6:                                                             // WAIT
          if (|((sync2 ^ (wide ? i_data : b)) & a)) begin waiting = 1; npc = pc; end
          else npop = binpop;
        3'd7: begin if (!wide) npop = 1; nstall = x; end                  // DELAY
        default: ;
      endcase
    end
  end

  wire [15:0] v0 =
      ({16{rsel[R_ADD]}}   & ar) |
      ({16{rsel[R_SUB]}}   & sr) |
      ({16{rsel[R_AND]}}   & (l & x)) |
      ({16{rsel[R_OR]}}    & (l | x)) |
      ({16{rsel[R_XOR]}}   & (l ^ x)) |
      ({16{rsel[R_SHL]}}   & {a[14:0], len & c}) |
      ({16{rsel[R_SHR]}}   & {len & c, a[15:1]}) |
      ({16{rsel[R_CMP]}}   & {16{a == b}}) |
      ({16{rsel[R_DUP]}}   & (len ? a & i_data : a)) |
      ({16{rsel[R_BREV]}}  & brev) |
      ({16{rsel[R_B]}}     & b) |
      ({16{rsel[R_LIT]}}   & i_data) |
      ({16{rsel[R_DEC]}}   & (a - 16'd1)) |
      ({16{rsel[R_PIN]}}   & sync2) |
      ({16{rsel[R_RS]}}    & rs[0]) |
      ({16{rsel[R_DMEM]}}  & d_rdata) |
      ({16{rsel[R_SWAPB]}} & {a[7:0], a[15:8]}) |
      ({16{rsel[R_CRC]}}   & crc[31:16]) |
      ({16{rsel[R_CRCL]}}  & crc[15:0]);

  // SRAMs are given next address, so data is on following cycle
  assign i_addr  = !run || state == S_PRIME ? 9'd0 :
                   state == S_EX && wide    ? pc + 9'd1 :
                   state == S_STALL         ? pc :
                   hazard || waiting        ? (wide ? pc + 9'd1 : pc) : npc;
  assign d_we    = run && dwe;
  assign d_addr  = dwe ? dptr : nptr;
  assign d_wdata = x;
  
  wire down1 = npop == 2'd0 && npush == 2'd1;
  wire up1   = (npop == 2'd1 && npush == 2'd0) || (npop == 2'd2 && npush == 2'd1);
  wire up2   = npop == 2'd2 && npush == 2'd0;

  integer i;
  always @(posedge clk) begin
    if (!run) begin
      state <= S_PRIME; pc <= 0; dptr <= 0; ir <= 0; stall <= 0; c <= 0; has_imm <= 0; wrote <= 0;
      pins_out <= 16'h0080; pins_oe <= 0;
      for (i = 0; i < 12; i = i + 1) begin ds[i] <= 0; rs[i] <= 0; end
    end else if (state == S_PRIME) begin
      state <= S_EX;
    end else begin
      c <= nc; wrote <= nwrote; dptr <= nptr; pins_out <= nout; pins_oe <= noe;

      // stack moves by npop, npush places
      if (npush != 2'd0) ds[0] <= v0;
      else if (npop == 2'd1) ds[0] <= ds[1];
      else if (npop == 2'd2) ds[0] <= ds[2];
      if (npush == 2'd2) ds[1] <= v1;
      else if (down1) ds[1] <= ds[0];
      else if (up1) ds[1] <= ds[2];
      else if (up2) ds[1] <= ds[3];
      for (i = 2; i < 10; i = i + 1) begin
        if (down1) ds[i] <= ds[i-1];
        else if (up1) ds[i] <= ds[i+1];
        else if (up2) ds[i] <= ds[i+2];
      end
      if (down1) begin ds[10] <= ds[9]; ds[11] <= ds[10]; end
      else if (up1) begin ds[10] <= ds[11]; ds[11] <= 16'd0; end
      else if (up2) begin ds[10] <= 16'd0; ds[11] <= 16'd0; end

      if (rpush && !rpop) begin
        rs[0] <= rval;
        for (i = 1; i < 12; i = i + 1) rs[i] <= rs[i-1];
      end else if (rpop && !rpush) begin
        for (i = 0; i < 11; i = i + 1) rs[i] <= rs[i+1];
      end else if (rpop && rpush) begin
        rs[0] <= rval;
      end

      if (state == S_STALL) begin
        stall <= stall - 16'd1;
        if (stall == 16'd1) state <= S_EX;
      end else if ((state == S_EX && wide) || hazard) begin
        ir <= i_data;
        has_imm <= wide;
        state <= S_IMM;
      end else if (!waiting) begin
        pc <= npc;
        has_imm <= 0;
        stall <= nstall;
        state <= (nstall != 0) ? S_STALL : S_EX;
      end
    end
  end
endmodule
`default_nettype wire