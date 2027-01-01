`default_nettype none

//      _~^~^~_
// (\)_/  o o  \_(/)   Ferris Labs - CMI/16 core
//    \_   w   _/
//   ///'-----'\\\
//   \\\       ///
// 16-bit stack CPU with side-set and predication.
// One word takes one cycle, two words take two (duh).
// SYS instructions: OUT! OE! IN@ >R R> DMEM_ADDR! DMEM_WR! DMEM_RD@ SWAPB OVER
// Everything else (float, CRC, timers, shifter, etc.) is NOP.

module core (
    input  wire        clk,
    input  wire        run,      // low: held in reset
    input  wire [15:0] pins_in,  // {uio_in, ui_in}
    output reg  [15:0] pins_out, // {uio_out, uo_out}
    output reg  [7:0]  pins_oe,
    output wire [7:0]  i_addr,   // instruction SRAM
    input  wire [15:0] i_data,
    output wire [7:0]  d_addr,   // data SRAM
    output wire        d_we,
    output wire [15:0] d_wdata,
    input  wire [15:0] d_rdata
);
  localparam S_PRIME = 2'd0, S_EX = 2'd1, S_IMM = 2'd2, S_STALL = 2'd3;

  reg [1:0]  state;
  reg [7:0]  pc, dptr;
  reg [15:0] ir, stall;
  reg [15:0] ds [0:11];   // dstack, ds[0] is top
  reg [15:0] rs [0:11];   // rstack
  reg        c, wrote;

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
  wire [15:0] x = wide ? i_data : a;        // right operand / SYS value
  wire [15:0] l = wide ? a : b;             // left operand
  wire [1:0]  binpop = wide ? 2'd1 : 2'd2;
  wire [16:0] sum = {1'b0, l} + {1'b0, x};
  wire [16:0] dif = {1'b0, l} - {1'b0, x};

  reg [1:0]  npop, npush;
  reg [15:0] v0, v1;                        // new top, new second
  reg        rpop, rpush, nc, nwrote, dwe, waiting;
  reg [15:0] rval, nstall, nout;
  reg [7:0]  noe, nptr, npc;
  integer    k;

  always @* begin
    npop = 0; npush = 0; v0 = 0; v1 = 0; rpop = 0; rpush = 0; rval = 0;
    nc = c; nwrote = 0; dwe = 0; waiting = 0; nstall = 0;
    nout = pins_out; noe = pins_oe; nptr = dptr;
    npc = pc + (wide ? 8'd2 : 8'd1);

    if (go) begin
      // side-set reaches uo[2:0]
      if (op != 4'hF) nout[2:0] = (pins_out[2:0] & ~bank) | (sval & bank);

      if (!op_skipped) case (op)
        4'h0: if (wide) begin npush = 1; v0 = i_data; end                 // LIT
        4'h1: begin npop = binpop; npush = 1; v0 = sum[15:0]; nc = sum[16]; end
        4'h2: begin npop = binpop; npush = 1; v0 = dif[15:0]; nc = dif[16]; end
        4'h3: begin npop = binpop; npush = 1; v0 = l & x; end
        4'h4: begin npop = binpop; npush = 1; v0 = l | x; end
        4'h5: begin npop = binpop; npush = 1; v0 = l ^ x; end
        4'h6: begin npop = 1; npush = 1; v0 = {a[14:0], len & c}; nc = a[15]; end
        4'h7: begin npop = 1; npush = 1; v0 = {len & c, a[15:1]}; nc = a[0]; end
        4'h8: if (len) nc = |(a & i_data);                                // TST
              else begin npop = 2; npush = 1; v0 = {16{a == b}}; end      // CMP
        4'h9: begin npush = 1; v0 = len ? a & i_data : a; end             // DUP
        4'hA: npop = len ? 2'd2 : 2'd1;                                   // DROP
        4'hB: if (len) begin                                              // BITREV
                npop = 1; npush = 1;
                for (k = 0; k < 16; k = k + 1) v0[k] = a[15-k];
              end else begin npop = 2; npush = 2; v0 = b; v1 = a; end     // SWAP
        4'hF: case ({bank, sval})
          {3'd0, 3'd0}: begin if (!wide) npop = 1; nout = x; end                    // OUT!
          {3'd0, 3'd1}: begin if (!wide) npop = 1; noe = x[7:0]; end                // OE!
          {3'd0, 3'd4}: if (!len) begin npush = 1; v0 = sync2; end                  // IN@
          {3'd0, 3'd6}: begin npop = 1; rpush = 1; rval = a; end                    // >R
          {3'd0, 3'd7}: begin npush = 1; v0 = rs[0]; rpop = 1; end                  // R>
          {3'd1, 3'd0}: begin if (!wide) npop = 1; nptr = x[7:0]; end               // DMEM_ADDR!
          {3'd1, 3'd1}: begin if (!wide) npop = 1; dwe = 1; nwrote = 1; nptr = dptr + 8'd1; end
          {3'd1, 3'd2}: if (!wide) begin npush = 1; v0 = d_rdata; nptr = dptr + 8'd1; end
          {3'd3, 3'd2}: begin npop = 1; npush = 1; v0 = {a[7:0], a[15:8]}; end      // SWAPB
          {3'd3, 3'd3}: begin npush = 1; v0 = b; end                                // OVER
          default: ;
        endcase
        default: ;
      endcase

      case (flow)
        3'd1: begin                                                       // RET
          npc = rpush ? rval[7:0] : rs[0][7:0];
          rpop = !rpush; rpush = 0;
        end
        3'd2: begin if (!wide) npop = 1; npc = x[7:0]; end                // JMP
        3'd3: begin                                                       // JZ
          npop = binpop;
          if (a == 16'd0) npc = wide ? i_data[7:0] : b[7:0];
        end
        3'd4: begin                                                       // DJNZ
          npop = 1;
          if (a != 16'd1) begin npush = 1; v0 = a - 16'd1; npc = wide ? i_data[7:0] : rs[0][7:0]; end
          else if (!wide) rpop = 1;
        end
        3'd5: begin                                                       // CALL
          if (!wide) npop = 1;
          rpush = 1; rval = {8'd0, npc}; npc = x[7:0];
        end
        3'd6:                                                             // WAIT
          if (|((sync2 ^ (wide ? i_data : b)) & a)) begin waiting = 1; npc = pc; end
          else npop = binpop;
        3'd7: begin if (!wide) npop = 1; nstall = x; end                  // DELAY
        default: ;
      endcase
    end
  end

  // SRAMs are given next address, so data is on following cycle
  assign i_addr  = !run || state == S_PRIME ? 8'd0 :
                   state == S_EX && wide    ? pc + 8'd1 :
                   state == S_STALL         ? pc :
                   hazard || waiting        ? (wide ? pc + 8'd1 : pc) : npc;
  assign d_we    = run && dwe;
  assign d_addr  = dwe ? dptr : nptr;
  assign d_wdata = x;

  integer i;
  always @(posedge clk) begin
    if (!run) begin
      state <= S_PRIME; pc <= 0; dptr <= 0; ir <= 0; stall <= 0; c <= 0; wrote <= 0;
      pins_out <= 16'h0080; pins_oe <= 0;
      for (i = 0; i < 12; i = i + 1) begin ds[i] <= 0; rs[i] <= 0; end
    end else if (state == S_PRIME) begin
      state <= S_EX;
    end else begin
      c <= nc; wrote <= nwrote; dptr <= nptr; pins_out <= nout; pins_oe <= noe;

      for (i = 0; i < 12; i = i + 1) begin
        if (npush != 0 && i == 0)      ds[i] <= v0;
        else if (npush == 2 && i == 1) ds[i] <= v1;
        else if (i + {30'd0, npop} >= {30'd0, npush} && i + {30'd0, npop} - {30'd0, npush} < 12)
          ds[i] <= ds[i + {30'd0, npop} - {30'd0, npush}];
        else ds[i] <= 0;
      end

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
        state <= S_IMM;
      end else if (!waiting) begin
        pc <= npc;
        stall <= nstall;
        state <= (nstall != 0) ? S_STALL : S_EX;
      end
    end
  end
endmodule
`default_nettype wire