// ULX3S bench top for the v2 chip (LFE5U-85F).  Single clock domain: the PLL
// makes CLK_HZ (12.5 MHz) from the 25 MHz board clock; the chip, the stimulus
// engine and the UART all run on it.
//
// WHAT IT DOES
//   Engine = reset chip, then 16 CHECKPOINTS of 256 enabled updates each
//   (4096 updates per run).  After each checkpoint the chip is paused (en=0),
//   its pose is captured and streamed as one 24-byte UART frame:
//       A5 5A | HDR | RUN | K_hi K_lo | pose (17 bytes) | CHK
//       HDR = {d_sat, 5'b0, mode[1:0]}   RUN = run counter   K = updates so far
//       pose = r.w r.x r.y r.z (16 bit each) d.w d.x d.y d.z (18 bit each), MSB first
//       CHK = XOR of the 21 bytes HDR .. last pose byte
//   Twist generator (identical in sim/bench_check.py):
//       mode 0  all six axes full-range pseudo-random   (the stress test)
//       mode 1  rotation full range, translation +-64
//       mode 2  constant gentle twist  (slow, easy to watch)
//       mode 3  zero twist (pose must stay at the identity)
//   sw[1:0] = mode (latched at the start of each run)
//   sw[2]   = 1: run forever;  0: one run, then wait for FIRE1
//   btn FIRE1 = restart (new run).  UP / DOWN = select pose byte for the LEDs.
//   btn RIGHT held = LEDs show the byte index instead of the byte.
//   UART: FTDI USB serial, 115200 8N1 (FPGA TX = pin L4).
module fpga_top #(
    parameter CLK_HZ = 12_500_000,
    parameter BAUD   = 115_200
)(
    input  wire       clk_25mhz,
    input  wire       btn_rst,      // FIRE1
    input  wire       btn_up,       // UP
    input  wire       btn_dn,       // DOWN
    input  wire       btn_idx,      // RIGHT
    input  wire [3:0] sw,
    output wire [7:0] led,
    output wire       ftdi_rxd,     // FPGA -> FTDI (PC receives)
    output wire       wifi_gpio0    // keep high so the board does not reboot
);
  assign wifi_gpio0 = 1'b1;

  // ------------------------------------------------------------ clock
  wire clk, locked;
  pll u_pll (.clkin(clk_25mhz), .clkout0(clk), .locked(locked));

  // ------------------------------------------------------------ buttons
  wire rst_btn, up_lvl, dn_lvl, idx_lvl;
  debounce #(.BITS(17)) d0 (.clk(clk), .in(btn_rst), .out(rst_btn));
  debounce #(.BITS(17)) d1 (.clk(clk), .in(btn_up),  .out(up_lvl));
  debounce #(.BITS(17)) d2 (.clk(clk), .in(btn_dn),  .out(dn_lvl));
  debounce #(.BITS(17)) d3 (.clk(clk), .in(btn_idx), .out(idx_lvl));
  reg rst_q = 0, up_q = 0, dn_q = 0;
  always @(posedge clk) begin rst_q <= rst_btn; up_q <= up_lvl; dn_q <= dn_lvl; end
  wire restart = rst_btn & ~rst_q;
  wire up_p = up_lvl & ~up_q, dn_p = dn_lvl & ~dn_q;

  reg [3:0] sw_s0 = 0, sw_s1 = 0;
  always @(posedge clk) begin sw_s0 <= sw; sw_s1 <= sw_s0; end

  // ------------------------------------------------------------ chip
  reg          rst_r = 1'b1, en_r = 1'b0;
  wire [95:0]  twist;
  wire [135:0] pose;
  wire         dsat;
  chip u_chip (.clk(clk), .rst(rst_r), .en(en_r), .twist_in(twist),
               .pose_out(pose), .d_sat(dsat));

  // ------------------------------------------------------------ twist generator
  localparam [63:0] SEED_A = 64'h9E3779B97F4A7C15, SEED_B = 64'hD1B54A32D192ED03;
  reg [63:0] xa = SEED_A, xb = SEED_B;
  function [63:0] xs(input [63:0] x);          // xorshift64 (13,7,17)
    reg [63:0] t;
    begin t = x ^ (x << 13); t = t ^ (t >> 7); xs = t ^ (t << 17); end
  endfunction
  reg [1:0]  mode = 2'd0;
  reg [15:0] wx_, wy_, wz_, vx_, vy_, vz_;
  always @* begin
    case (mode)
      2'd0: begin wx_ = xa[15:0];  wy_ = xa[31:16]; wz_ = xa[47:32];
                  vx_ = xa[63:48]; vy_ = xb[15:0];  vz_ = xb[31:16]; end
      2'd1: begin wx_ = xa[15:0];  wy_ = xa[31:16]; wz_ = xa[47:32];
                  vx_ = {{9{xa[54]}}, xa[54:48]}; vy_ = {{9{xb[6]}}, xb[6:0]};
                  vz_ = {{9{xb[22]}}, xb[22:16]}; end
      2'd2: begin wx_ = 16'd300;  wy_ = 16'hFF38; wz_ = 16'd1200;     // 300,-200,1200
                  vx_ = 16'd40;   vy_ = 16'hFFEC; vz_ = 16'd10; end   // 40,-20,10
      default: begin wx_ = 0; wy_ = 0; wz_ = 0; vx_ = 0; vy_ = 0; vz_ = 0; end
    endcase
  end
  assign twist = {wx_, wy_, wz_, vx_, vy_, vz_};

  // ------------------------------------------------------------ UART
  reg  [7:0] tx_data = 0; reg tx_go = 0; wire tx_busy;
  uart_tx #(.DIV((CLK_HZ + BAUD/2) / BAUD)) u_tx
      (.clk(clk), .data(tx_data), .go(tx_go), .busy(tx_busy), .tx(ftdi_rxd));

  // ------------------------------------------------------------ engine
  localparam S_PLL = 0, S_RST = 1, S_RUN = 2, S_SNAP = 3, S_TX = 4, S_NEXT = 5, S_IDLE = 6;
  reg [2:0]   state = S_PLL;
  reg [7:0]   hold = 0;
  reg [15:0]  kcnt = 0;                // enabled updates this run
  reg [3:0]   ckpt = 0;
  reg [7:0]   run_id = 0;
  reg [191:0] frame = 0;
  reg [4:0]   bidx = 0;                // frame byte being sent (0..23)
  reg         txs = 0;                 // 0: issue byte, 1: wait for the UART to take it
  reg [135:0] ledpose = 0;
  reg [4:0]   lidx = 0;                // LED byte index (0..16)

  wire [7:0] hdr = {dsat, 5'b0, mode};
  wire [7:0] chk_w = hdr ^ run_id ^ kcnt[15:8] ^ kcnt[7:0] ^
                     pose[135:128] ^ pose[127:120] ^ pose[119:112] ^ pose[111:104] ^
                     pose[103:96]  ^ pose[95:88]   ^ pose[87:80]   ^ pose[79:72]   ^
                     pose[71:64]   ^ pose[63:56]   ^ pose[55:48]   ^ pose[47:40]   ^
                     pose[39:32]   ^ pose[31:24]   ^ pose[23:16]   ^ pose[15:8]    ^ pose[7:0];

  always @(posedge clk) begin
    tx_go <= 1'b0;
    if (up_p) lidx <= (lidx == 5'd16) ? 5'd0  : lidx + 5'd1;
    if (dn_p) lidx <= (lidx == 5'd0)  ? 5'd16 : lidx - 5'd1;

    if (restart) begin state <= S_RST; hold <= 0; run_id <= 0; rst_r <= 1'b1; en_r <= 1'b0; end
    else case (state)
      S_PLL: if (locked) begin state <= S_RST; hold <= 0; end
      S_RST: begin                         // reset the chip, reseed the generator
        rst_r <= 1'b1; en_r <= 1'b0;
        mode <= sw_s1[1:0]; xa <= SEED_A; xb <= SEED_B;
        kcnt <= 0; ckpt <= 0; txs <= 1'b0; hold <= hold + 8'd1;
        if (hold == 8'd31) begin rst_r <= 1'b0; en_r <= 1'b1; state <= S_RUN; end
      end
      S_RUN: begin                         // 256 enabled updates per checkpoint
        if (en_r) begin
          xa <= xs(xa); xb <= xs(xb); kcnt <= kcnt + 16'd1;
          if (kcnt[7:0] == 8'hFF) begin en_r <= 1'b0; state <= S_SNAP; end
        end
      end
      S_SNAP: begin                        // chip paused for a clock: pose is stable
        frame   <= {8'hA5, 8'h5A, hdr, run_id, kcnt[15:8], kcnt[7:0], pose, chk_w};
        ledpose <= pose; bidx <= 5'd0; txs <= 1'b0; state <= S_TX;
      end
      S_TX: begin
        if (!txs) begin
          if (!tx_busy) begin tx_data <= frame[191 - 8*bidx -: 8]; tx_go <= 1'b1; txs <= 1'b1; end
        end else if (tx_busy) begin        // the UART has taken the byte
          txs <= 1'b0;
          if (bidx == 5'd23) state <= S_NEXT; else bidx <= bidx + 5'd1;
        end
      end
      S_NEXT: if (!tx_busy) begin          // last byte fully sent
        if (ckpt == 4'd15) begin
          run_id <= run_id + 8'd1;
          if (sw_s1[2]) begin state <= S_RST; hold <= 0; end else state <= S_IDLE;
        end else begin ckpt <= ckpt + 4'd1; en_r <= 1'b1; state <= S_RUN; end
      end
      default: ;                           // S_IDLE: wait for FIRE1
    endcase
  end

  // ------------------------------------------------------------ LED byte lane
  wire [7:0] led_byte = ledpose[135 - 8*lidx -: 8];   // 17 pose bytes, MSB first
  assign led = idx_lvl ? {3'b0, lidx} : led_byte;
endmodule

// ---------------------------------------------------------------------------
module debounce #(parameter BITS = 17)(input wire clk, input wire in, output reg out);
  reg s0 = 0, s1 = 0; reg [BITS-1:0] c = 0; initial out = 0;
  always @(posedge clk) begin
    s0 <= in; s1 <= s0;
    if (s1 == out) c <= 0;
    else begin c <= c + 1'b1; if (&c) out <= s1; end
  end
endmodule

// 8N1 transmitter.  `go` for one clock while !busy; busy rises two clocks later.
module uart_tx #(parameter DIV = 109)(input wire clk, input wire [7:0] data, input wire go,
                                      output wire busy, output reg tx);
  reg [9:0] sh = 10'h3FF; reg [3:0] n = 0; reg [15:0] c = 0; reg act = 0;
  initial tx = 1'b1;
  assign busy = act;
  always @(posedge clk) begin
    if (!act) begin
      tx <= 1'b1;
      if (go) begin sh <= {1'b1, data, 1'b0}; n <= 4'd10; c <= DIV - 1; act <= 1'b1; end
    end else begin
      tx <= sh[0];
      if (c == 0) begin
        c <= DIV - 1; sh <= {1'b1, sh[9:1]}; n <= n - 4'd1;
        if (n == 4'd1) act <= 1'b0;
      end else c <= c - 1'b1;
    end
  end
endmodule
