// Makerchip STRESS test for the v2 chip (module "chip").
// twist_in (96 bits, MSB first): wx wy wz vx vy vz, 16 bits each.
// pose_out (136 bits): rW rX rY rZ (16 bits each, Q1.15) dW dX dY dZ (18 bits each, Q3.15).
// d_sat: high while any translation component is on the +-4.0 rail.
//
// A bit-exact reference model (functions below: same arithmetic as MasterChip.hs, written
// independently) runs beside the chip and is compared EVERY cycle.  The model includes the
// 8-stage feed-forward twist pipeline: a twist sampled on enabled edge j reaches the pose
// after edge j+8.  In addition the chip output must satisfy, whenever |d| < 2.0 (half range):
//   | |r|^2 - 1 | <= 0.2%   and   |r . d| <= 16 LSB      (1 LSB = 2^-15).
//
// Schedule (cycle counter):
//   40-259 rotate x   260-479 rotate y   480-699 rotate z   (full turn each)
//   700-999 translate x, y, z            1000-1199 rotation + translation
//   1200-1439 all 8 corners of the maximum angular twist
//   1440-2399 random, full range (all 6 channels)
//   2400-2402 mid-run reset              2403-2699 random, full range
//   2700-2729 enable LOW with random twists (state must hold)
//   2730-3399 random, full range        3400-3899 random full-range angular,
//                                                  small linear (d stays in range)
//   3900-4499 random small twists        4500 -> PASS if nothing failed
module top(input wire clk, input wire reset, input wire [31:0] cyc_cnt,
           output wire passed, output wire failed);

  // BEGIN FUNCS  (all arithmetic in signed 64 bit; element i of a quaternion = bits [64*i +: 64],
  //               i = 0,1,2,3 = w,x,y,z)
  localparam signed [63:0] RMAX = 64'sd32767, DMAX = 64'sd131071, NDCL = 64'sd4194303;

  function automatic signed [63:0] clp(input signed [63:0] v, input signed [63:0] m);
    clp = (v > m) ? m : ((v < -m) ? -m : v);
  endfunction
  function automatic signed [63:0] mulq(input signed [63:0] a, input signed [63:0] b, input signed [63:0] m);
    mulq = clp((a * b + 64'sd16384) >>> 15, m);
  endfunction
  // SatSymmetric add/sub: the exact result is kept if it fits the signed range (so -max-1 can
  // occur); otherwise clamp to +-max by sign.
  function automatic signed [63:0] sad(input signed [63:0] a, input signed [63:0] b, input signed [63:0] m);
    reg signed [63:0] s;
    begin s = a + b; sad = (s > m) ? m : ((s < -m - 64'sd1) ? -m : s); end
  endfunction
  function automatic signed [63:0] ssb(input signed [63:0] a, input signed [63:0] b, input signed [63:0] m);
    reg signed [63:0] s;
    begin s = a - b; ssb = (s > m) ? m : ((s < -m - 64'sd1) ? -m : s); end
  endfunction
  function automatic signed [63:0] el(input [255:0] v, input integer i);
    el = $signed(v[64*i +: 64]);
  endfunction

  function automatic [255:0] ham(input [255:0] p, input [255:0] q, input signed [63:0] m);
    reg signed [63:0] w1, x1, y1, z1, w2, x2, y2, z2, w, x, y, z;
    begin
      w1 = el(p,0); x1 = el(p,1); y1 = el(p,2); z1 = el(p,3);
      w2 = el(q,0); x2 = el(q,1); y2 = el(q,2); z2 = el(q,3);
      w = ssb(ssb(ssb(mulq(w1,w2,m), mulq(x1,x2,m), m), mulq(y1,y2,m), m), mulq(z1,z2,m), m);
      x = ssb(sad(sad(mulq(w1,x2,m), mulq(x1,w2,m), m), mulq(y1,z2,m), m), mulq(z1,y2,m), m);
      y = sad(sad(ssb(mulq(w1,y2,m), mulq(x1,z2,m), m), mulq(y1,w2,m), m), mulq(z1,x2,m), m);
      z = sad(ssb(sad(mulq(w1,z2,m), mulq(x1,y2,m), m), mulq(y1,x2,m), m), mulq(z1,w2,m), m);
      ham = {z, y, x, w};
    end
  endfunction

  function automatic signed [63:0] sumsq(input [255:0] v);
    sumsq = el(v,0)*el(v,0) + el(v,1)*el(v,1) + el(v,2)*el(v,2) + el(v,3)*el(v,3);
  endfunction
  function automatic signed [63:0] dotf(input [255:0] a, input [255:0] b);   // rounded >>15, clamp DMAX
    dotf = clp((el(a,0)*el(b,0) + el(a,1)*el(b,1) + el(a,2)*el(b,2) + el(a,3)*el(b,3) + 64'sd16384) >>> 15, DMAX);
  endfunction

  // one Newton step on a rotation-format quaternion
  function automatic [255:0] newt(input [255:0] q);
    reg signed [63:0] c; integer i; reg [255:0] o;
    begin
      c = clp((64'sd1073741824 - sumsq(q) + 64'sd32768) >>> 16, RMAX);
      for (i = 0; i < 4; i = i + 1) o[64*i +: 64] = sad(el(q,i), mulq(el(q,i), c, RMAX), RMAX);
      newt = o;
    end
  endfunction

  // delta = {rd[255:0], dd[255:0], nd[63:0], kappa[63:0]}
  function automatic [639:0] frontf(input [95:0] tw);
    reg signed [15:0] wx, wy, wz, vx, vy, vz;
    reg [255:0] rd, dd; reg signed [63:0] nd, kraw, e, kap, sa, sb, sc, sd, se, sf;
    begin
      {wx, wy, wz, vx, vy, vz} = tw;
      sa = wx; sb = wy; sc = wz; sd = vx; se = vy; sf = vz;     // sign-extend to 64 bit
      rd = {sc >>> 1, sb >>> 1, sa >>> 1, 64'sd32767};
      dd = {sf >>> 1, se >>> 1, sd >>> 1, 64'sd0};
      rd = newt(newt(newt(rd)));
      nd   = sumsq(rd);
      kraw = dotf(rd, dd);
      e    = clp(64'sd1073741824 - nd, NDCL);
      kap  = clp(kraw + ((kraw * e + 64'sd536870912) >>> 30), DMAX);
      frontf = {rd, dd, nd, kap};
    end
  endfunction

  function automatic [639:0] identdelta(input integer dummy);
    identdelta = {192'd0, 64'sd32767, 256'd0, 64'sd1073676289, 64'sd0};
  endfunction

  // pose = {r: 4x16, d: 4x18}
  function automatic [135:0] loopf(input [135:0] pose, input [639:0] dl);
    reg [255:0] r, d, rd, dd, rnew, dA, dB, dnew, rp, dp; reg signed [63:0] nd, kap, c, rho, rh;
    integer i; reg [135:0] o;
    begin
      for (i = 0; i < 4; i = i + 1) begin
        r[64*i +: 64] = {{48{pose[135 - 16*i]}}, pose[135 - 16*i -: 16]};
        d[64*i +: 64] = {{46{pose[71 - 18*i]}},  pose[71 - 18*i -: 18]};
      end
      rd = dl[639:384]; dd = dl[383:128]; nd = $signed(dl[127:64]); kap = $signed(dl[63:0]);
      c    = clp((64'sd2147483648 - sumsq(r) - nd + 64'sd32768) >>> 16, RMAX);
      rnew = ham(r, rd, RMAX);
      dA   = ham(r, dd, DMAX);
      dB   = ham(d, rd, DMAX);
      for (i = 0; i < 4; i = i + 1) dnew[64*i +: 64] = sad(el(dA,i), el(dB,i), DMAX);
      rho  = dotf(r, d);
      rh   = sad(rho, kap, DMAX);
      for (i = 0; i < 4; i = i + 1) begin
        rp[64*i +: 64] = sad(el(rnew,i), mulq(el(rnew,i), c, RMAX), RMAX);
        dp[64*i +: 64] = ssb(el(dnew,i), mulq(rh, el(rnew,i), DMAX), DMAX);
      end
      for (i = 0; i < 4; i = i + 1) begin
        o[135 - 16*i -: 16] = el(rp,i);
        o[71  - 18*i -: 18] = el(dp,i);
      end
      loopf = o;
    end
  endfunction

  function automatic [31:0] xs32(input [31:0] x);
    reg [31:0] a, b, c;
    begin
      a = x ^ (x << 13);
      b = a ^ (a >> 17);
      c = b ^ (b << 5);
      xs32 = c;
    end
  endfunction
  // END FUNCS

  // ---------------- stimulus (all registered: no races) ----------------
  reg [31:0] l0 = 32'h1BADB002, l1 = 32'hDEADBEEF, l2 = 32'h0C0FFEE1,
             l3 = 32'h13579BDF, l4 = 32'h2468ACE1, l5 = 32'h7F4A7C15;
  always @(posedge clk) begin
    l0 <= xs32(l0); l1 <= xs32(l1); l2 <= xs32(l2);
    l3 <= xs32(l3); l4 <= xs32(l4); l5 <= xs32(l5);
  end

  reg signed [15:0] t_wx, t_wy, t_wz, t_vx, t_vy, t_vz;
  reg               t_en, t_rst;
  always @* begin
    t_wx = 16'sd0; t_wy = 16'sd0; t_wz = 16'sd0;
    t_vx = 16'sd0; t_vy = 16'sd0; t_vz = 16'sd0;
    t_en = 1'b1;   t_rst = 1'b0;
    if      (cyc_cnt <  32'd40)   begin end
    else if (cyc_cnt <  32'd260)  t_wx = 16'sd1000;
    else if (cyc_cnt <  32'd480)  t_wy = 16'sd1000;
    else if (cyc_cnt <  32'd700)  t_wz = 16'sd1000;
    else if (cyc_cnt <  32'd800)  t_vx = 16'sd300;
    else if (cyc_cnt <  32'd900)  t_vy = 16'sd300;
    else if (cyc_cnt <  32'd1000) t_vz = 16'sd300;
    else if (cyc_cnt <  32'd1200) begin
      t_wx = 16'sd1000; t_wy = 16'sd700; t_wz = -16'sd400;
      t_vx = 16'sd200;  t_vy = -16'sd100; t_vz = 16'sd150;
    end
    else if (cyc_cnt <  32'd1440) begin
      t_wx = cyc_cnt[0] ? 16'sd32767 : -16'sd32768;
      t_wy = cyc_cnt[1] ? 16'sd32767 : -16'sd32768;
      t_wz = cyc_cnt[2] ? 16'sd32767 : -16'sd32768;
    end
    else if (cyc_cnt <  32'd2400) begin
      t_wx = l0[15:0]; t_wy = l1[15:0]; t_wz = l2[15:0];
      t_vx = l3[15:0]; t_vy = l4[15:0]; t_vz = l5[15:0];
    end
    else if (cyc_cnt <  32'd2403) t_rst = 1'b1;
    else if (cyc_cnt <  32'd2700) begin
      t_wx = l0[15:0]; t_wy = l1[15:0]; t_wz = l2[15:0];
      t_vx = l3[15:0]; t_vy = l4[15:0]; t_vz = l5[15:0];
    end
    else if (cyc_cnt <  32'd2730) begin
      t_en = 1'b0;
      t_wx = l0[15:0]; t_wy = l1[15:0]; t_wz = l2[15:0];
      t_vx = l3[15:0]; t_vy = l4[15:0]; t_vz = l5[15:0];
    end
    else if (cyc_cnt <  32'd3400) begin
      t_wx = l0[15:0]; t_wy = l1[15:0]; t_wz = l2[15:0];
      t_vx = l3[15:0]; t_vy = l4[15:0]; t_vz = l5[15:0];
    end
    else if (cyc_cnt <  32'd3900) begin
      t_wx = l0[15:0]; t_wy = l1[15:0]; t_wz = l2[15:0];
      t_vx = {{9{l3[6]}}, l3[6:0]}; t_vy = {{9{l4[6]}}, l4[6:0]}; t_vz = {{9{l5[6]}}, l5[6:0]};
    end
    else begin
      t_wx = {{4{l0[11]}}, l0[11:0]}; t_wy = {{4{l1[11]}}, l1[11:0]}; t_wz = {{4{l2[11]}}, l2[11:0]};
      t_vx = {{4{l3[11]}}, l3[11:0]}; t_vy = {{4{l4[11]}}, l4[11:0]}; t_vz = {{4{l5[11]}}, l5[11:0]};
    end
  end

  reg [95:0] tw_q  = 96'd0;
  reg        en_q  = 1'b1;
  reg        rst_q = 1'b1;
  always @(posedge clk) begin
    tw_q  <= {t_wx, t_wy, t_wz, t_vx, t_vy, t_vz};
    en_q  <= t_en;
    rst_q <= reset | t_rst;
  end

  // ---------------- device under test ----------------
  wire [135:0] pose_out;
  wire         d_sat;
  chip dut (.clk(clk), .rst(rst_q), .en(en_q), .twist_in(tw_q), .pose_out(pose_out), .d_sat(d_sat));

  // ---------------- reference model ----------------
  localparam [135:0] IDENT = {16'sh7FFF, 16'h0000, 16'h0000, 16'h0000,
                              18'h00000, 18'h00000, 18'h00000, 18'h00000};
  reg [135:0] ref_pose = IDENT;
  reg [639:0] pipe [0:7];
  integer k;
  initial for (k = 0; k < 8; k = k + 1) pipe[k] = identdelta(0);
  always @(posedge clk or posedge rst_q) begin
    if (rst_q) begin
      ref_pose <= IDENT;
      for (k = 0; k < 8; k = k + 1) pipe[k] <= identdelta(0);
    end else if (en_q) begin
      ref_pose <= loopf(ref_pose, pipe[7]);
      pipe[0]  <= frontf(tw_q);
      for (k = 1; k < 8; k = k + 1) pipe[k] <= pipe[k-1];
    end
  end

  // ---------------- checks ----------------
  wire signed [15:0] o_rW = pose_out[135:120];
  wire signed [15:0] o_rX = pose_out[119:104];
  wire signed [15:0] o_rY = pose_out[103:88];
  wire signed [15:0] o_rZ = pose_out[87:72];
  wire signed [17:0] o_dW = pose_out[71:54];
  wire signed [17:0] o_dX = pose_out[53:36];
  wire signed [17:0] o_dY = pose_out[35:18];
  wire signed [17:0] o_dZ = pose_out[17:0];

  wire signed [63:0] nsq  = o_rW*o_rW + o_rX*o_rX + o_rY*o_rY + o_rZ*o_rZ;
  wire signed [63:0] nerr = nsq - 64'sd1073741824;
  wire norm_ok = (nerr > -64'sd2147483) && (nerr < 64'sd2147483);

  wire signed [63:0] dsum = o_rW*o_dW + o_rX*o_dX + o_rY*o_dY + o_rZ*o_dZ;
  wire signed [63:0] dotv = dsum >>> 15;
  wire dot_ok = (dotv >= -64'sd16) && (dotv <= 64'sd16);

  function automatic is_rail(input signed [17:0] v);
    is_rail = (v >= 18'sd131071) || (v <= -18'sd131071);
  endfunction
  function automatic is_big(input signed [17:0] v);       // |d| >= 2.0: near the rail, r.d not guaranteed
    is_big = (v >= 18'sd65536) || (v < -18'sd65536);
  endfunction
  wire rail = is_rail(o_dW) || is_rail(o_dX) || is_rail(o_dY) || is_rail(o_dZ);
  wire big  = is_big(o_dW)  || is_big(o_dX)  || is_big(o_dY)  || is_big(o_dZ);

  wire cmp_en = (cyc_cnt >= 32'd20);
  reg fail_cmp = 1'b0, fail_norm = 1'b0, fail_dot = 1'b0, fail_sat = 1'b0;
  always @(posedge clk) begin
    if (cmp_en) begin
      if (pose_out != ref_pose)    fail_cmp  <= 1'b1;
      if (d_sat != rail)           fail_sat  <= 1'b1;
      if (!big && !norm_ok)        fail_norm <= 1'b1;
      if (!big && !dot_ok)         fail_dot  <= 1'b1;
    end
  end

  assign failed = fail_cmp | fail_norm | fail_dot | fail_sat;
  assign passed = (cyc_cnt >= 32'd4500) && !failed;
endmodule
