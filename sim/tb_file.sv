// File-driven bit-exactness testbench.  +stim=<file>  +dump=<file>
// stim line: <96-bit twist hex> <en> <rst>   dump line: <136-bit pose hex> <d_sat>
`timescale 1ns/1ps
module tb;
  reg clk = 0, rst = 0, en = 0; reg [95:0] tw = 0;
  wire [135:0] pose; wire dsat;
  chip dut(.clk(clk), .rst(rst), .en(en), .twist_in(tw), .pose_out(pose), .d_sat(dsat));
  integer fi, fo, rc; reg [95:0] t; integer e, r; string sf, df;
  initial begin
    if (!$value$plusargs("stim=%s", sf)) sf = "stim.txt";
    if (!$value$plusargs("dump=%s", df)) df = "dump.txt";
    fi = $fopen(sf, "r"); fo = $fopen(df, "w");
    #5;
    while (!$feof(fi)) begin
      rc = $fscanf(fi, "%h %d %d\n", t, e, r);
      if (rc == 3) begin
        tw = t; en = e; rst = r;
        #5 clk = 1; #1;                 // posedge (async reset asserts at once)
        $fwrite(fo, "%h %0d\n", pose, dsat);
        #4 clk = 0;
      end
    end
    $fclose(fo); $finish;
  end
endmodule
