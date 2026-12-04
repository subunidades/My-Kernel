// Simulation stand-in for the ecppll-generated 25 -> 12.5 MHz PLL.
module pll(input wire clkin, output wire clkout0, output wire locked);
  reg q = 0; reg [3:0] n = 0;
  always @(posedge clkin) begin q <= ~q; if (n != 4'hF) n <= n + 1'b1; end
  assign clkout0 = q;
  assign locked  = (n == 4'hF);
endmodule
