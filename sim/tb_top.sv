// Full-top testbench: runs fpga_top, decodes the FTDI UART line at 115200 8N1
// like a PC would, writes every received byte as hex text.
// plusargs: +mode=N  +cont=0/1  +nbytes=N  +out=file  +up=N (UP presses)  +leds=file
`timescale 1ns/1ps
module tb_top;
  reg clk = 0; always #20 clk = ~clk;                // 25 MHz
  reg [3:0] sw = 0; reg b_rst = 0, b_up = 0, b_dn = 0, b_idx = 0;
  wire [7:0] led; wire tx, g0;
  fpga_top dut(.clk_25mhz(clk), .btn_rst(b_rst), .btn_up(b_up), .btn_dn(b_dn),
               .btn_idx(b_idx), .sw(sw), .led(led), .ftdi_rxd(tx), .wifi_gpio0(g0));
  integer mode, cont, nbytes, got, fo, fl, ups, i; string of, lf;
  reg [7:0] b;
  real BIT = 8680.5555;
  initial begin
    if (!$value$plusargs("mode=%d", mode)) mode = 0;
    if (!$value$plusargs("cont=%d", cont)) cont = 0;
    if (!$value$plusargs("nbytes=%d", nbytes)) nbytes = 384;
    if (!$value$plusargs("out=%s", of)) of = "uart.hex";
    if (!$value$plusargs("up=%d", ups)) ups = 0;
    sw = {1'b0, cont[0], mode[1:0]};
    fo = $fopen(of, "w"); got = 0;
    while (got < nbytes) begin
      @(negedge tx);                                 // start bit
      #(BIT * 1.5);
      for (i = 0; i < 8; i = i + 1) begin b[i] = tx; #(BIT); end
      $fwrite(fo, "%02x\n", b); got = got + 1;
    end
    // LED lane: step the byte selector with UP presses and log LED values
    if ($value$plusargs("leds=%s", lf)) begin
      fl = $fopen(lf, "w");
      for (i = 0; i <= ups; i = i + 1) begin
        $fwrite(fl, "%0d %02x\n", i, led);
        b_up = 1; #12000000; b_up = 0; #12000000;      // 12 ms: beyond the 10.5 ms debounce
      end
      b_idx = 1; #12000000; $fwrite(fl, "idx %02x\n", led); $fclose(fl);
    end
    $fclose(fo); $finish;
  end
endmodule
