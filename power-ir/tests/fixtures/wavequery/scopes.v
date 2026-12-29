// Both flags display as top.dut.shadow.flag. Only the escaped sibling switches.
`timescale 1ns/1ns
module leaf;
  reg flag = 0;
endmodule

module dut_block;
  leaf shadow();
endmodule

module top;
  dut_block dut();
  leaf \dut.shadow ();
  leaf observer();
  initial begin
    $dumpfile("scopes.fst");
    $dumpvars(0, top);
    repeat (4) #1 \dut.shadow .flag = !\dut.shadow .flag;
    $finish;
  end
endmodule
