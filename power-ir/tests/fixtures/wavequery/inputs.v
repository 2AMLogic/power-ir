// Primary inputs of the OpenROAD propagation capture over forty 10 ns cycles.
`timescale 1ns/1ns
module top;
  reg in_a = 0, in_b = 0, in_c = 0;
  initial begin
    $dumpfile("inputs.fst");
    $dumpvars(0, top);
    #400 $finish;
  end
  initial repeat (4) begin
    #10 in_a = 1;
    #30 in_a = 0;
  end
  initial begin
    repeat (6) begin
      #10 in_b = 1;
      #45 in_b = 0;
    end
    #10 in_b = 1;
    #50 in_b = 0;
  end
  initial repeat (12) begin
    #10 in_c = 1;
    #15 in_c = 0;
  end
endmodule
