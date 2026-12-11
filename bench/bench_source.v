`timescale 1ns/1ps
module bench_source;
    integer mode, beat, words=0, samples=0;
    reg clk=0, valid=0, ready=0, replay=0, tail=0;
    reg [11:0] sample=0;
    reg [7:0] held_group=8'hff, incoming_group=8'h00;
    always #5 clk=~clk;
    initial begin
        if (!$value$plusargs("case=%d",mode)) $finish_and_return(1);
        $dumpfile("build/source.vcd");
        $dumpvars(1,bench_source);
        for (beat=0;beat<192;beat=beat+1) begin
            @(negedge clk);
            valid=beat%4==0;
            if (valid) begin
                sample=mode==1?sample+1:sample+123;
                samples=samples+1;
            end
            replay=mode==3 && beat==38;
            ready=beat%64>=20 || (mode==3 && beat>=38 && beat<166);
            tail=beat==188;
            if (ready) words=words+1;
        end
        if (samples!=48 || words<132) $finish_and_return(2);
        $display("case=%0d samples=%0d transmit_slots=%0d new_group=%02x prior_group=%02x",
                mode,samples,words,incoming_group,held_group);
        $finish;
    end
endmodule
