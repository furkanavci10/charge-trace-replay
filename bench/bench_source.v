`timescale 1ns/1ps
module bench_source;
    integer mode, beat, samples=0, tx_slots=0, overlap=0, grant_cycle=-1;
    reg [1:0] client_query_valid=0, client_reply_valid=0, client_ready=2'b11;
    reg [7:0] gen0=8'h0c, gen1=8'h0d;
    reg [7:0] id0=8'hff, id1=8'hff;
    integer held_client=0, same_id_different_generation=0;
    integer source_first=128, source_tail=316, completed_receipts=0;
    reg clk=0, valid=0, ready=0, replay_nack=0, grant=0, tail=0;
    reg tx_frame_active=0, tx_frame_end=0, receipt_ack=0, cancel=0;
    reg [11:0] sample=0;
    reg [7:0] old_group=8'hff, new_group=8'h00;
    reg [7:0] ack_group=8'hff, ack_generation=8'h0c;
    always #5 clk=~clk;
    initial begin
        if (!$value$plusargs("case=%d",mode)) $finish_and_return(1);
        $dumpfile("build/source.vcd");
        $dumpvars(1,bench_source);
        for (beat=0;beat<341;beat=beat+1) begin
            @(negedge clk);
            tx_frame_active=beat<117;
            tx_frame_end=beat==116;
            client_query_valid[0]=mode==2 && beat==122;
            client_query_valid[1]=mode==2 && beat==123;
            client_ready[1]=mode!=2 || beat<125 || beat>=155;
            client_reply_valid[1]=mode==2 && beat>=125 && beat<155;
            if (client_reply_valid[1] && !client_ready[1]) held_client=held_client+1;
            if ((|client_query_valid) && (id0==id1) && gen0!=gen1)
                same_id_different_generation=same_id_different_generation+1;
            replay_nack=mode!=1 && (beat==122 || beat==307);
            cancel=mode==3 && beat==126;
            ready=beat%64>=20 || (mode==2 && beat>=128 && beat<256);
            grant=mode==2 && beat==128;
            if (grant) begin
                if (tx_frame_active || source_tail-beat<132) $finish_and_return(2);
                grant_cycle=beat;
            end
            valid=beat>=source_first && beat<=source_tail && beat%4==0;
            if (valid) begin
                sample=mode==1?sample+1:sample+123;
                samples=samples+1;
            end
            tail=beat==source_tail;
            if (mode==2 && grant_cycle>=0 && beat>=grant_cycle && beat<grant_cycle+128) begin
                if (ready) tx_slots=tx_slots+1;
                if (valid) overlap=overlap+1;
            end
            receipt_ack=mode!=1 && beat==329;
            if (receipt_ack) completed_receipts=completed_receipts+1;
        end
        if (samples!=48 || (mode==2 && (tx_slots!=128 || overlap!=32 || held_client!=30 || same_id_different_generation!=2)))
            $finish_and_return(3);
        $display("case=%0d old_group=%02x new_group=%02x samples=%0d grant_ready=%0d overlapping_samples=%0d receipt_acks=%0d",
                 mode,old_group,new_group,samples,tx_slots,overlap,completed_receipts);
        if (mode==2)
            $display("dual_client held_reply=%0d matching_id_different_generation=%0d replay_grant=%0d",
                     held_client,same_id_different_generation,grant_cycle);
        $finish;
    end
endmodule
