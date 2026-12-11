`timescale 1ns/1ps

module client_audit_probe;
    reg clk=0;
    reg [1:0] query_valid=0, query_ready=3, reply_valid=0, reply_ready=3;
    reg [7:0] query_group0=0, query_epoch0=0, query_seq0=0;
    reg [7:0] query_group1=0, query_epoch1=0, query_seq1=0;
    reg [7:0] hold_group=0, hold_epoch=0, hold_seq=0;
    reg [1:0] hold_state=0;
    reg receipt_ack0=0, receipt_ack1=0;
    reg packet_end=0;
    reg [7:0] sent_epoch=0, sent_group=0;
    reg [1:0] opcode0=0,opcode1=0;
    integer confirmed0=0,confirmed1=0,terminal_new=-1, old_requery=-1;
    integer old_subscribe=-1;
    integer mode,tick,held=0,client0_accepted=0,client1_accepted=0;
    always #5 clk=~clk;
    always @(posedge clk) begin
        if(packet_end && sent_epoch==8'h0d && sent_group==8'hff) terminal_new=tick-1;
        if(receipt_ack0) confirmed0=confirmed0+1;
        if(receipt_ack1) confirmed1=confirmed1+1;
        if(query_ready[1] && query_valid[1] && opcode1==1 && query_epoch1==8'h0c) old_subscribe=tick-1;
        if(query_ready[1] && query_valid[1] && opcode1==2 && terminal_new>=0 && query_epoch1==8'h0c)
            old_requery=tick-1;
        if(query_ready[0] && query_valid[0]) client0_accepted=client0_accepted+1;
        if(query_ready[1] && query_valid[1]) client1_accepted=client1_accepted+1;
        if(reply_valid[1] && !reply_ready[1]) begin
            held=held+1;
            if({hold_group,hold_epoch,hold_seq,hold_state}!=={8'hff,8'h0c,8'h93,2'b01})
                $finish_and_return(2);
        end
    end
    initial begin
        if(!$value$plusargs("audit_case=%d",mode)) $finish_and_return(1);
        $dumpfile("build/audit.vcd");
        $dumpvars(1,client_audit_probe);
        for(tick=0;tick<380;tick=tick+1) begin
            @(negedge clk);
            packet_end=tick==4 || tick==319;
            sent_epoch=tick<319?8'h0c:8'h0d;
            sent_group=8'hff;
            opcode0=tick<270?1:2;
            opcode1=tick<330?1:2;
            query_valid[0]=(tick==5 || tick==270);
            query_valid[1]=(tick==6 || tick==330);
            query_group0=8'hff;
            query_epoch0=tick<270?8'h0c:8'h0d;
            query_seq0=tick<270?8'h91:8'h92;
            query_group1=8'hff;
            query_epoch1=8'h0c;
            query_seq1=tick<330?8'h93:8'h94;
            receipt_ack0=tick==260;
            receipt_ack1=mode==2 && tick==350;
            reply_valid[1]=(tick>=9 && tick<=39);
            reply_ready[1]=tick<9 || tick>=39;
            {hold_group,hold_epoch,hold_seq,hold_state}={8'hff,8'h0c,8'h93,2'b01};
            if(tick==330 && query_epoch0==query_epoch1) $finish_and_return(3);
        end
        if(held!=30 || client0_accepted!=2 || client1_accepted!=2 || confirmed0!=1
            || confirmed1!=(mode==2) || old_subscribe!=6 || terminal_new!=319 || old_requery!=330) $finish_and_return(4);
        $display("audit case=%0d accepted_client_requests=%0d/%0d held=%0d old_subscribe=%0d new_packet_end=%0d old_requery=%0d acks=%0d/%0d",
                 mode,client0_accepted,client1_accepted,held,old_subscribe,terminal_new,old_requery,confirmed0,confirmed1);
        $finish;
    end
endmodule

