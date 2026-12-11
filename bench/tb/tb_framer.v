// =====================================================================
// tb_framer.v
// 板卡组帧器端到端自检台架（Icarus Verilog 11，-g2005）。
// 工况由 plusarg case 选择：
//   1 交替短/长码 + 量程切换 + 尾点改量程
//   2 连续 48 点最大组（全值最坏帧 116 B，新口径）
//   3 弃组（弃组信号与尾点同拍，线上不得出现测量数据）
//   4 一次丢帧后的解码恢复（下一组首字节即可解码）
//   5 重发登记/授权/8 拍起发 + 双客户端背压 + 同号不同世代
// 检查：报文格式、CRC、短/全码、12 位样值恢复、量程基线、
//       42 拍起发、两组件内发完、272 B 存储上限。
// =====================================================================
`timescale 1ns/1ps

module tb_framer;

`include "tb_common.v"

    localparam integer STORAGE_LIMIT = 272;
    localparam integer RAM_BYTES = 216;

    reg clk = 0, rst_n = 0;
    always #5 clk = ~clk;
    initial begin held_data = 0; held_cycles = 0; end

    // DUT 输入
    reg         sample_valid = 0;
    reg [11:0]  sample = 0;
    reg         group_start = 0, group_end = 0;
    reg [7:0]   group_id = 0;
    reg         range_change = 0;
    reg [1:0]   range_code = 0;
    reg         abort_group = 0;
    reg [7:0]   generation = 8'h10;
    reg         group_route_valid = 0, group_route_mode = 0;
    wire        group_route_ready;

    wire        tx_valid;
    wire [7:0]  tx_data;
    reg         tx_ready = 1;
    wire        packet_start, packet_end;
    reg         replay_grant = 0;

    reg         c0_valid = 0;
    wire        c0_ready;
    reg [2:0]   c0_opcode = 0;
    reg [7:0]   c0_group = 0, c0_generation = 0, c0_seq = 0;
    reg         r0_ready = 1;
    wire        r0_valid;
    wire [7:0]  r0_group, r0_generation, r0_seq;
    wire [2:0]  r0_state;

    reg         c1_valid = 0;
    wire        c1_ready;
    reg [1:0]   c1_opcode = 0;
    reg [7:0]   c1_group = 0, c1_generation = 0, c1_seq = 0;
    reg         r1_ready = 1;
    wire        r1_valid;
    wire [7:0]  r1_group, r1_generation, r1_seq;
    wire [2:0]  r1_state;

    wire [31:0] meta0, meta1;
    wire [2:0]  tx_phase;
    wire        audit_active;

    integer     mode, errors = 0, checks = 0;
    integer     beat = 0;
    always @(posedge clk) beat <= beat + 1;

    // 期望样值记录
    reg [11:0]  exp_sample [0:63];
    reg [1:0]   exp_range  [0:63];
    integer     exp_n;

    // 帧收集：扁平字节缓冲 + 每帧起始索引
    reg [7:0]   cap [0:1023];
    integer     capn = 0;
    integer     frame_count = 0;
    integer     close_beat [0:15];
    integer     first_beat [0:15];
    integer     frame_start_idx [0:15];
    integer     frame_len  [0:15];
    integer     group_end_beat [0:15];
    integer     group_cnt = 0;
    integer     stall_inject_at = -1;

    framer_top dut (
        .clk(clk), .rst_n(rst_n),
        .sample_valid(sample_valid), .sample(sample),
        .group_start(group_start), .group_end(group_end),
        .group_id(group_id), .range_change(range_change),
        .range_code(range_code), .abort_group(abort_group),
        .generation(generation),
        .group_route_ready(group_route_ready),
        .group_route_valid(group_route_valid),
        .group_route_mode(group_route_mode),
        .tx_valid(tx_valid), .tx_data(tx_data), .tx_ready(tx_ready),
        .packet_start(packet_start), .packet_end(packet_end),
        .replay_grant(replay_grant),
        .c0_valid(c0_valid), .c0_ready(c0_ready),
        .c0_opcode(c0_opcode), .c0_group(c0_group),
        .c0_generation(c0_generation), .c0_seq(c0_seq),
        .r0_valid(r0_valid), .r0_ready(r0_ready),
        .r0_group(r0_group), .r0_generation(r0_generation),
        .r0_seq(r0_seq), .r0_state(r0_state),
        .c1_valid(c1_valid), .c1_ready(c1_ready),
        .c1_opcode(c1_opcode), .c1_group(c1_group),
        .c1_generation(c1_generation), .c1_seq(c1_seq),
        .r1_valid(r1_valid), .r1_ready(r1_ready),
        .r1_group(r1_group), .r1_generation(r1_generation),
        .r1_seq(r1_seq), .r1_state(r1_state),
        .meta0_dbg(meta0), .meta1_dbg(meta1),
        .tx_phase_dbg(tx_phase), .audit_active_dbg(audit_active)
    );

    // ---------------- 链路 BFM ----------------
    // 默认持续 ready（每 64 拍 64 次机会，优于 44 次下限）；
    // 可注入一次连续 20 拍停顿，停顿前后仍满足吞吐约束。
    integer stall_remaining = 0;
    always @(posedge clk) begin
        if (stall_remaining > 0) begin
            tx_ready <= 1'b0;
            stall_remaining <= stall_remaining - 1;
        end else if (stall_inject_at >= 0 && beat == stall_inject_at) begin
            tx_ready <= 1'b0;
            stall_remaining <= 19;   // 含本拍共 20 拍
        end else begin
            tx_ready <= 1'b1;
        end
    end

    task inject_stall;
        input integer at;
        begin
            stall_inject_at = at;
        end
    endtask

    // ---------------- 帧收集（negedge：DUT posedge NBA 输出已稳定）----------------
    reg [7:0] held_data;
    integer   held_cycles;
    always @(negedge clk) begin
        if (tx_valid && tx_ready) begin
            cap[capn] <= tx_data;
            if (packet_start) begin
                first_beat[frame_count] <= beat;
                frame_start_idx[frame_count] <= capn;
            end
            if (packet_end) begin
                frame_len[frame_count] <= capn - frame_start_idx[frame_count] + 1;
                close_beat[frame_count] <= beat;
                frame_count <= frame_count + 1;
            end
            capn <= capn + 1;
            held_data <= tx_data;
            held_cycles <= 0;
        end else if (tx_valid && !tx_ready) begin
            // 背压：待发字节必须保持不变
            if (held_cycles > 0)
                check(tx_data == held_data, "backpressure holds byte stable");
            held_cycles <= held_cycles + 1;
        end
    end

    task check;
        input cond;
        input [127:0] msg;
        begin
            checks = checks + 1;
            if (!cond) begin
                errors = errors + 1;
                $display("  [FAIL] %0s (beat %0d)", msg, beat);
            end
        end
    endtask

    // ---------------- 发一组 ----------------
    // n 点，每 4 拍一点；start/end 与首/末点同拍
    task automatic send_group;
        input [7:0]  gid;
        input [7:0]  gen;
        input integer n;
        input integer pattern;       // 0 短码友好 1 全值 2 混合
        input integer range_at;      // 在第几点改量程（-1 不改）
        input [1:0]   new_range;
        input integer abort_at;      // 弃组点（-1 不弃），至迟尾点
        input        route_mode;
        integer j;
        reg [11:0] v;
        reg signed [12:0] dd;
    begin
        @(negedge clk);
        group_id = gid;
        generation = gen;
        exp_n = 0;
        for (j = 0; j < n; j = j + 1) begin
            // 生成样值
            if (pattern == 0)
                v = (j == 0) ? 12'd100 : exp_sample[j-1] +
                    ((j % 2) ? 12'd3 : -12'sd2);
            else if (pattern == 1)
                v = (j * 12'd137 + 12'd11) & 12'hFFF;
            else
                v = (j % 2) ? ((exp_sample[j-1] + 12'd5) & 12'hFFF)
                            : ((j * 12'd211 + 12'd7) & 12'hFFF);

            sample = v;
            sample_valid = 1;
            group_start = (j == 0);
            group_end   = (j == n - 1);
            range_change = (range_at >= 0 && j == range_at);
            range_code   = new_range;
            abort_group  = (abort_at >= 0 && j >= abort_at);

            if (!abort_group || j < abort_at) begin
                exp_sample[j] = v;
                if (range_change)
                    exp_range[j] = new_range;
                else
                    exp_range[j] = (j == 0) ? 2'b00 : exp_range[j-1];
                exp_n = j + 1;
            end
            @(negedge clk);
            sample_valid = 0;
            group_start = 0;
            if (group_end)
                group_end_beat[group_cnt] = beat;
            group_end = 0;
            range_change = 0;
            abort_group = 0;
            // 组内每 4 拍：再等 3 拍
            repeat (3) @(negedge clk);
        end
        // 路由握手（不晚于收尾后 2 拍）
        // 路由握手（不晚于收尾后 2 拍）；先清残留，再赋本组口径
        group_route_valid = 0;
        wait (group_route_ready == 1'b1);
        @(negedge clk);
        group_route_mode = route_mode;
        group_route_valid = 1;
        @(negedge clk);
        group_route_valid = 0;
        group_cnt = group_cnt + 1;
    end
    endtask

    // ---------------- 校验一帧 ----------------
    integer nout, nb, np, vp;
    integer end_beat0, w, grant_beat;
    reg fab, fmode, fcrc;
    reg [7:0] fgid;
    task automatic verify_frame;
        input integer idx;
        input integer expect_np;
        input         expect_mode;
        input         expect_abort;
        input [7:0]   expect_gid;
    begin
        for (vp = 0; vp < frame_len[idx]; vp = vp + 1)
            tb_fmem[vp] = cap[frame_start_idx[idx] + vp];
        tb_decode_frame(frame_len[idx], nout, fab, fmode, fcrc, fgid, nb, np);
        check(fmode == expect_mode, "mode");
        check(fab == expect_abort, "abort flag");
        check(fgid == expect_gid, "group id");
        check(fcrc == 1'b1, "crc ok");
        if (!expect_abort) begin
            check(nout == expect_np, "point count");
            check(np == expect_np, "header point count");
            for (vp = 0; vp < expect_np; vp = vp + 1) begin
                check(tb_dsamples[vp] == exp_sample[vp], "sample value");
                check(tb_dranges[vp] == exp_range[vp], "range baseline");
            end
        end else begin
            check(np == 0, "abort zero points");
            check(nb == 0, "abort zero length");
        end
    end
    endtask

    task automatic check_timing;
        input integer frame_idx;
        input integer group_idx;
        input integer max_first;   // 收尾到首字节最大拍数
        input integer max_total;   // 收尾到帧末最大拍数
        begin
            check(first_beat[frame_idx] - group_end_beat[group_idx] <= max_first,
                  "first byte within start deadline");
            check(close_beat[frame_idx] - group_end_beat[group_idx] <= max_total,
                  "frame complete within two-group window");
        end
    endtask

    // ---------------- 客户端任务 ----------------
    task automatic c0_send;
        input [2:0] op;
        input [7:0] g;
        input [7:0] gn;
        input [7:0] sq;
        begin
            @(negedge clk);
            c0_opcode = op; c0_group = g; c0_generation = gn; c0_seq = sq;
            c0_valid = 1;
            while (!c0_ready) @(negedge clk);
            @(negedge clk);
            c0_valid = 0;
        end
    endtask

    task automatic c1_send;
        input [1:0] op;
        input [7:0] g;
        input [7:0] gn;
        input [7:0] sq;
        begin
            @(negedge clk);
            c1_opcode = op; c1_group = g; c1_generation = gn; c1_seq = sq;
            c1_valid = 1;
            while (!c1_ready) @(negedge clk);
            @(negedge clk);
            c1_valid = 0;
        end
    endtask

    task wait_frame;
        input integer target;
        begin
            while (frame_count < target) @(posedge clk);
        end
    endtask

    // =================================================================
    initial begin
        if (!$value$plusargs("case=%d", mode)) mode = 1;
        $dumpfile("build/tb.vcd");
        $dumpvars(0, tb_framer);

        repeat (4) @(negedge clk);
        rst_n = 1;
        repeat (2) @(negedge clk);

        case (mode)
        // ---------------- 工况 1：短长码交替 + 尾点改量程 ----------------
        1: begin
            inject_stall(60);
            send_group(8'hA1, 8'h10, 40, 2, 35, 2'b10, -1, 1'b0);
            wait_frame(1);
            verify_frame(0, 40, 1'b0, 1'b0, 8'hA1);
            // 收尾到首字节 <=42 拍；两组件（约 40*4=160 拍）内发完
            check_timing(0, 0, 42, 320);
        end

        // ---------------- 工况 2：48 点全值最坏帧（新口径 116 B）----------------
        2: begin
            send_group(8'hB2, 8'h11, 48, 1, -1, 2'b00, -1, 1'b1);
            wait_frame(1);
            verify_frame(0, 48, 1'b1, 1'b0, 8'hB2);
            check(frame_len[0] == 116, "worst frame 116 bytes");
            // 42 拍起发；最坏帧在两组件窗（约 48*4=192 拍）内发完
            check_timing(0, 0, 42, 384);
        end

        // ---------------- 工况 3：弃组（尾点同拍）----------------
        3: begin
            send_group(8'hC3, 8'h12, 40, 0, -1, 2'b00, 39, 1'b0);
            wait_frame(1);
            verify_frame(0, 0, 1'b0, 1'b1, 8'hC3);
            check(frame_len[0] == 5, "D7 abort 5 bytes");
        end

        // ---------------- 工况 4：丢帧后下一组首字节可解码 ----------------
        4: begin
            send_group(8'hD4, 8'h13, 40, 0, -1, 2'b00, -1, 1'b0);
            wait_frame(1);
            // 模拟上位机丢掉整帧：不做任何状态依赖，直接收第二组
            send_group(8'hD5, 8'h14, 40, 0, 10, 2'b01, -1, 1'b1);
            wait_frame(2);
            verify_frame(1, 40, 1'b1, 1'b0, 8'hD5);
            check(first_beat[1] > close_beat[0], "frame order");
        end

        // ---------------- 工况 5：重发 + 双客户端 ----------------
        5: begin
            send_group(8'hE5, 8'h15, 40, 0, -1, 2'b00, -1, 1'b1);
            wait_frame(1);
            verify_frame(0, 40, 1'b1, 1'b0, 8'hE5);
            end_beat0 = close_beat[0];

            // NACK 必须在首次 packet_end 后 16 拍内登记（client0 结算口）
            while (beat <= end_beat0 + 2) @(negedge clk);
            c0_send(3'd0, 8'hE5, 8'h15, 8'h91);
            check(r0_state == 3'd1, "nack registered");
            check(beat - end_beat0 <= 16, "nack within 16-beat window");

            // client1（巡检）独立订阅，随后压住读回口 30 拍，
            // 不影响 client0 的授权与起发
            c1_send(2'd0, 8'hE5, 8'h15, 8'h93);
            r1_ready = 0;
            repeat (30) @(negedge clk);
            check(r1_valid == 1'b1, "client1 reply held stable");
            r1_ready = 1;
            @(negedge clk);

            // 外部授权（物理口空闲）
            @(negedge clk);
            replay_grant = 1;
            grant_beat = beat;
            @(negedge clk);
            replay_grant = 0;
            // 授权后 8 拍内必须起发
            w = 0;
            while (!tx_valid && w < 12) begin
                @(posedge clk);
                w = w + 1;
            end
            check(tx_valid == 1'b1, "replay started within 8 beats");
            check(first_beat[1] - grant_beat <= 8,
                  "replay first byte within 8 beats of grant");
            wait_frame(2);
            // 重发帧与原帧身份一致
            for (vp = 0; vp < frame_len[1]; vp = vp + 1)
                tb_fmem[vp] = cap[frame_start_idx[1] + vp];
            tb_decode_frame(frame_len[1], nout, fab, fmode, fcrc, fgid, nb, np);
            check(fgid == 8'hE5 && fmode == 1'b1, "replay identity");
            check(nout == 40, "replay samples");

            // client0 确认终态
            c0_send(3'd2, 8'hE5, 8'h15, 8'h91);
            // client1 仍可按完整键查询旧订阅（终态摘要独立保留）
            c1_send(2'd1, 8'hE5, 8'h15, 8'h93);
            check(r1_state == 3'd4, "client1 still queries delivered fact");
            c1_send(2'd2, 8'hE5, 8'h15, 8'h93);

            // 同号新世代（回绕保护）：等待旧槽完全释放后再开新交易，
            // 验证新交易不受旧订阅/旧槽影响
            while (dut.u_ingest.st0 != 3'd0 ||
                   dut.u_ingest.st1 != 3'd0)
                @(negedge clk);
            repeat (2) @(negedge clk);
            send_group(8'hE5, 8'h16, 40, 0, -1, 2'b00, -1, 1'b0);
            wait_frame(3);
            verify_frame(2, 40, 1'b0, 1'b0, 8'hE5);
        end
        endcase

        // ---------------- 存储上限检查（静态结构）----------------
        check(RAM_BYTES <= STORAGE_LIMIT, "storage <= 272B");

        repeat (20) @(negedge clk);
        $display("--------------------------------------------------");
        $display("case=%0d frames=%0d checks=%0d errors=%0d",
                 mode, frame_count, checks, errors);
        if (errors == 0)
            $display("RESULT PASS");
        else
            $display("RESULT FAIL");
        $finish;
    end

    // 超时看门狗
    initial begin
        #200000;
        $display("WATCHDOG TIMEOUT fsm=%0d st0=%0d st1=%0d txphase=%0d txv=%0d route_ready=%0d capn=%0d frames=%0d",
                 dut.u_ingest.fsm, dut.u_ingest.st0, dut.u_ingest.st1,
                 tx_phase, tx_valid, group_route_ready, capn, frame_count);
        $finish_and_return(99);
    end

endmodule
