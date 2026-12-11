// =====================================================================
// framer_top.v
// 移动充电车线路 12 位电流报文组帧器顶层。
//
// 子模块：
//   framer_store  双槽 216 字节同步 RAM（净荷）
//   framer_ingest 采集/编码/封口/弃组
//   framer_tx     D6/D7、E6/E7(+CRC16) 字节组帧发送
//   framer_audit  重发登记/授权/终态与双查询客户端
//
// 仲裁：
//   - 重发授权到达后 8 拍内启动重发，优先于正常组
//   - 无授权时正常组在组收尾后按 42 拍起发保证行事
//   - 重发与正常提交共用物理 packet 引脚，各有可见受理结果
// =====================================================================
`timescale 1ns/1ps

module framer_top (
    input  wire        clk,
    input  wire        rst_n,

    // ---------------- 计量端口 ----------------
    input  wire        sample_valid,
    input  wire [11:0] sample,
    input  wire        group_start,
    input  wire        group_end,
    input  wire [7:0]  group_id,
    input  wire        range_change,
    input  wire [1:0]  range_code,
    input  wire        abort_group,
    input  wire [7:0]  generation,

    // ---------------- 组路由（解码口径）----------------
    output wire        group_route_ready,
    input  wire        group_route_valid,
    input  wire        group_route_mode,

    // ---------------- 上传口（字节握手）----------------
    output wire        tx_valid,
    output wire [7:0]  tx_data,
    input  wire        tx_ready,
    output wire        packet_start,
    output wire        packet_end,

    // ---------------- 重发授权（外部）----------------
    input  wire        replay_grant,

    // ---------------- 对账辅助口 client0（结算）----------------
    input  wire        c0_valid,
    output wire        c0_ready,
    input  wire [2:0]  c0_opcode,
    input  wire [7:0]  c0_group,
    input  wire [7:0]  c0_generation,
    input  wire [7:0]  c0_seq,
    input  wire        r0_ready,
    output wire        r0_valid,
    output wire [7:0]  r0_group,
    output wire [7:0]  r0_generation,
    output wire [7:0]  r0_seq,
    output wire [2:0]  r0_state,

    // ---------------- 对账辅助口 client1（巡检）----------------
    input  wire        c1_valid,
    output wire        c1_ready,
    input  wire [1:0]  c1_opcode,
    input  wire [7:0]  c1_group,
    input  wire [7:0]  c1_generation,
    input  wire [7:0]  c1_seq,
    input  wire        r1_ready,
    output wire        r1_valid,
    output wire [7:0]  r1_group,
    output wire [7:0]  r1_generation,
    output wire [7:0]  r1_seq,
    output wire [2:0]  r1_state,

    // ---------------- 观测/调试 ----------------
    output wire [31:0] meta0_dbg,
    output wire [31:0] meta1_dbg,
    output wire [2:0]  tx_phase_dbg,
    output wire        audit_active_dbg
);

    localparam [2:0] ST_EMPTY = 3'd0, ST_FILLING = 3'd1,
                     ST_WAIT_ROUTE = 3'd2, ST_READY = 3'd3,
                     ST_TXING = 3'd4, ST_HELD = 3'd5,
                     ST_REPLAYING = 3'd6, ST_ABORTED = 3'd7;
    localparam [2:0] CMD_NOP = 3'b000, CMD_CLR = 3'b001,
                     CMD_HELD = 3'b010, CMD_RDONE = 3'b011,
                     CMD_TXING = 3'b100, CMD_REPL = 3'b101;
    localparam [2:0] AUDIT_REGISTERED = 3'd1,
                     AUDIT_GRANTED    = 3'd2;

    // ---------------- 槽位元数据拆分 ----------------
    // [2:0]st [3]abort [4]mode [10:5]np [18:11]nb [26:19]gid [28:27]range
    wire [31:0] meta0, meta1;
    wire [7:0]  gen0, gen1;
    wire        busy0, busy1;
    wire [2:0]  st0 = meta0[2:0],  st1 = meta1[2:0];
    wire        ab0 = meta0[3],    ab1 = meta1[3];
    wire        md0 = meta0[4],    md1 = meta1[4];
    wire [5:0]  np0 = meta0[10:5], np1 = meta1[10:5];
    wire [7:0]  nb0 = meta0[18:11],nb1 = meta1[18:11];
    wire [7:0]  gid0 = meta0[26:19], gid1 = meta1[26:19];

    // ---------------- 存储 ----------------
    wire        wr_en;
    wire [7:0]  wr_addr, wr_data;
    wire        rd_en;
    wire [7:0]  rd_addr, rd_data;

    framer_store u_store (
        .clk(clk), .rst_n(rst_n),
        .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_data(rd_data)
    );

    // ---------------- 采集 ----------------
    reg [2:0] cmd_a, cmd_b;
    wire      cur_slot;
    wire [2:0] fsm_dbg;
    wire [7:0] nbytes_dbg;

    framer_ingest u_ingest (
        .clk(clk), .rst_n(rst_n),
        .sample_valid(sample_valid), .sample(sample),
        .group_start(group_start), .group_end(group_end),
        .group_id(group_id), .range_change(range_change),
        .range_code(range_code), .abort_group(abort_group),
        .generation(generation),
        .group_route_ready(group_route_ready),
        .group_route_valid(group_route_valid),
        .group_route_mode(group_route_mode),
        .cmd_a(cmd_a), .cmd_b(cmd_b),
        .wr_en(wr_en), .wr_addr(wr_addr), .wr_data(wr_data),
        .meta0(meta0), .meta1(meta1),
        .gen0_out(gen0), .gen1_out(gen1),
        .busy0(busy0), .busy1(busy1),
        .cur_slot_dbg(cur_slot), .fsm_dbg(fsm_dbg),
        .nbytes_dbg(nbytes_dbg)
    );

    // ---------------- 发送 ----------------
    reg         tx_start, tx_is_replay, tx_abort_r, tx_mode_r, tx_slot_r;
    reg [7:0]   tx_group_r, tx_gen_r, tx_np_r, tx_nb_r;
    wire        tx_active, tx_done, tx_first, tx_replay_done;
    wire [2:0]  tx_phase_w;

    framer_tx u_tx (
        .clk(clk), .rst_n(rst_n),
        .start(tx_start), .is_replay(tx_is_replay),
        .tx_abort(tx_abort_r), .tx_mode(tx_mode_r),
        .tx_group(tx_group_r), .tx_generation(tx_gen_r),
        .tx_npoints(tx_np_r), .tx_nbytes(tx_nb_r),
        .tx_slot(tx_slot_r),
        .active(tx_active), .phase_dbg(tx_phase_w), .done_pulse(tx_done),
        .first_accept(tx_first), .replay_done(tx_replay_done),
        .rd_en(rd_en), .rd_addr(rd_addr), .rd_data(rd_data),
        .tx_valid(tx_valid), .tx_data(tx_data), .tx_ready(tx_ready),
        .packet_start(packet_start), .packet_end(packet_end)
    );

    // ---------------- 审计 ----------------
    reg         last_valid_r, last_abort_r, nack_window_r;
    reg [7:0]   last_group_r, last_gen_r;
    reg         timeout_pulse, replay_launched_r;
    reg [7:0]   win_cnt;
    reg [8:0]   grant_cnt;
    wire        replay_req;
    wire [7:0]  rep_group, rep_gen;
    wire        rec_active, rec_unacked;
    wire [7:0]  rec_g, rec_gen;
    wire        rec_ack_pulse;
    wire [7:0]  ack_pg, ack_pgen;
    wire [2:0]  rec_st_w;

    framer_audit u_audit (
        .clk(clk), .rst_n(rst_n),
        .last_valid(last_valid_r),
        .last_group(last_group_r),
        .last_generation(last_gen_r),
        .last_abort(last_abort_r),
        .nack_window(nack_window_r),
        .replay_grant_in(replay_grant),
        .timeout_pulse(timeout_pulse),
        .replay_tx_done(tx_replay_done),
        .replay_launched(replay_launched_r),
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
        .replay_req(replay_req),
        .replay_group(rep_group), .replay_generation(rep_gen),
        .rec_active(rec_active), .rec_unacked(rec_unacked),
        .rec_group(rec_g), .rec_generation(rec_gen),
        .rec_st_dbg(rec_st_w),
        .rec_ack_pulse(rec_ack_pulse),
        .ack_pulse_group(ack_pg), .ack_pulse_gen(ack_pgen)
    );

    // ---------------- 窗口/超时计数 ----------------
    always @(posedge clk) begin
        if (!rst_n) begin
            win_cnt       <= 8'd0;
            grant_cnt     <= 9'd0;
            nack_window_r <= 1'b0;
            timeout_pulse <= 1'b0;
        end else begin
            timeout_pulse <= 1'b0;

            if (tx_done && !tx_is_replay) begin
                win_cnt       <= 8'd16;
                nack_window_r <= 1'b1;
            end else if (win_cnt != 8'd0) begin
                if (win_cnt == 8'd1)
                    nack_window_r <= 1'b0;
                win_cnt <= win_cnt - 8'd1;
            end

            if (rec_active && rec_st_w == AUDIT_REGISTERED) begin
                if (grant_cnt == 9'd192) begin
                    timeout_pulse <= 1'b1;
                    grant_cnt     <= 9'd0;
                end else
                    grant_cnt <= grant_cnt + 9'd1;
            end else if (!rec_active) begin
                grant_cnt <= 9'd0;
            end
        end
    end

    // ---------------- 最近首次发送事实 ----------------
    always @(posedge clk) begin
        if (!rst_n) begin
            last_valid_r <= 1'b0;
            last_group_r <= 8'd0;
            last_gen_r   <= 8'd0;
            last_abort_r <= 1'b0;
        end else begin
            last_valid_r <= 1'b0;
            if (tx_done && !tx_is_replay) begin
                last_valid_r <= 1'b1;
                last_group_r <= tx_group_r;
                last_gen_r   <= tx_gen_r;
                last_abort_r <= tx_abort_r;
            end
        end
    end

    // ---------------- 槽位匹配 ----------------
    wire match0 = (gid0 == c0_group) && (gen0 == c0_generation);
    wire match1 = (gid1 == c0_group) && (gen1 == c0_generation);
    wire rmatch0 = (gid0 == rep_group) && (gen0 == rep_gen);
    wire rmatch1 = (gid1 == rep_group) && (gen1 == rep_gen);

    wire nack_accept = c0_valid && c0_ready && (c0_opcode == 3'd0);
    reg [8:0] retain_cnt [0:1];   // 发送后槽位保留计数（前置声明）
    reg       retain_run [0:1];   // 正常帧保留（可超时释放）
    reg       replay_hold [0:1];  // 重发后挂起：仅审计 ack 可释放，不倒数
    // 仅“尚未发过、未被采集占用、且本拍不会被确认释放”的 READY/ABORTED 槽
    // 参与正常调度。ack_pulse 当拍即冻结对应槽，杜绝 CLR 与重发的一拍竞争。
    wire ack_clr0 = rec_ack_pulse && gid0 == ack_pg && gen0 == ack_pgen;
    wire ack_clr1 = rec_ack_pulse && gid1 == ack_pg && gen1 == ack_pgen;
    // 仅“尚未发过、未被采集占用、且不在确认释放窗口”的 READY/ABORTED 槽
    // 参与正常调度。ack_clr 展宽一拍，覆盖 CLR 的 NBA 过渡，杜绝同槽在
    // EMPTY 生效前被正常仲裁重新选中。
    reg        ack_clr0_d, ack_clr1_d;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            ack_clr0_d <= 1'b0;
            ack_clr1_d <= 1'b0;
        end else begin
            ack_clr0_d <= ack_clr0;
            ack_clr1_d <= ack_clr1;
        end
    end
    wire n0 = (st0 == ST_READY || st0 == ST_ABORTED) &&
              !retain_run[0] && !busy0 &&
              !ack_clr0 && !ack_clr0_d && !replay_hold[0];
    wire n1 = (st1 == ST_READY || st1 == ST_ABORTED) &&
              !retain_run[1] && !busy1 &&
              !ack_clr1 && !ack_clr1_d && !replay_hold[1];
    reg  rr;

    // 重发槽定位
    reg [1:0] replay_slot;   // 0/1，2=无
    always @(*) begin
        if (st0 == ST_HELD && rmatch0)
            replay_slot = 2'd0;
        else if (st1 == ST_HELD && rmatch1)
            replay_slot = 2'd1;
        else
            replay_slot = 2'd2;
    end

    task set_tx_cfg;
        input integer slot;
        input         replay;
        begin
            if (slot == 0) begin
                tx_abort_r <= ab0; tx_mode_r <= md0;
                tx_group_r <= gid0; tx_gen_r <= gen0;
                tx_np_r    <= {2'b00, np0}; tx_nb_r <= nb0;
                tx_slot_r  <= 1'b0;
            end else begin
                tx_abort_r <= ab1; tx_mode_r <= md1;
                tx_group_r <= gid1; tx_gen_r <= gen1;
                tx_np_r    <= {2'b00, np1}; tx_nb_r <= nb1;
                tx_slot_r  <= 1'b1;
            end
            tx_is_replay <= replay;
        end
    endtask

    integer launch_slot;
    always @(*) begin
        launch_slot = -1;
        if (!tx_active) begin
            if (replay_req && replay_slot != 2'd2)
                launch_slot = replay_slot;
            else if (!replay_req) begin
                if (rr == 1'b0) begin
                    if (n0) launch_slot = 0;
                    else if (n1) launch_slot = 1;
                end else begin
                    if (n1) launch_slot = 1;
                    else if (n0) launch_slot = 0;
                end
            end
        end
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            tx_start          <= 1'b0;
            tx_is_replay      <= 1'b0;
            tx_abort_r        <= 1'b0;
            tx_mode_r         <= 1'b0;
            tx_slot_r         <= 1'b0;
            tx_group_r        <= 8'd0;
            tx_gen_r          <= 8'd0;
            tx_np_r           <= 8'd0;
            tx_nb_r           <= 8'd0;
            cmd_a             <= CMD_NOP;
            cmd_b             <= CMD_NOP;
            rr                <= 1'b0;
            replay_launched_r <= 1'b0;
            retain_cnt[0]     <= 9'd0;
            retain_cnt[1]     <= 9'd0;
            retain_run[0]     <= 1'b0;
            retain_run[1]     <= 1'b0;
            replay_hold[0]    <= 1'b0;
            replay_hold[1]    <= 1'b0;
        end else begin
            tx_start          <= 1'b0;
            replay_launched_r <= 1'b0;
            cmd_a             <= CMD_NOP;
            cmd_b             <= CMD_NOP;
            // replay_hold 为持续锁存，只在重发完成置位、ack/CLR 清，不默认清

            // ---- NACK 登记被接受：对应保留中的槽锁为 HELD ----
            if (nack_accept) begin
                if ((st0 == ST_READY) && match0)
                    cmd_a <= CMD_HELD;
                else if ((st1 == ST_READY) && match1)
                    cmd_b <= CMD_HELD;
            end

            // ---- 启动一帧 ----
            if (launch_slot == 0 || launch_slot == 1) begin
                if (replay_req && replay_slot == launch_slot[1:0]) begin
                    set_tx_cfg(launch_slot, 1'b1);
                    tx_start          <= 1'b1;
                    replay_launched_r <= 1'b1;
                    if (launch_slot == 0) cmd_a <= CMD_REPL;
                    else                  cmd_b <= CMD_REPL;
                end else if (!replay_req) begin
                    set_tx_cfg(launch_slot, 1'b0);
                    tx_start <= 1'b1;
                    rr       <= ~rr;
                    if (launch_slot == 0) cmd_a <= CMD_TXING;
                    else                  cmd_b <= CMD_TXING;
                end
            end

            // ---- 发送完成 ----
            if (tx_done && !tx_is_replay) begin
                // 正常帧完成：回到 READY 并启动保留计时，覆盖整个
                // NACK(16)+授权(192) 窗，期间可被重发登记锁为 HELD
                if (tx_slot_r == 1'b0) begin
                    cmd_a <= CMD_RDONE;
                    retain_cnt[0] <= 9'd192;
                    retain_run[0] <= 1'b1;
                    replay_hold[0] <= 1'b0;
                end else begin
                    cmd_b <= CMD_RDONE;
                    retain_cnt[1] <= 9'd192;
                    retain_run[1] <= 1'b1;
                    replay_hold[1] <= 1'b0;
                end
            end else if (tx_done && tx_is_replay) begin
                // 重发完成：槽回到 READY 并重新挂保留标记，使其不再被正常
                // 调度重发；正文只等审计终态确认（rec_ack_pulse）后释放。
                if (tx_slot_r == 1'b0) begin
                    cmd_a <= CMD_RDONE;
                    retain_cnt[0] <= 9'd192;
                    retain_run[0] <= 1'b1;
                    replay_hold[0] <= 1'b1;
                end else begin
                    cmd_b <= CMD_RDONE;
                    retain_cnt[1] <= 9'd192;
                    retain_run[1] <= 1'b1;
                    replay_hold[1] <= 1'b1;
                end
            end

            // ---- 保留计时（tx_done 拍不运行，避免与启动 NBA 竞争）----
            // 重发后挂起(replay_hold)的槽不倒数、不超时释放，只能由审计
            // rec_ack_pulse 回收；正常保留槽按 busy/重发态/确认停止。
            if (!tx_done) begin
                if (retain_run[0] && !replay_hold[0] &&
                    !(rec_ack_pulse && gid0 == ack_pg && gen0 == ack_pgen)) begin
                    if (busy0 || st0 == ST_HELD || st0 == ST_REPLAYING) begin
                        retain_run[0] <= 1'b0;
                    end else if (retain_cnt[0] == 9'd0) begin
                        cmd_a <= CMD_CLR;
                        retain_run[0] <= 1'b0;
                    end else begin
                        retain_cnt[0] <= retain_cnt[0] - 9'd1;
                    end
                end
                if (retain_run[1] && !replay_hold[1] &&
                    !(rec_ack_pulse && gid1 == ack_pg && gen1 == ack_pgen)) begin
                    if (busy1 || st1 == ST_HELD || st1 == ST_REPLAYING) begin
                        retain_run[1] <= 1'b0;
                    end else if (retain_cnt[1] == 9'd0) begin
                        cmd_b <= CMD_CLR;
                        retain_run[1] <= 1'b0;
                    end else begin
                        retain_cnt[1] <= retain_cnt[1] - 9'd1;
                    end
                end
            end

            // ---- client0 确认终态：立即回收对应槽（独立于保留计时）----
            if (rec_ack_pulse) begin
                if (gid0 == ack_pg && gen0 == ack_pgen &&
                    (st0 == ST_HELD || st0 == ST_READY ||
                     st0 == ST_REPLAYING)) begin
                    cmd_a <= CMD_CLR;
                    retain_run[0] <= 1'b0;
                    replay_hold[0] <= 1'b0;
                end
                if (gid1 == ack_pg && gen1 == ack_pgen &&
                    (st1 == ST_HELD || st1 == ST_READY ||
                     st1 == ST_REPLAYING)) begin
                    cmd_b <= CMD_CLR;
                    retain_run[1] <= 1'b0;
                    replay_hold[1] <= 1'b0;
                end
            end
        end
    end

    assign tx_phase_dbg     = tx_phase_w;
    assign meta0_dbg        = meta0;
    assign meta1_dbg        = meta1;
    assign audit_active_dbg = rec_active;

endmodule
