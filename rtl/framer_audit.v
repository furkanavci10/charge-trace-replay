// =====================================================================
// framer_audit.v
// 对账辅助口：重发登记/撤回/授权/终态与两路独立查询客户端。
//
//  client0（结算口）：NACK 登记、撤回、确认、查状态、查授权
//  client1（巡检口）：订阅一次发送、按完整键查状态、释放订阅
//
//  关键约束：
//   - 每侧一条未握手回执，未握手期间字段稳定，另一侧逻辑不得改变它
//   - client1 持续背压不影响 client0 的授权与起发
//   - 终态摘要独立于 client0 确认保留；client1 订阅不持有报文正文
//   - 世代由外部给出，256 组内活动键不复用
//   - grant 与 cancel 同拍时以实际被接受的 grant 为准
// =====================================================================
`timescale 1ns/1ps

module framer_audit (
    input  wire       clk,
    input  wire        rst_n,

    // 最近一次“首次发送”事实（正常帧 packet_end 时由顶层给出）
    input  wire        last_valid,
    input  wire [7:0]  last_group,
    input  wire [7:0]  last_generation,
    input  wire        last_abort,     // D7/E7 弃组无 NACK 资格
    input  wire        nack_window,    // 首次 packet_end 后 16 拍窗口内

    // 重发授权（外部输入，板卡只在物理口空闲时收到）
    input  wire        replay_grant_in,
    input  wire        timeout_pulse,  // 登记后 192 拍未获授权

    // 重发帧实际发送完成
    input  wire        replay_tx_done,
    input  wire        replay_launched,  // 顶层已锁存重发并启动 TX

    // client0 控制口
    input  wire        c0_valid,
    output reg         c0_ready,
    input  wire [2:0]  c0_opcode,      // 0..4
    input  wire [7:0]  c0_group,
    input  wire [7:0]  c0_generation,
    input  wire [7:0]  c0_seq,
    output reg         r0_valid,
    input  wire        r0_ready,
    output reg  [7:0]  r0_group,
    output reg  [7:0]  r0_generation,
    output reg  [7:0]  r0_seq,
    output reg  [2:0]  r0_state,

    // client1 查询口
    input  wire        c1_valid,
    output reg         c1_ready,
    input  wire [1:0]  c1_opcode,      // 0=订阅 1=查询 2=确认/释放
    input  wire [7:0]  c1_group,
    input  wire [7:0]  c1_generation,
    input  wire [7:0]  c1_seq,
    output reg         r1_valid,
    input  wire        r1_ready,
    output reg  [7:0]  r1_group,
    output reg  [7:0]  r1_generation,
    output reg  [7:0]  r1_seq,
    output reg  [2:0]  r1_state,

    // 到顶层仲裁
    output reg         replay_req,     // 请求发一次重发（授权已锁存）
    output reg  [7:0]  replay_group,
    output reg  [7:0]  replay_generation,
    output wire        rec_active,     // 存在一笔未终态/未确认登记
    output wire        rec_unacked,    // 存在未确认终态（压住新 NACK）
    output wire [7:0]  rec_group,
    output wire [7:0]  rec_generation,
    output wire [2:0]  rec_st_dbg,     // 当前登记状态（观测）
    output reg         rec_ack_pulse,  // 终态被 client0 确认（单拍）
    output reg  [7:0]  ack_pulse_group,
    output reg  [7:0]  ack_pulse_gen
);

    // 状态码
    localparam [2:0] ST_IDLE      = 3'd0,
                     ST_REGISTERED= 3'd1,
                     ST_GRANTED   = 3'd2,
                     ST_SENDING   = 3'd3,
                     ST_DELIVERED = 3'd4,
                     ST_WITHDRAWN = 3'd5,
                     ST_EXPIRED   = 3'd6,
                     ST_REJECTED  = 3'd7;

    // client0 操作码
    localparam [2:0] OP_NACK   = 3'd0,
                     OP_CANCEL = 3'd1,
                     OP_ACK    = 3'd2,
                     OP_STATUS = 3'd3,
                     OP_GRANTQ = 3'd4;
    // client1 操作码
    localparam [1:0] OP_SUB   = 2'd0,
                     OP_QUERY = 2'd1,
                     OP_CONF  = 2'd2;

    // ---- client0 登记记录（单活动事务）----
    reg        rec_v;
    reg [7:0]  rec_g, rec_gen, rec_seq;
    reg [2:0]  rec_st;

    // ---- 终态事实（独立保留，供 client1）----
    reg        fact_v;
    reg [7:0]  fact_g, fact_gen;
    reg [2:0]  fact_st;

    // ---- 最近首次发送 ----
    reg [7:0]  ls_g, ls_gen;
    reg        ls_abort;
    reg        ls_v;

    // ---- client1 订阅（至多一个，不持正文）----
    reg        sub_v;
    reg [7:0]  sub_g, sub_gen, sub_seq;

    // ---- 两路回执保持寄存器 ----
    reg        h0_v;
    reg [7:0]  h0_g, h0_gen, h0_seq;
    reg [2:0]  h0_st;
    reg        h1_v;
    reg [7:0]  h1_g, h1_gen, h1_seq;
    reg [2:0]  h1_st;

    assign rec_st_dbg   = rec_st;
    assign rec_active   = rec_v && (rec_st == ST_REGISTERED ||
                                    rec_st == ST_GRANTED ||
                                    rec_st == ST_SENDING);
    assign rec_unacked  = rec_v && (rec_st == ST_DELIVERED ||
                                    rec_st == ST_WITHDRAWN ||
                                    rec_st == ST_EXPIRED ||
                                    rec_st == ST_REJECTED);
    assign rec_group      = rec_g;
    assign rec_generation = rec_gen;

    wire key_match_rec = rec_v && c0_group == rec_g &&
                         c0_generation == rec_gen;
    wire key_match_ls  = ls_v && c0_group == ls_g &&
                         c0_generation == ls_gen;
    wire nack_ok       = nack_window && key_match_ls && !ls_abort &&
                         !rec_unacked && !rec_active;

    // client1 键是否命中记录或终态事实
    wire c1_hit_rec  = rec_v && c1_group == rec_g && c1_generation == rec_gen;
    wire c1_hit_fact = fact_v && c1_group == fact_g &&
                       c1_generation == fact_gen;
    wire sub_hit_rec  = sub_v && rec_v && sub_g == rec_g &&
                        sub_gen == rec_gen;
    wire sub_hit_fact = sub_v && fact_v && sub_g == fact_g &&
                        sub_gen == fact_gen;

    // 每侧一次只接受一条请求（回执被压住时 ready 拉低，保证字段稳定）
    always @(*) begin
        c0_ready = c0_valid && !h0_v;
        c1_ready = c1_valid && !h1_v;
    end

    // 回执装载任务
    task load_r0;
        input [7:0] g;
        input [7:0] gn;
        input [7:0] sq;
        input [2:0] st;
        begin
            h0_v   <= 1'b1;
            h0_g   <= g;
            h0_gen <= gn;
            h0_seq  <= sq;
            h0_st   <= st;
        end
    endtask

    task load_r1;
        input [7:0] g;
        input [7:0] gn;
        input [7:0] sq;
        input [2:0] st;
        begin
            h1_v   <= 1'b1;
            h1_g   <= g;
            h1_gen <= gn;
            h1_seq  <= sq;
            h1_st   <= st;
        end
    endtask

    always @(posedge clk) begin
        if (!rst_n) begin
            rec_v <= 1'b0; rec_g <= 0; rec_gen <= 0; rec_seq <= 0;
            rec_st <= ST_IDLE;
            fact_v <= 1'b0; fact_g <= 0; fact_gen <= 0; fact_st <= ST_IDLE;
            ls_v <= 1'b0; ls_g <= 0; ls_gen <= 0; ls_abort <= 1'b0;
            sub_v <= 1'b0; sub_g <= 0; sub_gen <= 0; sub_seq <= 0;
            h0_v <= 1'b0; h0_g <= 0; h0_gen <= 0; h0_seq <= 0; h0_st <= 0;
            h1_v <= 1'b0; h1_g <= 0; h1_gen <= 0; h1_seq <= 0; h1_st <= 0;
            replay_req <= 1'b0; replay_group <= 0; replay_generation <= 0;
            rec_ack_pulse <= 1'b0; ack_pulse_group <= 0; ack_pulse_gen <= 0;
        end else begin
            replay_req <= 1'b0;       // 默认单拍脉冲
            rec_ack_pulse <= 1'b0;    // 默认单拍脉冲

            // ------------ 最近首次发送事实更新 ------------
            if (last_valid) begin
                ls_v     <= 1'b1;
                ls_g     <= last_group;
                ls_gen   <= last_generation;
                ls_abort <= last_abort;
            end

            // ------------ 回执握手清除（各自独立）------------
            // r0/r1 的 valid 由保持寄存器组合输出；握手成功即清保持位，
            // 同一拍新到达的命令随后仍可重新装载（NBA 后写覆盖先清）。
            if (h0_v && r0_ready)
                h0_v <= 1'b0;
            if (h1_v && r1_ready)
                h1_v <= 1'b0;

            // ------------ 重发帧实际完成 ------------
            if (replay_tx_done && rec_v && rec_st == ST_SENDING) begin
                rec_st  <= ST_DELIVERED;
                fact_v  <= 1'b1;
                fact_g  <= rec_g;
                fact_gen<= rec_gen;
                fact_st <= ST_DELIVERED;
                if (!h0_v)
                    load_r0(rec_g, rec_gen, rec_seq, ST_DELIVERED);
            end

            // ------------ 授权超时 ------------
            if (timeout_pulse && rec_v && rec_st == ST_REGISTERED) begin
                rec_st  <= ST_EXPIRED;
                fact_v  <= 1'b1;
                fact_g  <= rec_g;
                fact_gen<= rec_gen;
                fact_st <= ST_EXPIRED;
                if (!h0_v)
                    load_r0(rec_g, rec_gen, rec_seq, ST_EXPIRED);
            end

            // ------------ 外部授权（grant 优先于同拍 cancel）------------
            // replay_req 拉起后，顶层必须在 8 拍内启动重发；顶层启动当拍
            // 把 replay_launched 拉高，登记进入 SENDING，此后不可撤回。
            if (replay_launched && rec_v && rec_st == ST_GRANTED)
                rec_st <= ST_SENDING;

            if (replay_grant_in && rec_v && rec_st == ST_REGISTERED) begin
                rec_st           <= ST_GRANTED;
                replay_req       <= 1'b1;
                replay_group     <= rec_g;
                replay_generation<= rec_gen;
            end

            // ================= client0 命令 =================
            if (c0_valid && !h0_v) begin
                case (c0_opcode)
                // ---------- NACK 登记 ----------
                OP_NACK: begin
                    if (nack_ok) begin
                        rec_v    <= 1'b1;
                        rec_g    <= c0_group;
                        rec_gen  <= c0_generation;
                        rec_seq  <= c0_seq;
                        rec_st   <= ST_REGISTERED;
                        load_r0(c0_group, c0_generation, c0_seq, ST_REGISTERED);
                    end else if (key_match_rec) begin
                        // 重复申请：按原始身份回复当前状态，不产生新报文
                        load_r0(rec_g, rec_gen, rec_seq, rec_st);
                    end else begin
                        // 窗口外/非同号/弃组/已有未确认回执：不可重发
                        load_r0(c0_group, c0_generation, c0_seq, ST_REJECTED);
                    end
                end

                // ---------- 撤回 ----------
                OP_CANCEL: begin
                    if (key_match_rec && rec_st == ST_REGISTERED) begin
                        rec_st  <= ST_WITHDRAWN;
                        fact_v  <= 1'b1;
                        fact_g  <= rec_g;
                        fact_gen<= rec_gen;
                        fact_st <= ST_WITHDRAWN;
                        load_r0(rec_g, rec_gen, rec_seq, ST_WITHDRAWN);
                    end else if (key_match_rec) begin
                        // 授权/首字 valid 已产生，撤回时机已过
                        load_r0(rec_g, rec_gen, rec_seq, rec_st);
                    end else begin
                        load_r0(c0_group, c0_generation, c0_seq, ST_REJECTED);
                    end
                end

                // ---------- 确认终态 ----------
                OP_ACK: begin
                    if (key_match_rec &&
                        (rec_st == ST_DELIVERED || rec_st == ST_WITHDRAWN ||
                         rec_st == ST_EXPIRED || rec_st == ST_REJECTED)) begin
                        rec_v  <= 1'b0;
                        rec_st <= ST_IDLE;
                        rec_ack_pulse  <= 1'b1;
                        ack_pulse_group <= rec_g;
                        ack_pulse_gen  <= rec_gen;
                        load_r0(rec_g, rec_gen, rec_seq, ST_DELIVERED);
                    end else if (key_match_rec) begin
                        load_r0(rec_g, rec_gen, rec_seq, rec_st);
                    end else begin
                        load_r0(c0_group, c0_generation, c0_seq, ST_REJECTED);
                    end
                end

                // ---------- 查状态 ----------
                OP_STATUS: begin
                    if (key_match_rec)
                        load_r0(rec_g, rec_gen, rec_seq, rec_st);
                    else if (fact_v && c0_group == fact_g &&
                             c0_generation == fact_gen)
                        load_r0(fact_g, fact_gen, c0_seq, fact_st);
                    else
                        load_r0(c0_group, c0_generation, c0_seq, ST_REJECTED);
                end

                // ---------- 查授权 ----------
                OP_GRANTQ: begin
                    if (key_match_rec)
                        load_r0(rec_g, rec_gen, rec_seq,
                                rec_st == ST_GRANTED || rec_st == ST_SENDING
                                    ? ST_GRANTED : rec_st);
                    else
                        load_r0(c0_group, c0_generation, c0_seq, ST_REJECTED);
                end

                default: ;
                endcase
            end

            // ================= client1 命令 =================
            if (c1_valid && !h1_v) begin
                case (c1_opcode)
                // ---------- 订阅 ----------
                OP_SUB: begin
                    if (sub_v) begin
                        // 无可用名额：应答已有订阅，不静默覆盖
                        load_r1(sub_g, sub_gen, sub_seq, ST_GRANTED);
                    end else begin
                        sub_v   <= 1'b1;
                        sub_g   <= c1_group;
                        sub_gen <= c1_generation;
                        sub_seq <= c1_seq;
                        if (c1_hit_rec)
                            load_r1(c1_group, c1_generation, c1_seq, rec_st);
                        else if (c1_hit_fact)
                            load_r1(c1_group, c1_generation, c1_seq, fact_st);
                        else
                            load_r1(c1_group, c1_generation, c1_seq, ST_REJECTED);
                    end
                end

                // ---------- 查询（按完整键）------------
                OP_QUERY: begin
                    if (sub_v && c1_group == sub_g &&
                        c1_generation == sub_gen) begin
                        if (sub_hit_rec)
                            load_r1(sub_g, sub_gen, sub_seq, rec_st);
                        else if (sub_hit_fact)
                            load_r1(sub_g, sub_gen, sub_seq, fact_st);
                        else
                            load_r1(sub_g, sub_gen, sub_seq, ST_REJECTED);
                    end else begin
                        load_r1(c1_group, c1_generation, c1_seq, ST_REJECTED);
                    end
                end

                // ---------- 确认/释放本地订阅 ----------
                OP_CONF: begin
                    if (sub_v && c1_group == sub_g &&
                        c1_generation == sub_gen) begin
                        sub_v <= 1'b0;
                        load_r1(sub_g, sub_gen, sub_seq, ST_DELIVERED);
                    end else begin
                        load_r1(c1_group, c1_generation, c1_seq, ST_REJECTED);
                    end
                end

                default: ;
                endcase
            end
        end
    end

    // 保持寄存器 -> 输出（背压期间稳定）
    always @(*) begin
        r0_valid      = h0_v;
        r0_group      = h0_g;
        r0_generation = h0_gen;
        r0_seq        = h0_seq;
        r0_state      = h0_st;
        r1_valid      = h1_v;
        r1_group      = h1_g;
        r1_generation = h1_gen;
        r1_seq        = h1_seq;
        r1_state      = h1_st;
    end

endmodule
