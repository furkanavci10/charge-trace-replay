// =====================================================================
// framer_ingest.v
// 计量侧采集/编码 FSM。
//  - 组内至多 48 点，组边界由外部 group_start/group_end 标记
//  - 12 位电流读数：首点与量程变化点强制全值（4'b1111 + 2 位量程 + 12 位）
//  - 同量程相邻差在 -7..+7 的点用 4 位短码，其余点全值
//  - 同一拍到达的 range_change 从该拍样值起生效（该点强制全值并带新量程）
//  - 弃组 (abort_group) 时不允许任何业务数据继续进入位流，组尾以弃组记录封口
//  - 双槽位独立维护元数据；外部命令负责槽位生命周期
// =====================================================================
`timescale 1ns/1ps

module framer_ingest (
    input  wire        clk,
    input  wire        rst_n,

    // 计量端口
    input  wire        sample_valid,
    input  wire [11:0] sample,
    input  wire        group_start,
    input  wire        group_end,
    input  wire [7:0]  group_id,
    input  wire        range_change,
    input  wire [1:0]  range_code,
    input  wire        abort_group,
    input  wire [7:0]  generation,

    // 组路由（目标解码口径），握手不晚于组结束后 2 拍
    output wire        group_route_ready,
    input  wire        group_route_valid,
    input  wire        group_route_mode,

    // 槽位生命周期命令（来自顶层仲裁）
    //   3'b000 NOP        3'b001 CLR（释放槽）
    //   3'b010 HELD       3'b011 REPLAY_DONE(重发完成回 READY)
    input  wire [2:0]  cmd_a,
    input  wire [2:0]  cmd_b,

    // 到共享 RAM 的写口
    output reg         wr_en,
    output reg  [7:0]  wr_addr,
    output wire [7:0]  wr_data,

    // 槽位元数据（每个槽 32 bit，无重叠）
    // [2:0]   状态
    // [3]     弃组
    // [4]     口径(0=旧 D6/D7,1=新 E6/E7+CRC)
    // [10:5]  点数 (0..48)
    // [18:11] 位流字节数 (0..108)
    // [26:19] 组号
    // [28:27] 末点量程
    // [31:29] 保留
    output wire [31:0] meta0,
    output wire [31:0] meta1,
    output wire [7:0]  gen0_out,
    output wire [7:0]  gen1_out,
    // 采集占用：该槽正被当前组写入（FILLING/FLUSH/WAIT_ROUTE），
    // 顶层据此禁止把它当发送候选，避免与在途组竞争
    output wire        busy0,
    output wire        busy1,

    output wire        cur_slot_dbg,
    output wire [2:0]  fsm_dbg,
    output wire [7:0]  nbytes_dbg
);

    // ---------------- 槽位状态 ----------------
    localparam [2:0] ST_EMPTY      = 3'd0,
                     ST_FILLING    = 3'd1,
                     ST_WAIT_ROUTE = 3'd2,
                     ST_READY      = 3'd3,
                     ST_TXING      = 3'd4,
                     ST_HELD       = 3'd5,
                     ST_REPLAYING  = 3'd6,
                     ST_ABORTED    = 3'd7;
    localparam [2:0] CMD_NOP   = 3'b000,
                     CMD_CLR   = 3'b001,
                     CMD_HELD  = 3'b010,
                     CMD_RDONE = 3'b011,
                     CMD_TXING = 3'b100,
                     CMD_REPL  = 3'b101;

    // 采集 FSM
    localparam [2:0] S_IDLE  = 3'd0,
                     S_FILL  = 3'd1,
                     S_FLUSH = 3'd2,
                     S_ROUTE = 3'd3;

    reg [2:0]  fsm;
    integer    cs;                       // 当前槽 0/1
    reg [2:0]  st0, st1;
    reg [7:0]  gid0, gid1, gen0, gen1;
    reg        mode0, mode1;
    reg        abort0, abort1;
    reg [5:0]  np0, np1;                 // 点数 0..48
    reg [7:0]  nb0, nb1;                 // 位流字节数 0..108
    reg [1:0]  lr0, lr1;                 // 末点量程

    // 量程基线（复位约定量程 0；每组首点全值重建）
    reg [1:0]  range_cur;
    reg [11:0] prev_sample;
    reg        have_prev;

    // 打包器（压码为组合直连，采样当拍即进入 packer，无寄存器延迟）
    wire       put_valid_w;
    wire [17:0] put_bits_w;
    wire [4:0]  put_len_w;
    reg        flush_req;
    wire       p_byte_valid;
    wire [7:0] p_byte_data;
    wire       p_busy;
    wire       pop_en;

    framer_packer u_packer (
        .clk       (clk),
        .rst_n     (rst_n),
        .put_valid (put_valid_w),
        .put_bits  (put_bits_w),
        .put_len   (put_len_w),
        .flush_req (flush_req),
        .pop_en    (pop_en),
        .byte_valid(p_byte_valid),
        .byte_data (p_byte_data),
        .busy      (p_busy)
    );

    // 同槽基准地址（sel 为当前组实际占用的槽，组开始当拍即正确）
    wire sel = (fsm == S_IDLE && group_start && sample_valid)
                   ? (st0 == ST_EMPTY ? 1'b0 : 1'b1)
                   : cs[0];
    wire [7:0] base = sel ? 8'd108 : 8'd0;

    // 短码判定：非首点、同量程、无同拍量程变化、相邻差 -7..+7
    wire signed [12:0] delta =
        $signed({1'b0, sample}) - $signed({1'b0, prev_sample});
    wire use_short = have_prev && !range_change && !abort_group &&
                     (delta >= -13'sd7) && (delta <= 13'sd7);

    assign group_route_ready = (fsm == S_ROUTE);

    // 组合编码：采样当拍直接产出码字。压入对弹字节优先（pop_en 已排除本拍）。
    // 首点与 group_start 同拍，此时 fsm 仍为 S_IDLE，必须同样具备压入资格，
    // 否则首点（必为全值）会丢。尾点与 group_end 同拍 fsm 仍为 S_FILL。
    assign put_valid_w = sample_valid && !abort_group && (
        (fsm == S_FILL) ||
        (fsm == S_FLUSH) ||
        (fsm == S_IDLE && group_start));
    assign put_len_w   = use_short ? 5'd4 : 5'd18;
    assign put_bits_w  = use_short
        ? {14'h0, delta[3:0] + 4'd7}
        : {4'b1111, range_change ? range_code : range_cur, sample};

    // 弹字节即写 RAM；压入拍一律不弹（put 优先），顺延到后续拍
    assign pop_en = p_byte_valid && !put_valid_w &&
                    (fsm == S_FILL || fsm == S_FLUSH);
    always @(*) begin
        wr_en   = pop_en;
        wr_addr = base + (sel ? nb1 : nb0);
    end
    assign wr_data = p_byte_data;

    // ---------------- 主时序 ----------------
    always @(posedge clk) begin
        if (!rst_n) begin
            fsm         <= S_IDLE;
            cs          <= 0;
            st0         <= ST_EMPTY; st1 <= ST_EMPTY;
            gid0        <= 8'd0; gid1 <= 8'd0;
            gen0        <= 8'd0; gen1 <= 8'd0;
            mode0       <= 1'b0; mode1 <= 1'b0;
            abort0      <= 1'b0; abort1 <= 1'b0;
            np0         <= 6'd0; np1 <= 6'd0;
            nb0         <= 8'd0; nb1 <= 8'd0;
            lr0         <= 2'b00; lr1 <= 2'b00;
            range_cur   <= 2'b00;
            prev_sample <= 12'd0;
            have_prev    <= 1'b0;
            flush_req    <= 1'b0;
        end else begin
            // ------------ 槽位生命周期命令 ------------
            if (cmd_a != CMD_NOP) apply_cmd(0, cmd_a);
            if (cmd_b != CMD_NOP) apply_cmd(1, cmd_b);

            // ------------ 弹字节计数 ------------
            if (pop_en) begin
                if (sel == 1'b0) nb0 <= nb0 + 8'd1;
                else             nb1 <= nb1 + 8'd1;
            end

            case (fsm)
            // ---------------- S_IDLE ----------------
            S_IDLE: begin
                flush_req <= 1'b0;
                if (group_start && sample_valid) begin
                    cs <= sel;
                    if (sel == 1'b0) begin
                        gid0   <= group_id;
                        gen0   <= generation;
                        np0    <= 6'd1;          // 首点本拍已全值压入
                        nb0    <= 8'd0;
                        abort0 <= abort_group;
                        mode0  <= 1'b0;          // 清旧口径，路由握手再设
                        lr0    <= range_change ? range_code : range_cur;
                        st0    <= ST_FILLING;
                    end else begin
                        gid1   <= group_id;
                        gen1   <= generation;
                        np1    <= 6'd1;
                        nb1    <= 8'd0;
                        abort1 <= abort_group;
                        mode1  <= 1'b0;
                        lr1    <= range_change ? range_code : range_cur;
                        st1    <= ST_FILLING;
                    end
                    // 首点（非弃组）：全值码已由 put_valid_w 同拍压入 packer
                    if (!abort_group) begin
                        prev_sample <= sample;
                        have_prev   <= 1'b1;
                        if (range_change)
                            range_cur <= range_code;
                    end
                    fsm <= S_FILL;
                end
            end

            // ---------------- S_FILL ----------------
            S_FILL: begin
                // 弃组锁存：此后采样照常消耗，但不再压入业务数据
                if (abort_group) begin
                    if (sel == 1'b0) abort0 <= 1'b1;
                    else             abort1 <= 1'b1;
                end

                if (sample_valid) begin
                    // 同拍量程变化从该拍样值起生效
                    if (range_change)
                        range_cur <= range_code;
                    if (sel == 1'b0) lr0 <= range_change ? range_code : range_cur;
                    else             lr1 <= range_change ? range_code : range_cur;

                    // 码字由组合 put_valid_w 同拍压入 packer（put 优先于 pop）。
                    // 采样最快每 4 拍一点，压入后 3 拍内必弹空，下一点到达前
                    // 不会出现整字节，故 put_valid_w 在采样拍恒可成立。
                    if (put_valid_w) begin
                        if (sel == 1'b0) np0 <= np0 + 6'd1;
                        else             np1 <= np1 + 6'd1;
                        prev_sample <= sample;
                        have_prev   <= 1'b1;
                    end
                end

                if (group_end) begin
                    // 组尾与最后一点同拍：该点已在上方编码
                    if (abort_group) begin
                        if (sel == 1'b0) abort0 <= 1'b1;
                        else             abort1 <= 1'b1;
                    end
                    flush_req <= 1'b1;
                    fsm       <= S_FLUSH;
                end
            end

            // ---------------- S_FLUSH ----------------
            S_FLUSH: begin
                if (!p_busy && !p_byte_valid) begin
                    flush_req <= 1'b0;
                    if (sel == 1'b0) st0 <= abort0 ? ST_ABORTED : ST_WAIT_ROUTE;
                    else             st1 <= abort1 ? ST_ABORTED : ST_WAIT_ROUTE;
                    fsm <= S_ROUTE;
                end
            end

            // ---------------- S_ROUTE ----------------
            S_ROUTE: begin
                if (group_route_valid) begin
                    if (sel == 1'b0) begin
                        mode0 <= group_route_mode;
                        if (!abort0) st0 <= ST_READY;
                    end else begin
                        mode1 <= group_route_mode;
                        if (!abort1) st1 <= ST_READY;
                    end
                    fsm <= S_IDLE;
                end
            end

            default: fsm <= S_IDLE;
            endcase
        end
    end

    task apply_cmd;
        input integer slot;
        input [2:0]   c;
        begin
            case (c)
                CMD_CLR: begin
                    if (slot == 0) begin
                        st0 <= ST_EMPTY; np0 <= 6'd0; nb0 <= 8'd0; abort0 <= 1'b0;
                    end else begin
                        st1 <= ST_EMPTY; np1 <= 6'd0; nb1 <= 8'd0; abort1 <= 1'b0;
                    end
                end
                CMD_HELD: begin
                    if (slot == 0) st0 <= ST_HELD;
                    else           st1 <= ST_HELD;
                end
                CMD_RDONE: begin
                    if (slot == 0) st0 <= ST_READY;
                    else           st1 <= ST_READY;
                end
                CMD_TXING: begin
                    if (slot == 0) st0 <= ST_TXING;
                    else           st1 <= ST_TXING;
                end
                CMD_REPL: begin
                    if (slot == 0) st0 <= ST_REPLAYING;
                    else           st1 <= ST_REPLAYING;
                end
                default: ;
            endcase
        end
    endtask

    // {3 保留,2 量程,8 组号,8 字节数,6 点数,1 口径,1 弃组,3 状态} = 32
    assign meta0 = {3'b000, lr0, gid0, nb0, np0,
                    mode0, abort0, st0};
    assign meta1 = {3'b000, lr1, gid1, nb1, np1,
                    mode1, abort1, st1};
    assign gen0_out     = gen0;
    assign gen1_out     = gen1;
    assign busy0 = (st0 == ST_FILLING || st0 == ST_WAIT_ROUTE);
    assign busy1 = (st1 == ST_FILLING || st1 == ST_WAIT_ROUTE);
    assign cur_slot_dbg = sel;
    assign fsm_dbg      = fsm;
    assign nbytes_dbg   = sel ? nb1 : nb0;

endmodule
