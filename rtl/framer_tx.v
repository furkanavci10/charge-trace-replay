// =====================================================================
// framer_tx.v
// 字节流组帧发送 FSM，按字节与上传口握手。
//  - 旧口径: D6/D7，无 CRC
//  - 新口径: E6/E7，长度字段前插 1 字节世代标记，帧尾 CRC16
//    (CRC-16/CCITT-FALSE, poly 0x1021, init 0xFFFF, 高字节在后)
//  - 长度 16 bit 低字节在前；弃组帧点数=0、长度=0
//  - packet_start/packet_end 为组合输出，与 (tx_valid & tx_ready) 严格同拍
//  - 净荷走同步 RAM + 单级 skid 流水：满速 1 字节/拍，背压下字节保持
// =====================================================================
`timescale 1ns/1ps

module framer_tx (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        start,
    input  wire        is_replay,
    input  wire        tx_abort,
    input  wire        tx_mode,
    input  wire [7:0]  tx_group,
    input  wire [7:0]  tx_generation,
    input  wire [7:0]  tx_npoints,
    input  wire [7:0]  tx_nbytes,
    input  wire        tx_slot,
    output wire        active,
    output wire [2:0]  phase_dbg,
    output reg         done_pulse,
    output reg         first_accept,
    output reg         replay_done,

    output reg         rd_en,
    output reg  [7:0]  rd_addr,
    input  wire [7:0]  rd_data,

    output wire        tx_valid,
    output reg  [7:0]  tx_data,
    input  wire        tx_ready,
    output wire        packet_start,
    output wire        packet_end
);

    localparam [2:0] P_IDLE = 3'd0,
                     P_HDR  = 3'd1,
                     P_PAY  = 3'd2,
                     P_CRC  = 3'd3,
                     P_DONE = 3'd4;

    reg [2:0] phase;
    reg [7:0] hidx;
    reg [7:0] pidx;          // 净荷已握手计数
    reg [7:0] fidx;          // 已发起读取的字节序号
    reg [15:0] crc;
    reg [7:0] crc_i;
    reg       replay_r;
    reg       hdr_drv;
    reg [7:0] skid;
    reg       skid_v;
    reg       rd_pending;    // 已发读，下一拍 rd_data 到达
    reg       tx_v;

    wire [7:0] hlen = tx_mode ? 8'd6 : 8'd5;
    wire       accept = tx_v && tx_ready;
    wire [7:0] slot_base = tx_slot ? 8'd108 : 8'd0;

    function [7:0] hdr_byte;
        input [7:0] idx;
        begin
            if (tx_mode) begin
                case (idx)
                8'd0: hdr_byte = tx_abort ? 8'hE7 : 8'hE6;
                8'd1: hdr_byte = tx_group;
                8'd2: hdr_byte = tx_generation;
                8'd3: hdr_byte = tx_abort ? 8'h00 : tx_npoints;
                8'd4: hdr_byte = tx_abort ? 8'h00 : tx_nbytes;
                8'd5: hdr_byte = 8'h00;
                default: hdr_byte = 8'h00;
                endcase
            end else begin
                case (idx)
                8'd0: hdr_byte = tx_abort ? 8'hD7 : 8'hD6;
                8'd1: hdr_byte = tx_group;
                8'd2: hdr_byte = tx_abort ? 8'h00 : tx_npoints;
                8'd3: hdr_byte = tx_abort ? 8'h00 : tx_nbytes;
                8'd4: hdr_byte = 8'h00;
                default: hdr_byte = 8'h00;
                endcase
            end
        end
    endfunction

    function [15:0] crc_step;
        input [15:0] c;
        input [7:0]  b;
        integer i;
        reg [15:0] cc;
        begin
            cc = c ^ ({b, 8'h00});
            for (i = 0; i < 8; i = i + 1)
                cc = cc[15] ? ((cc << 1) ^ 16'h1021) : (cc << 1);
            crc_step = cc;
        end
    endfunction

    assign active = (phase != P_IDLE);
    assign phase_dbg = phase;

    wire hdr_last = (hidx == hlen - 8'd1);
    wire pay_last = (pidx == tx_nbytes - 8'd1);

    // ---------------- 净荷读流水 ----------------
    // skid 空且还有未读字节时发起一次读；rd_pending 记录在途读，
    // 下一拍把 rd_data 装入 skid。背压（skid 满）时不发新读，地址不变。
    wire want_read = (phase == P_PAY) && !skid_v && !rd_pending &&
                     (fidx < tx_nbytes);

    always @(*) begin
        rd_en   = 1'b0;
        rd_addr = slot_base + fidx;
        if (want_read)
            rd_en = 1'b1;
    end

    // ---------------- 输出数据/valid ----------------
    always @(*) begin
        tx_data = 8'h00;
        tx_v    = 1'b0;
        if (phase == P_HDR && hdr_drv) begin
            tx_data = hdr_byte(hidx);
            tx_v    = 1'b1;
        end else if (phase == P_PAY && skid_v) begin
            tx_data = skid;
            tx_v    = 1'b1;
        end else if (phase == P_CRC && hdr_drv) begin
            tx_data = (crc_i == 8'd0) ? crc[7:0] : crc[15:8];
            tx_v    = 1'b1;
        end
    end
    assign tx_valid = tx_v;

    // 帧边界与成功握手严格同拍
    assign packet_start = accept && (phase == P_HDR) && (hidx == 8'd0);
    assign packet_end   = accept && (
        (phase == P_HDR && hdr_last && tx_abort && !tx_mode) ||
        (phase == P_PAY && pay_last && !tx_mode) ||
        (phase == P_CRC && crc_i == 8'd1)
    );

    always @(posedge clk) begin
        if (!rst_n) begin
            phase        <= P_IDLE;
            hidx         <= 8'd0;
            pidx         <= 8'd0;
            fidx         <= 8'd0;
            crc          <= 16'hFFFF;
            crc_i        <= 8'd0;
            replay_r     <= 1'b0;
            hdr_drv      <= 1'b0;
            skid         <= 8'd0;
            skid_v       <= 1'b0;
            rd_pending   <= 1'b0;
            done_pulse   <= 1'b0;
            first_accept <= 1'b0;
            replay_done  <= 1'b0;
        end else begin
            done_pulse   <= 1'b0;
            first_accept <= 1'b0;
            replay_done  <= 1'b0;

            // 在途读回：下一拍装入 skid（仅当 skid 空）
            if (rd_pending) begin
                skid       <= rd_data;
                skid_v     <= 1'b1;
                rd_pending <= 1'b0;
            end
            if (want_read) begin
                rd_pending <= 1'b1;
                fidx       <= fidx + 8'd1;
            end

            if (start && phase == P_IDLE) begin
                phase      <= P_HDR;
                hidx       <= 8'd0;
                pidx       <= 8'd0;
                fidx       <= 8'd0;
                crc        <= 16'hFFFF;
                crc_i      <= 8'd0;
                hdr_drv    <= 1'b1;
                skid_v     <= 1'b0;
                rd_pending <= 1'b0;
                replay_r   <= is_replay;
            end else case (phase)
            // ---------------- 头部 ----------------
            P_HDR: begin
                if (accept) begin
                    if (tx_mode)
                        crc <= crc_step(crc, tx_data);
                    if (hidx == 8'd0)
                        first_accept <= 1'b1;
                    if (hdr_last) begin
                        if (tx_abort && !tx_mode) begin
                            done_pulse <= 1'b1;
                            hdr_drv    <= 1'b0;
                            phase      <= P_DONE;
                        end else if (tx_abort) begin
                            crc_i   <= 8'd0;
                            phase   <= P_CRC;
                        end else begin
                            hdr_drv <= 1'b0;
                            phase   <= P_PAY;
                        end
                    end else begin
                        hidx <= hidx + 8'd1;
                    end
                end
            end

            // ---------------- 净荷 ----------------
            P_PAY: begin
                if (skid_v && accept) begin
                    if (tx_mode)
                        crc <= crc_step(crc, skid);
                    pidx   <= pidx + 8'd1;
                    skid_v <= 1'b0;          // 消费，下一字节由读流水补入
                    if (pay_last) begin
                        if (tx_mode) begin
                            hdr_drv <= 1'b1;
                            crc_i   <= 8'd0;
                            phase   <= P_CRC;
                        end else begin
                            done_pulse <= 1'b1;
                            if (replay_r) replay_done <= 1'b1;
                            phase <= P_DONE;
                        end
                    end
                end
            end

            // ---------------- CRC ----------------
            P_CRC: begin
                if (accept) begin
                    if (crc_i == 8'd0) begin
                        crc_i <= 8'd1;
                    end else begin
                        done_pulse <= 1'b1;
                        if (replay_r) replay_done <= 1'b1;
                        hdr_drv <= 1'b0;
                        phase   <= P_DONE;
                    end
                end
            end

            P_DONE: begin
                hdr_drv <= 1'b0;
                skid_v  <= 1'b0;
                phase   <= P_IDLE;
            end
            default: phase <= P_IDLE;
            endcase
        end
    end

endmodule
