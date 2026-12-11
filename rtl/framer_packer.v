// =====================================================================
// framer_packer.v
// MSB 首位的位拼接器：把 4 位短码 / 18 位全值码拼成整字节流。
//
// 采用左对齐位缓冲：acc[31] 是位流的第一个（MSB）位，数据从高端向
// 低端填充。压入新码字时追加到当前残位之后；弹出整字节永远取 acc[31:24]。
// 组尾残位按报文规约在低位补零，输出仍取 acc[31:24]。
//
// 内部最大滞留 25 bit（18 位压入前最坏已有 7 位残位），32 位足够。
// 全部为同步寄存器逻辑，无锁存器。
// =====================================================================
`timescale 1ns/1ps

module framer_packer (
    input  wire        clk,
    input  wire        rst_n,

    input  wire        put_valid,
    input  wire [17:0] put_bits,
    input  wire [4:0]  put_len,      // 4 或 18

    input  wire        flush_req,

    input  wire        pop_en,
    output wire        byte_valid,
    output reg  [7:0]  byte_data,
    output wire        busy
);

    reg [31:0] acc;
    reg [5:0]  fill;                 // 0..25

    // 把 LSB 对齐的码字左对齐到 32 位
    wire [31:0] put_aligned = put_bits << (6'd32 - put_len);

    assign byte_valid = (fill >= 6'd8) || (flush_req && fill != 6'd0);
    assign busy       = (fill != 6'd0);

    // MSB 首位：当前输出永远是缓冲最高 8 位（残位低位补零后同样如此）
    always @(*) begin
        byte_data = acc[31:24];
    end

    always @(posedge clk) begin
        if (!rst_n) begin
            acc  <= 32'h0;
            fill <= 6'd0;
        end else if (put_valid) begin
            // 现有残位保持在高端，新码字左对齐后右移到残位之后
            acc  <= acc | (put_aligned >> fill);
            fill <= fill + put_len;
        end else if (pop_en && byte_valid) begin
            if (fill >= 6'd8) begin
                acc  <= acc << 8;
                fill <= fill - 6'd8;
            end else begin
                // flush 的最后残位字节，低位已补零
                acc  <= 32'h0;
                fill <= 6'd0;
            end
        end
    end

endmodule
