// =====================================================================
// framer_store.v
// 组帧器的共享字节缓存：单写口 / 单读口同步 RAM，存放两个槽位各自的
// 位流净荷（最多 108 字节/槽）。头部在发送时现拼，CRC 在发送时现算，
// 不占业务数据缓存。
// 所有输出寄存器化，综合映射为块 RAM 或分布式 RAM，无锁存器。
// =====================================================================
`timescale 1ns/1ps

module framer_store (
    input  wire       clk,
    input  wire       rst_n,

    // 写口（采集/编码侧）
    input  wire       wr_en,
    input  wire [7:0] wr_addr,
    input  wire [7:0] wr_data,

    // 读口（发送侧，读出延迟 1 拍）
    input  wire       rd_en,
    input  wire [7:0] rd_addr,
    output reg  [7:0] rd_data
);

    // 每槽最坏净荷 108 字节（48 点全值 = 864 bit -> 108 B），双槽 216 B。
    localparam [7:0] RAM_DEPTH = 8'd216;

    reg [7:0] mem [0:215];
    integer   i;

    always @(posedge clk) begin
        if (!rst_n) begin
            // 综合工具将其视为上电初始化；仿真中给出确定值。
            for (i = 0; i < 216; i = i + 1)
                mem[i] <= 8'h00;
            rd_data <= 8'h00;
        end else begin
            if (wr_en)
                mem[wr_addr] <= wr_data;
            if (rd_en)
                rd_data <= mem[rd_addr];
        end
    end

endmodule
