// =====================================================================
// tb_common.v
// 台架公共任务与参考解码器：
//   - 链路 BFM：每 64 拍至少 44 次收字节机会，允许一次连续 20 拍停顿
//   - 字节/帧收集
//   - 既有报文格式参考解码器（D6/D7 与 E6/E7），恢复 12 位样值与量程
// 注：Verilog-2005 函数无数组端口，帧数据放在全局 tb_fmem。
// 本文件由 tb_framer.v 在 module 内部 `include。

reg [7:0] tb_fmem [0:255];
reg [11:0] tb_dsamples [0:63];
reg [1:0]  tb_dranges  [0:63];

// CRC-16/CCITT-FALSE
function [15:0] tb_crc16;
    input [15:0] c;
    input [7:0]  b;
    integer i;
    reg [15:0] cc;
    begin
        cc = c ^ ({b, 8'h00});
        for (i = 0; i < 8; i = i + 1)
            cc = cc[15] ? ((cc << 1) ^ 16'h1021) : (cc << 1);
        tb_crc16 = cc;
    end
endfunction

function tb_get1;
    input integer hdr;
    input integer bitpos;
    integer byteidx, bitidx;
    begin
        byteidx = hdr + (bitpos / 8);
        bitidx  = 7 - (bitpos % 8);
        tb_get1 = tb_fmem[byteidx][bitidx];
    end
endfunction

function [3:0] tb_get4;
    input integer hdr;
    input integer bitpos;
    begin
        tb_get4 = {tb_get1(hdr, bitpos+0), tb_get1(hdr, bitpos+1),
                   tb_get1(hdr, bitpos+2), tb_get1(hdr, bitpos+3)};
    end
endfunction

function [1:0] tb_get2;
    input integer hdr;
    input integer bitpos;
    begin
        tb_get2 = {tb_get1(hdr, bitpos), tb_get1(hdr, bitpos+1)};
    end
endfunction

// 解码 tb_fmem[0..flen-1]，结果写 tb_dsamples/tb_dranges
task automatic tb_decode_frame;
    input  integer flen;
    output integer nout;
    output        abort;
    output        mode;
    output        crc_ok;
    output [7:0]  gid;
    output integer nbytes_val;
    output integer npoints_val;
    integer       i, k, hdr, bitpos, totalbits;
    reg [15:0]    crc, expect;
    reg [3:0]     nib;
    reg [17:0]    full;
    reg signed [12:0] d;
    reg [11:0]    prev;
    reg [1:0]     cur_range;
begin : tb_decode_body
    nout = 0;
    crc_ok = 1'b0;
    abort = 1'b0;
    mode = 1'b0;
    gid = tb_fmem[1];

    if (tb_fmem[0] == 8'hE6 || tb_fmem[0] == 8'hE7) begin
        mode = 1'b1;
        hdr = 6;
        abort = (tb_fmem[0] == 8'hE7);
        npoints_val = tb_fmem[3];
        nbytes_val  = tb_fmem[4];
        crc = 16'hFFFF;
        for (i = 0; i < flen - 2; i = i + 1)
            crc = tb_crc16(crc, tb_fmem[i]);
        expect = {tb_fmem[flen-1], tb_fmem[flen-2]};
        crc_ok = (crc == expect);
    end else begin
        mode = 1'b0;
        hdr = 5;
        abort = (tb_fmem[0] == 8'hD7);
        npoints_val = tb_fmem[2];
        nbytes_val  = tb_fmem[3];
        crc_ok = 1'b1;
    end

    if (abort) begin
        nout = 0;
        disable tb_decode_body;
    end

    bitpos = 0;
    totalbits = nbytes_val * 8;
    cur_range = 2'b00;
    prev = 12'd0;
    k = 0;
    while (bitpos < totalbits && k < npoints_val) begin
        nib = tb_get4(hdr, bitpos);
        bitpos = bitpos + 4;
        if (nib == 4'hF) begin
            full[17:16] = tb_get2(hdr, bitpos);
            bitpos = bitpos + 2;
            // bitpos 为 12 位样值 MSB，顺序拼成 full[11:0]
            full[11] = tb_get1(hdr, bitpos+0);
            full[10] = tb_get1(hdr, bitpos+1);
            full[9]  = tb_get1(hdr, bitpos+2);
            full[8]  = tb_get1(hdr, bitpos+3);
            full[7]  = tb_get1(hdr, bitpos+4);
            full[6]  = tb_get1(hdr, bitpos+5);
            full[5]  = tb_get1(hdr, bitpos+6);
            full[4]  = tb_get1(hdr, bitpos+7);
            full[3]  = tb_get1(hdr, bitpos+8);
            full[2]  = tb_get1(hdr, bitpos+9);
            full[1]  = tb_get1(hdr, bitpos+10);
            full[0]  = tb_get1(hdr, bitpos+11);
            bitpos = bitpos + 12;
            cur_range = full[17:16];
            prev = full[11:0];
            tb_dsamples[k] = full[11:0];
            tb_dranges[k]  = cur_range;
            k = k + 1;
        end else begin
            d = $signed({9'b0, nib}) - 13'sd7;
            prev = prev + d[11:0];
            tb_dsamples[k] = prev;
            tb_dranges[k]  = cur_range;
            k = k + 1;
        end
    end
    nout = k;
end
endtask
