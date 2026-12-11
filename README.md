# 充电台的读数、回执和报文线路就绪

接线和公开字段见 [板卡接口](板卡接口.md)。在安装 Icarus Verilog 11.0 的环境中运行 `sh bench/run.sh 1`、`sh bench/run.sh 2`、`sh bench/run.sh 3`。脚本将外设来件和握手波形写入 `build/source.vcd`。

第二组同时驱动两份对账请求，组号相同而世代不同。一侧读回口被压住 30 拍，另一侧仍保持外部给出的重发授权和下一组采样来件。
