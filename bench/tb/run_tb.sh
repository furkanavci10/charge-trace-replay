#!/bin/sh
# 组帧器端到端自检台架（含参考解码器、时限与存储核对）
# 用法: sh bench/tb/run_tb.sh [case 1..5]
set -eu
cd "$(dirname "$0")/../.."
mkdir -p build
CASE="${1:-1}"
iverilog -g2005 -Wall -Ibench/tb -o build/tb_framer \
    rtl/framer_store.v \
    rtl/framer_packer.v \
    rtl/framer_ingest.v \
    rtl/framer_tx.v \
    rtl/framer_audit.v \
    rtl/framer_top.v \
    bench/tb/tb_framer.v
vvp build/tb_framer "+case=${CASE}"
