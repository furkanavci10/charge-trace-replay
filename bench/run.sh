#!/bin/sh
set -eu
mkdir -p build
iverilog -g2005 -s bench_source -o build/source bench/bench_source.v
vvp build/source "+case=${1:-1}"
