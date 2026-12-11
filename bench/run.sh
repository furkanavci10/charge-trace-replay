#!/bin/sh
set -eu
mkdir -p build
if [ "${1:-1}" = 4 ] || [ "${1:-1}" = 5 ]; then
    iverilog -g2005 -s client_audit_probe -o build/audit bench/client_audit_probe.v
    vvp build/audit "+audit_case=$(($1-3))"
else
    iverilog -g2005 -s bench_source -o build/source bench/bench_source.v
    vvp build/source "+case=${1:-1}"
fi
