#!/bin/sh
# Run native USB firmware regressions without rebuilding the shared AVR WASM.
set -eu
cd "$(dirname "$0")/.."
g++ -std=c++17 -O1 -DARDENS_JUMPERLY -Isrc -Ideps/bitsery/include \
  jumperly/usb-host.test.cpp \
  src/absim_reset.cpp src/absim_decode.cpp src/absim_merge_instrs.cpp \
  src/absim_execute.cpp src/absim_disassemble.cpp src/absim_cpu_data.cpp \
  jumperly/absim_i2c_link.cpp -o /tmp/jumperly-usb-host-tests
/tmp/jumperly-usb-host-tests
