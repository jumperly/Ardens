#!/bin/sh
# Run the native AVR6 CPU, ELF image and USB-host regression binaries.
set -eu
cd "$(dirname "$0")/.."

g++ -std=c++17 -O1 -DARDENS_JUMPERLY -Isrc -Ideps/bitsery/include \
  jumperly/mega-cpu.test.cpp \
  src/absim_reset.cpp src/absim_decode.cpp src/absim_merge_instrs.cpp \
  src/absim_execute.cpp src/absim_disassemble.cpp src/absim_cpu_data.cpp \
  jumperly/absim_i2c_link.cpp -o /tmp/jumperly-mega-cpu-tests
/tmp/jumperly-mega-cpu-tests

g++ -std=c++17 -Isrc jumperly/mega-elf.test.cpp -o /tmp/jumperly-mega-elf-tests
/tmp/jumperly-mega-elf-tests ../fixtures/bin/mega-advanced.elf

sh jumperly/run-usb-host-tests.sh

echo "Native Mega AVR6 and USB host regressions passed"
