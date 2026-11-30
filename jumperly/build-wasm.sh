#!/bin/sh
# Build the standalone Jumperly ABI without the Arduboy application.
set -eu
cd "$(dirname "$0")/.."
out=${1:-build-jumperly/avr.wasm}
mkdir -p "$(dirname "$out")"
em++ -std=c++17 -O2 -DNDEBUG -DARDENS_JUMPERLY --no-entry \
  -Isrc -Ideps/bitsery/include \
  -sSTANDALONE_WASM=1 -sALLOW_MEMORY_GROWTH=1 \
  '-sEXPORTED_FUNCTIONS=["_malloc","_free","_avr_new","_avr_new_device","_avr_delete","_avr_load","_avr_reset","_avr_cycles","_avr_gpio_state","_avr_gpio_input","_avr_pwm_freq","_avr_pwm_duty","_avr_uart_take","_avr_uart_write","_avr_uart_baud","_avr_run","_avr_halted","_avr_instructions","_avr_bus_kind","_avr_bus_arg0","_avr_bus_arg1","_avr_bus_complete"]' \
  jumperly/avr.cpp src/absim_reset.cpp src/absim_decode.cpp \
  src/absim_merge_instrs.cpp src/absim_execute.cpp src/absim_disassemble.cpp \
  src/absim_cpu_data.cpp jumperly/absim_i2c_link.cpp -o "$out"
