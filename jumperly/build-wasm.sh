#!/bin/sh
# Build the standalone Jumperly ABI without the Arduboy application.
set -eu
cd "$(dirname "$0")/.."
out=${1:-build-jumperly/avr.wasm}
mkdir -p "$(dirname "$out")"
em++ -std=c++17 -O2 -DNDEBUG -DARDENS_JUMPERLY --no-entry \
  -Isrc -Ideps/bitsery/include \
  -sSTANDALONE_WASM=1 -sALLOW_MEMORY_GROWTH=1 \
  '-sEXPORTED_FUNCTIONS=["_malloc","_free","_avr_new","_avr_new_device","_avr_delete","_avr_load","_avr_reset","_avr_startup_delay","_avr_in_startup","_avr_in_boot_section","_avr_late_lines","_avr_derailed","_avr_lines_lost","_avr_seed","_avr_usb_vbus","_avr_xmem_sram","_avr_usb_suspend","_avr_usb_host_read","_avr_usb_host_write","_avr_cycles","_avr_use_cycles","_avr_program_size","_avr_data_size","_avr_eeprom_size","_avr_eeprom_read","_avr_eeprom_write","_avr_eeprom_take_changed","_avr_eeprom_finish_write","_avr_fuse_low","_avr_fuse_high","_avr_set_fuse_low","_avr_set_fuse_high","_avr_signature_byte","_avr_clock_divider","_avr_clock_hz","_avr_data_address_valid","_avr_data_read","_avr_gpio_state","_avr_board_led_level","_avr_gpio_input","_avr_analog_input","_avr_spi_slave_state","_avr_spi_slave_begin","_avr_spi_slave_complete","_avr_spi_slave_cancel","_avr_spi_master_abort_epoch","_avr_reset_count","_avr_twi_slave_claims","_avr_twi_slave_ready","_avr_twi_slave_address","_avr_twi_slave_write","_avr_twi_slave_read","_avr_twi_slave_stop","_avr_twi_host_detach","_avr_twi_host_pending","_avr_twi_host_complete","_avr_twi_host_abort","_avr_pwm_freq","_avr_pwm_duty","_avr_uart_take","_avr_uart_write","_avr_uart_baud","_avr_uart_baud_port","_avr_run","_avr_halted","_avr_instructions","_avr_bus_kind","_avr_bus_arg0","_avr_bus_arg1","_avr_bus_complete"]' \
  jumperly/avr.cpp src/absim_reset.cpp src/absim_decode.cpp \
  src/absim_merge_instrs.cpp src/absim_execute.cpp src/absim_disassemble.cpp \
  src/absim_cpu_data.cpp jumperly/absim_i2c_link.cpp -o "$out"
