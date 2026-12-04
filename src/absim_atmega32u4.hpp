#include "absim.hpp"

#include "absim_instructions.hpp"
#include "absim_timer.hpp"
#include "absim_adc.hpp"
#include "absim_pll.hpp"
#include "absim_spi.hpp"
#include "absim_twi.hpp"
#include "absim_eeprom.hpp"
#ifndef ARDENS_JUMPERLY
#include "absim_w25q128.hpp"
#endif
#include "absim_sound.hpp"
#include "absim_usb.hpp"
#include "absim_tiny85.hpp"

#include <algorithm>

namespace absim
{

void atmega32u4_t::st_handle_prr0(
    atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    assert(ptr == reg::addr::PRR0);
    sync_write_barrier(cpu);
    if(cpu.is_328p() || cpu.is_2560()) x &= 0xef; // PRR0 bit 4 is reserved.
    cpu.data[reg::addr::PRR0] = x;
    // PRSPI (bit 2) gates the serial peripheral on both 328P and 32U4.
    if(x & reg::bit::PRR0::PRSPI)
    {
        cpu.spi_busy = false;
        cpu.spi_slave_busy = false;
        cpu.spi_flag_cycle = UINT64_MAX;
        cpu.peripheral_queue.reschedule(UINT64_MAX, PQ_SPI);
    }
    cpu.update_sync_timers();
    cpu.adc_handle_prr0(x);
    cpu.twi_handle_prr0(x);
}

void atmega32u4_t::st_handle_prr1(
    atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    assert(ptr == reg::addr::PRR1);
    sync_write_barrier(cpu);
    if(cpu.is_32u4()) timer4_write_barrier(cpu);
    cpu.data[reg::addr::PRR1] = cpu.is_2560() ? x & 0x3f : x;
    cpu.update_sync_timers();
    if(cpu.is_32u4()) cpu.update_timer4();
}

void atmega32u4_t::st_handle_pin(
    atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    if(cpu.is_2560() && ptr == 0x32) x &= 0x3f;
    cpu.data[ptr + 2] ^= x;
    if(!cpu.is_2560() && ptr == reg::addr::PINC)
        cpu.data[reg::addr::PINC] = cpu.data[reg::addr::PORTC];
}

void atmega32u4_t::mega_ext_st(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    if(ptr == 0x3b || ptr == 0x3c) cpu.data[ptr] &= ~x;
    else cpu.data[ptr] = ptr == 0x68 ? x & 7 : x;
    cpu.schedule_interrupt_check();
    cpu.adc328p_poll_trigger();
}

void atmega32u4_t::st_handle_ddrd(
    atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    cpu.data[ptr] = x;
    if(cpu.twi_adapter)
        cpu.twi_adapter->sync_bus_lines();
}

void atmega32u4_t::st_handle_port(
    atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    cpu.data[ptr] = x;
    if(ptr == reg::addr::PORTC)
        cpu.data[reg::addr::PINC] = x;
    if(ptr == reg::addr::PORTD && cpu.twi_adapter)
        cpu.twi_adapter->sync_bus_lines();
}

void atmega32u4_t::st_handle_mcucr(
    atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    x &= ~reg::bit::MCUCR::IVCE;
    cpu.data[ptr] = x;
}

void atmega32u4_t::st_handle_mcusr(
    atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    if(cpu.is_tiny())
    {
        cpu.data[ptr] &= x & 0x0f;
        return;
    }
    if(!cpu.is_32u4() || cpu.jumperly_owner)
    {
        cpu.data[ptr] &= x & cpu.reset_cause_mask();
        if(cpu.data[ptr] & 8) cpu.data[reg::addr::WDTCSR] |= 8;
        return;
    }
    x &= reg::bit::MCUSR::PORF |
        reg::bit::MCUSR::EXTRF |
        reg::bit::MCUSR::BORF |
        reg::bit::MCUSR::JTRF;
    x |= (cpu.data[reg::addr::MCUSR] & reg::bit::MCUSR::USBRF);
    if(x & reg::bit::MCUSR::WDRF)
        cpu.data[reg::addr::WDTCSR] |= reg::bit::WDTCSR::WDE;
    cpu.data[ptr] = x;
}

void atmega32u4_t::st_handle_wdtcsr(
    atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    if(!cpu.is_32u4() || cpu.jumperly_owner)
    {
        cpu.update_watchdog();
        uint8_t old = cpu.data[ptr];
        // Only clearing WDE and changing WDP need the timed sequence: WDE
        // and WDIE may be set by any write (7810D 10.9.2, 8126 8.4). The
        // ATtiny85 at safety level 1 (WDTON unprogrammed) takes WDP3:0 from
        // any write: "How to Change Time-out: No limitations" (2586Q Table
        // 8-1, p. 43), although its WDCE text (8.5.2, p. 46) asks for the
        // sequence; the choice is recorded in the facts file, section 12.1.
        const uint8_t wdp_free = cpu.is_tiny85() && !cpu.WDTON() ? 0x27 : 0;
        uint8_t v = (old & 0x2f & ~wdp_free) | (x & (0x48 | wdp_free)) |
            (old & ~x & 0x80);
        if((x & 0x18) == 0x18)
        {
            cpu.watchdog_unlock_until = cpu.cycle_count + 4;
            v |= 0x18;
        }
        else if(cpu.watchdog_unlock_until && cpu.cycle_count <= cpu.watchdog_unlock_until)
        {
            v = (x & 0x6f) | (old & ~x & 0x80);
            cpu.watchdog_unlock_until = 0;
        }
        if(cpu.data[reg::addr::MCUSR] & 8) v |= 8;
        cpu.data[ptr] = v;
        if(((old ^ v) & 0x2f) || (!(old & 0x48) && (v & 0x48)))
            cpu.watchdog_divider_cycle = 0;
        cpu.update_watchdog_prescaler();
        cpu.watchdog_next_cycle = cpu.cycle_count +
            (cpu.watchdog_divider - cpu.watchdog_divider_cycle + cpu.clock_divider() - 1) / cpu.clock_divider();
        cpu.peripheral_queue.reschedule(cpu.watchdog_next_cycle, PQ_WATCHDOG);
        cpu.schedule_interrupt_check();
        return;
    }
    // TODO: WDTON fuse
    // TODO: model WDCE behavior
    cpu.watchdog_divider_cycle = 0;
    x &= ~reg::bit::WDTCSR::WDIF;
    cpu.data[ptr] = x;
    cpu.update_watchdog();
}

uint8_t atmega32u4_t::ld_handle_wdtcsr(atmega32u4_t& c, uint16_t p)
{
    if(c.cycle_count > c.watchdog_unlock_until) c.data[p] &= ~0x10;
    return c.data[p];
}

uint8_t atmega32u4_t::ld_handle_clkpr(atmega32u4_t& c, uint16_t p)
{
    if(c.cycle_count > c.clkpr_unlock_until) c.data[p] &= ~0x80;
    return c.data[p];
}

void atmega32u4_t::st_handle_clkpr(atmega32u4_t& c, uint16_t p, uint8_t x)
{
    if(c.is_tiny())
    {
        const bool unlocked = c.clkpr_unlock_until && c.cycle_count <= c.clkpr_unlock_until;
        if(x == 0x80)
        {
            // Rewriting CLKPCE inside its four cycles neither extends the
            // time-out nor clears the bit (2586Q 6.5.2, DS40002307A 6.4.2).
            if(unlocked) return;
            c.clkpr_unlock_until = c.cycle_count + 4;
            c.data[p] = 0x80 | (c.data[p] & 0x0f);
        }
        else if(unlocked)
        {
            // The watchdog runs from its own 128 kHz oscillator: account the
            // elapsed CPU cycles at the old prescaler before switching. So
            // does Timer1 on the PCK clock domain (absim_tiny85.hpp).
            c.update_watchdog();
            if(c.is_tiny85()) c.tiny85_timer1_update();
            c.data[p] = x & 0x0f;
            c.clkpr_unlock_until = 0;
            c.watchdog_next_cycle = c.cycle_count +
                (c.watchdog_divider - c.watchdog_divider_cycle + c.clock_divider() - 1) / c.clock_divider();
            c.peripheral_queue.reschedule(c.watchdog_next_cycle, PQ_WATCHDOG);
        }
        return;
    }
    if(x == 0x80)
    {
        c.clkpr_unlock_until = c.cycle_count + 4;
        c.data[p] |= 0x80;
    }
    else if(c.clkpr_unlock_until && c.cycle_count <= c.clkpr_unlock_until)
    {
        c.update_watchdog();
        c.update_eeprom();
        c.update_sync_timers();
        if(c.is_32u4()) c.update_timer4();
        c.data[p] = std::min<uint8_t>(x & 15, 8);
        c.clkpr_unlock_until = 0;
        if(c.is_32u4()) c.update_timer4();
        c.watchdog_next_cycle = c.cycle_count +
            (c.watchdog_divider - c.watchdog_divider_cycle + c.clock_divider() - 1) / c.clock_divider();
        c.peripheral_queue.reschedule(c.watchdog_next_cycle, PQ_WATCHDOG);
        if(c.eeprom_program_cycles)
        {
            uint32_t next = (c.eeprom_program_cycles + c.clock_divider() - 1) / c.clock_divider();
            if(c.eeprom_clear_eempe_cycles)
                next = std::min(next, c.eeprom_clear_eempe_cycles);
            c.peripheral_queue.reschedule(c.cycle_count + next, PQ_EEPROM);
        }
    }
}

void atmega32u4_t::update_watchdog_prescaler()
{
    uint8_t wdp = data[watchdog_csr_addr()];
    wdp = (wdp &
        (reg::bit::WDTCSR::WDP0 |
         reg::bit::WDTCSR::WDP1 |
         reg::bit::WDTCSR::WDP2)) |
        ((wdp & reg::bit::WDTCSR::WDP3) >> 2);
    if(wdp > 9) wdp = 9;

    // 2K << WDP periods of the 128 kHz watchdog oscillator (2586Q 8.4, p. 42;
    // Table 8-3, p. 46), in cycles of the undivided system clock, so CLKPR
    // does not change the time-out. Exact also at the 8 MHz RC, whose 62.5
    // cycles per watchdog period do not divide evenly.
    watchdog_divider = uint32_t((uint64_t(source_clock_hz()) << (wdp + 11)) / 128000u);
}

void atmega32u4_t::update_watchdog()
{
    uint32_t cycles = uint32_t(cycle_count - watchdog_prev_cycle);
    watchdog_prev_cycle = cycle_count;

    uint32_t wdt_hits = increase_counter(watchdog_divider_cycle, cycles * clock_divider(), watchdog_divider);

    if(wdt_hits != 0)
    {
        // watchdog timeout
        const uint16_t csr_addr = watchdog_csr_addr();
        uint8_t csr = data[csr_addr];
        if((csr & reg::bit::WDTCSR::WDIE) &&
            !((!is_32u4() || jumperly_owner) && (csr & 0xc8) == 0xc8))
        {
            // interrupt
            data[csr_addr] |= reg::bit::WDTCSR::WDIF;
            schedule_interrupt_check();
            if((csr & reg::bit::WDTCSR::WDE) && is_32u4() && !jumperly_owner)
            {
                // if also system reset, disable interrupt
                data[csr_addr] &= ~reg::bit::WDTCSR::WDIE;
            }
        }
        else if(csr & reg::bit::WDTCSR::WDE)
        {
            // system reset
            uint8_t old_reset_flags = data[reg::addr::MCUSR];
            soft_reset();
            data[reg::addr::MCUSR] |= reg::bit::MCUSR::WDRF;
            if(!is_32u4() || jumperly_owner)
            {
                data[reg::addr::MCUSR] |= old_reset_flags & reset_cause_mask();
                data[csr_addr] |= reg::bit::WDTCSR::WDE;
            }
            return;
        }
    }

    update_watchdog_prescaler();

    // normalize divider cycle in case divider decreased
    watchdog_divider_cycle %= watchdog_divider;

    // schedule next update
    watchdog_next_cycle = watchdog_prev_cycle +
        (watchdog_divider - watchdog_divider_cycle + clock_divider() - 1) / clock_divider();
    peripheral_queue.schedule(watchdog_next_cycle, PQ_WATCHDOG);
}

void atmega32u4_t::st_handle_spmcsr(
    atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    if(cpu.is_tiny())
    {
        // The tiny SPMCSR has RFLB/PGWRT/PGERS/SPMEN at bits 3..0 (the
        // ATtiny13A calls SPMEN SELFPRGEN; the ATtiny85 adds CTPB and RSIG).
        // Only fuse/lock-byte reads (RFLB) and the ATtiny85 signature imprint
        // table read (RSIG, 2586Q 19.6.3, p. 144) are modelled; flash
        // self-programming is deliberately left unsupported. The ATtiny13A
        // mask has no RSIG bit, so 0x21 never matches there.
        if(cpu.tiny_eeprom_write_pending) return;
        const uint8_t mask = cpu.tiny().spmcsr_mask;
        cpu.spm_op = (x & mask) == 0x09 ? cpu.SPM_OP_BLB_SET :
            (x & mask) == 0x21 ? cpu.SPM_OP_SIG_READ : cpu.SPM_OP_NONE;
        cpu.spm_busy = cpu.spm_op != cpu.SPM_OP_NONE;
        cpu.spm_en_cycles = cpu.spm_busy ? 4 : 0;
        cpu.data[ptr] = cpu.spm_busy ? (x & mask) : 0;
        if(cpu.spm_busy)
            cpu.peripheral_queue.reschedule(cpu.cycle_count + cpu.spm_en_cycles, PQ_SPM);
        return;
    }
    cpu.update_spm();
    if(cpu.spm_op != cpu.SPM_OP_NONE)
        x |= reg::bit::SPMCSR::SPMEN;
    else
    {
        uint8_t const mask =
            reg::bit::SPMCSR::SPMEN |
            reg::bit::SPMCSR::PGERS |
            reg::bit::SPMCSR::PGWRT |
            reg::bit::SPMCSR::BLBSET |
            reg::bit::SPMCSR::RWWSRE |
            reg::bit::SPMCSR::SIGRD;
        if((x & mask) ==
            (reg::bit::SPMCSR::SPMEN | reg::bit::SPMCSR::PGERS))
            cpu.spm_op = cpu.SPM_OP_PAGE_ERASE;
        else if((x & mask) ==
            (reg::bit::SPMCSR::SPMEN | reg::bit::SPMCSR::PGWRT))
            cpu.spm_op = cpu.SPM_OP_PAGE_WRITE;
        else if((x & mask) ==
            (reg::bit::SPMCSR::SPMEN | reg::bit::SPMCSR::BLBSET))
            cpu.spm_op = cpu.SPM_OP_BLB_SET;
        else if((x & mask) ==
            (reg::bit::SPMCSR::SPMEN | reg::bit::SPMCSR::RWWSRE))
        {
            cpu.spm_op = cpu.SPM_OP_RWW_EN;
            cpu.erase_spm_buffer();
        }
        else if((x & mask) ==
            (reg::bit::SPMCSR::SPMEN | reg::bit::SPMCSR::SIGRD))
            cpu.spm_op = cpu.SPM_OP_SIG_READ;
        else if((x & mask) == reg::bit::SPMCSR::SPMEN)
            cpu.spm_op = cpu.SPM_OP_PAGE_LOAD;
        else
            return; // no effect
        cpu.spm_busy = true;
        cpu.spm_en_cycles = 5;
        cpu.peripheral_queue.schedule(cpu.cycle_count + cpu.spm_en_cycles, PQ_SPM);
    }
    cpu.data[ptr] = x;
}

void atmega32u4_t::start_tiny_adc(bool triggered, bool continuous)
{
    const tiny_regs_t& t = tiny();
    if(tiny_adc_busy || !(data[t.adcsra] & 0x80)) return;
    if(data[t.prr] & t.pradc)
    {
        data[t.adcsra] &= ~0x40;
        return;
    }
    if(is_tiny13a() && (data[t.adcsra] & 0x20) && (data[t.adcsrb] & 0x07))
    {
        // ATtiny13A: only free-running auto-trigger mode is implemented. The
        // ATtiny85 converts on ADSC in every auto trigger mode (2586Q 17.4,
        // p. 125) and on its trigger edges (tiny85_adc_poll_trigger).
        tiny_adc_busy = false;
        return;
    }
    static constexpr uint8_t prescalers[] = { 2, 2, 4, 8, 16, 32, 64, 128 };
    const uint32_t divider = prescalers[data[t.adcsra] & 7];
    bool first = tiny_adc_first;
    uint64_t start = cycle_count;
    uint32_t sample_half_cycles = first ? 27 : 3; // 13.5 / 1.5 ADC clocks.
    uint32_t conversion_half_cycles = first ? 50 : 26; // 25 / 13 ADC clocks.
    if(is_tiny85())
    {
        // 2586Q: a REFS change makes the next conversion 25 ADC clocks
        // (17.13.1, p. 134), timed as a first one (Table 17-1, p. 127).
        auto& s = tiny85_analog;
        first = first || s.refs_changed;
        s.refs_changed = false;
        if(triggered)
        {
            // The trigger resets the prescaler; three CPU clocks of
            // synchronization; sample at 2 and end at 13.5 ADC clocks (17.5,
            // p. 126; Table 17-1).
            s.clock_origin = start;
            start += t85::TRIGGER_SYNC_CLOCKS;
        }
        else if(continuous)
            start = tiny_adc_end_cycle; // Free running: at once (p. 127).
        else // The next rising ADC clock edge after ADSC (p. 125).
            start += divider - (start - s.clock_origin) % divider;
        sample_half_cycles = first ? 27 : triggered ? 4 : 3;
        conversion_half_cycles = first ? 50 : triggered ? 27 : 26;
    }
    tiny_adc_mux = data[t.admux] & t.mux_mask;
    tiny_adc_admux = data[t.admux];
    tiny_adc_sampled = false;
    tiny_adc_busy = true;
    tiny_adc_sample_cycle = start + (sample_half_cycles * divider + 1) / 2;
    tiny_adc_end_cycle = start + conversion_half_cycles * divider / 2;
    peripheral_queue.schedule(tiny_adc_sample_cycle, PQ_ADC);
}

void atmega32u4_t::update_tiny_adc()
{
    const tiny_regs_t& t = tiny();
    if(!tiny_adc_busy) return;
    if(data[t.prr] & t.pradc)
    {
        tiny_adc_busy = false;
        data[t.adcsra] &= ~0x40;
        return;
    }
    if(!tiny_adc_sampled)
    {
        tiny_adc_sample = jumperly_adc ?
            std::min<uint16_t>(1023, jumperly_adc(*this, tiny_adc_mux, (tiny_adc_admux >> 6) & 1)) : 0;
        tiny_adc_sampled = true;
        peripheral_queue.schedule(tiny_adc_end_cycle, PQ_ADC);
        return;
    }

    const uint16_t result = tiny_adc_sample & 0x03ff;
    if(is_tiny85())
    {
        // 2586Q 17.3 (p. 124): after an ADCL read the data registers are
        // not updated until ADCH is read, and this result is lost; ADIF is
        // set anyway. The registers present it by the ADLAR in force.
        if(!tiny_adc_low_read)
        {
            tiny85_analog.result = result;
            tiny85_adc_show();
        }
    }
    else if(tiny_adc_low_read)
    {
        tiny_adc_pending_result = result;
        tiny_adc_result_pending = true;
        tiny_adc_pending_left_adjust = (tiny_adc_admux & 0x20) != 0;
    }
    else
    {
        if(tiny_adc_admux & 0x20)
        {
            data[t.adcl] = uint8_t(((result >> 8) & 3) << 6);
            data[t.adch] = uint8_t(result >> 2);
        }
        else
        {
            data[t.adcl] = uint8_t(result);
            data[t.adch] = uint8_t(result >> 8);
        }
    }

    data[t.adcsra] |= 0x10; // ADIF
    data[t.adcsra] &= ~0x40; // ADSC
    tiny_adc_busy = false;
    tiny_adc_first = false;
    if((data[t.adcsra] & 0xa0) == 0xa0 && (data[t.adcsrb] & 7) == 0)
    {
        data[t.adcsra] |= 0x40;
        start_tiny_adc(false, true);
    }
}

void atmega32u4_t::st_handle_tiny_eecr(
    atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    const tiny_regs_t& t = cpu.tiny();
    if((x & 1) && !(x & 2) && !cpu.tiny_eeprom_write_pending)
        cpu.data[t.eedr] = cpu.eeprom[cpu.tiny_eeprom_address()];

    uint8_t value = x & 0x38; // EEPM[1:0] and EERIE.
    // While EEPE is set, a write to EEPMn is ignored (2586Q 5.5.4, p. 21;
    // DS40002307A 5.5.3, p. 27).
    if(cpu.tiny_eeprom_write_pending)
        value = (cpu.data[ptr] & 0x30) | (x & 0x08);
    if(cpu.tiny_eeprom_master_enable_until > cpu.cycle_count)
        value |= 0x04;
    if(cpu.tiny_eeprom_write_pending)
        value |= 0x02;

    if((x & 0x04) && !(x & 0x02) && !cpu.tiny_eeprom_write_pending)
    {
        cpu.tiny_eeprom_master_enable_until = cpu.cycle_count + 4;
        value |= 0x04;
        cpu.peripheral_queue.reschedule(cpu.tiny_eeprom_master_enable_until, PQ_EEPROM);
    }
    if((x & 0x02) && (x & 0x30) != 0x30 && !cpu.tiny_eeprom_write_pending &&
       cpu.tiny_eeprom_master_enable_until &&
       cpu.cycle_count <= cpu.tiny_eeprom_master_enable_until)
    {
        cpu.tiny_eeprom_pending_addr = cpu.tiny_eeprom_address();
        cpu.tiny_eeprom_pending_data = cpu.data[t.eedr];
        cpu.tiny_eeprom_pending_mode = (x >> 4) & 3;
        // Table 5-1 (2586Q p. 21; DS40002307A p. 27): 3.4 ms for the atomic
        // erase and write (EEPM = 00), 1.8 ms for erase only (01) and write
        // only (10), counted in units of 0.1 ms: 34 or 18. In CPU clocks at the
        // factory clock: 4080 and 2160 at the 1.2 MHz of the ATtiny13A, 3400 and
        // 1800 at the 1 MHz of the ATtiny85.
        const uint32_t time_units = cpu.tiny_eeprom_pending_mode == 0 ? 34u : 18u;
        cpu.tiny_eeprom_done_cycle = cpu.cycle_count +
            std::max<uint32_t>(1, cpu.source_clock_hz() / 10000u * time_units / cpu.clock_divider());
        cpu.tiny_eeprom_write_pending = true;
        cpu.tiny_eeprom_master_enable_until = 0;
        value = (value & ~0x04) | 0x02;
        cpu.peripheral_queue.reschedule(cpu.tiny_eeprom_done_cycle, PQ_EEPROM);
    }
    cpu.data[ptr] = value;
}

void atmega32u4_t::update_tiny_eeprom()
{
    const tiny_regs_t& t = tiny();
    if(tiny_eeprom_master_enable_until && cycle_count >= tiny_eeprom_master_enable_until)
    {
        data[t.eecr] &= ~0x04;
        tiny_eeprom_master_enable_until = 0;
    }
    if(!tiny_eeprom_write_pending || cycle_count < tiny_eeprom_done_cycle) return;

    uint8_t& value = eeprom[tiny_eeprom_pending_addr & t.eeprom_mask];
    switch(tiny_eeprom_pending_mode)
    {
    case 0: value = tiny_eeprom_pending_data; break; // erase and write
    case 1: value = 0xff; break; // erase only
    case 2: value &= tiny_eeprom_pending_data; break; // write only
    default: break;
    }
    eeprom_modified_bytes.set(tiny_eeprom_pending_addr & t.eeprom_mask);
    eeprom_modified = eeprom_dirty = true;
    tiny_eeprom_write_pending = false;
    tiny_eeprom_done_cycle = 0;
    data[t.eecr] &= ~0x02;
}

void atmega32u4_t::update_tiny_timer(uint32_t cycles)
{
    // Timer/Counter0 of the tiny chips, DS40002307A and 2586Q section 11.
    const tiny_regs_t& t = tiny();
    const uint8_t tccra = data[t.tccr0a];
    const uint8_t tccrb = data[t.tccr0b];
    const uint8_t wgm = uint8_t((tccra & 3) | ((tccrb >> 1) & 4));
    const uint8_t cs = tccrb & 7;
    static constexpr uint16_t dividers[] = { 0, 1, 8, 64, 256, 1024, 0, 0 };
    // clkI/O stops in ADC Noise Reduction and Power-down, not while the CPU
    // only waits out an interrupt response; PRTIM0 stops the module. TSM,
    // GTCCR bit 7, halts the counter (2586Q 11.9.1, p. 77).
    const bool clocked = !(data[t.prr] & t.prtim0) && !(sleep328p && sleep328p_mode != 0);
    const bool counting = clocked && !(data[t.gtccr] & 0x80) && wgm != 4 && wgm != 6;
    const uint32_t divider = counting ? dividers[cs] : 0;

    // T0 pin sampling (2586Q 11.3.3 and Figure 11-2, p. 67): the pad passes
    // a synchronizer and an edge detector clocked by clkI/O, and the counter
    // moves three cycles after the edge, within the 2.5 to 3.5 the datasheet
    // gives. The stages sample whatever CS0 selects, so selecting the
    // external clock while T0 is stable gives no false clock pulse. CS0 =
    // 110 counts falling and 111 rising edges, without the prescaler; T0
    // counts also when PB2 is an output (Table 11-6, p. 80).
    uint32_t t0_clocks = 0;
    if(t.t0_bit && clocked)
    {
        const uint8_t level = (tiny_pad_levels & t.t0_bit) ? 7 : 0;
        for(uint32_t n = 0; n < cycles && tiny_t0_sync != level; ++n)
        {
            const uint8_t next = uint8_t(((tiny_t0_sync << 1) | (level & 1)) & 7);
            if(((next ^ tiny_t0_sync) & 4) && cs >= 6 && ((next & 4) != 0) == (cs == 7))
                ++t0_clocks;
            tiny_t0_sync = next;
        }
        if(!counting) t0_clocks = 0;
    }

    const bool fast_pwm = wgm == 3 || wgm == 7;
    const bool phase_correct = wgm == 1 || wgm == 5;
    // 11.5: OCR0x are double buffered in the PWM modes; normal and CTC mode
    // compare with the written value at once.
    if(!fast_pwm && !phase_correct)
    {
        timer0.ocrNa = data[t.ocr0a];
        timer0.ocrNb = data[t.ocr0b];
    }
    auto top_value = [&]() -> uint8_t {
        if(wgm != 2 && wgm != 5 && wgm != 7) return 0xff;
        const uint8_t top = uint8_t(timer0.ocrNa);
        return phase_correct && top == 0 ? 1 : top;
    };
    timer0.divider = divider;
    timer0.top = top_value();
    timer0.tcnt = data[t.tcnt0];
    timer0.fast_pwm = fast_pwm;
    timer0.phase_correct = phase_correct;
    if(!phase_correct) timer0.count_down = false;
    if(!divider && !t0_clocks) return;

    const uint8_t com_a = (tccra >> 6) & 3;
    const uint8_t com_b = (tccra >> 4) & 3;
    // Normal and CTC mode (Tables 11-2 and 11-5): toggle, clear or set.
    auto compare_output = [](bool& output, uint8_t com) {
        if(com == 1) output = !output;
        else if(com == 2) output = false;
        else if(com == 3) output = true;
    };
    // One timer clock, from the prescaler or from T0.
    auto clock_timer = [&]() {
        const uint8_t current = data[t.tcnt0];
        const uint8_t top = top_value();
        // 11.5.2: a TCNT0 write blocks the compare matches of the next
        // timer clock.
        const bool blocked = timer0.compare_block_next_tick;
        timer0.compare_block_next_tick = false;
        // 11.5, Figures 11-10 and 11-11: TCNT0 equal to OCR0x sets the flag
        // at the next timer clock, the one that leaves the compare value.
        const bool match_a = !blocked && current == timer0.ocrNa;
        const bool match_b = !blocked && current == timer0.ocrNb;
        uint8_t next = uint8_t(current + 1);
        bool tov = false;
        bool top_to_bottom = false; // fast PWM, 11.7.3
        bool top_turn = false;      // phase correct PWM, 11.7.4
        if(phase_correct)
        {
            if(timer0.count_down)
            {
                if(current == 0)
                {
                    timer0.count_down = false;
                    next = 1;
                }
                else
                {
                    next = uint8_t(current - 1);
                    if(next == 0)
                    {
                        timer0.count_down = false;
                        tov = true;
                    }
                }
            }
            else if(current >= top)
            {
                top_turn = true;
                if(top <= 1)
                {
                    next = 0;
                    tov = true;
                }
                else
                {
                    timer0.count_down = true;
                    next = uint8_t(top - 1);
                }
            }
        }
        else if(fast_pwm)
        {
            // TOP is held one timer clock, then the counter clears; above
            // TOP it runs to MAX and wraps without the TOP events.
            if(current == top)
            {
                next = 0;
                tov = true;
                top_to_bottom = true;
            }
        }
        else if(wgm == 2)
        {
            // 11.7.2: the compare match clears the counter; a match it
            // missed lets it count to MAX and wrap.
            if(match_a || current == 0xff) next = 0;
            tov = current == 0xff;
        }
        else tov = current == 0xff;

        if(match_a) data[t.tifr] |= t.ocf0a;
        if(match_b) data[t.tifr] |= t.ocf0b;
        if(tov) data[t.tifr] |= t.tov0;
        // The ATtiny85 USI clock with USICS = 01 (absim_tiny85.hpp).
        if(match_a && is_tiny85()) tiny85_usi_timer0_match();

        if(!fast_pwm && !phase_correct)
        {
            if(match_a) compare_output(timer0.ocA, com_a);
            if(match_b) compare_output(timer0.ocB, com_b);
        }
        else if(fast_pwm)
        {
            // 11.7.3: the non-inverting output clears on the compare match
            // and sets at TOP to BOTTOM; with OCR0x equal to TOP the TOP
            // action wins (Table 11-3 note). COM0A = 1 toggles OC0A when
            // WGM02 is set; COM0B = 1 is reserved.
            auto fast_output = [&](bool& output, uint8_t com, bool match, bool toggle) {
                if(com == 1)
                {
                    if(toggle && match) output = !output;
                    return;
                }
                if(com == 0) return;
                if(match) output = com == 3;
                if(top_to_bottom) output = com == 2;
            };
            fast_output(timer0.ocA, com_a, match_a, wgm == 7);
            fast_output(timer0.ocB, com_b, match_b, false);
            // Figure 11-6: OCR0x update at TOP to BOTTOM.
            if(top_to_bottom)
            {
                timer0.ocrNa = data[t.ocr0a];
                timer0.ocrNb = data[t.ocr0b];
            }
        }
        else
        {
            // 11.7.4: the non-inverting output clears on the up-counting
            // compare match and sets on the down-counting one. Leaving TOP
            // the output takes the up-counting result, or the down-counting
            // one when OCR0x is TOP (Table 11-4 note), so it stays
            // symmetric around BOTTOM.
            const bool down_step = next < current;
            auto phase_output = [&](bool& output, uint8_t com, bool match, bool toggle,
                uint32_t ocr) {
                if(com == 1)
                {
                    if(toggle && match) output = !output;
                    return;
                }
                if(com == 0) return;
                const bool up_result = com == 3;
                const bool down_result = com == 2;
                if(match) output = down_step ? down_result : up_result;
                if(top_turn) output = ocr >= top ? down_result : up_result;
            };
            phase_output(timer0.ocA, com_a, match_a, wgm == 5, timer0.ocrNa);
            phase_output(timer0.ocB, com_b, match_b, false, timer0.ocrNb);
            // Figure 11-7: OCR0x update when the counter reaches TOP, so
            // leaving TOP already compares with the new value.
            if(!timer0.count_down && !top_turn && next >= top)
            {
                timer0.ocrNa = data[t.ocr0a];
                timer0.ocrNb = data[t.ocr0b];
            }
        }
        data[t.tcnt0] = next;
    };
    if(divider)
    {
        for(uint32_t elapsed = 0; elapsed < cycles; ++elapsed)
        {
            if(++tiny_timer_prescaler_cycle < divider) continue;
            tiny_timer_prescaler_cycle -= divider;
            clock_timer();
        }
    }
    else
        while(t0_clocks--) clock_timer();
    timer0.top = top_value();
    timer0.tcnt = data[t.tcnt0];
}

void atmega32u4_t::execute_spm()
{
    constexpr uint32_t SPM_CYCLES = 16000000 / 250; // 4ms
    switch(spm_op)
    {
    case SPM_OP_PAGE_LOAD:
    {
        // address in Z-reg
        uint8_t i = data[30] & 0x7e;
        spm_buffer[i + 0] &= data[0];
        spm_buffer[i + 1] &= data[1];
        break;
    }
    case SPM_OP_PAGE_ERASE:
    {
        if(spm_cycles != 0)
            break; // TODO: autobreak
        uint32_t a = std::min<uint32_t>(PROG_SIZE_BYTES, z_word() & 0xff80);
        uint32_t b = std::min<uint32_t>(PROG_SIZE_BYTES, a + 128);
        if(a >= bootloader_address() * 2u)
            break; // TODO: autobreak / this should halt the device
        for(uint32_t i = a; i < b; ++i)
            prog[i] = 0xff;
        data[reg::addr::SPMCSR] |= reg::bit::SPMCSR::RWWSB;
        decode();
        last_addr = 0x7fff;
        spm_cycles = SPM_CYCLES;
        break;
    }
    case SPM_OP_PAGE_WRITE:
    {
        if(spm_cycles != 0)
            break; // TODO: autobreak
        uint32_t a = std::min<uint32_t>(PROG_SIZE_BYTES, z_word() & 0xff80);
        uint32_t b = std::min<uint32_t>(PROG_SIZE_BYTES, a + 128);
        if(a >= bootloader_address() * 2u)
            break; // TODO: autobreak / this should halt the device
        for(uint32_t i = a; i < b; ++i)
            prog[i] &= spm_buffer[i - a];
        erase_spm_buffer();
        data[reg::addr::SPMCSR] |= reg::bit::SPMCSR::RWWSB;
        decode();
        last_addr = 0x7fff;
        spm_cycles = SPM_CYCLES;
        break;
    }
    case SPM_OP_BLB_SET:
    {
        // TODO: complete this
        if(spm_cycles != 0)
            break; // TODO: autobreak
        spm_cycles = SPM_CYCLES;
        break;
    }
    case SPM_OP_RWW_EN:
    {
        data[reg::addr::SPMCSR] &= ~reg::bit::SPMCSR::RWWSB;
        break;
    }
    default:
        break;
    }
    if(spm_cycles != 0)
        peripheral_queue.schedule(cycle_count + spm_cycles, PQ_SPM);
}

void atmega32u4_t::update_spm()
{
    if(!spm_busy)
    {
        spm_prev_cycle = cycle_count;
        return;
    }

    uint32_t cycles = uint32_t(cycle_count - spm_prev_cycle);
    spm_prev_cycle = cycle_count;

    if(spm_cycles != 0)
    {
        spm_en_cycles = 0;
        if(spm_cycles <= cycles)
            spm_busy = false;
        else
        {
            spm_cycles -= cycles;
            peripheral_queue.schedule(cycle_count + spm_cycles, PQ_SPM);
        }
    }
    else
    {
        assert(spm_en_cycles != 0);
        if(spm_en_cycles <= cycles)
            spm_busy = false;
        else
        {
            spm_en_cycles -= cycles;
            peripheral_queue.schedule(cycle_count + spm_en_cycles, PQ_SPM);
        }
    }

    if(!spm_busy)
    {
        spm_op = SPM_OP_NONE;
        spm_en_cycles = 0;
        spm_cycles = 0;
        data[reg::addr::SPMCSR] &= (reg::bit::SPMCSR::RWWSB | reg::bit::SPMCSR::SPMIE);
    }
}

inline void atmega32u4_t::schedule_interrupt_check()
{
    peripheral_queue.schedule(cycle_count, PQ_INTERRUPT);
}

void atmega32u4_t::enter_sleep328p()
{
    uint8_t mode = (data[reg::addr::SMCR] >> 1) & 7;
    // SM=4 and 5 are reserved on this part.
    if(mode == 4 || mode == 5) return;
    update_sync_timers();
    if(is_32u4()) update_timer4();
    sleep328p = true;
    sleep328p_mode = mode;
    sleep328p_start_cycle = cycle_count;
    sleep328p_paused.fill(UINT64_MAX);
    if(mode != 0)
    {
        constexpr pqueue_type types[] = {PQ_SPI, PQ_TWI, PQ_ADC};
        for(unsigned n = 0; n < (mode == 1 ? 2u : 3u); ++n)
        {
            sleep328p_paused[n] = peripheral_queue.scheduled_cycle(types[n]);
            peripheral_queue.reschedule(UINT64_MAX, types[n]);
        }
    }
    update_sync_timers();
    if(is_32u4()) update_timer4();
    active = false;
    // Idle and ADC Noise Reduction start a conversion of the enabled ADC
    // (DS40002211A 11.2, 11.4, 26.6; the 7766J noise canceler names Idle too).
    if((!is_32u4() || jumperly_adc) && mode <= 1 &&
       (data[reg::addr::ADCSRA] & 0x80) && !adc_busy)
        adc328p_start(false);
    schedule_interrupt_check();
}

void atmega32u4_t::leave_sleep328p()
{
    if(!sleep328p) return;
    if(is_tiny())
    {
        // Timer0 stops with clkI/O in update_tiny_timer; the ADC and the
        // EEPROM keep their own deadlines, so nothing is shifted.
        sleep328p = false;
        sleep328p_mode = 0;
        return;
    }
    update_sync_timers();
    if(is_32u4()) update_timer4();
    uint64_t elapsed = cycle_count - sleep328p_start_cycle;
    auto shift = [elapsed](uint64_t& t) { if(t != UINT64_MAX) t += elapsed; };
    if(sleep328p_mode != 0)
    {
        if(spi_busy) { shift(spi_transmit_zero_cycle); shift(spi_done_cycle); }
        shift(spi_flag_cycle);
        if(twi_busy) shift(twi_done_cycle);
        if(sleep328p_mode != 1)
        {
            shift(adc328p_clock_origin);
            if(adc_busy) { shift(adc328p_sample_cycle); shift(adc328p_end_cycle); }
        }
        constexpr pqueue_type types[] = {PQ_SPI, PQ_TWI, PQ_ADC};
        for(unsigned n = 0; n < 3; ++n)
            if(sleep328p_paused[n] != UINT64_MAX)
                peripheral_queue.reschedule(sleep328p_paused[n] + elapsed, types[n]);
    }
    sleep328p = false;
    sleep328p_mode = 0;
    update_sync_timers();
    if(is_32u4()) update_timer4();
}

bool atmega32u4_t::sleep328p_wake_allowed(uint8_t vector) const
{
    if(!sleep328p || sleep328p_mode == 0) return true;
    if(is_tiny())
    {
        // 8126 and 2586Q Table 7-1 (p. 34): ADC Noise Reduction and
        // Power-down wake on the INT0 low level, a pin change and the
        // watchdog; ADC Noise Reduction also on EEPROM ready and ADC
        // conversion complete. INT0 edges need clkI/O.
        const tiny_regs_t& t = tiny();
        // The ATtiny85 USI start condition wakes from every sleep mode, the
        // counter overflow from Idle only (2586Q 15.5.3, p. 115-116).
        if(t.usi_start_vect && vector == t.usi_start_vect) return true;
        if(vector == t.int0_vect) return (data[t.mcucr] & 3) == 0;
        if(vector == t.pcint0_vect || vector == t.wdt_vect) return true;
        return sleep328p_mode == 1 && (vector == t.ee_rdy_vect || vector == t.adc_vect);
    }
    if(is_2560())
    {
        if(vector >= 2 && vector <= 16 && !(vector & 1))
        {
            unsigned n = vector / 2 - 1;
            return n < 4 || !(data[reg::addr::EICRB] & (3u << (2 * (n - 4))));
        }
        if(vector >= 18 && vector <= 24) return true;
        if(vector == 78)
        {
            switch(twi_status & 0xf8)
            {
            case 0x60: case 0x68: case 0x70: case 0x78: case 0xa8: case 0xb0: return true;
            default: return false;
            }
        }
        if(vector >= 26 && vector <= 30)
            return (data[reg::addr::ASSR] & 0x20) &&
                (sleep328p_mode == 1 || sleep328p_mode == 3 || sleep328p_mode == 7);
        return sleep328p_mode == 1 && (vector == 58 || vector == 60 || vector == 80);
    }
    if(!is_328p())
    {
        // 7766J sleep table: all deeper modes allow INT3:0, INT6 level,
        // pin change, TWI address match, watchdog, and asynchronous USB.
        if(vector >= 2 && vector <= 8 && (vector & 1) == 0) return true;
        if(vector == 14)
            return (data[reg::addr::EICRB] & 0x30) == 0;
        if(vector == 72)
        {
            // Only a slave address match is asynchronous (7766J Table 7-1).
            // A pending master START/data interrupt cannot wake a stopped clock.
            switch(twi_status & 0xf8)
            {
            case 0x60: case 0x68: case 0x70: case 0x78: case 0xa8: case 0xb0:
                return true;
            default: return false;
            }
        }
        if(vector == 18 || vector == 24)
            return true;
        if(vector == 20)
        {
            // USB General wakes the deeper modes only by its asynchronous
            // sources, VBUSTI and WAKEUPI (7766J Table 7-1, note 3); start of
            // frame, end of reset and the other synchronous ones wake Idle only.
            return (data[reg::addr::USBINT] & data[reg::addr::USBCON] &
                    reg::bit::USBINT::VBUSTI) != 0 ||
                (data[reg::addr::UDINT] & data[reg::addr::UDIEN] &
                    reg::bit::UDINT::WAKEUPI) != 0;
        }
        // ADC Noise Reduction retains ADC and EEPROM/SPM ready wake sources.
        return sleep328p_mode == 1 && (vector == 58 || vector == 60);
    }
    if(vector >= 6 && vector <= 12) return true; // PCINT and watchdog
    if(vector == 48) return true; // TWI address match is asynchronous
    if(vector == 2 || vector == 4)
        return !(data[reg::addr::EICRA] & (3u << (vector - 2)));
    if(vector >= 14 && vector <= 18)
        return sleep328p_mode == 3 || sleep328p_mode == 7 ||
            (sleep328p_mode == 1 && (data[reg::addr::ASSR] & 0x20));
    return sleep328p_mode == 1 && (vector == 42 || vector == 44 || vector == 50);
}

ARDENS_FORCEINLINE bool atmega32u4_t::check_interrupt(
    uint8_t vector, uint8_t flag, uint8_t& tifr)
{
    if(!flag) return false;
    if(sleep328p)
    {
        if(!sleep328p_wake_allowed(vector)) return false;
        leave_sleep328p();
        if(!(data[reg::addr::SREG] & reg::bit::SREG::I))
        {
            // An individually enabled wake source resumes execution even with
            // the global I flag cleared; no vector and no flag acknowledgement.
            active = false;
            wakeup_cycles = 4;
            return true;
        }
    }
    //if(wakeup_cycles != 0) return false;
    assert(wakeup_cycles == 0);
    push_stack_frame(pc);
    xmem_extra_cycles = 0;
    push_pc(pc);
    if(vector != 0 && !is_tiny() &&
       (data[reg::addr::MCUCR] & reg::bit::MCUCR::IVSEL) != 0)
        pc = vector + bootloader_address();
    else
        pc = vector;
    tifr &= ~flag;
    data[reg::addr::SREG] &= ~reg::bit::SREG::I;
    wakeup_cycles = uint8_t((is_2560() ? 5 : 4) + xmem_extra_cycles);
    xmem_extra_cycles = 0;
    if(!active)
        wakeup_cycles += 4;
    active = false;
    just_interrupted = true;
    return true;
}

ARDENS_FORCEINLINE void atmega32u4_t::check_all_interrupts()
{
    auto& sreg = data[reg::addr::SREG];
    if(is_tiny())
    {
        if(!sleep328p && !(prev_sreg & sreg & reg::bit::SREG::I))
            return;
        check_stack_overflow();
        if(wakeup_cycles != 0) return;

        // The lower the vector address, the higher the priority (8126 4.7,
        // 2586Q 4.8, p. 12): the requests are collected by vector number and
        // tried lowest first. One that cannot wake the chip from its sleep
        // mode is passed over for the next.
        const tiny_regs_t& t = tiny();
        auto& gifr = data[t.gifr];
        const uint8_t gimsk = data[t.gimsk];
        // The INT0 low level is detected asynchronously (9.2): the pad, not
        // the synchronized PINB.
        uint8_t int0 = gifr & 0x40;
        if(!(data[t.mcucr] & 3) && !(tiny_pad_levels & t.int0_bit)) int0 = 0x40;
        auto& tifr = data[t.tifr];
        // Timer0 and, on the ATtiny85, Timer1 flags with their enables.
        const uint8_t timers = tifr & data[t.timsk] & t.timer_flags;
        auto& acsr = data[t.acsr];
        auto& wdtcr = data[t.wdtcr];
        auto& adcsra = data[t.adcsra];
        const bool int0_on = (gimsk & 0x40) && int0;
        const bool pcint0_on = (gimsk & 0x20) && (gifr & 0x20);
        const bool ee_rdy_on = (data[t.eecr] & 0x0a) == 0x08;
        const bool ana_comp_on = (acsr & 0x18) == 0x18;
        const bool wdt_on = (wdtcr & 0xc0) == 0xc0;
        const bool adc_on = (adcsra & 0x18) == 0x18;
        // ATtiny85 USI_START and USI_OVF (absim_tiny85.hpp).
        const bool usi_start_on = is_tiny85() && tiny85_usi_requests(false);
        const bool usi_ovf_on = is_tiny85() && tiny85_usi_requests(true);
        // Nothing requested: the common case, checked every cycle.
        if(!(int0_on | pcint0_on | ee_rdy_on | ana_comp_on | wdt_on | adc_on | (timers != 0) |
             usi_start_on | usi_ovf_on))
            return;

        uint32_t pending = 0;
        auto request = [&pending](uint8_t vector, bool on) {
            if(on) pending |= 1u << vector;
        };
        request(t.int0_vect, int0_on);
        request(t.pcint0_vect, pcint0_on);
        request(t.tim0_ovf_vect, (timers & t.tov0) != 0);
        request(t.ee_rdy_vect, ee_rdy_on);
        request(t.ana_comp_vect, ana_comp_on);
        request(t.tim0_compa_vect, (timers & t.ocf0a) != 0);
        request(t.tim0_compb_vect, (timers & t.ocf0b) != 0);
        request(t.wdt_vect, wdt_on);
        request(t.adc_vect, adc_on);
        // Timer1 (2586Q Table 9-1, p. 48); the bits are 0 on the ATtiny13A.
        request(t.tim1_compa_vect, (timers & t.ocf1a) != 0);
        request(t.tim1_ovf_vect, (timers & t.tov1) != 0);
        request(t.tim1_compb_vect, (timers & t.ocf1b) != 0);
        // USI (2586Q Table 9-1, p. 48); the vectors are 0 on the ATtiny13A.
        request(t.usi_start_vect, usi_start_on);
        request(t.usi_ovf_vect, usi_ovf_on);

        auto serve = [&](uint8_t vector) {
            if(vector == t.int0_vect) return check_interrupt(vector, int0, gifr);
            if(vector == t.pcint0_vect) return check_interrupt(vector, 0x20, gifr);
            if(vector == t.tim0_ovf_vect) return check_interrupt(vector, t.tov0, tifr);
            if(vector == t.ee_rdy_vect)
            {
                uint8_t dummy = 1;
                return check_interrupt(vector, 1, dummy);
            }
            if(vector == t.ana_comp_vect) return check_interrupt(vector, 0x10, acsr);
            if(vector == t.tim0_compa_vect) return check_interrupt(vector, t.ocf0a, tifr);
            if(vector == t.tim0_compb_vect) return check_interrupt(vector, t.ocf0b, tifr);
            if(vector == t.wdt_vect)
            {
                // WDIF with WDIE; in Interrupt and System Reset mode the
                // vector also clears WDIE, so the next time-out resets
                // (8126 8.5.2). 2586Q 8.5.2 (p. 45) has the time-out itself
                // clear WDIE, to be set again after each interrupt; here
                // WDIE reads one until the vector is entered.
                if(!check_interrupt(vector, 0x80, wdtcr)) return false;
                if((wdtcr & 0x08) && !(wdtcr & 0x80)) wdtcr &= ~0x40;
                return true;
            }
            if(vector == t.adc_vect) return check_interrupt(vector, 0x10, adcsra);
            // Entering a Timer1 vector clears its flag (2586Q 12.3.8, p. 93).
            if(vector == t.tim1_compa_vect) return check_interrupt(vector, t.ocf1a, tifr);
            if(vector == t.tim1_ovf_vect) return check_interrupt(vector, t.tov1, tifr);
            if(vector == t.tim1_compb_vect) return check_interrupt(vector, t.ocf1b, tifr);
            // USISIF and USIOIF are cleared only by writing one (2586Q
            // 15.5.3, p. 115-116), not by the vector.
            if(vector == t.usi_start_vect || vector == t.usi_ovf_vect)
            {
                uint8_t dummy = 1;
                return check_interrupt(vector, 1, dummy);
            }
            // Every requested vector is one of the sources above; a vector
            // added to the requests needs its own case here.
            assert(false);
            return false;
        };
        for(uint8_t vector = 0; pending != 0; ++vector, pending >>= 1)
            if((pending & 1) && serve(vector)) return;
        return;
    }
    auto& udint = data[reg::addr::UDINT];
    auto& udien = data[reg::addr::UDIEN];
    auto& usbint = data[reg::addr::USBINT];
    auto& usbc = data[reg::addr::USBCON];
    auto& ueint = data[reg::addr::UEINT];
    auto& wdtcsr = data[reg::addr::WDTCSR];
    auto& tifr1 = data[reg::addr::TIFR1];
    auto& timsk1 = data[reg::addr::TIMSK1];
    auto& tifr0 = data[reg::addr::TIFR0];
    auto& timsk0 = data[reg::addr::TIMSK0];
    auto& tifr3 = data[reg::addr::TIFR3];
    auto& timsk3 = data[reg::addr::TIMSK3];
    auto& tifr4 = data[reg::addr::TIFR4];
    auto& timsk4 = data[reg::addr::TIMSK4];

    if(!sleep328p && !(prev_sreg & sreg & reg::bit::SREG::I))
    {
        if(sreg & reg::bit::SREG::I)
            peripheral_queue.schedule(cycle_count + 1, PQ_INTERRUPT);
        return;
    }

    // check for stack overflow only when interrupts are enabled
    check_stack_overflow();

    if(wakeup_cycles != 0) return;

    if(is_328p()) { check_328p_interrupts(); return; }
    if(is_2560()) { check_2560_interrupts(); return; }

    // handle interrupts here
    uint8_t i;

    auto& eifr = data[reg::addr::EIFR];
    // Low-level sources are live requests, not latched edge flags.
    i = eifr;
    for(unsigned n = 0; n < 4; ++n)
        if(!(data[reg::addr::EICRA] & (3u << (2*n))) &&
           !(data[reg::addr::PIND] & (1u << n))) i |= uint8_t(1u << n);
    if(!(data[reg::addr::EICRB] & 0x30) &&
       !(data[reg::addr::PINE] & 0x40)) i |= 0x40;
    i &= data[reg::addr::EIMSK];
    for(unsigned n = 0; n < 4; ++n)
        if(check_interrupt(uint8_t(2 + 2*n), i & (1u << n), eifr)) return;
    if(check_interrupt(0x0e, i & 0x40, eifr)) return;
    auto& pcifr = data[reg::addr::PCIFR];
    if(check_interrupt(0x12, pcifr & data[reg::addr::PCICR] & 1, pcifr)) return;

    // usb general
    i = (udint & udien) | (usbint & usbc);
    if(i)
    {
        uint8_t dummy = 0;
        if(check_interrupt(0x14, i, dummy)) return;
    }

    // usb endpoint
    i = ueint;
    if(check_interrupt(0x16, i, ueint)) return;

    // watchdog timeout
    if(check_interrupt(0x18, (wdtcsr & reg::bit::WDTCSR::WDIE) || !jumperly_owner ?
        wdtcsr & reg::bit::WDTCSR::WDIF : 0, wdtcsr))
    {
        if(jumperly_owner && (wdtcsr & reg::bit::WDTCSR::WDE))
            wdtcsr &= ~reg::bit::WDTCSR::WDIE;
        return;
    }

    i = tifr1 & timsk1;
    if(i)
    {
        if(check_interrupt(0x20, i & reg::bit::TIFR1::ICF1, tifr1)) return; // TIMER1 CAPT
        if(check_interrupt(0x22, i & reg::bit::TIFR1::OCF1A, tifr1)) return; // TIMER1 COMPA
        if(check_interrupt(0x24, i & reg::bit::TIFR1::OCF1B, tifr1)) return; // TIMER1 COMPB
        if(check_interrupt(0x26, i & reg::bit::TIFR1::OCF1C, tifr1)) return; // TIMER1 COMPC
        if(check_interrupt(0x28, i & reg::bit::TIFR1::TOV1, tifr1)) return; // TIMER1 OVF
    }

    i = tifr0 & timsk0;
    if(i)
    {
        if(check_interrupt(0x2a, i & reg::bit::TIFR0::OCF0A, tifr0)) return; // TIMER0 COMPA
        if(check_interrupt(0x2c, i & reg::bit::TIFR0::OCF0B, tifr0)) return; // TIMER0 COMPB
        if(check_interrupt(0x2e, i & reg::bit::TIFR0::TOV0, tifr0)) return; // TIMER0 OVF
    }

    if(check_interrupt(0x30, data[reg::addr::SPCR] & data[reg::addr::SPSR] & 0x80,
        data[reg::addr::SPSR])) return;

    // USART1 status and interrupt enables share bit positions.
    i = data[reg::addr::UCSR1A] & data[reg::addr::UCSR1B];
    {
        uint8_t dummy = i;
        if(check_interrupt(0x32, i & 0x80, dummy)) return;
        if(check_interrupt(0x34, i & 0x20, dummy)) return;
        if(check_interrupt(0x36, i & 0x40, data[reg::addr::UCSR1A])) return;
    }

    auto& acsr = data[reg::addr::ACSR];
    if((acsr & 0x18) == 0x18 && check_interrupt(0x38, 0x10, acsr)) return;
    auto& adcsra = data[reg::addr::ADCSRA];
    if((adcsra & 0x18) == 0x18)
        if(check_interrupt(0x3a, 0x10, adcsra)) return;
    if((data[reg::addr::EECR] & 0x0a) == 0x08)
    {
        uint8_t dummy = 1;
        if(check_interrupt(0x3c, 1, dummy)) return;
    }

    i = tifr3 & timsk3;
    if(i)
    {
        if(check_interrupt(0x3e, i & reg::bit::TIFR3::ICF3, tifr3)) return; // TIMER3 CAPT
        if(check_interrupt(0x40, i & reg::bit::TIFR3::OCF3A, tifr3)) return; // TIMER3 COMPA
        if(check_interrupt(0x42, i & reg::bit::TIFR3::OCF3B, tifr3)) return; // TIMER3 COMPB
        if(check_interrupt(0x44, i & reg::bit::TIFR3::OCF3C, tifr3)) return; // TIMER3 COMPC
        if(check_interrupt(0x46, i & reg::bit::TIFR3::TOV3, tifr3)) return; // TIMER3 OVF
    }

    auto const& twcr = data[reg::addr::TWCR];
    i = (twcr & (reg::bit::TWCR::TWINT | reg::bit::TWCR::TWIE)) ==
        (reg::bit::TWCR::TWINT | reg::bit::TWCR::TWIE) ?
        reg::bit::TWCR::TWINT :
        0;
    if(i)
    {
        uint8_t dummy = i;
        if(check_interrupt(0x48, i, dummy)) return; // TWI
    }

    i = tifr4 & timsk4;
    if(i)
    {
        if(check_interrupt(0x4c, i & reg::bit::TIFR4::OCF4A, tifr4)) return; // TIMER4 COMPA
        if(check_interrupt(0x4e, i & reg::bit::TIFR4::OCF4B, tifr4)) return; // TIMER4 COMPB
        if(check_interrupt(0x50, i & reg::bit::TIFR4::OCF4D, tifr4)) return; // TIMER4 COMPD
        if(check_interrupt(0x52, i & reg::bit::TIFR4::TOV4, tifr4)) return; // TIMER4 OVF
    }
    auto& fault = data[reg::addr::TCCR4D];
    if((fault & 0x84) == 0x84 && check_interrupt(0x54, 4, fault)) return;
}

// ATmega328P vector addresses are word addresses (two words per vector).
void atmega32u4_t::check_328p_interrupts()
{
    auto& eifr = data[reg::addr::EIFR];
    uint8_t ext = eifr;
    for(unsigned n = 0; n < 2; ++n)
        if(!(data[reg::addr::EICRA] & (3u << (2*n))) &&
           !(data[reg::addr::PIND] & (1u << (n+2)))) ext |= uint8_t(1u << n);
    ext &= data[reg::addr::EIMSK];
    for(unsigned n = 0; n < 2; ++n)
        if(check_interrupt(2 + 2*n, ext & (1u << n), eifr)) return;
    auto& pcifr = data[reg::addr::PCIFR];
    for(unsigned n = 0; n < 3; ++n)
        if(check_interrupt(6 + 2*n, pcifr & data[reg::addr::PCICR] & (1u << n), pcifr)) return;
    auto& wdt = data[reg::addr::WDTCSR];
    if(check_interrupt(12, (wdt & 0x40) ? (wdt & 0x80) : 0, wdt))
    {
        if((wdt & 8) && !(wdt & 0x80)) wdt &= ~0x40;
        return;
    }
    auto timer = [&](uint8_t flags, uint8_t mask, uint8_t first) {
        auto& f = data[flags];
        uint8_t i = f & data[mask];
        return check_interrupt(first, i & 2, f) ||
            check_interrupt(first+2, i & 4, f) || check_interrupt(first+4, i & 1, f);
    };
    if(timer(reg::addr::TIFR2, reg::addr::TIMSK2, 14)) return;
    auto& tifr1 = data[reg::addr::TIFR1];
    if(check_interrupt(20, tifr1 & data[reg::addr::TIMSK1] & 0x20, tifr1)) return;
    if(timer(reg::addr::TIFR1, reg::addr::TIMSK1, 22)) return;
    if(timer(reg::addr::TIFR0, reg::addr::TIMSK0, 28)) return;
    if(check_interrupt(34, data[reg::addr::SPCR] & data[reg::addr::SPSR] & 0x80, data[reg::addr::SPSR])) return;
    uint8_t i = data[reg::addr::UCSR0A] & data[reg::addr::UCSR0B];
    uint8_t dummy = i;
    if(check_interrupt(36, i & 0x80, dummy)) return;
    if(check_interrupt(38, i & 0x20, dummy)) return;
    if(check_interrupt(40, i & 0x40, data[reg::addr::UCSR0A])) return;
    auto& adc = data[reg::addr::ADCSRA];
    if((adc & 0x18) == 0x18 && check_interrupt(42, 0x10, adc)) return;
    if((data[reg::addr::EECR] & 0x0a) == 0x08)
    {
        dummy = 1;
        if(check_interrupt(44, 1, dummy)) return;
    }
    auto& acsr = data[reg::addr::ACSR];
    if((acsr & 0x18) == 0x18 && check_interrupt(46, 0x10, acsr)) return;
    auto& twcr = data[reg::addr::TWCR];
    if((twcr & 0x81) == 0x81)
    {
        dummy = 0x80;
        if(check_interrupt(48, 0x80, dummy)) return;
    }
}

// ATmega2560 interrupt table: vectors occupy two instruction words.
// Peripheral flag generation remains the responsibility of each device model.
void atmega32u4_t::check_2560_interrupts()
{
    auto& eifr = data[reg::addr::EIFR];
    uint8_t ext = eifr;
    // INT0..3 = PD0..3, INT4..7 = PE4..7. Low-level requests
    // remain asserted while the physical pad is low, even after vector entry.
    for(unsigned n = 0; n < 8; ++n)
    {
        auto sense = data[n < 4 ? reg::addr::EICRA : reg::addr::EICRB];
        if(!(sense & (3u << (2 * (n & 3)))))
        {
            uint8_t bit = uint8_t(1u << n);
            ext &= ~bit;
            if(!(data[n < 4 ? reg::addr::PIND : reg::addr::PINE] & bit)) ext |= bit;
        }
    }
    for(unsigned n = 0; n < 8; ++n)
        if(check_interrupt(2 + 2*n, ext & data[reg::addr::EIMSK] & (1u << n), eifr)) return;
    auto& pcifr = data[reg::addr::PCIFR];
    for(unsigned n = 0; n < 3; ++n)
        if(check_interrupt(18 + 2*n, pcifr & data[reg::addr::PCICR] & (1u << n), pcifr)) return;
    auto& wdt = data[reg::addr::WDTCSR];
    if(check_interrupt(24, (wdt & 0x40) ? (wdt & 0x80) : 0, wdt))
    {
        if(wdt & 8) wdt &= ~0x40;
        return;
    }
    auto timer8 = [&](unsigned n, unsigned vector) {
        auto& f = data[0x35 + n];
        uint8_t flags = f & data[0x6e + n];
        return check_interrupt(vector, flags & 2, f) ||
            check_interrupt(vector+2, flags & 4, f) ||
            check_interrupt(vector+4, flags & 1, f);
    };
    auto timer16 = [&](unsigned n, unsigned vector) {
        auto& f = data[0x35 + n];
        uint8_t flags = f & data[0x6e + n];
        return check_interrupt(vector, flags & 0x20, f) ||
            check_interrupt(vector+2, flags & 2, f) ||
            check_interrupt(vector+4, flags & 4, f) ||
            check_interrupt(vector+6, flags & 8, f) ||
            check_interrupt(vector+8, flags & 1, f);
    };
    auto uart = [&](unsigned base, unsigned vector) {
        uint8_t dummy = data[base] & data[base + 1];
        return check_interrupt(vector, dummy & 0x80, dummy) ||
            check_interrupt(vector+2, dummy & 0x20, dummy) ||
            check_interrupt(vector+4, dummy & 0x40, data[base]);
    };
    if(timer8(2, 26) || timer16(1, 32) || timer8(0, 42)) return;
    if(check_interrupt(48, data[reg::addr::SPCR] & data[reg::addr::SPSR] & 0x80,
        data[reg::addr::SPSR])) return;
    if(uart(0xc0, 50)) return;
    auto& acsr = data[reg::addr::ACSR];
    if((acsr & 0x18) == 0x18 && check_interrupt(56, 0x10, acsr)) return;
    auto& adc = data[reg::addr::ADCSRA];
    if((adc & 0x18) == 0x18 && check_interrupt(58, 0x10, adc)) return;
    uint8_t dummy = 1;
    if((data[reg::addr::EECR] & 0x0a) == 0x08 && check_interrupt(60, 1, dummy)) return;
    if(timer16(3, 62) || uart(0xc8, 72)) return;
    if((data[reg::addr::TWCR] & 0x81) == 0x81 && check_interrupt(78, 1, dummy)) return;
    if((data[reg::addr::SPMCSR] & 0x81) == 0x80 && check_interrupt(80, 1, dummy)) return;
    if(timer16(4, 82) || timer16(5, 92) || uart(0xd0, 102)) return;
    uart(0x130, 108);
}

size_t atmega32u4_t::addr_to_disassembled_index(uint32_t addr)
{
    absim::disassembled_instr_t temp;
    temp.addr = addr;
    auto it = std::lower_bound(
        disassembled_prog.begin(),
        disassembled_prog.begin() + num_instrs_total,
        temp,
        [](auto const& a, auto const& b) { return a.addr < b.addr; }
    );

    auto index = std::distance(disassembled_prog.begin(), it);

    return (size_t)index;
}

bool atmega32u4_t::advance_peripherals()
{
    if(is_tiny())
    {
        for(;;)
        {
            if(jumperly_blocked) return false;
            // ATtiny85 ADC auto trigger: flags set since the last poll.
            if(is_tiny85()) tiny85_adc_poll_trigger();
            auto qi = peripheral_queue.next();
            if(qi.cycle > cycle_count) break;
            if(jumperly_gate && !jumperly_gate(*this, qi.type)) return false;
            peripheral_queue.pop();
            switch(qi.type)
            {
            case PQ_ADC: update_tiny_adc(); break;
            case PQ_EEPROM: update_tiny_eeprom(); break;
            case PQ_WATCHDOG: update_watchdog(); break;
            case PQ_SPM:
                spm_op = SPM_OP_NONE;
                spm_busy = false;
                spm_en_cycles = 0;
                data[tiny().spmcsr] = 0;
                break;
            case PQ_INTERRUPT: check_all_interrupts(); break;
            default: break;
            }
        }
        check_all_interrupts();
        return !jumperly_blocked;
    }
    // Keep an unserved peripheral event in the queue until its host result is available.
    for(;;)
    {
        if(jumperly_blocked)
            return false;
        adc328p_poll_trigger();
        auto qi = peripheral_queue.next();
        if(qi.cycle > cycle_count)
            break;
        if(jumperly_gate && !jumperly_gate(*this, qi.type))
            return false;
        peripheral_queue.pop();
        switch(qi.type)
        {
        case PQ_SPI: update_spi(); break;
        case PQ_TIMER_SYNC: update_sync_timers(); break;
        case PQ_TIMER1: break;
        case PQ_TIMER3: break;
        case PQ_TIMER4: if(is_32u4()) update_timer4(); break;
        case PQ_USB: if(is_32u4()) update_usb(); break;
        case PQ_WATCHDOG: update_watchdog(); break;
        case PQ_EEPROM: update_eeprom(); break;
        case PQ_PLL: if(is_32u4()) update_pll(); break;
        case PQ_ADC: update_adc(); break;
        case PQ_SPM: update_spm(); break;
        case PQ_TWI: update_twi(); break;
        case PQ_INTERRUPT: check_all_interrupts(); break;
        default: break;
        }
    }
    return true;
}

ARDENS_FORCEINLINE uint32_t atmega32u4_t::advance_cycle()
{
    uint32_t cycles = 1;
    just_interrupted = false;
    auto& sreg = data[reg::addr::SREG];
    constexpr uint64_t MAX_MERGED_CYCLES = 1024;
    if(!advance_peripherals())
        return 0;

    if(active)
    {
        // not sleeping: execute instruction(s)

        int64_t max_merged_cycles = int64_t(
            peripheral_queue.next_cycle() - cycle_count - MAX_INSTR_CYCLES);

#ifndef ARDENS_NO_DEBUGGER
        executing_instr_pc = pc;
#endif
        const uint32_t last_pc = uint32_t(program_size() / 2);
        if(xmem_enabled() || max_merged_cycles < 0 ||
#ifndef ARDENS_NO_DEBUGGER
            no_merged ||
#endif
            false)
        {
            just_read = 0xffffffff;
            just_written = 0xffffffff;
            if(pc >= last_pc)
            {
                autobreak(AB_OOB_PC);
                return 1;
            }
            auto const& i = decoded_prog[pc];
            prev_sreg = sreg;
            ++jumperly_instructions;
            xmem_extra_cycles = 0;
            cycles = INSTR_MAP[i.func](*this, i);
            pc &= is_2560() || is_tiny() ? pc_mask() : 0xffffu;
            assert(cycles <= MAX_INSTR_CYCLES);
            cycles += xmem_extra_cycles;
            xmem_extra_cycles = 0;
            cycle_count += cycles;
        }
        else
        {
            uint64_t tcycles = cycle_count;
            int64_t cycles_max = std::min<uint64_t>(
                max_merged_cycles, MAX_MERGED_CYCLES);

            // this can happen here because if SREG I-bit is ever changed
            // it'll break out of the loop anyway
            prev_sreg = sreg;
            
            io_reg_accessed = false;
            do
            {
                if(pc >= last_pc)
                {
                    autobreak(AB_OOB_PC);
                    return 1;
                }
                auto const& i = merged_prog[pc];
                auto const old_sreg = sreg;
                auto instr_cycles = INSTR_MAP[i.func](*this, i);
                pc &= is_2560() || is_tiny() ? pc_mask() : 0xffffu;
                bool const i_changed = (old_sreg ^ sreg) & reg::bit::SREG::I;
                assert(instr_cycles <= MAX_INSTR_CYCLES);
                cycle_count += instr_cycles;
                if(!active || i_changed || io_reg_accessed || should_autobreak())
                    break;
                cycles_max -= instr_cycles;
            } while((int64_t)cycles_max > 0);
            cycles = uint32_t(cycle_count - tcycles);
        }
    }
    else if(wakeup_cycles > 0)
    {
        prev_sreg = sreg;
        // sleeping but waking up from an interrupt

#ifndef ARDENS_NO_DEBUGGER
        // set this here so we don't steal profiler cycle from
        // instruction that was running when interrupt hit
        if(wakeup_cycles == 4)
            executing_instr_pc = pc;
#endif

        if(--wakeup_cycles == 0)
            active = true;

        cycle_count += cycles;
    }
    else
    {
        // sleeping and not waking up from an interrupt
        prev_sreg = sreg;

        // boost executed cycles to speed up timer code
        uint64_t t = std::max(cycle_count + 1, peripheral_queue.next_cycle());
        t -= cycle_count;
        t = std::min<uint64_t>(t, no_merged ? 1 : MAX_MERGED_CYCLES);
        cycles = (uint32_t)t;
        cycle_count += cycles;
    }

    // if interrupts were just enabled, schedule interrupt check for next cycle
    // (allows next instruction to execute)
    if(!is_tiny() && (~prev_sreg & sreg & reg::bit::SREG::I))
        peripheral_queue.schedule(cycle_count + 1, PQ_INTERRUPT);

    if(is_tiny())
    {
        update_tiny_timer(cycles);
        if(is_tiny85()) tiny85_timer1_update();
    }

    if(is_32u4()) update_sound();

    return cycles;
}

void atmega32u4_t::update_all()
{
    if(is_tiny())
    {
        update_tiny_timer(0);
        if(is_tiny85()) tiny85_timer1_update();
        return;
    }
    update_sync_timers();
    if(is_32u4()) { update_timer4(); update_usb(); update_sound(); }
    update_twi();
}

}
