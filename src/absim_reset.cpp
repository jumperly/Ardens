#include "absim.hpp"

#include <random>

namespace absim
{

void atmega32u4_t::reset()
{
    cycle_count = 0;

    soft_reset(true);

    // power-on reset flag
    data[reg::addr::MCUSR] |= reg::bit::MCUSR::PORF;

    for(auto& byte : eeprom) byte = 0xff;

    eeprom_modified_bytes.reset();
    eeprom_modified = false;
    eeprom_dirty = false;

    serial_bytes.clear();

    for(auto& h : ld_handlers) h = nullptr;
    for(auto& h : st_handlers) h = nullptr;

    if(is_tiny())
    {
        ld_handlers[tiny().clkpr] = ld_handle_clkpr;
        return;
    }

    adc_seed = 0xcafebabe;
    if(adc_nondeterminism)
        adc_seed = (uint32_t)std::random_device{}();

    sound_buffer.clear();

    if(is_2560())
    {
        for(unsigned pin : {0x20u, 0x23u, 0x26u, 0x29u, 0x2cu, 0x2fu, 0x32u,
                            0x100u, 0x103u, 0x106u, 0x109u})
            st_handlers[pin] = st_handle_pin;
        for(unsigned r : {0x3bu, 0x3cu, 0x3du, 0x68u, 0x69u, 0x6au,
                          0x6bu, 0x6cu, 0x6du})
            st_handlers[r] = mega_ext_st;
        // CPU foundation only. Install handlers whose register semantics
        // are shared and verified; never install 32U4 Timer4/USB handlers
        // on the Mega USART0/2 or extended I/O register addresses.
        st_handlers[reg::addr::EECR] = eeprom_handle_st_eecr;
        st_handlers[reg::addr::TWCR] = twi_handle_st_twcr;
        st_handlers[reg::addr::TWSR] = twi_handle_st_twsr;
        st_handlers[reg::addr::TWDR] = twi_handle_st_twdr;
        st_handlers[reg::addr::TWAR] = twi_handle_st_twar_or_twamr;
        st_handlers[reg::addr::TWAMR] = twi_handle_st_twar_or_twamr;
        st_handlers[reg::addr::SPCR] = spi_handle_st_spcr_or_spsr;
        st_handlers[reg::addr::SPSR] = spi_handle_st_spcr_or_spsr;
        st_handlers[reg::addr::SPDR] = spi_handle_st_spdr;
        ld_handlers[reg::addr::SPSR] = spi_handle_ld_spsr;
        ld_handlers[reg::addr::SPDR] = spi_handle_ld_spdr;
        st_handlers[reg::addr::MCUSR] = st_handle_mcusr;
        st_handlers[reg::addr::MCUCR] = st_handle_mcucr;
        st_handlers[reg::addr::WDTCSR] = st_handle_wdtcsr;
        ld_handlers[reg::addr::WDTCSR] = ld_handle_wdtcsr;
        st_handlers[reg::addr::CLKPR] = st_handle_clkpr;
        ld_handlers[reg::addr::CLKPR] = ld_handle_clkpr;
        st_handlers[reg::addr::PRR0] = st_handle_prr0;
        st_handlers[reg::addr::PRR1] = st_handle_prr1;
        st_handlers[reg::addr::GTCCR] = st_handle_gtccr;
        for(unsigned i = 0x6e; i <= 0x73; ++i)
            st_handlers[i] = st_handler_timsk;
        for(unsigned i = 0x44; i <= 0x48; ++i)
            st_handlers[i] = timer0_handle_st_regs;
        st_handlers[0x46] = timer0_handle_st_tcnt;
        ld_handlers[0x46] = timer0_handle_ld_tcnt;
        st_handlers[0x35] = timer0_handle_st_tifr;
        for(unsigned i = 0xb0; i <= 0xb4; ++i)
            st_handlers[i] = timer2_handle_st_regs;
        st_handlers[0xb2] = timer2_handle_st_tcnt;
        ld_handlers[0xb2] = timer0_handle_ld_tcnt;
        st_handlers[0x37] = timer2_handle_st_tifr;
        st_handlers[reg::addr::ASSR] = timer2_handle_st_assr;
        for(unsigned i = 0x80; i <= 0x8d; ++i)
        {
            st_handlers[i] = timer1_handle_st_regs;
            if(i >= 0x84) ld_handlers[i] = timer1_handle_ld_regs;
        }
        st_handlers[0x36] = timer1_handle_st_tifr;
        for(unsigned i = 0x90; i <= 0x9d; ++i)
        {
            st_handlers[i] = timer3_handle_st_regs;
            if(i >= 0x94) ld_handlers[i] = timer3_handle_ld_regs;
        }
        st_handlers[0x38] = timer3_handle_st_tifr;
        for(unsigned base : {0xa0u, 0x120u})
            for(unsigned i = base; i <= base + 0xd; ++i)
            {
                st_handlers[i] = mega_timer45_st;
                if(i >= base + 4) ld_handlers[i] = mega_timer45_ld;
            }
        st_handlers[0x39] = st_handlers[0x3a] = mega_timer45_tifr;
        st_handlers[reg::addr::ADCSRA] = adc_st_handle_adcsra;
        st_handlers[reg::addr::ADCSRB] = adc328p_st_adcsrb;
        st_handlers[reg::addr::ACSR] = adc328p_st_acsr;
        ld_handlers[reg::addr::ADCL] = ld_handlers[reg::addr::ADCH] = adc328p_ld_result;
        st_handlers[reg::addr::ADCL] = st_handlers[reg::addr::ADCH] = adc328p_ignore_result_write;
        st_handlers[reg::addr::ADMUX] = adc328p_st_admux;
        return;
    }

    st_handlers[reg::addr::EECR] = eeprom_handle_st_eecr;
    st_handlers[reg::addr::PLLCSR] = pll_handle_st_pllcsr;
    st_handlers[reg::addr::SPCR] = spi_handle_st_spcr_or_spsr;
    st_handlers[reg::addr::SPSR] = spi_handle_st_spcr_or_spsr;
    st_handlers[reg::addr::SPDR] = spi_handle_st_spdr;
    st_handlers[reg::addr::PRR0] = st_handle_prr0;
    st_handlers[reg::addr::PRR1] = st_handle_prr1;
    st_handlers[reg::addr::GTCCR] = st_handle_gtccr;
    st_handlers[reg::addr::ADCSRA] = adc_st_handle_adcsra;
#ifdef ARDENS_JUMPERLY
    st_handlers[reg::addr::ADCSRB] = adc328p_st_adcsrb;
    st_handlers[reg::addr::ACSR] = adc328p_st_acsr;
    ld_handlers[reg::addr::ADCL] = adc328p_ld_result;
    ld_handlers[reg::addr::ADCH] = adc328p_ld_result;
    st_handlers[reg::addr::ADCL] = adc328p_ignore_result_write;
    st_handlers[reg::addr::ADCH] = adc328p_ignore_result_write;
    st_handlers[reg::addr::ADMUX] = adc328p_st_admux;
#endif
    st_handlers[reg::addr::TWSR] = twi_handle_st_twsr;
    st_handlers[reg::addr::TWAR] = twi_handle_st_twar_or_twamr;
    st_handlers[reg::addr::TWDR] = twi_handle_st_twdr;
    st_handlers[reg::addr::TWCR] = twi_handle_st_twcr;
    st_handlers[reg::addr::TWAMR] = twi_handle_st_twar_or_twamr;

    st_handlers[reg::addr::PINB] = st_handle_pin;
    st_handlers[reg::addr::PINC] = st_handle_pin;
    st_handlers[reg::addr::PIND] = st_handle_pin;
    st_handlers[reg::addr::PINE] = st_handle_pin;
    st_handlers[reg::addr::PINF] = st_handle_pin;

    //st_handlers[reg::addr::PORTB] = st_handle_port;
    st_handlers[reg::addr::PORTC] = st_handle_port;
    st_handlers[reg::addr::DDRD] = st_handle_ddrd;
    st_handlers[reg::addr::PORTD] = st_handle_port;
    //st_handlers[reg::addr::PORTE] = st_handle_port;
    //st_handlers[reg::addr::PORTF] = st_handle_port;

    for(int i = reg::addr::TCCR0A; i <= reg::addr::OCR0B; ++i)
        st_handlers[i] = timer0_handle_st_regs;
    st_handlers[reg::addr::TCNT0] = timer0_handle_st_tcnt;

    for(int i = reg::addr::TCCR1A; i <= (is_328p() ? reg::addr::OCR1BH : reg::addr::OCR1CH); ++i)
        st_handlers[i] = timer1_handle_st_regs;
    for(int i = reg::addr::TCCR3A; i <= reg::addr::OCR3CH; ++i)
        st_handlers[i] = timer3_handle_st_regs;
    for(int i = reg::addr::TCNT4; i <= reg::addr::TCCR4E; ++i)
        st_handlers[i] = timer4_handle_st_regs;
    for(int i = reg::addr::OCR4A; i <= reg::addr::OCR4D; ++i)
        st_handlers[i] = timer4_handle_st_ocrN;

    if(is_32u4()) st_handlers[reg::addr::DT4] = timer4_handle_st_regs;

    // TIMSK4
    st_handlers[reg::addr::TIMSK4] = timer4_handle_st_regs;

    st_handlers[reg::addr::TIFR0] = timer0_handle_st_tifr;
    st_handlers[reg::addr::TIFR1] = timer1_handle_st_tifr;
    st_handlers[reg::addr::TIFR3] = timer3_handle_st_tifr;
    st_handlers[reg::addr::TIFR4] = timer4_handle_st_tifr;

    st_handlers[reg::addr::DDRC] = sound_st_handler_ddrc;

    ld_handlers[reg::addr::SPSR] = spi_handle_ld_spsr;
    ld_handlers[reg::addr::SPDR] = spi_handle_ld_spdr;
    ld_handlers[reg::addr::TCNT0] = timer0_handle_ld_tcnt;
    ld_handlers[reg::addr::PIND] = twi_handle_ld_pind;

    st_handlers[reg::addr::MCUSR] = st_handle_mcusr;
    st_handlers[reg::addr::MCUCR] = st_handle_mcucr;
    st_handlers[reg::addr::SPMCSR] = st_handle_spmcsr;
    st_handlers[reg::addr::WDTCSR] = st_handle_wdtcsr;
#ifdef ARDENS_JUMPERLY
    ld_handlers[reg::addr::WDTCSR] = ld_handle_wdtcsr;
#endif

    st_handlers[reg::addr::TIMSK0] = st_handler_timsk;
    st_handlers[reg::addr::TIMSK1] = st_handler_timsk;
    st_handlers[reg::addr::TIMSK3] = st_handler_timsk;
    st_handlers[reg::addr::TIMSK4] = st_handler_timsk;

    for(int i = reg::addr::TCNT1L; i <= (is_328p() ? reg::addr::OCR1BH : reg::addr::OCR1CH); ++i)
        ld_handlers[i] = timer1_handle_ld_regs;
    for(int i = reg::addr::TCNT3L; i <= reg::addr::OCR3CH; ++i)
        ld_handlers[i] = timer3_handle_ld_regs;
    ld_handlers[reg::addr::TCNT4] = timer4_handle_ld_tcnt;
    ld_handlers[reg::addr::TC4H] = timer4_handle_ld_tcnt;

    st_handlers[reg::addr::UHWCON] = usb_st_handler;
    st_handlers[reg::addr::USBCON] = usb_st_handler;
    st_handlers[reg::addr::USBSTA] = usb_st_handler;
    st_handlers[reg::addr::USBINT] = usb_st_handler;
    ld_handlers[reg::addr::UHWCON] = usb_ld_handler;
    ld_handlers[reg::addr::USBCON] = usb_ld_handler;
    ld_handlers[reg::addr::USBSTA] = usb_ld_handler;
    ld_handlers[reg::addr::USBINT] = usb_ld_handler;
    for(int i = reg::addr::UDCON; i <= reg::addr::UDMFN; ++i)
    {
        st_handlers[i] = usb_st_handler;
        ld_handlers[i] = usb_ld_handler;
    }
    for(int i = reg::addr::UEINTX; i <= reg::addr::UEINT; ++i)
    {
        st_handlers[i] = usb_st_handler;
        ld_handlers[i] = usb_ld_handler;
    }
    st_handlers[reg::addr::CLKPR] = st_handle_clkpr;
    ld_handlers[reg::addr::CLKPR] = ld_handle_clkpr;
    if(is_328p())
    {
        ld_handlers[reg::addr::WDTCSR] = ld_handle_wdtcsr;
        st_handlers[reg::addr::ADCSRB] = adc328p_st_adcsrb;
        st_handlers[reg::addr::ACSR] = adc328p_st_acsr;
        ld_handlers[reg::addr::ADCL] = adc328p_ld_result;
        ld_handlers[reg::addr::ADCH] = adc328p_ld_result;
        st_handlers[reg::addr::ADCL] = adc328p_ignore_result_write;
        st_handlers[reg::addr::ADCH] = adc328p_ignore_result_write;
        st_handlers[reg::addr::ADMUX] = adc328p_st_admux;
        // Never allow an overlapping Timer4 handler to claim a USART0 register.
        for(unsigned i = 0; i < 256; ++i)
            if(!data_address_valid(i)) ld_handlers[i] = nullptr, st_handlers[i] = nullptr;
        for(unsigned i = reg::addr::UCSR0A; i <= reg::addr::UDR0; ++i)
            ld_handlers[i] = nullptr, st_handlers[i] = nullptr;
        st_handlers[reg::addr::DDRC] = nullptr;
        st_handlers[reg::addr::PORTC] = nullptr;
        ld_handlers[reg::addr::PIND] = nullptr;
        for(unsigned i = reg::addr::TCCR2A; i <= reg::addr::OCR2B; ++i)
            st_handlers[i] = timer2_handle_st_regs;
        st_handlers[reg::addr::TCNT2] = timer2_handle_st_tcnt;
        ld_handlers[reg::addr::TCNT2] = timer0_handle_ld_tcnt;
        st_handlers[reg::addr::TIFR2] = timer2_handle_st_tifr;
        st_handlers[reg::addr::TIMSK2] = st_handler_timsk;
    }
}

void atmega32u4_t::soft_reset(bool power_on)
{
    if(is_tiny())
    {
        const tiny_regs_t& t = tiny();
        uint8_t cause = power_on ? 0 : data[t.mcusr] & 0x0f;
        if(power_on) data = {};
        else std::fill(data.begin(), data.begin() + sram_start(), 0);

        pc = 0;
        executing_instr_pc = 0;
        just_read = just_written = 0xffffffff;
        active = true;
        wakeup_cycles = 0;
        just_interrupted = false;
        sleep328p = false;
        sleep328p_mode = 0;
        clkpr_unlock_until = watchdog_unlock_until = 0;
        num_stack_frames = 0;
        pushed_at_least_once = false;
        autobreaks.reset();
        prev_sreg = 0;
        min_stack = 0xffff;
        stack_check = uint32_t(sram_start());

        timer0 = {};
        timer0.next_update_cycle = UINT64_MAX;
        timer2 = {};
        timer2_prescaler_cycle = 0;
        tiny_timer_prescaler_cycle = 0;
        tiny_t0_sync = 0;

        tiny_adc_busy = false;
        tiny_adc_sampled = false;
        tiny_adc_first = true;
        tiny_adc_low_read = false;
        tiny_adc_mux = tiny_adc_admux = 0;
        tiny_adc_sample = 0;
        tiny_adc_pending_result = 0;
        tiny_adc_result_pending = false;
        tiny_adc_pending_left_adjust = false;
        tiny_adc_sample_cycle = tiny_adc_end_cycle = 0;
        adc_busy = false;

        tiny_eeprom_master_enable_until = 0;
        if(power_on) tiny_eeprom_write_pending = false;
        if(!tiny_eeprom_write_pending) tiny_eeprom_done_cycle = 0;

        spm_prev_cycle = cycle_count;
        spm_busy = false;
        spm_op = SPM_OP_NONE;
        spm_en_cycles = spm_cycles = 0;
        erase_spm_buffer();
        watchdog_divider = watchdog_divider_cycle = 0;
        watchdog_prev_cycle = cycle_count;
        watchdog_next_cycle = UINT64_MAX;
        peripheral_queue.clear();
        if(tiny_eeprom_write_pending)
            peripheral_queue.schedule(tiny_eeprom_done_cycle, PQ_EEPROM);

        data[t.mcusr] = cause;
        data[reg::addr::SPL] = uint8_t(data_size() - 1); // RAMEND
        if(t.sph_mask) data[reg::addr::SPH] = uint8_t((data_size() - 1) >> 8);
        data[t.clkpr] = CKDIV8() ? 3 : 0;
        data[t.osccal] = t.osccal_reset;
        data[t.spmcsr] = 0;
        // The watchdog counter restarts at the reset; it times out only with
        // WDE or WDTIE set (a watchdog reset leaves WDE forced by WDRF).
        update_watchdog_prescaler();
        watchdog_next_cycle = cycle_count +
            (watchdog_divider + clock_divider() - 1) / clock_divider();
        peripheral_queue.schedule(watchdog_next_cycle, PQ_WATCHDOG);
        if(is_tiny85())
        {
            tiny85_timer1_reset();
            tiny85_analog_reset();
            tiny85_usi_reset();
        }
        if(jumperly_reset) jumperly_reset(*this);
        return;
    }

    // EEPROM programming has its own timing. RESET/WDT with power present
    // must finish an already started write, at the original deadline.
    if(!power_on)
        update_eeprom();
    bool keep_eeprom_write = !power_on && eeprom_program_cycles != 0;

    // Reset registers. External/watchdog reset retains SRAM on both AVR profiles.

    // preserve button pins
    uint8_t pinb = data[reg::addr::PINB];
    uint8_t pine = data[reg::addr::PINE];
    uint8_t pinf = data[reg::addr::PINF];

    if((!is_32u4() || jumperly_owner) && !power_on)
    {
        uint8_t cause = data[reg::addr::MCUSR] & reset_cause_mask();
        std::fill(data.begin(), data.begin() + sram_start(), 0);
        data[reg::addr::MCUSR] = cause;
        if(cause & reg::bit::MCUSR::WDRF)
            data[reg::addr::WDTCSR] = reg::bit::WDTCSR::WDE;
    }
    else data = {};

    data[reg::addr::PINB] = pinb;
    data[reg::addr::PINE] = pine;
    data[reg::addr::PINF] = pinf;

    // turn off TX/RX LEDs at reset (assume bootloader has turned them off)
    if(!is_2560())
    {
        data[reg::addr::PORTB] |= reg::bit::PORTB::PORTB0;
        data[reg::addr::PORTD] |= reg::bit::PORTD::PORTD5;
        data[reg::addr::PLLFRQ] = reg::bit::PLLFRQ::PDIV2;
    }

    pc = BOOTRST() ? bootloader_address() : 0;
    executing_instr_pc = pc;

    just_read = 0xffffffff;
    just_written = 0xffffffff;

    active = true;
    wakeup_cycles = false;
    just_interrupted = false;
    sleep328p = false;
    sleep328p_mode = 0;
    clkpr_unlock_until = watchdog_unlock_until = 0;

    num_stack_frames = 0;
    pushed_at_least_once = false;
    autobreaks.reset();

    prev_sreg = 0;

    timer0 = {};
    timer2 = {};
    timer2_prescaler_cycle = 0;
    timer1 = {};
    timer3 = {};
    timer4mega = {};
    timer5 = {};
    timer4 = {};
    xmem_extra_cycles = 0;
    xmem_last_address = 0;
    timer_sync = {};

    if(!is_2560())
        data[reg::addr::OCR4C] = timer4.ocrNc = timer4.ocrNc_next = timer4.top = 0xff;

    timer1.base_addr = reg::addr::TCCR1A;
    timer3.base_addr = reg::addr::TCCR3A;
    timer1.tifrN_addr = reg::addr::TIFR1;
    timer3.tifrN_addr = reg::addr::TIFR3;
    timer1.timskN_addr = reg::addr::TIMSK1;
    timer3.timskN_addr = reg::addr::TIMSK3;
    timer1.prr_addr = reg::addr::PRR0;
    timer3.prr_addr = reg::addr::PRR1;
    timer1.prr_mask = reg::bit::PRR0::PRTIM1;
    timer3.prr_mask = reg::bit::PRR1::PRTIM3;
    if(is_2560())
    {
        timer3.prr_mask = 0x08;
        timer4mega.base_addr = 0xa0;
        timer5.base_addr = 0x120;
        timer4mega.tifrN_addr = 0x39;
        timer5.tifrN_addr = 0x3a;
        timer4mega.timskN_addr = 0x72;
        timer5.timskN_addr = 0x73;
        timer4mega.prr_addr = timer5.prr_addr = reg::addr::PRR1;
        timer4mega.prr_mask = 0x10;
        timer5.prr_mask = 0x20;
        timer4mega.next_update_cycle = timer5.next_update_cycle = UINT64_MAX;
    }

    timer_sync.prev_update_cycle = cycle_count;
    timer4.prev_update_cycle = cycle_count;

    timer_sync.next_update_cycle = UINT64_MAX;
    timer0.next_update_cycle = UINT64_MAX;
    timer1.next_update_cycle = UINT64_MAX;
    timer3.next_update_cycle = UINT64_MAX;
    timer4.next_update_cycle = UINT64_MAX;

    pll_prev_cycle = cycle_count;
    pll_lock_cycle = 0;
    pll_num12 = 0;
    pll_busy = false;

    spsr_read_after_transmit = false;
    spi_busy = false;
    spi_wcol_read = false;
    spi_fast_transfer = false;
    spi_data_latched = false;
    spi_slave_busy = false;
    spi_slave_tx = spi_slave_rx = 0;
    spi_data_byte = 0;
    spi_datain_byte = 0;
    spi_clock_cycles = 4;
    spi_done_cycle = UINT64_MAX;
    spi_transmit_zero_cycle = UINT64_MAX;
    spi_flag_cycle = UINT64_MAX;

    twi_adapter = nullptr;
    twi_adapter_endpoint = i2c_link_adapter_t::BROADCAST_ENDPOINT;
    twi_prev_cycle = cycle_count;
    twi_done_cycle = UINT64_MAX;
    twi_mode = TWI_MODE_IDLE;
    twi_pending = TWI_PENDING_NONE;
    twi_status = 0xf8;
    twi_address = 0;
    twi_busy = false;
    twi_started = false;
    twi_repeated_start = false;
    twi_reading = false;
    twi_general_call = false;
    twi_pull_scl_low = false;
    twi_pull_sda_low = false;
    twi_external_scl_low = false;
    twi_external_sda_low = false;
    data[reg::addr::TWBR] = 0x00;
    data[reg::addr::TWSR] = 0xf8;
    data[reg::addr::TWAR] = 0xfe;
    data[reg::addr::TWDR] = 0xff;
    data[reg::addr::TWCR] = 0x00;
    data[reg::addr::TWAMR] = 0x00;

    eeprom_prev_cycle = cycle_count;
    eeprom_clear_eempe_cycles = 0;
    if(!keep_eeprom_write)
    {
        eeprom_write_addr = 0;
        eeprom_write_data = 0;
        eeprom_program_cycles = 0;
    }
    eeprom_busy = keep_eeprom_write;
    if(keep_eeprom_write)
        data[reg::addr::EECR] = reg::bit::EECR::EEPE;

    adc_prev_cycle = cycle_count;
    adc_prescaler_cycle = 0;
    adc_cycle = 0;
    adc_ref = 0;
    adc_result = 0;
    adc_busy = false;
    adc328p_first = true;
    adc328p_sampled = adc328p_locked = adc328p_trigger_high = false;
    adc328p_clock_origin = cycle_count;
    adc328p_sample_cycle = adc328p_end_cycle = 0;
    adc328p_admux = 0;
    adc_latched_mux = 0;
    adc328p_sample = 0;

    sound_prev_cycle = cycle_count;
    sound_cycle = 0;
    sound_enabled = 0;
    sound_pwm = false;
    sound_pwm_val = 0;

    min_stack = 0xffff;
    pushed_at_least_once = false;

    if(is_32u4()) reset_usb();

    spm_prev_cycle = cycle_count;
    spm_busy = false;
    spm_op = SPM_OP_NONE;
    spm_cycles = 0;
    erase_spm_buffer();

    watchdog_divider = 0;
    watchdog_divider_cycle = 0;
    watchdog_prev_cycle = cycle_count;
    update_watchdog_prescaler();
    watchdog_next_cycle = cycle_count + watchdog_divider;
    peripheral_queue.schedule(watchdog_next_cycle, PQ_WATCHDOG);

    data[reg::addr::OSCCAL] = 0x6d;
    if(is_328p())
    {
        data[reg::addr::PORTB] = data[reg::addr::PORTD] = 0;
        data[reg::addr::SPL] = 0xff;
        data[reg::addr::SPH] = 0x08;
        data[reg::addr::UCSR0A] = 0x20;
        data[reg::addr::UCSR0C] = 0x06;
        for(unsigned i = 0x20; i < 0x100; ++i)
            if(!data_address_valid(i)) data[i] = 0;
    }
    if(is_2560())
    {
        data[reg::addr::SPL] = 0xff;
        data[reg::addr::SPH] = 0x21;
        data[reg::addr::CLKPR] = CKDIV8() ? 3 : 0;
        for(unsigned base : {0xc0u, 0xc8u, 0xd0u, 0x130u})
        {
            data[base] = 0x20; // UDRE
            data[base + 2] = 0x06; // UCSZ[1:0]
        }
        for(unsigned i = 0x20; i < sram_start(); ++i)
            if(!data_address_valid(i)) data[i] = 0;
    }

    peripheral_queue.clear();
    if(!is_32u4())
        peripheral_queue.schedule(watchdog_next_cycle, PQ_WATCHDOG);
    if(keep_eeprom_write)
        peripheral_queue.schedule(cycle_count +
            (eeprom_program_cycles + clock_divider() - 1) / clock_divider(), PQ_EEPROM);
    if(jumperly_reset)
        jumperly_reset(*this);
}

}
