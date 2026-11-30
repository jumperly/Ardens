#include "absim.hpp"

// Jumperly uses the scheduled sample/complete path for both AVR profiles.

namespace absim
{

void atmega32u4_t::adc_handle_prr0(uint8_t x)
{
    if(!is_32u4() || jumperly_adc)
    {
        if(x & 1)
        {
            adc_busy = false;
            adc328p_first = true;
            data[reg::addr::ADCSRA] &= ~0x40;
            peripheral_queue.reschedule(UINT64_MAX, PQ_ADC);
        }
        return;
    }
    constexpr uint8_t pradc = reg::bit::PRR0::PRADC;
    if(x & pradc)
        adc_busy = false;
    else
    {
        uint8_t adcsra = data[reg::addr::ADCSRA];
        adc_busy = (adcsra & 0xc0) == 0xc0;
        adc_prev_cycle = cycle_count;
    }
    adc_schedule();
}

void atmega32u4_t::adc_st_handle_adcsra(
    atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    assert(ptr == reg::addr::ADCSRA);
    constexpr uint8_t pradc = reg::bit::PRR0::PRADC;
    if(cpu.data[reg::addr::PRR0] & pradc)
        return;
    auto old = cpu.data[reg::addr::ADCSRA];
    if(!cpu.is_32u4() || cpu.jumperly_adc)
    {
        auto& control = cpu.data[reg::addr::ADCSRA];
        control = (x & ~0x10) | (old & ~x & 0x10);
        if(!(control & 0x80))
        {
            cpu.adc_busy = false;
            cpu.adc328p_first = true;
            control &= ~0x40;
            cpu.peripheral_queue.reschedule(UINT64_MAX, PQ_ADC);
        }
        else
        {
            if(!(old & 0x80))
            {
                cpu.adc328p_first = true;
                cpu.adc328p_clock_origin = cpu.cycle_count;
            }
            if(cpu.adc_busy) control |= 0x40;
            else if(control & 0x40) cpu.adc328p_start(false);
        }
        cpu.adc328p_poll_trigger();
        cpu.schedule_interrupt_check();
        return;
    }
    if(cpu.adc_busy && (x & 0x80))
        x |= 0x40; // ADSC stays set until conversion completes.
    bool start = !cpu.adc_busy && (x & 0xc0) == 0xc0;
    if(start) {
        cpu.adc_busy = true;
        cpu.adc_prev_cycle = cpu.cycle_count;
        cpu.adc_cycle = cpu.adc_prescaler_cycle = 0;
    }
    if(!(x & 0x80)) {
        cpu.adc_busy = false;
        x &= ~0x40;
    }
    cpu.data[reg::addr::ADCSRA] = (x & ~0x10) | (old & ~x & 0x10);
    cpu.schedule_interrupt_check();
    cpu.adc_schedule();
}

void atmega32u4_t::adc_schedule()
{
    if(adc_busy)
    {
        uint32_t adps = data[reg::addr::ADCSRA] &
            (reg::bit::ADCSRA::ADPS0 | reg::bit::ADCSRA::ADPS1 | reg::bit::ADCSRA::ADPS2);
        uint32_t prescaler = 1 << adps;
        if(prescaler <= 1)
            prescaler = 2;
        uint32_t cycles = prescaler * (13 - adc_cycle) - adc_prescaler_cycle;
        if(cycles == 0) cycles = 1;
        peripheral_queue.schedule(cycle_count + cycles, PQ_ADC);
    }
}

// Interrupt flag edges, not interrupt enable bits, select the ADC trigger.
bool atmega32u4_t::adc328p_trigger_level() const
{
    switch(data[reg::addr::ADCSRB] & (is_32u4() ? 15 : 7))
    {
    case 1: return (data[reg::addr::ACSR] & 0x10) != 0;
    case 2: return (data[reg::addr::EIFR] & 1) != 0;
    case 3: return (data[reg::addr::TIFR0] & 2) != 0;
    case 4: return (data[reg::addr::TIFR0] & 1) != 0;
    case 5: return (data[reg::addr::TIFR1] & 4) != 0;
    case 6: return (data[reg::addr::TIFR1] & 1) != 0;
    case 7: return (data[reg::addr::TIFR1] & 0x20) != 0;
    case 8: return (data[reg::addr::TIFR4] & reg::bit::TIFR4::TOV4) != 0;
    case 9: return (data[reg::addr::TIFR4] & reg::bit::TIFR4::OCF4A) != 0;
    case 10: return (data[reg::addr::TIFR4] & reg::bit::TIFR4::OCF4B) != 0;
    case 11: return (data[reg::addr::TIFR4] & reg::bit::TIFR4::OCF4D) != 0;
    default: return false;
    }
}

void atmega32u4_t::adc328p_poll_trigger()
{
    if(is_32u4() && !jumperly_adc) return;
    bool level = adc328p_trigger_level();
    if(level && !adc328p_trigger_high && (!sleep328p || sleep328p_mode <= 1) &&
       (data[reg::addr::ADCSRA] & 0xa0) == 0xa0 &&
       !(data[reg::addr::PRR0] & 1) && !adc_busy)
        adc328p_start(true);
    adc328p_trigger_high = level;
}

void atmega32u4_t::adc328p_st_adcsrb(atmega32u4_t& c, uint16_t p, uint8_t x)
{
    // 32U4 has MUX5, ADHSM and a fourth trigger select bit (Table 24-6).
    c.data[p] = x & (c.is_2560() ? 0x4f : c.is_328p() ? 0x47 : 0xef);
    // Switching the trigger source can itself generate a positive edge;
    // retain the previous selected signal level until the poll below.
    c.adc328p_poll_trigger();
}

void atmega32u4_t::adc328p_st_acsr(atmega32u4_t& c, uint16_t p, uint8_t x)
{
    const uint8_t old = c.data[p];
    // ACO is read-only, ACI is cleared by writing one. Remaining bits
    // select the source, capture routing and comparator interrupt mode.
    c.data[p] = (x & 0xcf) | (old & 0x20) | (old & ~x & 0x10);
    c.adc328p_poll_trigger();
    c.schedule_interrupt_check();
}

uint8_t atmega32u4_t::adc328p_ld_result(atmega32u4_t& c, uint16_t p)
{
    c.adc328p_locked = p == reg::addr::ADCL;
    return c.data[p];
}

void atmega32u4_t::adc328p_ignore_result_write(atmega32u4_t&, uint16_t, uint8_t) {}

void atmega32u4_t::adc328p_st_admux(atmega32u4_t& c, uint16_t p, uint8_t x)
{
    c.data[p] = c.is_328p() ? x & 0xef : x;
    uint16_t result = c.adc_result;
    if(x & 0x20) result <<= 6;
    c.data[reg::addr::ADCL] = uint8_t(result);
    c.data[reg::addr::ADCH] = uint8_t(result >> 8);
}

void atmega32u4_t::adc328p_start(bool triggered, bool continuous)
{
    if(adc_busy || (sleep328p && sleep328p_mode > 1) || !(data[reg::addr::ADCSRA] & 0x80) ||
       (data[reg::addr::PRR0] & 1)) return;
    uint32_t div = std::max(2u, 1u << (data[reg::addr::ADCSRA] & 7));
    uint64_t start = cycle_count;
    if(triggered)
    {
        adc328p_clock_origin = start;
        start += 3; // trigger synchronizer
    }
    else if(!continuous)
        start += div - (start - adc328p_clock_origin) % div;
    adc328p_admux = data[reg::addr::ADMUX];
    adc_latched_mux = uint8_t(adc_mux());
    adc328p_sampled = false;
    // 7766J Table 24-1: first 32U4 sample at 14.5 clocks (328P 13.5).
    adc328p_sample_cycle = start + (adc328p_first ? (is_32u4() ? 29 : 27) * div / 2 :
        triggered ? 2 * div : 3 * div / 2);
    adc328p_end_cycle = start + (adc328p_first ? 25 * div :
        triggered ? 27 * div / 2 : 13 * div);
    adc328p_first = false;
    adc_busy = true;
    data[reg::addr::ADCSRA] |= 0x40;
    peripheral_queue.reschedule(adc328p_sample_cycle, PQ_ADC);
}

void atmega32u4_t::adc328p_update()
{
    if(!adc_busy) return;
    if(!adc328p_sampled)
    {
        adc328p_sample = jumperly_adc ? jumperly_adc(*this,
            adc_latched_mux, adc328p_admux >> 6) : 0;
        adc328p_sample = std::min<uint16_t>(1023, adc328p_sample);
        adc328p_sampled = true;
        peripheral_queue.schedule(adc328p_end_cycle, PQ_ADC);
        return;
    }
    auto& control = data[reg::addr::ADCSRA];
    if(!adc328p_locked)
    {
        adc_result = adc328p_sample;
        uint16_t result = adc328p_sample;
        if(data[reg::addr::ADMUX] & 0x20) result <<= 6;
        data[reg::addr::ADCL] = uint8_t(result);
        data[reg::addr::ADCH] = uint8_t(result >> 8);
    }
    control |= 0x10;
    adc_busy = false;
    if((control & 0xa0) == 0xa0 && !(data[reg::addr::ADCSRB] & (is_32u4() ? 15 : 7)))
        adc328p_start(false, true);
    else control &= ~0x40;
    schedule_interrupt_check();
}

ARDENS_FORCEINLINE void atmega32u4_t::update_adc()
{
    if(!is_32u4() || jumperly_adc) { adc328p_update(); return; }
    if(!adc_busy)
        return;

    uint32_t cycles = uint32_t(cycle_count - adc_prev_cycle);
    adc_prev_cycle = cycle_count;

	uint8_t& adcsra = data[reg::addr::ADCSRA];
	uint32_t adps  = adcsra &
        (reg::bit::ADCSRA::ADPS0 | reg::bit::ADCSRA::ADPS1 | reg::bit::ADCSRA::ADPS2);
	uint32_t prescaler = 1 << adps;
	if(prescaler <= 1)
		prescaler = 2;

    uint32_t tcycles = increase_counter(adc_prescaler_cycle, cycles, prescaler);
    if(tcycles == 0)
    {
        adc_schedule();
        return;
    }

	uint32_t admux = data[reg::addr::ADMUX];
	uint32_t mux = adc_mux();

	for(uint32_t i = 0; i < tcycles; ++i)
	{
		if(++adc_cycle < 13)
			continue;
		adc_cycle = 0;

		constexpr uint8_t ADSC = reg::bit::ADCSRA::ADSC;
		adcsra &= ~ADSC;
        
        int n = 41;
        if(mux == 0x27)
        {
            // temperature sensor
            adc_result = 302;
            n = 5;
        }
        else if(mux == 0x1e)
        {
            // voltage with bandgap ref
            adc_result = 265;
        }
        else
            adc_result = 100;

        uint32_t x = adc_seed;
        for(int i = 0; i < n; ++i)
        {
            x ^= x << 13;
            x ^= x >> 7;
            x ^= x << 17;
            if(x & 2)
            {
                if(x & 1)
                    ++adc_result;
                else
                    --adc_result;
            }
        }
        adc_seed = x;

        if(jumperly_adc)
            adc_result = jumperly_adc(*this, mux, admux >> 6);
        adcsra |= 0x10; // ADIF
        schedule_interrupt_check();
        adc_busy = false;
        break;
	}

	uint32_t adc = adc_result;

	// ADLAR
	if(admux & reg::bit::ADMUX::ADLAR)
		adc <<= 6;

	uint8_t& adcl = data[reg::addr::ADCL];
	uint8_t& adch = data[reg::addr::ADCH];
	adcl = uint8_t(adc >> 0);
	adch = uint8_t(adc >> 8);

    adc_schedule();
}

}
