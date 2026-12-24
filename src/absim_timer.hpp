#include "absim.hpp"

namespace absim
{

static constexpr uint32_t SYNC_PRESCALER_PERIOD = 1024;

void atmega32u4_t::st_handler_timsk(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    cpu.data[ptr] = x;
    cpu.schedule_interrupt_check();
}

ARDENS_FORCEINLINE static uint32_t word(atmega32u4_t const& cpu, uint32_t addr)
{
    uint32_t lo = cpu.data[addr + 0];
    uint32_t hi = cpu.data[addr + 1];
    return lo | (hi << 8);
}

ARDENS_FORCEINLINE static void set_word(atmega32u4_t& cpu, uint32_t addr, uint32_t x)
{
    cpu.data[addr + 0] = uint8_t(x >> 0);
    cpu.data[addr + 1] = uint8_t(x >> 8);
}

ARDENS_FORCEINLINE static uint32_t get_sync_divider(uint32_t cs)
{
    assert((cs & ~7) == 0);
    static constexpr uint32_t DIVIDERS[8] =
    {
        0, 1, 8, 64, 256, 1024, 0, 0,
    };
    return DIVIDERS[cs];
}

ARDENS_FORCEINLINE static uint64_t min_nonzero64(uint64_t a, uint64_t b)
{
    if(b == 0) return a;
    return std::min(a, b);
}

ARDENS_FORCEINLINE static uint32_t min_nonzero(uint32_t a, uint32_t top, int32_t b)
{
    if(b <= 0) return std::min(a, top);
    return std::min(a, (uint32_t)b);
}

ARDENS_FORCEINLINE static bool sync_tsm(atmega32u4_t const& cpu)
{
    return (cpu.data[reg::addr::GTCCR] & reg::bit::GTCCR::TSM) != 0;
}

ARDENS_FORCEINLINE static bool timer328p_clk_io_running(atmega32u4_t const& cpu)
{
    // Both AVR profiles keep clkI/O active only in Idle sleep.
    return !cpu.sleep328p || cpu.sleep328p_mode == 0;
}

ARDENS_FORCEINLINE static bool timer328p_timer2_clock_running(atmega32u4_t const& cpu)
{
    // Datasheet 9.6: in Power-save and Extended Standby the synchronous
    // clock may continue for Timer2 alone. TOSC is not wired on these boards.
    return timer328p_clk_io_running(cpu) ||
        (cpu.sleep328p_mode == 3 || cpu.sleep328p_mode == 7);
}

ARDENS_FORCEINLINE static void set_timer_flags(
    atmega32u4_t& cpu, uint32_t tifr_addr, uint8_t flags)
{
    if(flags == 0)
        return;
    cpu.data[tifr_addr] |= flags;
    cpu.schedule_interrupt_check();
}

ARDENS_FORCEINLINE static uint64_t ticks_from_sync_cycles(
    uint32_t prescaler_phase, uint64_t cycles, uint32_t divider)
{
    if(divider == 0)
        return 0;
    if(divider == 1)
        return cycles;
    return ((prescaler_phase % divider) + cycles) / divider;
}

ARDENS_FORCEINLINE static uint64_t cycles_until_sync_ticks(
    uint32_t prescaler_phase, uint32_t divider, uint64_t ticks)
{
    if(ticks == 0 || divider == 0)
        return UINT64_MAX;
    if(divider == 1)
        return ticks;
    uint64_t first = divider - (prescaler_phase % divider);
    return first + (ticks - 1) * divider;
}

ARDENS_FORCEINLINE static void process_wgm8(
    uint32_t wgm, uint32_t& top, uint32_t& tov, uint32_t ocr)
{
    top = 0xff;
    tov = 0xff;
    
    switch(wgm)
    {
    case 0x0: // normal
        break;
    case 0x1: // PWM, phase correct
        tov = 0x00;
        break;
    case 0x2: // CTC
        top = ocr;
        break;
    case 0x3: // fast PWM
        break;
    case 0x5: // PWM, phase correct
        tov = 0x00;
        top = ocr;
        break;
    case 0x7: // fast PWM
        top = ocr;
        break;
    default:
        break;
    }

    if((wgm & 1) == 1)
        top = std::max<uint32_t>(3, top);
}

template<bool Second = false>
ARDENS_FORCEINLINE static uint32_t timer0_wgm(atmega32u4_t const& cpu)
{
    uint32_t tccr0a = cpu.data[(Second ? reg::addr::TCCR2A : reg::addr::TCCR0A)];
    uint32_t tccr0b = cpu.data[(Second ? reg::addr::TCCR2B : reg::addr::TCCR0B)];
    return (tccr0a & 0x3) | ((tccr0b >> 1) & 0x4);
}

template<bool Second = false>
ARDENS_FORCEINLINE static bool timer0_powered(atmega32u4_t const& cpu)
{
    return (cpu.data[reg::addr::PRR0] & (Second ? 0x40 : reg::bit::PRR0::PRTIM0)) == 0;
}

template<bool Second = false>
ARDENS_FORCEINLINE static bool timer0_running(atmega32u4_t const& cpu)
{
    // AS2=1 selects the external 32.768-kHz TOSC1/TOSC2 clock on ATmega328P.
    // Original UNO/Nano circuit manifests do not expose that oscillator's pads;
    // deliberately stop instead of inventing a synchronous 16-MHz Timer2 clock.
    return timer0_powered<Second>(cpu) &&
        (Second ? timer328p_timer2_clock_running(cpu) : timer328p_clk_io_running(cpu)) &&
        !sync_tsm(cpu) &&
        (!Second || !(cpu.data[reg::addr::ASSR] & 0x20)) &&
        (Second ? cpu.timer2 : cpu.timer0).divider != 0;
}

template<bool Second = false>
static void timer0_refresh_config(atmega32u4_t& cpu, bool force_active)
{
    // Power reduction must not transfer a pending PWM buffer to the active OCR.
    if(cpu.is_2560() && !timer0_powered<Second>(cpu)) return;
    auto& timer = (Second ? cpu.timer2 : cpu.timer0);
    uint32_t old_divider = timer.divider;
    uint32_t cs = cpu.data[(Second ? reg::addr::TCCR2B : reg::addr::TCCR0B)] & 0x7;
    uint32_t wgm = timer0_wgm<Second>(cpu);
    uint32_t wgm_mask = 1u << wgm;

    static constexpr uint32_t DIVIDERS2[] = {0, 1, 8, 32, 64, 128, 256, 1024};
    timer.divider = Second ? DIVIDERS2[cs] : get_sync_divider(cs);
    timer.ocrNa_buffer = cpu.data[(Second ? reg::addr::OCR2A : reg::addr::OCR0A)];
    timer.ocrNb_buffer = cpu.data[(Second ? reg::addr::OCR2B : reg::addr::OCR0B)];
    timer.update_ocrN_at_top = (wgm_mask & 0xaa) != 0;
    timer.phase_correct = (wgm_mask & 0x22) != 0;
    timer.fast_pwm = (wgm_mask & 0x88) != 0;

    bool immediate = (wgm_mask & 0x55) != 0;
    bool stopped = !timer0_powered<Second>(cpu) || timer.divider == 0;
    if(force_active || old_divider == 0 || stopped || immediate)
    {
        timer.ocrNa = timer.ocrNa_buffer;
        timer.ocrNb = timer.ocrNb_buffer;
    }

    if(timer.update_ocrN_at_top && timer.tcnt == timer.top)
    {
        timer.ocrNa = timer.ocrNa_buffer;
        timer.ocrNb = timer.ocrNb_buffer;
    }

    process_wgm8(wgm, timer.top, timer.tov, timer.ocrNa);
    if(!timer.phase_correct)
        timer.count_down = false;
}

ARDENS_FORCEINLINE static void toggle_pinb7(atmega32u4_t& cpu)
{
    if(!(cpu.data[reg::addr::DDRB] & reg::bit::DDRB::DDB7)) return;
    cpu.data[reg::addr::PINB] ^= reg::bit::PINB::PINB7;
}

ARDENS_FORCEINLINE static void clear_pinb7(atmega32u4_t& cpu)
{
    if(!(cpu.data[reg::addr::DDRB] & reg::bit::DDRB::DDB7)) return;
    cpu.data[reg::addr::PINB] &= ~reg::bit::PINB::PINB7;
}

ARDENS_FORCEINLINE static void set_pinb7(atmega32u4_t& cpu)
{
    if(!(cpu.data[reg::addr::DDRB] & reg::bit::DDRB::DDB7)) return;
    cpu.data[reg::addr::PINB] |= reg::bit::PINB::PINB7;
}

ARDENS_FORCEINLINE static void apply_compare_latch(bool& latch, unsigned com)
{
    if(com == 1) latch = !latch;
    if(com == 2) latch = false;
    if(com == 3) latch = true;
}

ARDENS_FORCEINLINE static void pwm_compare_latch(bool& latch, unsigned com, bool down)
{
    // Non-inverting: clear on compare while counting up, set counting down.
    // Inverting: the inverse. Fast PWM counts up only.
    if(com == 2) latch = down;
    if(com == 3) latch = !down;
}

ARDENS_FORCEINLINE static void pwm_bottom_latch(bool& latch, unsigned com)
{
    if(com == 2) latch = true;
    if(com == 3) latch = false;
}

template<bool Second = false>
ARDENS_FORCEINLINE static void timer0_force_oc0b(atmega32u4_t& cpu)
{
    auto& t = Second ? cpu.timer2 : cpu.timer0;
    if(!t.phase_correct && !t.fast_pwm)
        apply_compare_latch(t.ocB, (cpu.data[Second ? reg::addr::TCCR2A : reg::addr::TCCR0A] >> 4) & 3);
}

template<bool Second = false>
ARDENS_FORCEINLINE static void timer0_apply_oc0a(atmega32u4_t& cpu)
{
    auto& t = Second ? cpu.timer2 : cpu.timer0;
    unsigned com = (cpu.data[Second ? reg::addr::TCCR2A : reg::addr::TCCR0A] >> 6) & 3;
    if(!t.phase_correct && !t.fast_pwm)
    {
        apply_compare_latch(t.ocA, com);
    }
    // The A pin may toggle with OCRnA as TOP in PWM modes 5 and 7.
    else if((timer0_wgm<Second>(cpu) == 5 || timer0_wgm<Second>(cpu) == 7) && com == 1)
        t.ocA = !t.ocA;
}

template<bool Second = false>
ARDENS_FORCEINLINE static void timer0_tick_compare_blocked(
    atmega32u4_t& cpu, uint8_t& tifr)
{
    auto& timer = (Second ? cpu.timer2 : cpu.timer0);
    uint32_t tcnt = timer.tcnt;

    if(timer.count_down)
    {
        if(tcnt != 0)
            --tcnt;
        if(tcnt == 0)
            tifr |= reg::bit::TIFR0::TOV0, timer.count_down = false;
    }
    else if(tcnt > timer.top)
    {
        tcnt = (tcnt + 1) & 0xff;
        if(timer.top == 0xff && tcnt == 0)
            tifr |= reg::bit::TIFR0::TOV0;
    }
    else
    {
        ++tcnt;
        if(tcnt == timer.top + 1)
        {
            if(timer.phase_correct)
                timer.count_down = true, tcnt -= 2;
            else
            {
                if(timer.top == 0xff || timer.fast_pwm)
                    tifr |= reg::bit::TIFR0::TOV0;
                tcnt = 0;
            }
        }
    }

    timer.tcnt = tcnt & 0xff;
}

template<bool Second = false>
static void timer0_advance_ticks(atmega32u4_t& cpu, uint64_t ticks)
{
    auto& timer = (Second ? cpu.timer2 : cpu.timer0);
    uint8_t tifr = 0;

    if(timer.compare_block_next_tick && ticks != 0)
    {
        timer0_tick_compare_blocked<Second>(cpu, tifr);
        timer.compare_block_next_tick = false;
        --ticks;
    }

    uint32_t tcnt = timer.tcnt;
    bool count_down = timer.count_down;
    uint32_t ocrNa = timer.ocrNa;
    uint32_t ocrNb = timer.ocrNb;
    uint32_t top = timer.top;

    while(ticks > 0)
    {
        if(count_down)
        {
            uint32_t stop = 0;
            if(ocrNa < tcnt) stop = std::max(stop, ocrNa);
            if(ocrNb < tcnt) stop = std::max(stop, ocrNb);
            uint64_t t = tcnt - stop;
            t = std::min(t, ticks);
            ticks -= t;
            tcnt -= uint32_t(t);
            if(tcnt == 0)
                tifr |= reg::bit::TIFR0::TOV0, count_down = false;
        }
        else if(tcnt > top)
        {
            uint64_t t = 256;
            t = std::min(t, ticks);
            ticks -= t;
            tcnt += uint32_t(t);
            tcnt &= 0xff;
            if(top == 0xff)
                tifr |= reg::bit::TIFR0::TOV0;
        }
        else
        {
            uint32_t stop = top + 1;
            if(ocrNa > tcnt) stop = std::min(stop, ocrNa);
            if(ocrNb > tcnt) stop = std::min(stop, ocrNb);
            uint64_t t = stop - tcnt;
            t = std::min(t, ticks);
            ticks -= t;
            tcnt += uint32_t(t);
            if(tcnt == top + 1)
            {
                if(timer.phase_correct)
                    count_down = true, tcnt -= 2;
                else
                {
                    if(top == 0xff || timer.fast_pwm)
                        tifr |= reg::bit::TIFR0::TOV0;
                    tcnt = 0;
                }
                // Latch the compare buffers at the PWM cycle boundary.
                if(timer.update_ocrN_at_top)
                {
                    timer.ocrNa = ocrNa = timer.ocrNa_buffer;
                    timer.ocrNb = ocrNb = timer.ocrNb_buffer;
                    process_wgm8(timer0_wgm<Second>(cpu), timer.top, timer.tov, ocrNa);
                    top = timer.top;
                }
            }
        }
        if(tcnt == ocrNa)
        {
            timer0_apply_oc0a<Second>(cpu);
            tifr |= reg::bit::TIFR0::OCF0A;
            if((timer.fast_pwm || timer.phase_correct) &&
               (!timer.fast_pwm || ocrNa != top))
                pwm_compare_latch(timer.ocA,
                    (cpu.data[Second ? reg::addr::TCCR2A : reg::addr::TCCR0A] >> 6) & 3,
                    count_down);
        }
        if(tcnt == ocrNb)
        {
            tifr |= reg::bit::TIFR0::OCF0B;
            if(!timer.phase_correct && !timer.fast_pwm)
            {
                unsigned com = (cpu.data[Second ? reg::addr::TCCR2A : reg::addr::TCCR0A] >> 4) & 3;
                if(com == 1) timer.ocB = !timer.ocB;
                if(com == 2) timer.ocB = false;
                if(com == 3) timer.ocB = true;
            }
            else if((timer.fast_pwm || timer.phase_correct) &&
                    (!timer.fast_pwm || ocrNb != top))
                pwm_compare_latch(timer.ocB,
                    (cpu.data[Second ? reg::addr::TCCR2A : reg::addr::TCCR0A] >> 4) & 3,
                    count_down);
        }
        if(timer.fast_pwm && tcnt == 0)
        {
            uint8_t com = cpu.data[Second ? reg::addr::TCCR2A : reg::addr::TCCR0A];
            pwm_bottom_latch(timer.ocA, (com >> 6) & 3);
            pwm_bottom_latch(timer.ocB, (com >> 4) & 3);
        }
        // Fast-PWM OCR=0 is a one-timer-clock pulse, not a continuous HIGH.
        if(timer.fast_pwm && tcnt == 1)
        {
            uint8_t com = cpu.data[Second ? reg::addr::TCCR2A : reg::addr::TCCR0A];
            if(ocrNa == 0) pwm_compare_latch(timer.ocA, (com >> 6) & 3, false);
            if(ocrNb == 0) pwm_compare_latch(timer.ocB, (com >> 4) & 3, false);
        }
    }

    timer.tcnt = tcnt & 0xff;
    timer.count_down = count_down;
    cpu.data[(Second ? reg::addr::TCNT2 : reg::addr::TCNT0)] = uint8_t(timer.tcnt);
    set_timer_flags(cpu, (Second ? reg::addr::TIFR2 : reg::addr::TIFR0), tifr);
}

template<bool Second = false>
static uint64_t timer0_next_ticks(atmega32u4_t const& cpu)
{
    auto const& timer = (Second ? cpu.timer2 : cpu.timer0);
    if(!timer0_running<Second>(cpu))
        return UINT64_MAX;
    if(timer.compare_block_next_tick)
        return 1;

    uint32_t update_tcycles = UINT32_MAX;
    if(timer.count_down)
    {
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tcnt);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tcnt - timer.ocrNa);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tcnt - timer.ocrNb);
    }
    else
    {
        if(timer.phase_correct)
            update_tcycles = min_nonzero(update_tcycles, timer.top, timer.top - timer.tcnt);
        else
            update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tov - timer.tcnt + 1);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.ocrNa - timer.tcnt);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.ocrNb - timer.tcnt);
        if(timer.tcnt == timer.top && timer.top != 0)
            update_tcycles = 1;
    }
    if(update_tcycles == UINT32_MAX)
    {
        update_tcycles = std::max<uint32_t>(1, timer.top);
        if(timer.phase_correct)
            update_tcycles *= 2;
    }
    return std::max<uint32_t>(1, update_tcycles);
}

ARDENS_FORCEINLINE static void process_wgm16(
    uint32_t wgm, uint32_t& top, uint32_t& tov, uint32_t ocr, uint32_t icr)
{
    uint32_t ttop = 0xffff;
    uint32_t ttov = 0xffff;

    switch(wgm)
    {
    case 0x0: break;                    // normal
    case 0x1: ttop = 0x00ff; ttov = 0; break;
    case 0x2: ttop = 0x01ff; ttov = 0; break;
    case 0x3: ttop = 0x03ff; ttov = 0; break;
    case 0x4: ttop = ocr; break;        // CTC OCRnA
    case 0x5: ttop = 0x00ff; break;
    case 0x6: ttop = 0x01ff; break;
    case 0x7: ttop = 0x03ff; break;
    case 0x8: ttop = icr; ttov = 0; break;
    case 0x9: ttop = ocr; ttov = 0; break;
    case 0xa: ttop = icr; ttov = 0; break;
    case 0xb: ttop = ocr; ttov = 0; break;
    case 0xc: ttop = icr; break;        // CTC ICRn
    case 0xd: break;                    // reserved
    case 0xe: ttop = icr; break;
    case 0xf: ttop = std::max<uint32_t>(3, ocr); break;
    default: break;
    }

    top = ttop;
    tov = ttov;
}

ARDENS_FORCEINLINE static bool timer16_powered(
    atmega32u4_t const& cpu, atmega32u4_t::timer16_t const& timer)
{
    return (cpu.data[timer.prr_addr] & timer.prr_mask) == 0;
}

ARDENS_FORCEINLINE static bool timer16_running(
    atmega32u4_t const& cpu, atmega32u4_t::timer16_t const& timer)
{
    return timer16_powered(cpu, timer) && timer328p_clk_io_running(cpu) &&
        !sync_tsm(cpu) && timer.divider != 0;
}

static void timer16_refresh_config(
    atmega32u4_t& cpu, atmega32u4_t::timer16_t& timer, bool force_active)
{
    if(cpu.is_2560() && !timer16_powered(cpu, timer)) return;
    uint32_t old_divider = timer.divider;
    uint32_t addr = timer.base_addr;
    uint32_t tccrNa = cpu.data[addr + 0x0];
    uint32_t tccrNb = cpu.data[addr + 0x1];
    uint32_t wgm = (tccrNa & 0x3) | ((tccrNb >> 1) & 0xc);
    uint32_t wgm_mask = 1u << wgm;

    timer.divider = get_sync_divider(tccrNb & 0x7);
    timer.ocrNa_buffer = word(cpu, addr + 0x8);
    timer.ocrNb_buffer = word(cpu, addr + 0xa);
    timer.ocrNc_buffer = word(cpu, addr + 0xc);
    timer.icrN = word(cpu, addr + 0x6);
    // Both chips latch PWM compare buffers at the same counter boundary.
    // 32U4 7766J Fig. 14-12/13: in Fast PWM, "Update at TOP" means
    // the clock edge leaving TOP for BOTTOM, not the clock entering TOP.
    // Phase/frequency correct PWM updates at BOTTOM; phase correct at TOP.
    timer.update_ocrN_at_bottom =
        wgm == 5 || wgm == 6 || wgm == 7 || wgm == 8 ||
        wgm == 9 || wgm == 14 || wgm == 15;
    timer.update_ocrN_at_top =
        wgm == 1 || wgm == 2 || wgm == 3 || wgm == 10 || wgm == 11;
    timer.fast_pwm = (wgm_mask & 0xc0e0) != 0;
    timer.top_source_icr = (wgm_mask & 0x4500) != 0;
    timer.phase_correct = (wgm_mask & 0x0f0e) != 0;
    timer.com3a = tccrNa >> 6;

    bool immediate = (wgm_mask & 0x1011) != 0;
    bool stopped = !timer16_powered(cpu, timer) || timer.divider == 0;
    if(force_active || old_divider == 0 || stopped || immediate)
    {
        timer.ocrNa = timer.ocrNa_buffer;
        timer.ocrNb = timer.ocrNb_buffer;
        timer.ocrNc = timer.ocrNc_buffer;
    }

    // Buffered OCR values are transferred by timer16_advance_ticks at the
    // actual counter boundary. TCNTn may remain at BOTTOM/TOP for many CPU
    // cycles with a prescaler: an unrelated register write is not a timer tick.
    // Keep the immediate transfer above for stopped/start and non-PWM modes.

    process_wgm16(wgm, timer.top, timer.tov, timer.ocrNa, timer.icrN);
    if(!timer.phase_correct)
        timer.count_down = false;
}

ARDENS_FORCEINLINE static void toggle_portc6(atmega32u4_t& cpu)
{
    if(!(cpu.data[reg::addr::DDRC] & reg::bit::DDRC::DDC6)) return;
    cpu.update_sound();
    cpu.data[reg::addr::PINC] ^= reg::bit::PINC::PINC6;
}

ARDENS_FORCEINLINE static void clear_portc6(atmega32u4_t& cpu)
{
    if(!(cpu.data[reg::addr::DDRC] & reg::bit::DDRC::DDC6)) return;
    cpu.update_sound();
    cpu.data[reg::addr::PINC] &= ~reg::bit::PINC::PINC6;
}

ARDENS_FORCEINLINE static void set_portc6(atmega32u4_t& cpu)
{
    if(!(cpu.data[reg::addr::DDRC] & reg::bit::DDRC::DDC6)) return;
    cpu.update_sound();
    cpu.data[reg::addr::PINC] |= reg::bit::PINC::PINC6;
}

static void timer16_tick_compare_blocked(
    atmega32u4_t& cpu,
    atmega32u4_t::timer16_t& timer,
    uint8_t& tifr)
{
    uint32_t tcnt = timer.tcnt;

    if(timer.count_down)
    {
        if(tcnt != 0)
            --tcnt;
        if(tcnt == 0)
            tifr |= reg::bit::TIFR1::TOV1, timer.count_down = false;
    }
    else if(tcnt == timer.top)
    {
        if(timer.phase_correct)
        {
            timer.count_down = true;
            if(tcnt != 0)
                --tcnt;
            if(timer.top_source_icr)
                tifr |= reg::bit::TIFR1::ICF1;
        }
        else
        {
            if(timer.fast_pwm)
            {
                tifr |= reg::bit::TIFR1::TOV1;
                if(timer.top_source_icr)
                    tifr |= reg::bit::TIFR1::ICF1;
            }
            else if(timer.top == 0xffff)
                tifr |= reg::bit::TIFR1::TOV1;
            tcnt = 0;
        }
    }
    else if(tcnt > timer.top)
    {
        tcnt = (tcnt + 1) & 0xffff;
        if(timer.top == 0xffff && tcnt == 0)
            tifr |= reg::bit::TIFR1::TOV1;
    }
    else
    {
        ++tcnt;
    }

    timer.tcnt = tcnt & 0xffff;
}

static void timer16_advance_ticks(
    atmega32u4_t& cpu, atmega32u4_t::timer16_t& timer, uint64_t ticks)
{
    uint8_t tifr = timer.delayed_tifr_flags;
    timer.delayed_tifr_flags = 0;

    if(timer.compare_block_next_tick && ticks != 0)
    {
        timer16_tick_compare_blocked(cpu, timer, tifr);
        timer.compare_block_next_tick = false;
        --ticks;
    }

    uint32_t tcnt = timer.tcnt;
    bool count_down = timer.count_down;
    uint32_t ocrNa = timer.ocrNa;
    uint32_t ocrNb = timer.ocrNb;
    uint32_t ocrNc = timer.ocrNc;
    uint32_t top = timer.top;

    while(ticks > 0)
    {
        bool reached_phase_bottom = false;
        if(count_down)
        {
            uint32_t stop = 0;
            if(ocrNa < tcnt) stop = std::max(stop, ocrNa);
            if(ocrNb < tcnt) stop = std::max(stop, ocrNb);
            if(ocrNc < tcnt) stop = std::max(stop, ocrNc);
            uint64_t t = tcnt - stop;
            t = std::min(t, ticks);
            ticks -= t;
            tcnt -= uint32_t(t);
            if(tcnt == 0)
            {
                reached_phase_bottom = timer.phase_correct;
                if(!reached_phase_bottom)
                    tifr |= reg::bit::TIFR1::TOV1;
                count_down = false;
            }
        }
        else if(tcnt == top)
        {
            if(timer.phase_correct)
            {
                count_down = true;
                --tcnt;
                if(timer.top_source_icr)
                    tifr |= reg::bit::TIFR1::ICF1;
            }
            else
            {
                if(timer.fast_pwm)
                {
                    tifr |= reg::bit::TIFR1::TOV1;
                    if(timer.top_source_icr)
                        tifr |= reg::bit::TIFR1::ICF1;
                }
                else if(top == 0xffff)
                    tifr |= reg::bit::TIFR1::TOV1;
                tcnt = 0;
            }
            ticks -= 1;
            if(timer.update_ocrN_at_top)
            {
                timer.ocrNa = timer.ocrNa_buffer;
                timer.ocrNb = timer.ocrNb_buffer;
                timer.ocrNc = timer.ocrNc_buffer;
                process_wgm16(
                    (cpu.data[timer.base_addr] & 0x3) |
                    ((cpu.data[timer.base_addr + 1] >> 1) & 0xc),
                    timer.top, timer.tov, timer.ocrNa, timer.icrN);
                top = timer.top;
                ocrNa = timer.ocrNa;
                ocrNb = timer.ocrNb;
                ocrNc = timer.ocrNc;
            }
        }
        else if(tcnt > top)
        {
            uint64_t t = 256;
            t = std::min(t, ticks);
            ticks -= t;
            tcnt += uint32_t(t);
            tcnt &= 0xffff;
            if(top == 0xffff)
                tifr |= reg::bit::TIFR1::TOV1;
        }
        else
        {
            uint32_t stop = top;
            if(ocrNa > tcnt) stop = std::min(stop, ocrNa);
            if(ocrNb > tcnt) stop = std::min(stop, ocrNb);
            if(ocrNc > tcnt) stop = std::min(stop, ocrNc);
            uint64_t t = stop - tcnt;
            t = std::min(t, ticks);
            ticks -= t;
            tcnt += uint32_t(t);
        }

        uint8_t compare_flags = 0;
        if(!timer.phase_correct && !timer.fast_pwm)
        {
            if(tcnt == ocrNa) apply_compare_latch(timer.ocA, cpu.data[timer.base_addr] >> 6);
            if(tcnt == ocrNb) apply_compare_latch(timer.ocB, (cpu.data[timer.base_addr] >> 4) & 3);
            if(!cpu.is_328p() && tcnt == ocrNc)
                apply_compare_latch(timer.ocC, (cpu.data[timer.base_addr] >> 2) & 3);
        }
        else if(tcnt == ocrNa &&
                (cpu.data[timer.base_addr] & 0xc0) == 0x40)
        {
            uint32_t wgm = (cpu.data[timer.base_addr] & 3) |
                ((cpu.data[timer.base_addr + 1] >> 1) & 0xc);
            if((timer.fast_pwm && (wgm == 14 || wgm == 15)) ||
               (timer.phase_correct && (wgm == 9 || wgm == 11)))
                timer.ocA = !timer.ocA;
        }
        if(timer.fast_pwm || timer.phase_correct)
        {
            uint8_t com = cpu.data[timer.base_addr];
            if(tcnt == ocrNa && (!timer.fast_pwm || ocrNa != top))
                pwm_compare_latch(timer.ocA, (com >> 6) & 3, count_down);
            if(tcnt == ocrNb && (!timer.fast_pwm || ocrNb != top))
                pwm_compare_latch(timer.ocB, (com >> 4) & 3, count_down);
            if(!cpu.is_328p() && tcnt == ocrNc && (!timer.fast_pwm || ocrNc != top))
                pwm_compare_latch(timer.ocC, (com >> 2) & 3, count_down);
            if(timer.fast_pwm && tcnt == 0)
            {
                pwm_bottom_latch(timer.ocA, (com >> 6) & 3);
                pwm_bottom_latch(timer.ocB, (com >> 4) & 3);
                if(!cpu.is_328p()) pwm_bottom_latch(timer.ocC, (com >> 2) & 3);
            }
            if(timer.fast_pwm && tcnt == 1)
            {
                if(ocrNa == 0) pwm_compare_latch(timer.ocA, (com >> 6) & 3, false);
                if(ocrNb == 0) pwm_compare_latch(timer.ocB, (com >> 4) & 3, false);
                if(!cpu.is_328p() && ocrNc == 0)
                    pwm_compare_latch(timer.ocC, (com >> 2) & 3, false);
            }
        }
        if(tcnt == ocrNa) compare_flags |= reg::bit::TIFR1::OCF1A;
        if(tcnt == ocrNb) compare_flags |= reg::bit::TIFR1::OCF1B;
        if(!cpu.is_328p() && tcnt == ocrNc) compare_flags |= reg::bit::TIFR1::OCF1C;
        if(reached_phase_bottom)
            timer.delayed_tifr_flags |= compare_flags | reg::bit::TIFR1::TOV1;
        else
            tifr |= compare_flags;
        // The three OCRn channels latch their buffered values at BOTTOM.
        if(timer.update_ocrN_at_bottom && tcnt == 0)
        {
            timer.ocrNa = ocrNa = timer.ocrNa_buffer;
            timer.ocrNb = ocrNb = timer.ocrNb_buffer;
            if(!cpu.is_328p()) timer.ocrNc = ocrNc = timer.ocrNc_buffer;
            process_wgm16((cpu.data[timer.base_addr] & 3) |
                ((cpu.data[timer.base_addr + 1] >> 1) & 0xc),
                timer.top, timer.tov, ocrNa, timer.icrN);
            top = timer.top;
        }
    }

    timer.tcnt = tcnt & 0xffff;
    timer.count_down = count_down;
    set_word(cpu, timer.base_addr + 0x4, timer.tcnt);
    set_timer_flags(cpu, timer.tifrN_addr, tifr);
}

static uint64_t timer16_next_ticks(
    atmega32u4_t const& cpu, atmega32u4_t::timer16_t const& timer)
{
    if(!timer16_running(cpu, timer))
        return UINT64_MAX;
    if(timer.compare_block_next_tick)
        return 1;

    uint32_t update_tcycles = UINT32_MAX;
    if(timer.count_down)
    {
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tcnt);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tcnt - timer.ocrNa);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tcnt - timer.ocrNb);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tcnt - timer.ocrNc);
    }
    else
    {
        if(timer.phase_correct)
            update_tcycles = min_nonzero(update_tcycles, timer.top, timer.top - timer.tcnt);
        else
            update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tov - timer.tcnt + 1);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.ocrNa - timer.tcnt);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.ocrNb - timer.tcnt);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.ocrNc - timer.tcnt);
        if(timer.tcnt == timer.top && timer.top != 0)
            update_tcycles = 1;
    }
    if(update_tcycles == UINT32_MAX)
    {
        update_tcycles = std::max<uint32_t>(1, timer.top);
        if(timer.phase_correct)
            update_tcycles *= 2;
    }
    return std::max<uint32_t>(1, update_tcycles);
}

static void sync_refresh_configs(atmega32u4_t& cpu, bool force_active)
{
    timer0_refresh_config(cpu, force_active);
    timer16_refresh_config(cpu, cpu.timer1, force_active);
    if(!cpu.is_32u4()) timer0_refresh_config<true>(cpu, force_active);
    if(!cpu.is_328p()) timer16_refresh_config(cpu, cpu.timer3, force_active);
    if(cpu.is_2560())
    {
        timer16_refresh_config(cpu, cpu.timer4mega, force_active);
        timer16_refresh_config(cpu, cpu.timer5, force_active);
    }
}

static void sync_reschedule(atmega32u4_t& cpu)
{
    uint64_t next = UINT64_MAX;
    uint32_t phase = cpu.timer_sync.prescaler_cycle;

    uint64_t ticks0 = timer0_next_ticks(cpu);
    cpu.timer0.next_update_cycle = UINT64_MAX;
    if(ticks0 != UINT64_MAX)
    {
        uint64_t cycles = cycles_until_sync_ticks(phase, cpu.timer0.divider, ticks0);
        cpu.timer0.next_update_cycle = cpu.timer_sync.prev_update_cycle + cycles;
        next = std::min(next, cpu.timer0.next_update_cycle);
    }

    uint64_t ticks1 = timer16_next_ticks(cpu, cpu.timer1);
    cpu.timer1.next_update_cycle = UINT64_MAX;
    if(ticks1 != UINT64_MAX)
    {
        uint64_t cycles = cycles_until_sync_ticks(phase, cpu.timer1.divider, ticks1);
        cpu.timer1.next_update_cycle = cpu.timer_sync.prev_update_cycle + cycles;
        next = std::min(next, cpu.timer1.next_update_cycle);
    }

    uint64_t ticks3 = cpu.is_328p() ? UINT64_MAX : timer16_next_ticks(cpu, cpu.timer3);
    cpu.timer3.next_update_cycle = UINT64_MAX;
    if(ticks3 != UINT64_MAX)
    {
        uint64_t cycles = cycles_until_sync_ticks(phase, cpu.timer3.divider, ticks3);
        cpu.timer3.next_update_cycle = cpu.timer_sync.prev_update_cycle + cycles;
        next = std::min(next, cpu.timer3.next_update_cycle);
    }

    if(cpu.is_2560())
    {
        for(auto* timer : {&cpu.timer4mega, &cpu.timer5})
        {
            uint64_t ticks = timer16_next_ticks(cpu, *timer);
            timer->next_update_cycle = UINT64_MAX;
            if(ticks != UINT64_MAX)
            {
                timer->next_update_cycle = cpu.timer_sync.prev_update_cycle +
                    cycles_until_sync_ticks(phase, timer->divider, ticks);
                next = std::min(next, timer->next_update_cycle);
            }
        }
    }
    if(!cpu.is_32u4())
    {
        uint64_t ticks2 = timer0_next_ticks<true>(cpu);
        cpu.timer2.next_update_cycle = UINT64_MAX;
        if(ticks2 != UINT64_MAX)
        {
            uint64_t cycles = cycles_until_sync_ticks(cpu.timer2_prescaler_cycle, cpu.timer2.divider, ticks2);
            cpu.timer2.next_update_cycle = cpu.timer_sync.prev_update_cycle + cycles;
            next = std::min(next, cpu.timer2.next_update_cycle);
        }
    }
    cpu.timer_sync.next_update_cycle = next;
    cpu.peripheral_queue.reschedule(next, PQ_TIMER_SYNC);
}

static void sync_advance_to(atmega32u4_t& cpu, uint64_t target_cycle)
{
    if(target_cycle <= cpu.timer_sync.prev_update_cycle)
        return;

    uint64_t cycles = target_cycle - cpu.timer_sync.prev_update_cycle;
    uint32_t phase = cpu.timer_sync.prescaler_cycle;

    bool any_running =
        timer0_running(cpu) ||
        timer16_running(cpu, cpu.timer1) ||
        (!cpu.is_328p() && timer16_running(cpu, cpu.timer3)) ||
        (cpu.is_2560() && (timer16_running(cpu, cpu.timer4mega) || timer16_running(cpu, cpu.timer5)));

    if(!sync_tsm(cpu) && any_running)
    {
        if(timer0_running(cpu))
            timer0_advance_ticks(
                cpu, ticks_from_sync_cycles(phase, cycles, cpu.timer0.divider));
        if(timer16_running(cpu, cpu.timer1))
            timer16_advance_ticks(
                cpu, cpu.timer1,
                ticks_from_sync_cycles(phase, cycles, cpu.timer1.divider));
        if(!cpu.is_328p() && timer16_running(cpu, cpu.timer3))
            timer16_advance_ticks(
                cpu, cpu.timer3,
                ticks_from_sync_cycles(phase, cycles, cpu.timer3.divider));
        if(cpu.is_2560())
            for(auto* timer : {&cpu.timer4mega, &cpu.timer5})
                if(timer16_running(cpu, *timer))
                    timer16_advance_ticks(cpu, *timer, ticks_from_sync_cycles(phase, cycles, timer->divider));

        cpu.timer_sync.prescaler_cycle =
            uint32_t((phase + cycles) % SYNC_PRESCALER_PERIOD);
    }
    else if(sync_tsm(cpu))
    {
        cpu.timer_sync.prescaler_cycle = 0;
    }

    if(!cpu.is_32u4())
    {
        if(timer0_running<true>(cpu))
            timer0_advance_ticks<true>(cpu, ticks_from_sync_cycles(cpu.timer2_prescaler_cycle, cycles, cpu.timer2.divider));
        if(sync_tsm(cpu)) cpu.timer2_prescaler_cycle = 0;
        else if(timer328p_timer2_clock_running(cpu) && !(cpu.data[reg::addr::ASSR] & 0x20))
            cpu.timer2_prescaler_cycle = uint32_t((cpu.timer2_prescaler_cycle + cycles) % SYNC_PRESCALER_PERIOD);
    }
    cpu.timer_sync.prev_update_cycle = target_cycle;
}

void atmega32u4_t::timer_external_clock_edge(
    unsigned timer_number, bool rising, uint64_t sample_cycle, bool clock_running)
{
    if(!clock_running || sync_tsm(*this)) return;
    if(sample_cycle == UINT64_MAX) sample_cycle = cycle_count;
    // CSn=6 samples the falling Tn edge, CSn=7 the rising edge.
    // The host provides those synchronized digital edge transitions at its MCU boundary.
    timer16_t* timer = nullptr;
    uint8_t cs = 0;
    if(timer_number == 0)
        cs = data[reg::addr::TCCR0B] & 7;
    else
    {
        if(timer_number == 1) timer = &timer1;
        else if(is_2560() && timer_number == 3) timer = &timer3;
        else if(is_2560() && timer_number == 4) timer = &timer4mega;
        else if(is_2560() && timer_number == 5) timer = &timer5;
        else return;
        cs = data[timer->base_addr + 1] & 7;
    }
    if(cs != (rising ? 7 : 6)) return;
    if(timer ? !timer16_powered(*this, *timer) : !timer0_powered(*this)) return;
    sync_advance_to(*this, sample_cycle);
    if(timer_number == 0) timer0_advance_ticks(*this, 1);
    else timer16_advance_ticks(*this, *timer, 1);
    sync_reschedule(*this);
}

// What the pads and their PWM report take from the timers (jumperly/avr.cpp):
// the output latches, the compare values in use, TOP, the clock and the mode.
// A store and a peripheral event step the pad epoch themselves. A read of a
// timer register and a captured edge bring the timers up to date as well, and
// may hand over a buffered compare value: the watch steps the epoch when
// any of it has changed while it was alive.
struct timer_pads_watch
{
    struct pads_t
    {
        uint32_t a, b, c, top, divider, bits;
        bool operator!=(pads_t const& o) const
        {
            return a != o.a || b != o.b || c != o.c || top != o.top ||
                divider != o.divider || bits != o.bits;
        }
    };
    static pads_t of(atmega32u4_t::timer8_t const& t)
    {
        return {t.ocrNa, t.ocrNb, 0, t.top, t.divider, uint32_t(t.ocA) | uint32_t(t.ocB) << 1 |
            uint32_t(t.phase_correct) << 3 | uint32_t(t.fast_pwm) << 4};
    }
    static pads_t of(atmega32u4_t::timer16_t const& t)
    {
        return {t.ocrNa, t.ocrNb, t.ocrNc, t.top, t.divider, uint32_t(t.ocA) | uint32_t(t.ocB) << 1 |
            uint32_t(t.ocC) << 2 | uint32_t(t.phase_correct) << 3 | uint32_t(t.fast_pwm) << 4};
    }
    static pads_t of(atmega32u4_t::timer10_t const& t)
    {
        uint32_t bits = uint32_t(t.ocA) | uint32_t(t.ocB) << 1 | uint32_t(t.ocD) << 2 |
            uint32_t(t.phase_correct) << 3 | uint32_t(t.enhc) << 4;
        for(unsigned i = 0; i < t.dead_pairs.size(); ++i)
            bits |= (uint32_t(t.dead_pairs[i].primary) | uint32_t(t.dead_pairs[i].complement) << 1)
                << (5 + 2 * i);
        return {t.ocrNa, t.ocrNb, t.ocrNd, t.top, t.divider, bits};
    }
    unsigned read(std::array<pads_t, 6>& out) const
    {
        unsigned n = 0;
        if(timer4) { out[n++] = of(cpu.timer4); return n; }
        out[n++] = of(cpu.timer0);
        out[n++] = of(cpu.timer1);
        if(!cpu.is_32u4()) out[n++] = of(cpu.timer2);
        if(!cpu.is_328p()) out[n++] = of(cpu.timer3);
        if(cpu.is_2560())
        {
            out[n++] = of(cpu.timer4mega);
            out[n++] = of(cpu.timer5);
        }
        return n;
    }
    atmega32u4_t& cpu;
    bool timer4;
    std::array<pads_t, 6> before;
    timer_pads_watch(atmega32u4_t& c, bool t4 = false) : cpu(c), timer4(t4) { read(before); }
    ~timer_pads_watch()
    {
        std::array<pads_t, 6> now;
        const unsigned count = read(now);
        for(unsigned i = 0; i < count; ++i)
            if(now[i] != before[i]) { ++cpu.jumperly_pad_epoch; return; }
    }
};

static void timer16_latch_capture(
    atmega32u4_t& cpu, atmega32u4_t::timer16_t& timer, uint64_t sample_cycle)
{
    if(cpu.data[timer.prr_addr] & timer.prr_mask) return;
    uint32_t wgm = (cpu.data[timer.base_addr] & 3) |
        ((cpu.data[timer.base_addr + 1] >> 1) & 12);
    // ICRn is TOP in these modes, so the input capture unit is disabled.
    if(wgm == 8 || wgm == 10 || wgm == 12 || wgm == 14) return;
    timer_pads_watch watch(cpu);
    sync_advance_to(cpu, sample_cycle);
    sync_refresh_configs(cpu, false);
    sync_reschedule(cpu);
    set_word(cpu, timer.base_addr + 0x6, timer.tcnt);
    timer.icrN = timer.tcnt;
    set_timer_flags(cpu, timer.tifrN_addr, 0x20);
}

static void timer16_capture_sample(
    atmega32u4_t& cpu, atmega32u4_t::timer16_t& t,
    bool level, bool from_comparator, uint64_t sample_cycle, bool clock_running)
{
    if(sample_cycle == UINT64_MAX) sample_cycle = cpu.cycle_count;
    if(from_comparator) t.capture_comparator_level = level;
    else t.capture_pin_level = level;
    // ACIC selects the comparator input for Timer1 only.
    bool const use_comparator = &t == &cpu.timer1 &&
        (cpu.data[reg::addr::ACSR] & 0x04) != 0;
    bool const sample = use_comparator ? t.capture_comparator_level : t.capture_pin_level;
    if(!clock_running)
    {
        t.capture_last_level = sample;
        t.capture_initialized = true;
        t.capture_pending = false;
        return;
    }
    if(!t.capture_initialized)
    {
        t.capture_last_level = sample;
        t.capture_initialized = true;
        return;
    }
    // Cancel a pending noise-filtered edge before committing if the level changed.
    if(sample != t.capture_last_level) t.capture_pending = false;
    else if(t.capture_pending && sample_cycle >= t.capture_pending_cycle + 4)
    {
        if(sample == t.capture_pending_level) timer16_latch_capture(cpu, t, sample_cycle);
        t.capture_pending = false;
    }
    if(sample == t.capture_last_level) return;
    bool const rising = sample;
    t.capture_last_level = sample;
    bool const wanted_rising = (cpu.data[t.base_addr + 1] & 0x40) != 0;
    t.capture_pending = false;
    if(rising != wanted_rising || (cpu.data[t.prr_addr] & t.prr_mask)) return;
    if(!(cpu.data[t.base_addr + 1] & 0x80)) timer16_latch_capture(cpu, t, sample_cycle);
    else
    {
        t.capture_pending_level = sample;
        t.capture_pending_cycle = sample_cycle;
        t.capture_pending = true;
    }
}

void atmega32u4_t::timer1_capture_sample(
    bool level, bool from_comparator, uint64_t sample_cycle, bool clock_running)
{
    timer16_capture_sample(*this, timer1, level, from_comparator, sample_cycle, clock_running);
}

void atmega32u4_t::timer3_capture_sample(bool level, uint64_t sample_cycle, bool clock_running)
{
    if(is_328p()) return;
    timer16_capture_sample(*this, timer3, level, false, sample_cycle, clock_running);
}
void atmega32u4_t::timer4_capture_sample(bool level, uint64_t sample_cycle, bool clock_running)
{
    if(is_2560()) timer16_capture_sample(*this, timer4mega, level, false, sample_cycle, clock_running);
}
void atmega32u4_t::timer5_capture_sample(bool level, uint64_t sample_cycle, bool clock_running)
{
    if(is_2560()) timer16_capture_sample(*this, timer5, level, false, sample_cycle, clock_running);
}

void atmega32u4_t::timer1_capture_edge(bool high)
{
    // An ACO transition is an edge (not a first-level sample); seed its
    // opposite prior level when the comparator is the selected source.
    if((data[reg::addr::ACSR] & 0x04) &&
       !timer1.capture_initialized)
    {
        timer1.capture_initialized = true;
        timer1.capture_last_level = !high;
    }
    timer1_capture_sample(high, true);
}

void atmega32u4_t::update_sync_timers()
{
    timer_pads_watch watch(*this);
    sync_advance_to(*this, cycle_count);
    sync_refresh_configs(*this, false);
    sync_reschedule(*this);
}

void atmega32u4_t::update_timer0()
{
    update_sync_timers();
}

ARDENS_FORCEINLINE void atmega32u4_t::update_timer1()
{
    update_sync_timers();
}

ARDENS_FORCEINLINE void atmega32u4_t::update_timer3()
{
    update_sync_timers();
}

ARDENS_FORCEINLINE static void sync_write_barrier(atmega32u4_t& cpu)
{
    sync_advance_to(cpu, cpu.cycle_count + 1);
}

void atmega32u4_t::timer0_handle_st_regs(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    if(cpu.is_2560() && (cpu.data[reg::addr::PRR0] & 0x20)) return;
    sync_write_barrier(cpu);
    if(ptr == reg::addr::TCCR0B)
    {
        if(x & reg::bit::TCCR0B::FOC0A)
            timer0_apply_oc0a(cpu);
        if(x & reg::bit::TCCR0B::FOC0B)
            timer0_force_oc0b(cpu);
        x &= ~(reg::bit::TCCR0B::FOC0A | reg::bit::TCCR0B::FOC0B);
    }
    cpu.data[ptr] = x;
    sync_refresh_configs(cpu, false);
    sync_reschedule(cpu);
}

void atmega32u4_t::timer0_handle_st_tifr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    assert(ptr == reg::addr::TIFR0);
    cpu.data[reg::addr::TIFR0] &= ~x;
    cpu.schedule_interrupt_check();
}

uint8_t atmega32u4_t::timer0_handle_ld_tcnt(atmega32u4_t& cpu, uint16_t ptr)
{
    cpu.update_sync_timers();
    return cpu.data[ptr];
}

void atmega32u4_t::timer0_handle_st_tcnt(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    assert(ptr == reg::addr::TCNT0);
    if(cpu.is_2560() && (cpu.data[reg::addr::PRR0] & 0x20)) return;
    sync_write_barrier(cpu);
    cpu.data[ptr] = x;
    cpu.timer0.tcnt = x;
    cpu.timer0.compare_block_next_tick = timer0_running(cpu);
    sync_refresh_configs(cpu, false);
    sync_reschedule(cpu);
}

void atmega32u4_t::timer2_handle_st_regs(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    if(cpu.is_2560() && (cpu.data[reg::addr::PRR0] & 0x40)) return;
    // Mega Rev3e has no TOSC clock connected. Asynchronous writes remain
    // pending without its two synchronization edges (DS40002211A, ASSR).
    if(cpu.is_2560() && (cpu.data[reg::addr::ASSR] & 0x20))
    {
        unsigned bit = ptr == reg::addr::TCCR2A ? 1 : ptr == reg::addr::TCCR2B ? 0 :
            ptr == reg::addr::OCR2A ? 3 : 2;
        cpu.data[reg::addr::ASSR] |= uint8_t(1u << bit);
        return;
    }
    sync_write_barrier(cpu);
    if(ptr == reg::addr::TCCR2B)
    {
        if(x & 0x80) timer0_apply_oc0a<true>(cpu);
        if(x & 0x40) timer0_force_oc0b<true>(cpu);
        x &= 0x0f; // FOC2A/FOC2B are strobes.
    }
    cpu.data[ptr] = x;
    sync_refresh_configs(cpu, false);
    sync_reschedule(cpu);
}

void atmega32u4_t::timer2_handle_st_tcnt(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    if(cpu.is_2560() && (cpu.data[reg::addr::PRR0] & 0x40)) return;
    if(cpu.is_2560() && (cpu.data[reg::addr::ASSR] & 0x20))
    {
        cpu.data[reg::addr::ASSR] |= 0x10;
        return;
    }
    sync_write_barrier(cpu);
    cpu.data[ptr] = x;
    cpu.timer2.tcnt = x;
    cpu.timer2.compare_block_next_tick = timer0_running<true>(cpu);
    sync_refresh_configs(cpu, false);
    sync_reschedule(cpu);
}

void atmega32u4_t::timer2_handle_st_tifr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    cpu.data[ptr] &= ~x;
    cpu.schedule_interrupt_check();
}

void atmega32u4_t::timer2_handle_st_assr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    if(cpu.is_2560() && (cpu.data[reg::addr::PRR0] & 0x40)) return;
    sync_write_barrier(cpu);
    // The five update-busy bits are read-only; bit 7 is reserved.
    // Returning to synchronous mode discards unsynchronized writes because
    // no physical asynchronous oscillator exists in this board model.
    cpu.data[ptr] = (x & 0x60) | ((x & 0x20) ? cpu.data[ptr] & 0x1f : 0);
    sync_refresh_configs(cpu, false);
    sync_reschedule(cpu);
}

static void timer16_handle_st_regs(
    atmega32u4_t& cpu, atmega32u4_t::timer16_t& timer, uint16_t ptr, uint8_t x)
{
    // DS40002211A 11.8: stopping the peripheral clock freezes its state.
    if(cpu.is_2560() && (cpu.data[timer.prr_addr] & timer.prr_mask)) return;
    sync_write_barrier(cpu);

    if(ptr >= timer.base_addr + 0x4 &&
        ptr <= timer.base_addr + 0xd &&
        (ptr & 1) == 1)
    {
        timer.temp = x;
        return;
    }

    if(ptr >= timer.base_addr + 0x4 &&
        ptr <= timer.base_addr + 0xd &&
        (ptr & 1) == 0)
    {
        cpu.data[ptr] = x;
        cpu.data[ptr + 1] = timer.temp;
        uint16_t val = (uint16_t(timer.temp) << 8) | x;
        if(ptr == timer.base_addr + 0x4)
        {
            timer.tcnt = val;
            timer.compare_block_next_tick = timer16_running(cpu, timer);
        }
        sync_refresh_configs(cpu, false);
        sync_reschedule(cpu);
        return;
    }

    if(ptr == timer.base_addr + 0x2)
    {
        if(!timer.phase_correct && !timer.fast_pwm)
        {
            unsigned com = cpu.data[timer.base_addr];
            if(x & 0x80) apply_compare_latch(timer.ocA, com >> 6);
            if(x & 0x40) apply_compare_latch(timer.ocB, (com >> 4) & 3);
            if(!cpu.is_328p() && (x & 0x20))
                apply_compare_latch(timer.ocC, (com >> 2) & 3);
        }
        x = 0; // force-compare bits are strobes and read back as zero
    }

    cpu.data[ptr] = x;
    sync_refresh_configs(cpu, false);
    sync_reschedule(cpu);
}

void atmega32u4_t::timer1_handle_st_regs(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    timer16_handle_st_regs(cpu, cpu.timer1, ptr, x);
}

void atmega32u4_t::timer1_handle_st_tifr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    assert(ptr == reg::addr::TIFR1);
    cpu.data[reg::addr::TIFR1] &= ~x;
    cpu.timer1.delayed_tifr_flags &= ~x;
    cpu.schedule_interrupt_check();
}

void atmega32u4_t::timer3_handle_st_regs(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    timer16_handle_st_regs(cpu, cpu.timer3, ptr, x);
}

void atmega32u4_t::timer3_handle_st_tifr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    assert(ptr == reg::addr::TIFR3);
    cpu.data[reg::addr::TIFR3] &= ~x;
    cpu.timer3.delayed_tifr_flags &= ~x;
    cpu.schedule_interrupt_check();
}

static uint8_t timer16_handle_ld_reg16(
    atmega32u4_t& cpu, atmega32u4_t::timer16_t& timer, uint16_t ptr)
{
    // Inaccessible peripheral reads must not mutate the frozen TEMP latch.
    if(cpu.is_2560() && !timer16_powered(cpu, timer)) return 0;
    cpu.update_sync_timers();
    // On the 328P OCR1A/B have ordinary readback. Only TCNT1 and ICR1 latch
    // the shared TEMP byte on a low-byte read (datasheet section 15.3).
    if(!cpu.is_32u4() && ptr >= timer.base_addr + 0x8)
        return cpu.data[ptr];
    if(ptr >= timer.base_addr + 0x4 &&
        ptr <= timer.base_addr + 0xd &&
        (ptr & 1) == 0)
    {
        timer.temp = cpu.data[ptr + 1];
        return cpu.data[ptr];
    }
    if(ptr >= timer.base_addr + 0x4 &&
        ptr <= timer.base_addr + 0xd &&
        (ptr & 1) == 1)
    {
        return timer.temp;
    }
    return cpu.data[ptr];
}

uint8_t atmega32u4_t::timer1_handle_ld_regs(atmega32u4_t& cpu, uint16_t ptr)
{
    return timer16_handle_ld_reg16(cpu, cpu.timer1, ptr);
}

uint8_t atmega32u4_t::timer3_handle_ld_regs(atmega32u4_t& cpu, uint16_t ptr)
{
    return timer16_handle_ld_reg16(cpu, cpu.timer3, ptr);
}
void atmega32u4_t::mega_timer45_st(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    timer16_handle_st_regs(cpu, ptr >= 0x120 ? cpu.timer5 : cpu.timer4mega, ptr, x);
}
uint8_t atmega32u4_t::mega_timer45_ld(atmega32u4_t& cpu, uint16_t ptr)
{
    return timer16_handle_ld_reg16(cpu, ptr >= 0x120 ? cpu.timer5 : cpu.timer4mega, ptr);
}
void atmega32u4_t::mega_timer45_tifr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    auto& timer = ptr == 0x3a ? cpu.timer5 : cpu.timer4mega;
    cpu.data[ptr] &= ~x;
    timer.delayed_tifr_flags &= ~x;
    cpu.schedule_interrupt_check();
}

static constexpr uint8_t TIMER4_OCR_A_MASK = 1u << 0;
static constexpr uint8_t TIMER4_OCR_B_MASK = 1u << 1;
static constexpr uint8_t TIMER4_OCR_C_MASK = 1u << 2;
static constexpr uint8_t TIMER4_OCR_D_MASK = 1u << 3;
static constexpr uint8_t TIMER4_OCR_ALL_MASK =
    TIMER4_OCR_A_MASK | TIMER4_OCR_B_MASK | TIMER4_OCR_C_MASK | TIMER4_OCR_D_MASK;

ARDENS_FORCEINLINE static void timer10_update_ocrN(
    atmega32u4_t& cpu,
    atmega32u4_t::timer10_t& timer,
    uint8_t update_mask)
{
    if(!timer.tlock)
    {
        if(update_mask & TIMER4_OCR_A_MASK)
        {
            timer.ocrNa = timer.ocrNa_next;
            cpu.data[reg::addr::OCR4A] = uint8_t(timer.ocrNa);
        }
        if(update_mask & TIMER4_OCR_B_MASK)
        {
            timer.ocrNb = timer.ocrNb_next;
            cpu.data[reg::addr::OCR4B] = uint8_t(timer.ocrNb);
        }
        if(update_mask & TIMER4_OCR_C_MASK)
        {
            timer.ocrNc = timer.ocrNc_next;
            timer.top = std::max<uint32_t>(3, timer.ocrNc);
            timer.tov = timer.top;
            cpu.data[reg::addr::OCR4C] = uint8_t(timer.ocrNc);
        }
        if(update_mask & TIMER4_OCR_D_MASK)
        {
            timer.ocrNd = timer.ocrNd_next;
            cpu.data[reg::addr::OCR4D] = uint8_t(timer.ocrNd);
        }
        if(timer.tlock_release_pending &&
            (update_mask & TIMER4_OCR_ALL_MASK) == TIMER4_OCR_ALL_MASK)
            timer.tlock_release_pending = false;
    }
}

ARDENS_FORCEINLINE static bool timer4_powered(atmega32u4_t const& cpu)
{
    return (cpu.data[reg::addr::PRR1] & reg::bit::PRR1::PRTIM4) == 0;
}

ARDENS_FORCEINLINE static bool timer4_running(atmega32u4_t const& cpu)
{
    return timer4_powered(cpu) && timer328p_clk_io_running(cpu) &&
        cpu.timer4.divider != 0;
}

static void timer4_refresh_config(atmega32u4_t& cpu, bool force_active)
{
    auto& timer = cpu.timer4;
    uint32_t old_divider = timer.divider;
    uint32_t tccr4a = cpu.data[reg::addr::TCCR4A];
    uint32_t tccr4b = cpu.data[reg::addr::TCCR4B];
    uint32_t tccr4c = cpu.data[reg::addr::TCCR4C];
    uint32_t tccr4d = cpu.data[reg::addr::TCCR4D];
    uint32_t tccr4e = cpu.data[reg::addr::TCCR4E];

    bool was_tlock = timer.tlock;
    timer.tlock = (tccr4e & reg::bit::TCCR4E::TLOCK4) != 0;
    timer.enhc = (tccr4e & reg::bit::TCCR4E::ENHC4) != 0;

    uint32_t cs = tccr4b & 0xf;
    timer.divider = (cs == 0 ? 0 : 1u << (cs - 1));

    uint8_t pwm_update_mask = 0;
    if(tccr4a & reg::bit::TCCR4A::PWM4A) pwm_update_mask |= TIMER4_OCR_A_MASK;
    if(tccr4a & reg::bit::TCCR4A::PWM4B) pwm_update_mask |= TIMER4_OCR_B_MASK;
    if(tccr4c & reg::bit::TCCR4C::PWM4D) pwm_update_mask |= TIMER4_OCR_D_MASK;
    bool channel_pwm_enabled = pwm_update_mask != 0;
    uint32_t wgm = tccr4d & 0x3;

    if(timer.tlock)
        timer.tlock_release_pending = false;
    else if(was_tlock)
        timer.tlock_release_pending = channel_pwm_enabled;

    // PWM4A/B/D select PWM independently for their own compare channels. OCR4C
    // is TOP, so it follows the buffered update boundary whenever any channel
    // is in PWM mode. A non-PWM channel's OCR remains immediate even when a
    // different Timer4 channel is generating PWM.
    uint8_t buffered_update_mask = pwm_update_mask;
    if(channel_pwm_enabled) buffered_update_mask |= TIMER4_OCR_C_MASK;
    if(timer.tlock_release_pending) buffered_update_mask = TIMER4_OCR_ALL_MASK;
    uint8_t immediate_update_mask = TIMER4_OCR_ALL_MASK & ~buffered_update_mask;
    timer.update_ocrN_at_top_mask =
        ((wgm & 0x1) == 0) ? buffered_update_mask : 0;
    timer.update_ocrN_at_bottom_mask =
        ((wgm & 0x1) != 0) ? buffered_update_mask : 0;
    timer.update_ocrN_at_top = timer.update_ocrN_at_top_mask != 0;
    timer.update_ocrN_at_bottom = timer.update_ocrN_at_bottom_mask != 0;
    timer.phase_correct = channel_pwm_enabled && ((wgm & 0x1) != 0);
    if(!timer.phase_correct)
        timer.count_down = false;

    bool stopped = !timer4_powered(cpu) || timer.divider == 0;
    uint8_t immediate_commit_mask =
        (force_active || stopped || old_divider == 0) ? TIMER4_OCR_ALL_MASK : immediate_update_mask;
    timer10_update_ocrN(cpu, timer, immediate_commit_mask);
    if(timer.update_ocrN_at_bottom && timer.tcnt == 0)
        timer10_update_ocrN(cpu, timer, timer.update_ocrN_at_bottom_mask);
    if(timer.update_ocrN_at_top && timer.tcnt == timer.top)
        timer10_update_ocrN(cpu, timer, timer.update_ocrN_at_top_mask);

    timer.top = std::max<uint32_t>(3, timer.ocrNc);
    timer.tov = timer.top;

    if(stopped)
    {
        timer.divider_cycle = 0;
        timer.source_cycle = 0;
        timer.next_update_cycle = UINT64_MAX;
        cpu.sound_pwm = false;
        return;
    }

    if(old_divider == 0 && timer.divider == 1)
        timer.start_delay_cycles = std::max<uint32_t>(timer.start_delay_cycles, 3);

    cpu.update_sound();
    cpu.sound_pwm = false;
    uint32_t com = timer.com4a = tccr4a >> 6;
    if((tccr4a & (reg::bit::TCCR4A::COM4A1 | reg::bit::TCCR4A::COM4A0)) != 0 &&
        (tccr4a & reg::bit::TCCR4A::PWM4A) != 0)
    {
        uint32_t period = (timer.top + 1) * timer.divider;
        if(wgm != 0) period *= 2;
        if(timer.enhc) period = std::max<uint32_t>(1, period / 2);

        int32_t val = timer.ocrNa_next * atmega32u4_t::SOUND_GAIN /
            std::max<uint32_t>(1, timer.top);
        if(timer.enhc) val /= 2;
        if(com == 1) val = val * 2 - atmega32u4_t::SOUND_GAIN;
        if(com == 3) val = atmega32u4_t::SOUND_GAIN - val;
        cpu.sound_pwm_val = (int16_t)val;

        uint32_t max_period = 800; // 20kHz
        if(cpu.pll_num12 > 0)
            period *= 12, max_period *= cpu.pll_num12;
        if(period <= max_period)
            cpu.sound_pwm = true;
    }
}

ARDENS_FORCEINLINE static uint64_t timer4_source_ticks(
    atmega32u4_t& cpu, uint64_t cycles)
{
    if(cpu.pll_num12 == 0)
        return cycles;
    // PLL source is clocked from the crystal and remains unchanged by CLKPR.
    uint64_t t = cycles * cpu.pll_num12 * cpu.clock_divider() +
        cpu.timer4.source_cycle;
    uint64_t d = t / 12;
    cpu.timer4.source_cycle = uint32_t(t % 12);
    return d;
}

ARDENS_FORCEINLINE static uint64_t source_cycles_until_ticks(
    atmega32u4_t const& cpu, uint64_t source_ticks)
{
    if(source_ticks == 0)
        return 0;
    if(cpu.pll_num12 == 0)
        return source_ticks;
    uint64_t need = source_ticks * 12;
    uint64_t have = cpu.timer4.source_cycle;
    if(need <= have)
        return 1;
    uint64_t source_per_cycle = uint64_t(cpu.pll_num12) * cpu.clock_divider();
    return (need - have + source_per_cycle - 1) / source_per_cycle;
}

ARDENS_FORCEINLINE static uint64_t ticks_from_timer4_source(
    uint32_t divider_phase, uint64_t source_ticks, uint32_t divider)
{
    if(divider == 0)
        return 0;
    if(divider == 1)
        return source_ticks;
    return (divider_phase + source_ticks) / divider;
}

ARDENS_FORCEINLINE static uint64_t source_until_timer4_ticks(
    uint32_t divider_phase, uint32_t divider, uint64_t ticks)
{
    if(ticks == 0 || divider == 0)
        return UINT64_MAX;
    if(divider == 1)
        return ticks;
    uint64_t first = divider - divider_phase;
    if(first == 0)
        first = divider;
    return first + (ticks - 1) * divider;
}

static void timer4_tick_compare_blocked(atmega32u4_t& cpu, uint8_t& tifr)
{
    auto& timer = cpu.timer4;
    uint32_t tcnt = timer.tcnt;
    uint32_t ocrNa = timer.enhc ? timer.ocrNa / 2 : timer.ocrNa;
    uint32_t ocrNb = timer.enhc ? timer.ocrNb / 2 : timer.ocrNb;
    uint32_t ocrNd = timer.enhc ? timer.ocrNd / 2 : timer.ocrNd;

    auto apply_bottom = [&]() {
        unsigned a = cpu.data[reg::addr::TCCR4A];
        unsigned c = cpu.data[reg::addr::TCCR4C];
        if(a & reg::bit::TCCR4A::PWM4A)
            pwm_bottom_latch(timer.ocA, ((a >> 6) & 3) == 1 ? 2 : (a >> 6) & 3);
        if(a & reg::bit::TCCR4A::PWM4B)
            pwm_bottom_latch(timer.ocB, ((a >> 4) & 3) == 1 ? 2 : (a >> 4) & 3);
        if(c & reg::bit::TCCR4C::PWM4D)
            pwm_bottom_latch(timer.ocD, ((c >> 2) & 3) == 1 ? 2 : (c >> 2) & 3);
    };

    if(tcnt == 0 && !timer.count_down) apply_bottom();

    if(timer.count_down)
    {
        if(tcnt != 0)
            --tcnt;
        if(tcnt == 0)
            tifr |= reg::bit::TIFR4::TOV4, timer.count_down = false;
    }
    else if(tcnt == timer.top)
    {
        if(timer.phase_correct)
            timer.count_down = true, --tcnt;
        else
            tifr |= reg::bit::TIFR4::TOV4, tcnt = 0;
        if(timer.update_ocrN_at_top)
            timer10_update_ocrN(cpu, timer, timer.update_ocrN_at_top_mask);
    }
    else if(tcnt > timer.top)
    {
        tcnt = 0;
        tifr |= reg::bit::TIFR4::TOV4;
    }
    else
    {
        ++tcnt;
    }

    if(tcnt == 0 && !timer.count_down) apply_bottom();

    timer.tcnt = tcnt & 0x07ff;
}

static void timer4_advance_ticks(atmega32u4_t& cpu, uint64_t ticks)
{
    auto& timer = cpu.timer4;
    uint8_t tifr = 0;

    if(timer.compare_block_next_tick && ticks != 0)
    {
        timer4_tick_compare_blocked(cpu, tifr);
        timer.compare_block_next_tick = false;
        --ticks;
    }

    uint32_t tcnt = timer.tcnt;
    bool count_down = timer.count_down;
    uint32_t ocrNa = timer.enhc ? timer.ocrNa / 2 : timer.ocrNa;
    uint32_t ocrNb = timer.enhc ? timer.ocrNb / 2 : timer.ocrNb;
    uint32_t ocrNd = timer.enhc ? timer.ocrNd / 2 : timer.ocrNd;
    uint32_t top = timer.top;
    while(ticks > 0)
    {
        if(tcnt == ocrNa) tifr |= reg::bit::TIFR4::OCF4A;
        if(tcnt == ocrNb) tifr |= reg::bit::TIFR4::OCF4B;
        if(tcnt == ocrNd) tifr |= reg::bit::TIFR4::OCF4D;

        if(count_down)
        {
            uint32_t stop = 0;
            if(ocrNa < tcnt) stop = std::max(stop, ocrNa);
            if(ocrNb < tcnt) stop = std::max(stop, ocrNb);
            if(ocrNd < tcnt) stop = std::max(stop, ocrNd);
            uint64_t t = tcnt - stop;
            t = std::min(t, ticks);
            ticks -= t;
            tcnt -= uint32_t(t);
            if(tcnt == 0) tifr |= reg::bit::TIFR4::TOV4, count_down = false;
        }
        else if(tcnt == top)
        {
            if(timer.phase_correct)
                count_down = true, --tcnt;
            else
                tifr |= reg::bit::TIFR4::TOV4, tcnt = 0;
            ticks -= 1;
            if(timer.update_ocrN_at_top)
            {
                timer10_update_ocrN(cpu, timer, timer.update_ocrN_at_top_mask);
                top = timer.top;
                ocrNa = timer.enhc ? timer.ocrNa / 2 : timer.ocrNa;
                ocrNb = timer.enhc ? timer.ocrNb / 2 : timer.ocrNb;
                ocrNd = timer.enhc ? timer.ocrNd / 2 : timer.ocrNd;
            }
        }
        else if(tcnt > top)
        {
            ticks -= 1;
            tcnt = 0;
            tifr |= reg::bit::TIFR4::TOV4;
        }
        else
        {
            uint32_t stop = top;
            if(ocrNa > tcnt) stop = std::min(stop, ocrNa);
            if(ocrNb > tcnt) stop = std::min(stop, ocrNb);
            if(ocrNd > tcnt) stop = std::min(stop, ocrNd);
            uint64_t t = stop - tcnt;
            t = std::min(t, ticks);
            ticks -= t;
            tcnt += uint32_t(t);
        }

        if(tcnt == ocrNa)
        {
            unsigned com = (cpu.data[reg::addr::TCCR4A] >> 6) & 3;
            if(cpu.data[reg::addr::TCCR4A] & reg::bit::TCCR4A::PWM4A)
                pwm_compare_latch(timer.ocA, com == 1 ? 2 : com, count_down);
            else apply_compare_latch(timer.ocA, com);
        }
        if(tcnt == ocrNb)
        {
            unsigned com = (cpu.data[reg::addr::TCCR4A] >> 4) & 3;
            if(cpu.data[reg::addr::TCCR4A] & reg::bit::TCCR4A::PWM4B)
                pwm_compare_latch(timer.ocB, com == 1 ? 2 : com, count_down);
            else apply_compare_latch(timer.ocB, com);
        }
        if(tcnt == ocrNd)
        {
            unsigned com = (cpu.data[reg::addr::TCCR4C] >> 2) & 3;
            if(cpu.data[reg::addr::TCCR4C] & reg::bit::TCCR4C::PWM4D)
                pwm_compare_latch(timer.ocD, com == 1 ? 2 : com, count_down);
            else apply_compare_latch(timer.ocD, com);
        }
        if(tcnt == 0 && !count_down)
        {
            unsigned a = cpu.data[reg::addr::TCCR4A];
            unsigned c = cpu.data[reg::addr::TCCR4C];
            if(a & reg::bit::TCCR4A::PWM4A)
                pwm_bottom_latch(timer.ocA, ((a >> 6) & 3) == 1 ? 2 : (a >> 6) & 3);
            if(a & reg::bit::TCCR4A::PWM4B)
                pwm_bottom_latch(timer.ocB, ((a >> 4) & 3) == 1 ? 2 : (a >> 4) & 3);
            if(c & reg::bit::TCCR4C::PWM4D)
                pwm_bottom_latch(timer.ocD, ((c >> 2) & 3) == 1 ? 2 : (c >> 2) & 3);
        }
    }

    timer.tcnt = tcnt;
    timer.count_down = count_down;

    cpu.data[reg::addr::TCNT4] = uint8_t(timer.tcnt);
    set_timer_flags(cpu, reg::addr::TIFR4, tifr);
}

// Complementary outputs are driven by a separate CK/PCK-clocked
// dead-time generator, not by adjusting the averaged PWM duty.
bool atmega32u4_t::timer4_deadtime_enabled(unsigned channel) const
{
    if(!is_32u4() || channel >= 3) return false;
    auto a = data[reg::addr::TCCR4A], c = data[reg::addr::TCCR4C];
    if((a & 2) && (data[reg::addr::TCCR4D] & 2))
        // PWM6 routes the shared OCW4A waveform to all enabled pairs for
        // every nonzero COM mode; COM=01 is required only in normal PWM.
        return (a & 0xc0) && (channel == 0 || (channel == 1 ? a & 0x30 : c & 0x0c));
    if(channel == 0) return (a & 0xc2) == 0x42;
    if(channel == 1) return (a & 0x31) == 0x11;
    return (c & 0x0d) == 0x05;
}
static void timer4_deadtime_update(atmega32u4_t& cpu, bool tick)
{
    auto& t = cpu.timer4;
    bool pwm6 = (cpu.data[reg::addr::TCCR4A] & 2) && (cpu.data[reg::addr::TCCR4D] & 2);
    const bool raw[] = {t.ocA, pwm6 ? t.ocA : t.ocB, pwm6 ? t.ocA : t.ocD};
    const uint32_t prescale = 1u << ((cpu.data[reg::addr::TCCR4B] >> 4) & 3);
    const uint8_t dt = cpu.data[reg::addr::DT4];
    for(unsigned i=0; i<3; ++i) {
        auto& p = t.dead_pairs[i];
        if(!cpu.timer4_deadtime_enabled(i)) { p = {}; continue; }
        if(!p.active || p.raw != raw[i]) {
            p.active = true; p.raw = raw[i];
            p.primary = p.complement = false;
            // DTPS divides the already-prescaled Timer4 clock (CK/PCK).
            // Even DT4=0 has the documented one-dead-time-clock minimum.
            const uint32_t dead_ticks = std::max(1u, uint32_t(raw[i] ? dt >> 4 : dt & 15));
            p.pending = dead_ticks * prescale * std::max(1u, t.divider);
        } else if(tick && p.pending && --p.pending == 0) {
            p.primary = p.raw;
            p.complement = !p.raw;
        }
    }
}

static uint64_t timer4_next_ticks(atmega32u4_t const& cpu)
{
    auto const& timer = cpu.timer4;
    if(!timer4_running(cpu))
        return UINT64_MAX;
    if(timer.compare_block_next_tick)
        return 1;
    if(timer.tcnt > timer.top)
        return 1;

    uint32_t ocrNa = timer.enhc ? timer.ocrNa / 2 : timer.ocrNa;
    uint32_t ocrNb = timer.enhc ? timer.ocrNb / 2 : timer.ocrNb;
    uint32_t ocrNd = timer.enhc ? timer.ocrNd / 2 : timer.ocrNd;
    uint32_t update_tcycles = UINT32_MAX;

    if(timer.count_down)
    {
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tcnt);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tcnt - ocrNa);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tcnt - ocrNb);
        update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tcnt - ocrNd);
    }
    else
    {
        if(timer.phase_correct)
            update_tcycles = min_nonzero(update_tcycles, timer.top, timer.top - timer.tcnt);
        else
            update_tcycles = min_nonzero(update_tcycles, timer.top, timer.tov - timer.tcnt + 1);
        update_tcycles = min_nonzero(update_tcycles, timer.top, ocrNa - timer.tcnt);
        update_tcycles = min_nonzero(update_tcycles, timer.top, ocrNb - timer.tcnt);
        update_tcycles = min_nonzero(update_tcycles, timer.top, ocrNd - timer.tcnt);
        if(timer.tcnt == timer.top && timer.top != 0)
            update_tcycles = 1;
    }
    if(update_tcycles == UINT32_MAX)
    {
        update_tcycles = std::max<uint32_t>(1, timer.top);
        if(timer.phase_correct)
            update_tcycles *= 2;
    }
    return std::max<uint32_t>(1, update_tcycles);
}

static void timer4_reschedule(atmega32u4_t& cpu)
{
    auto& timer = cpu.timer4;
    uint64_t next = UINT64_MAX;
    if(timer4_running(cpu) && timer.start_delay_cycles != 0)
    {
        next = timer.prev_update_cycle + timer.start_delay_cycles;
    }
    else if(timer4_running(cpu))
    {
        uint64_t timer_ticks = timer4_next_ticks(cpu);
        uint64_t source_ticks = source_until_timer4_ticks(
            timer.divider_cycle, timer.divider, timer_ticks);
        if(cpu.timer4_deadtime_enabled(0) || cpu.timer4_deadtime_enabled(1) ||
            cpu.timer4_deadtime_enabled(2)) source_ticks = 1;
        uint64_t cycles = source_cycles_until_ticks(cpu, source_ticks);
        if(cycles != UINT64_MAX)
            next = timer.prev_update_cycle + std::max<uint64_t>(1, cycles);
    }
    timer.next_update_cycle = next;
    cpu.peripheral_queue.reschedule(next, PQ_TIMER4);
}

static void timer4_advance_to(atmega32u4_t& cpu, uint64_t target_cycle)
{
    auto& timer = cpu.timer4;
    if(target_cycle <= timer.prev_update_cycle)
        return;
    if(!timer4_running(cpu))
    {
        // Power reduction and deep sleep also pause the oscillator start delay.
        timer.prev_update_cycle = target_cycle;
        return;
    }

    uint64_t cycles = target_cycle - timer.prev_update_cycle;
    if(timer.start_delay_cycles != 0)
    {
        if(cycles < timer.start_delay_cycles)
        {
            timer.start_delay_cycles -= uint32_t(cycles);
            timer.prev_update_cycle = target_cycle;
            return;
        }
        cycles -= timer.start_delay_cycles;
        timer.start_delay_cycles = 0;
    }

    if(timer4_running(cpu) && cycles != 0)
    {
        uint64_t source_ticks = timer4_source_ticks(cpu, cycles);
        if(cpu.timer4_deadtime_enabled(0) || cpu.timer4_deadtime_enabled(1) ||
            cpu.timer4_deadtime_enabled(2)) {
            while(source_ticks--) {
                timer4_deadtime_update(cpu, true);
                if(++timer.divider_cycle >= timer.divider) {
                    timer.divider_cycle = 0;
                    timer4_advance_ticks(cpu, 1);
                    timer4_deadtime_update(cpu, false);
                }
            }
        } else {
            uint64_t timer_ticks = ticks_from_timer4_source(
                timer.divider_cycle, source_ticks, timer.divider);
            timer.divider_cycle = uint32_t(
                (timer.divider_cycle + source_ticks) % timer.divider);
            timer4_advance_ticks(cpu, timer_ticks);
        }
    }

    timer.prev_update_cycle = target_cycle;
}

void atmega32u4_t::timer4_fault_sample(bool pin, bool comparator, uint64_t sample_cycle)
{
    if(!is_32u4()) return;
    auto& t = timer4;
    auto& d = data[reg::addr::TCCR4D];
    const bool level = d & 8 ? comparator : pin;
    const bool edge = level != t.fault_level;
    t.fault_level = level;
    if(!(d & 0x40) || (data[reg::addr::PRR1] & 0x10)) {
        t.fault_pending = false; return;
    }
    const bool selected = level == bool(d & 0x10);
    if(!selected) { t.fault_pending = false; return; }
    if(edge) {
        t.fault_pending = true;
        t.fault_due = sample_cycle + ((d & 0x20) ? 4 : 0);
    }
    if(!t.fault_pending || sample_cycle < t.fault_due) return;
    t.fault_pending = false;
    ++jumperly_pad_epoch;
    timer4_advance_to(*this, sample_cycle);
    // A fault clears the COM bits and releases the pins to PORT/DDR.
    data[reg::addr::TCCR4A] &= 0x0f;
    data[reg::addr::TCCR4C] &= 0x03;
    d = uint8_t((d & ~0x40) | 4);
    timer4_deadtime_update(*this, false);
    timer4_refresh_config(*this, false);
    timer4_reschedule(*this);
    schedule_interrupt_check();
}

void atmega32u4_t::update_timer4()
{
    timer_pads_watch watch(*this, true);
    timer4_advance_to(*this, cycle_count);
    timer4_refresh_config(*this, false);
    timer4_reschedule(*this);
}

ARDENS_FORCEINLINE static void timer4_write_barrier(atmega32u4_t& cpu)
{
    timer4_advance_to(cpu, cpu.cycle_count + 1);
}

void atmega32u4_t::timer4_handle_st_regs(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    timer4_write_barrier(cpu);

    if(ptr == reg::addr::TCCR4A)
    {
        if(!(x & reg::bit::TCCR4A::PWM4A) && (x & reg::bit::TCCR4A::FOC4A))
            apply_compare_latch(cpu.timer4.ocA, x >> 6);
        if(!(x & reg::bit::TCCR4A::PWM4B) && (x & reg::bit::TCCR4A::FOC4B))
            apply_compare_latch(cpu.timer4.ocB, (x >> 4) & 3);
        x &= uint8_t(~(reg::bit::TCCR4A::FOC4A | reg::bit::TCCR4A::FOC4B));
    }
    if(ptr == reg::addr::TCCR4C)
    {
        if(!(x & reg::bit::TCCR4C::PWM4D) && (x & reg::bit::TCCR4C::FOC4D))
            apply_compare_latch(cpu.timer4.ocD, (x >> 2) & 3);
        x &= uint8_t(~reg::bit::TCCR4C::FOC4D);
    }
    if(ptr == reg::addr::TIFR4)
        x = cpu.data[reg::addr::TIFR4] & ~x;

    if(ptr == reg::addr::TCCR4B)
    {
        if(x & reg::bit::TCCR4B::PSR4)
            cpu.timer4.divider_cycle = 0;
        x &= ~reg::bit::TCCR4B::PSR4;
    }

    if(ptr == reg::addr::TC4H)
        x &= 0x07;

    if(ptr == reg::addr::TCCR4D) {
        // FPF4 is W1C. A zero write preserves the latched fault.
        x = uint8_t((x & ~4) | (cpu.data[ptr] & 4 & ~x));
        cpu.timer4.fault_pending = false;
        cpu.schedule_interrupt_check();
    }
    cpu.data[ptr] = x;
    timer4_deadtime_update(cpu, false);

    if(ptr == reg::addr::TCNT4)
    {
        uint32_t hi_mask = cpu.timer4.enhc ? 0x07 : 0x03;
        uint32_t tcnt = (((uint32_t)cpu.data[reg::addr::TC4H] & hi_mask) << 8) | x;
        tcnt &= 0x07ff;
        cpu.timer4.compare_block_next_tick = true;
        if(!timer4_running(cpu))
        {
            cpu.timer4.tcnt = tcnt;
            cpu.data[reg::addr::TCNT4] = uint8_t(tcnt);
            cpu.timer4.tcnt_write_pending = false;
            cpu.timer4.tcnt_write_pending_seen = false;
        }
        else
        {
            cpu.timer4.tcnt_write_pending = true;
            cpu.timer4.tcnt_write_pending_seen = false;
            cpu.timer4.tcnt_write_value = tcnt;
            cpu.data[reg::addr::TCNT4] = uint8_t(cpu.timer4.tcnt);
        }
    }

    timer4_refresh_config(cpu, false);
    timer4_reschedule(cpu);
}

void atmega32u4_t::timer4_handle_st_tifr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    assert(ptr == reg::addr::TIFR4);
    cpu.data[reg::addr::TIFR4] &= ~x;
    cpu.schedule_interrupt_check();
}

void atmega32u4_t::timer4_handle_st_ocrN(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    timer4_write_barrier(cpu);
    uint16_t ocr = ((uint16_t)cpu.data[reg::addr::TC4H] << 8);
    ocr &= (cpu.timer4.enhc ? 0x700 : 0x300);
    ocr |= x;
    if(ptr == reg::addr::OCR4A) cpu.timer4.ocrNa_next = ocr;
    if(ptr == reg::addr::OCR4B) cpu.timer4.ocrNb_next = ocr;
    if(ptr == reg::addr::OCR4C) cpu.timer4.ocrNc_next = ocr;
    if(ptr == reg::addr::OCR4D) cpu.timer4.ocrNd_next = ocr;
    cpu.data[ptr] = x;
    timer4_refresh_config(cpu, false);
    timer4_reschedule(cpu);
}

uint8_t atmega32u4_t::timer4_handle_ld_tcnt(atmega32u4_t& cpu, uint16_t ptr)
{
    if(cpu.timer4.tcnt_write_pending && cpu.timer4.tcnt_write_pending_seen)
    {
        cpu.timer4.prev_update_cycle = cpu.cycle_count;
        cpu.timer4.tcnt = cpu.timer4.tcnt_write_value;
        cpu.timer4.compare_block_next_tick = true;
        cpu.timer4.tcnt_write_pending = false;
        cpu.timer4.tcnt_write_pending_seen = false;
        cpu.data[reg::addr::TCNT4] = uint8_t(cpu.timer4.tcnt);
    }

    cpu.update_timer4();
    if(ptr == reg::addr::TCNT4)
    {
        cpu.timer4.tc4h_latch = uint8_t((cpu.timer4.tcnt >> 8) & 0x07);
        cpu.data[reg::addr::TC4H] = cpu.timer4.tc4h_latch;
    }
    if(cpu.timer4.tcnt_write_pending)
        cpu.timer4.tcnt_write_pending_seen = true;
    return cpu.data[ptr];
}

void atmega32u4_t::st_handle_gtccr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x)
{
    assert(ptr == reg::addr::GTCCR);
    sync_write_barrier(cpu);
    if(x & (reg::bit::GTCCR::PSRSYNC | reg::bit::GTCCR::TSM))
        cpu.timer_sync.prescaler_cycle = 0;
    if(!cpu.is_32u4() && (x & (reg::bit::GTCCR::PSRASY | reg::bit::GTCCR::TSM)))
        cpu.timer2_prescaler_cycle = 0;
    cpu.data[reg::addr::GTCCR] = x & reg::bit::GTCCR::TSM;
    sync_refresh_configs(cpu, false);
    sync_reschedule(cpu);
}

}
