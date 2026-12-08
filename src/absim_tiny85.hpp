#include "absim.hpp"

namespace absim
{

// ATtiny85 blocks the ATtiny13A does not have (2586Q): Timer1 (section 12),
// its PLL clock (6.1.5, 12.3.9), the dead time generator (14), USI (15), the
// extended ADC (17) and the analog comparator (16). The shared tiny blocks
// (port B, INT0 and PCINT, Timer0, EEPROM, watchdog, sleep, CLKPR) live with
// the ATtiny13A code and read the chip's layout from tiny(). The ADC
// conversion engine is shared too; its registers, the auto trigger and the
// comparator (tiny_adc_*, tiny_comparator_*) are here and serve both chips:
// the ATtiny13A has the same blocks with a narrower selection (DS40002307A
// 13, 14), which its masks in tiny_regs_t express.
//
// Registers without behaviour of their own (GPIOR0-GPIOR2, DWDR) are plain
// storage: valid data addresses in data_address_valid().

namespace t85
{
// Data addresses (I/O address + 0x20), register summary (23, p. 200).
constexpr uint16_t PRR = 0x40, DTPS1 = 0x43, DT1B = 0x44, DT1A = 0x45, PLLCSR = 0x47,
    OCR1B = 0x4b, GTCCR = 0x4c, OCR1C = 0x4d, OCR1A = 0x4e, TCNT1 = 0x4f, TCCR1 = 0x50;
// TCCR1 (12.3.1, p. 89), GTCCR (12.3.2, p. 90), PLLCSR (12.3.9, p. 94),
// PRR (7.5.2, p. 38).
constexpr uint8_t CTC1 = 0x80, PWM1A = 0x40, PWM1B = 0x40, FOC1B = 0x08, FOC1A = 0x04,
    PSR1 = 0x02, PSR0 = 0x01, LSM = 0x80, PCKE = 0x04, PLLE = 0x02, PLOCK = 0x01,
    PRTIM1 = 0x08;
// PCK, the fast peripheral clock: 64 MHz, 32 MHz in Low Speed Mode (12.1,
// p. 83; 12.3.9, p. 94).
constexpr uint64_t PCK_HZ = 64000000, PCK_LSM_HZ = 32000000;
// ADMUX (17.13.1, p. 134), ADCSRA (17.13.2, p. 136), ADCSRB (17.13.4,
// p. 137-138; bits 4:3 read zero) and ACSR (16.2.2, p. 120; bit 2 reads
// zero).
constexpr uint8_t REFS1 = 0x80, REFS0 = 0x40, ADLAR = 0x20, REFS2 = 0x10,
    ADEN = 0x80, ADSC = 0x40, ADATE = 0x20, ADIF = 0x10, BIN = 0x80, ACME = 0x40, IPR = 0x20,
    ADTS = 0x07, ACD = 0x80, ACBG = 0x40, ACO = 0x20, ACI = 0x10;
// INTF0 and PCIF in GIFR (9.3.3, p. 52).
constexpr uint8_t INTF0 = 0x40, PCIF = 0x20;
// Board ABI analog inputs (avr_analog_input) of both tiny chips: 0-3
// ADC0-ADC3 (PB5, PB2, PB4, PB3; Table 17-4, p. 135; DS40002307A Table
// 14-3), 4 AIN0 (PB0) and 5 AIN1 (PB1) (Table 10-5, p. 63; DS40002307A 13).
constexpr unsigned AIN0_INPUT = 4, AIN1_INPUT = 5;
// The bandgap ACBG puts on the comparator's positive input, VBG typical
// (Table 21-4, p. 165).
constexpr int32_t BANDGAP_MV = 1100;
// Three CPU clocks of trigger synchronization (17.5, p. 126).
constexpr uint32_t TRIGGER_SYNC_CLOCKS = 3;
// USICR (15.5.4, p. 116) and USISR (15.5.3, p. 115) bits; USCK/SCL is PB2, DI/SDA PB0 and DO PB1
// (Table 10-5, p. 63).
constexpr uint8_t USISIE = 0x80, USIOIE = 0x40, USIWM1 = 0x20, USIWM0 = 0x10, USIWM = 0x30,
    USICS1 = 0x08, USICS0 = 0x04, USICLK = 0x02, USITC = 0x01, USISIF = 0x80, USIOIF = 0x40,
    USIPF = 0x20, USIDC = 0x10, USICNT = 0x0f, USI_FLAGS = 0xe0, USI_SCL = 0x04, USI_SDA = 0x01;
constexpr unsigned USI_SDA_GPIO = 0, USI_DO_GPIO = 1, USI_SCL_GPIO = 2;

// Timer clocks from TCNT1 = c until it reads v. The counter counts up and
// goes back to 0x00 after OCR1C (`top`) when `clears` (CTC1 or a PWM mode)
// and it is not above OCR1C, after 0xFF otherwise. UINT32_MAX: never.
inline uint32_t timer1_distance(uint8_t c, uint8_t v, bool clears, uint8_t top)
{
    if(clears && c <= top)
    {
        if(v > top) return UINT32_MAX;
        return v > c ? uint32_t(v - c) : uint32_t(top - c) + 1 + v;
    }
    if(v > c) return uint32_t(v - c);
    if(clears && v > top) return UINT32_MAX;
    return 0x100u - c + v;
}
}

void atmega32u4_t::tiny85_timer1_reset()
{
    // OCR1C resets to 0xFF (12.3.6, p. 92), the other Timer1 registers to
    // zero. With the PLL as the system clock (CKSEL = 0001, Table 6-1) PLLE
    // always reads one (12.3.9, p. 94); PLOCK follows it (spec decision 10).
    data[t85::OCR1C] = 0xff;
    data[t85::PLLCSR] = tiny85_pll_clock() ? t85::PLLE | t85::PLOCK : 0;
    tiny85_t1 = {};
    tiny85_t1.last_cycle = cycle_count;
    tiny85_timer1_schedule();
}

// Timer1 accounting, at the end of every executed step (advance_cycle) and
// before a write that changes how it counts.
//
// Two clock domains (12.1-12.2, p. 83-84). In the synchronous mode Timer1
// counts CK, the system clock after CLKPR, one per CPU clock. In the
// asynchronous mode (PCKE) it counts PCK, 64 MHz or 32 MHz with LSM, which
// the PLL makes from the RC oscillator and CLKPR does not divide: the
// elapsed CPU clocks are converted at the CLKPR divider in force while they
// ran into cycles of the undivided system clock (the 8 MHz RC oscillator, or
// the 16 MHz PLL clock with CKSEL = 0001, 6.2.2) and from there into PCK
// clocks, the remainder carried over, so a CLKPR change neither gains nor
// loses PCK clocks. The synchronization registers between the domains (Figure
// 12-2, p. 84; 12.3.3, p. 91) delay TCNT1, the flags and written values by
// one or two clocks; that delay is not modelled, and neither is the PLL lock
// time: PLOCK comes with PLLE (spec decision 10).
void atmega32u4_t::tiny85_timer1_update()
{
    auto& s = tiny85_t1;
    const uint64_t elapsed = cycle_count - s.last_cycle;
    s.last_cycle = cycle_count;
    if(!elapsed) return;
    // clkI/O and clkPCK run awake and in Idle only (Table 7-1, p. 34);
    // PRTIM1 freezes the module (7.3, p. 36; 7.5.2, p. 38).
    if((sleep328p && sleep328p_mode != 0) || (data[t85::PRR] & t85::PRTIM1)) return;
    const uint8_t pllcsr = data[t85::PLLCSR];
    uint64_t clocks = elapsed;
    if(pllcsr & t85::PCKE)
    {
        // Without PLLE the PLL is stopped and there is no PCK (12.3.9).
        if(!(pllcsr & t85::PLLE)) return;
        const uint64_t pck = (pllcsr & t85::LSM) ? t85::PCK_LSM_HZ : t85::PCK_HZ;
        const uint64_t total = s.pck_rem + elapsed * clock_divider() * pck;
        clocks = total / source_clock_hz();
        s.pck_rem = total % source_clock_hz();
    }
    // The 14-bit prescaler counts T1CK whatever CS1 selects (Figure 12-1,
    // p. 83); CS1 = n takes T1CK / 2^(n - 1) from it (Table 12-5, p. 89-90).
    const uint64_t before = s.prescaler;
    s.prescaler = uint32_t((before + clocks) & 0x3fff);
    const uint32_t cs = data[t85::TCCR1] & 0x0f;
    if(!cs) return;
    uint64_t ticks = ((before + clocks) >> (cs - 1)) - (before >> (cs - 1));
    // Clocks without an effect only move TCNT1; 0x00 is always an event, so
    // that never wraps.
    while(ticks >= s.to_event)
    {
        ticks -= s.to_event;
        data[t85::TCNT1] = uint8_t(data[t85::TCNT1] + s.to_event - 1);
        tiny85_timer1_clock();
        tiny85_timer1_schedule();
    }
    data[t85::TCNT1] = uint8_t(data[t85::TCNT1] + ticks);
    s.to_event -= uint32_t(ticks);
}

// One Timer1 clock: TCNT1 moves on, the compare matches set their flags and
// outputs (12.2-12.3, p. 85-93; the model's reading of the datasheet is in
// the facts file, section 12.1).
void atmega32u4_t::tiny85_timer1_clock()
{
    auto& s = tiny85_t1;
    const tiny_regs_t& t = tiny();
    const uint8_t tccr1 = data[t85::TCCR1], gtccr = data[t85::GTCCR];
    const uint8_t top = data[t85::OCR1C];
    const bool pwm_a = (tccr1 & t85::PWM1A) != 0, pwm_b = (gtccr & t85::PWM1B) != 0;
    const bool pwm = pwm_a || pwm_b;
    // CTC1 and the PWM modes reset the counter after the OCR1C match (12.3.1-
    // 12.3.2, p. 89-90), at the next timer clock: the period is OCR1C + 1
    // timer clocks (fPWM, p. 87).
    const bool clears = pwm || (tccr1 & t85::CTC1);
    const uint8_t c = data[t85::TCNT1];
    const uint8_t n = clears && c == top ? 0 : uint8_t(c + 1);
    // A match needs the counter to count to the value (12.3.4-12.3.6, p. 91-92).
    const bool match_a = n == s.ocr1a, match_b = n == s.ocr1b;
    // TOV1 (12.3.8, p. 93; 12.2, p. 85): the overflow from 0xFF in normal
    // mode; in PWM mode the OCR1C match, or 0xFF to 0x00 above OCR1C.
    const bool tov = pwm ? n == top || (c == 0xff && c != top) : c == 0xff;
    data[t.tifr] |= uint8_t((match_a ? t.ocf1a : 0) | (match_b ? t.ocf1b : 0) | (tov ? t.tov1 : 0));
    // PWM mode (Table 12-1, p. 86): COM1x = 01 and 10 set OC1x at TCNT1 = 0x00
    // and clear it on the match, 11 the other way round. At 0x00 the match
    // comes after BOTTOM, so OCR1x = 0x00 holds the match level; with OCR1x =
    // OCR1C the match does not act (Table 12-2, p. 87). Normal mode (Tables
    // 12-4 and 12-6, p. 89-90): toggle, clear or set on the match.
    auto output = [&](bool& oc, uint8_t com, bool pwm_x, bool match, uint8_t ocr) {
        if(!com) return;
        if(pwm_x)
        {
            if(n == 0) oc = com != 3;
            if(match && ocr != top) oc = com == 3;
        }
        else if(match) oc = com == 1 ? !oc : com == 3;
    };
    output(s.oc1a, (tccr1 >> 4) & 3, pwm_a, match_a, s.ocr1a);
    output(s.oc1b, (gtccr >> 4) & 3, pwm_b, match_b, s.ocr1b);
    // PWM mode latches the written OCR1A and OCR1B when the counter reaches
    // OCR1C (12.2.2, p. 86); each channel by its own PWM1x bit.
    if(n == top)
    {
        if(pwm_a) s.ocr1a = data[t85::OCR1A];
        if(pwm_b) s.ocr1b = data[t85::OCR1B];
    }
    data[t85::TCNT1] = n;
}

// Timer clocks until the next clock with an effect: 0x00 (overflow, clear,
// BOTTOM), the compare values and, in PWM mode, OCR1C (TOV1 and the latch).
void atmega32u4_t::tiny85_timer1_schedule()
{
    auto& s = tiny85_t1;
    const uint8_t c = data[t85::TCNT1], top = data[t85::OCR1C];
    const bool pwm = (data[t85::TCCR1] & t85::PWM1A) || (data[t85::GTCCR] & t85::PWM1B);
    const bool clears = pwm || (data[t85::TCCR1] & t85::CTC1);
    uint32_t next = t85::timer1_distance(c, 0, clears, top);
    next = std::min(next, t85::timer1_distance(c, s.ocr1a, clears, top));
    next = std::min(next, t85::timer1_distance(c, s.ocr1b, clears, top));
    if(pwm) next = std::min(next, t85::timer1_distance(c, top, clears, top));
    s.to_event = next;
}

// Timer1, PLL and dead time register writes, DTPS1 (0x43) to TCCR1 (0x50);
// false for the other registers of that range, which the shared tiny code
// stores.
bool atmega32u4_t::st_tiny85_timer1(uint16_t ptr, uint8_t x)
{
    auto& s = tiny85_t1;
    switch(ptr)
    {
    case t85::DTPS1: // Bits 7:2 read zero (14.1.1, p. 106).
        data[ptr] = x & 0x03;
        return true;
    case t85::DT1B: // 14.1.2-14.1.3, p. 107.
    case t85::DT1A:
        data[ptr] = x;
        return true;
    case t85::PLLCSR:
    {
        tiny85_timer1_update();
        // 12.3.9 (p. 94): PCKE "can be set only if PLLE bit is set" and "if
        // the PLL has been enabled earlier"; with the PLL as the system clock
        // PLLE always reads one and LSM cannot be set; bits 6:3 read zero.
        // PLOCK comes with PLLE (spec decision 10). The model also takes
        // PCKE from the write that sets PLLE, the one-line PCKE | PLLE of
        // published sketches (a model reading, facts section 12.1); PCKE
        // with PLLE zero in the register and in the value is refused.
        const bool pll_clock = tiny85_pll_clock();
        const bool plle = (x & t85::PLLE) || pll_clock;
        const bool pcke = (x & t85::PCKE) && ((data[ptr] | x) & t85::PLLE);
        const bool lsm = (x & t85::LSM) && !pll_clock;
        data[ptr] = uint8_t((lsm ? t85::LSM : 0) | (pcke ? t85::PCKE : 0) |
            (plle ? t85::PLLE | t85::PLOCK : 0));
        return true;
    }
    case t85::OCR1A:
        tiny85_timer1_update();
        data[ptr] = x;
        // Normal mode compares with the written value at once; PWM mode
        // latches it at OCR1C (12.2.2, p. 86).
        if(!(data[t85::TCCR1] & t85::PWM1A)) s.ocr1a = x;
        break;
    case t85::OCR1B:
        tiny85_timer1_update();
        data[ptr] = x;
        if(!(data[t85::GTCCR] & t85::PWM1B)) s.ocr1b = x;
        break;
    case t85::OCR1C:
    case t85::TCNT1:
        // A TCNT1 write equal to OCR1x is no match: matches come only from
        // counting (12.3.4-12.3.6, p. 91-92).
        tiny85_timer1_update();
        data[ptr] = x;
        break;
    case t85::TCCR1:
        tiny85_timer1_update();
        data[ptr] = x;
        if(!(x & t85::PWM1A)) s.ocr1a = data[t85::OCR1A];
        break;
    case t85::GTCCR:
    {
        tiny85_timer1_update();
        // FOC1A and FOC1B (12.3.2, p. 90-91) act in normal mode only, by the
        // COM1x bits in force (COM1B and PWM1B from this write), as a compare
        // match without the flag, and read zero.
        auto force = [](bool& oc, uint8_t com) {
            if(com == 1) oc = !oc;
            else if(com == 2) oc = false;
            else if(com == 3) oc = true;
        };
        if((x & t85::FOC1A) && !(data[t85::TCCR1] & t85::PWM1A))
            force(s.oc1a, (data[t85::TCCR1] >> 4) & 3);
        if((x & t85::FOC1B) && !(x & t85::PWM1B))
            force(s.oc1b, (x >> 4) & 3);
        // PSR1 resets the Timer1 prescaler, leaves TCNT1 and reads zero
        // (p. 91); TSM holds PSR0 only (11.9.1, p. 77). PSR0 as on the
        // ATtiny13A.
        if(x & t85::PSR1) s.prescaler = 0;
        if(x & t85::PSR0) tiny_timer_prescaler_cycle = 0;
        data[ptr] = x & tiny().gtccr_mask;
        if(!(x & t85::PWM1B)) s.ocr1b = data[t85::OCR1B];
        break;
    }
    default:
        return false;
    }
    tiny85_timer1_schedule();
    return true;
}

// Timer1's level on port B pin `gpio` ahead of the dead time generator, or
// -1 when Timer1 does not drive the pin: OC1A on PB1 and OC1B on PB4 when
// COM1x is not 00, their inverses on PB0 and PB3 with COM1x = 01 in PWM mode
// only (Tables 12-1 and 12-4 to 12-6, p. 86-90; Tables 10-4 and 10-5,
// p. 63). The pin needs its DDRB bit (12.3.1, p. 89), checked by the caller.
int atmega32u4_t::tiny85_timer1_output(unsigned gpio) const
{
    const uint8_t tccr1 = data[t85::TCCR1], gtccr = data[t85::GTCCR];
    switch(gpio)
    {
    case 0: return (tccr1 & 0x70) == 0x50 ? !tiny85_t1.oc1a : -1;
    case 1: return (tccr1 & 0x30) ? tiny85_t1.oc1a : -1;
    case 3: return (gtccr & 0x70) == 0x50 ? !tiny85_t1.oc1b : -1;
    case 4: return (gtccr & 0x30) ? tiny85_t1.oc1b : -1;
    default: return -1;
    }
}

// The frequency and duty Timer1 gives pin `gpio`, zero frequency when it does
// not drive the pin or holds it at a level. The dead time generator (14,
// p. 105-107) delays the rise of OC1x by DT1xH and of its inverse by DT1xL
// clocks of the dead time prescaler, which divides the Timer1 clock ahead of
// CS1 (CK or PCK) by 1, 2, 4 or 8: each arm's duty is shorter by its delay,
// not below zero (spec decision 9).
atmega32u4_t::tiny85_pwm_t atmega32u4_t::tiny85_timer1_pwm(unsigned gpio) const
{
    if(tiny85_timer1_output(gpio) < 0) return {};
    const uint8_t tccr1 = data[t85::TCCR1], gtccr = data[t85::GTCCR];
    const uint8_t pllcsr = data[t85::PLLCSR];
    const uint32_t cs = tccr1 & 0x0f;
    // A stopped, frozen or unclocked Timer1 holds its outputs.
    if(!cs || (data[t85::PRR] & t85::PRTIM1) || (sleep328p && sleep328p_mode != 0)) return {};
    const bool async = (pllcsr & t85::PCKE) != 0;
    if(async && !(pllcsr & t85::PLLE)) return {};
    const double t1ck = async ? double((pllcsr & t85::LSM) ? t85::PCK_LSM_HZ : t85::PCK_HZ) :
        double(source_clock_hz()) / clock_divider();
    const double n = double(1u << (cs - 1));
    const bool b = gpio == 3 || gpio == 4, inverted = gpio == 0 || gpio == 3;
    const uint8_t control = b ? gtccr : tccr1;
    const uint8_t com = (control >> 4) & 3;
    const uint8_t top = data[t85::OCR1C];
    const uint8_t ocr = b ? tiny85_t1.ocr1b : tiny85_t1.ocr1a;
    const bool clears = (tccr1 & (t85::PWM1A | t85::CTC1)) || (gtccr & t85::PWM1B);
    const double period = clears ? top + 1.0 : 256.0; // timer clocks
    if(!(control & 0x40))
    {
        // Normal mode: toggling on the one match of each counter period is a
        // square wave; clear and set leave a level.
        if(com != 1 || (clears && ocr > top)) return {};
        return {t1ck / (2.0 * n * period), 0.5};
    }
    // Table 12-2 (p. 87): OCR1x = 0x00 or OCR1C holds the level; above OCR1C
    // there is no match.
    if(ocr == 0 || ocr >= top) return {};
    const double high = (com == 3 ? period - ocr : double(ocr)) * n; // T1CK clocks
    const uint8_t dt = data[b ? t85::DT1B : t85::DT1A];
    const double unit = double(1u << (data[t85::DTPS1] & 3));
    const double pulse = inverted ? period * n - high - (dt & 15) * unit : high - (dt >> 4) * unit;
    return {t1ck / (n * period), std::max(0.0, pulse) / (n * period)};
}

// ADC (17) and analog comparator (16) of the ATtiny85 and the ATtiny13A
// (DS40002307A 14 and 13). The conversion engine (start, sample, end, ADCL
// lock) is in absim_atmega32u4.hpp; the code of a conversion comes from the
// host, asked at the sample (jumperly gate, tiny_adc_request_*), which owns
// the voltages, references and result formulas (spec decisions 6-8). Model
// readings of the datasheet are in the facts file, section 12.1.

void atmega32u4_t::tiny_analog_reset()
{
    tiny_analog = {};
    tiny_analog.clock_origin = cycle_count;
}

// The data registers present the result by the ADLAR in force: a change
// acts at once, during a conversion or not (17.13.1, p. 134; 17.13.3,
// p. 137).
void atmega32u4_t::tiny_adc_show()
{
    const tiny_regs_t& t = tiny();
    const uint16_t result = tiny_analog.result;
    if(data[t.admux] & t85::ADLAR)
    {
        data[t.adcl] = uint8_t((result & 3) << 6);
        data[t.adch] = uint8_t(result >> 2);
    }
    else
    {
        data[t.adcl] = uint8_t(result);
        data[t.adch] = uint8_t(result >> 8);
    }
}

// The host request of the conversion in progress, made at its sample:
// MUX3:0 | BIN << 4 | IPR << 5 and REFS2 << 2 | REFS1 << 1 | REFS0. MUX and
// REFS are the selection latched at the start (17.6, p. 128); BIN and IPR
// are not buffered and are read now. The ATtiny13A has MUX1:0 and REFS0
// only: the bits it lacks read zero in its registers.
uint32_t atmega32u4_t::tiny_adc_request_mux() const
{
    const uint8_t adcsrb = data[tiny().adcsrb];
    return uint32_t(tiny_adc_mux & 0x0f) | ((adcsrb & t85::BIN) ? 0x10u : 0u) |
        ((adcsrb & t85::IPR) ? 0x20u : 0u);
}

uint32_t atmega32u4_t::tiny_adc_request_refs() const
{
    const uint8_t admux = tiny_adc_admux;
    return ((admux & t85::REFS2) ? 4u : 0u) | ((admux & t85::REFS1) ? 2u : 0u) |
        ((admux & t85::REFS0) ? 1u : 0u);
}

// ADMUX, ADCSRB and ACSR writes; false for the other registers.
bool atmega32u4_t::st_tiny_analog(uint16_t ptr, uint8_t x)
{
    const tiny_regs_t& t = tiny();
    if(ptr == t.admux)
    {
        const uint8_t old = data[ptr];
        x &= t.admux_mask;
        data[ptr] = x;
        // "Whenever these bits are changed, the next conversion will take
        // 25 ADC clock cycles" (2586Q 17.13.1, p. 134).
        if((old ^ x) & t.refs_restart_mask) tiny_analog.refs_changed = true;
        if((old ^ x) & t85::ADLAR) tiny_adc_show();
        return true;
    }
    if(ptr == t.adcsrb)
    {
        data[ptr] = x & t.adcsrb_mask;
        // Selecting a source whose flag is set is a trigger edge (17.13.4,
        // p. 138).
        tiny_adc_poll_trigger();
        return true;
    }
    if(ptr == t.acsr)
    {
        // ACO is read-only, ACI is write-one-to-clear (16.2.2, p. 120).
        const uint8_t old = data[ptr];
        data[ptr] = uint8_t((x & 0xcb) | (old & t85::ACO) | ((x & t85::ACI) ? 0 : old & t85::ACI));
        tiny_adc_poll_trigger();
        return true;
    }
    return false;
}

// The auto trigger signal: the interrupt flag ADTS selects (Table 17-6,
// p. 138). 000 is free running, which the end of a conversion restarts;
// 111 has no source.
bool atmega32u4_t::tiny_adc_trigger_level() const
{
    const tiny_regs_t& t = tiny();
    switch(data[t.adcsrb] & t85::ADTS)
    {
    case 1: return (data[t.acsr] & t85::ACI) != 0;
    case 2: return (data[t.gifr] & t85::INTF0) != 0;
    case 3: return (data[t.tifr] & t.ocf0a) != 0;
    case 4: return (data[t.tifr] & t.tov0) != 0;
    case 5: return (data[t.tifr] & t.ocf0b) != 0;
    case 6: return (data[t.gifr] & t85::PCIF) != 0;
    default: return false;
    }
}

// The edge detector of Figure 17-2 (p. 125), polled at instruction
// boundaries and after the writes that select the source or clear its flag.
// A rising edge with ADEN and ADATE starts a conversion unless one is in
// progress; a flag that stays set starts no other (17.4, p. 124). The ADC
// runs awake, in Idle and in ADC Noise Reduction (Table 7-1, p. 34).
void atmega32u4_t::tiny_adc_poll_trigger()
{
    const tiny_regs_t& t = tiny();
    const bool level = tiny_adc_trigger_level();
    if(level && !tiny_analog.trigger_high &&
       (data[t.adcsra] & (t85::ADEN | t85::ADATE)) == (t85::ADEN | t85::ADATE) &&
       !tiny_adc_busy && !(data[t.prr] & t.pradc) && (!sleep328p || sleep328p_mode <= 1))
    {
        data[t.adcsra] |= t85::ADSC; // ADSC reads one in every conversion (p. 125).
        start_tiny_adc(true);
    }
    tiny_analog.trigger_high = level;
}

// The comparator compares while ACD = 0 and PRADC = 0 (16.2.2, p. 120;
// 7.5.2, p. 38) and its output synchronizer has the I/O clock: awake and in
// Idle (Table 7-1, p. 34).
bool atmega32u4_t::tiny_comparator_active() const
{
    const tiny_regs_t& t = tiny();
    return !(data[t.acsr] & t85::ACD) && !(data[t.prr] & t.pradc) &&
        !(sleep328p && sleep328p_mode != 0);
}

// The board analog input on the negative comparator input: ADC channel
// MUX[1:0] with ACME and the ADC off, AIN1 otherwise (Table 16-1, p. 119).
unsigned atmega32u4_t::tiny_comparator_negative() const
{
    const tiny_regs_t& t = tiny();
    if((data[t.adcsrb] & t85::ACME) && !(data[t.adcsra] & t85::ADEN)) return data[t.admux] & 3;
    return t85::AIN1_INPUT;
}

// One comparison, inputs in millivolts, negative when unknown: AIN0, or the
// bandgap with ACBG (16.2.2, p. 120), against the negative input. ACO is set
// when the positive input is higher (16, p. 119) and holds while an input is
// unknown. ACI follows the output event ACIS selects (Table 16-2, p. 121;
// the reserved 01 sets nothing). The first comparison after a reset only
// sets ACO: its initial value is N/A, ACI's zero (p. 120).
void atmega32u4_t::tiny_comparator_update(int32_t ain0_mv, int32_t negative_mv)
{
    if(!tiny_comparator_active()) return;
    auto& acsr = data[tiny().acsr];
    const int32_t positive = (acsr & t85::ACBG) ? t85::BANDGAP_MV : ain0_mv;
    if(positive < 0 || negative_mv < 0) return;
    const bool high = positive > negative_mv;
    const bool before = (acsr & t85::ACO) != 0;
    acsr = uint8_t((acsr & ~t85::ACO) | (high ? t85::ACO : 0));
    if(!tiny_analog.aco_valid)
    {
        tiny_analog.aco_valid = true;
        return;
    }
    if(before == high) return;
    const uint8_t mode = acsr & 3;
    if(mode == 0 || (mode == 2 && !high) || (mode == 3 && high)) acsr |= t85::ACI;
}

// USI (15) at pin level. The board adapter reports the pads at every
// instruction boundary (tiny85_usi_pads) and takes the pin overrides of
// Table 10-5 from tiny85_usi_output and tiny85_usi_open_drain. Model
// readings of the datasheet are in the facts file, section 12.1.

void atmega32u4_t::tiny85_usi_reset()
{
    tiny85_usi = {};
}

// PRUSI stops the module's clock (7.5.2, p. 38): no strobe, edge, Timer0
// clock or start condition changes it.
bool atmega32u4_t::tiny85_usi_stopped() const
{
    const tiny_regs_t& t = tiny();
    return (data[t.prr] & t.prusi) != 0;
}

// USI_SCL_HOLD of Table 10-5: the start detector hold, and in mode 11 a set
// USIOIF (Table 15-1, p. 117).
bool atmega32u4_t::tiny85_usi_scl_hold() const
{
    const tiny_regs_t& t = tiny();
    return tiny85_usi.start_hold ||
        ((data[t.usicr] & t85::USIWM) == t85::USIWM && (data[t.usisr] & t85::USIOIF));
}

// USISR as read: USIDC is one when USIDR bit 7 differs from the SDA pad
// (p. 116).
uint8_t atmega32u4_t::tiny85_usi_status() const
{
    const tiny_regs_t& t = tiny();
    const bool msb = (data[t.usidr] & 0x80) != 0;
    const bool sda = (tiny_pad_levels & t85::USI_SDA) != 0;
    return uint8_t(data[t.usisr] | (msb != sda ? t85::USIDC : 0));
}

// The output latch is transparent with an internal clock, and with an
// external one in the first half of the serial clock cycle: USCK/SCL low in
// mode 0, high in mode 1 (p. 110, 115). While open it follows USIDR bit 7.
void atmega32u4_t::tiny85_usi_latch()
{
    if(tiny85_usi_stopped()) return;
    const tiny_regs_t& t = tiny();
    const uint8_t usicr = data[t.usicr];
    const bool scl = (tiny85_usi.pads & t85::USI_SCL) != 0;
    if(!(usicr & t85::USICS1) || scl == ((usicr & t85::USICS0) != 0))
        tiny85_usi.latch = (data[t.usidr] & 0x80) != 0;
}

// One data clock: USIDR shifts left and takes the DI/SDA pad as the USI saw
// it at the last instruction boundary, or at the clock edge being processed
// (p. 115, 118).
void atmega32u4_t::tiny85_usi_shift()
{
    const tiny_regs_t& t = tiny();
    data[t.usidr] = uint8_t((data[t.usidr] << 1) | ((tiny85_usi.pads & t85::USI_SDA) ? 1 : 0));
}

// One counter clock. 15 to 0 sets USIOIF (p. 116) and completes a transfer:
// USIBR gets USIDR (p. 115).
void atmega32u4_t::tiny85_usi_count()
{
    const tiny_regs_t& t = tiny();
    auto& usisr = data[t.usisr];
    const uint8_t count = uint8_t((usisr + 1) & t85::USICNT);
    usisr = uint8_t((usisr & ~t85::USICNT) | count);
    if(count != 0) return;
    usisr |= t85::USIOIF;
    data[t.usibr] = data[t.usidr];
}

// USICR, USISR, USIDR and USIBR writes, false for the other registers.
// `mask` holds the bits the write reaches: SBI and CBI write one bit, also on
// these flag registers (register summary note 3, p. 201).
bool atmega32u4_t::st_tiny85_usi(uint16_t ptr, uint8_t x, uint8_t mask)
{
    const tiny_regs_t& t = tiny();
    auto& u = tiny85_usi;
    if(ptr == t.usibr) return true; // Read-only (15.5.2, p. 115).
    if(ptr == t.usidr)
    {
        data[ptr] = uint8_t((data[ptr] & ~mask) | (x & mask));
        tiny85_usi_latch(); // An open latch passes a new MSB at once (p. 115).
        return true;
    }
    if(ptr == t.usisr)
    {
        // Flags are write-one-to-clear, USIDC is read-only, USICNT is R/W.
        // Clearing USISIF releases the start detector hold (p. 115-116).
        auto& usisr = data[ptr];
        const uint8_t clear = x & mask & t85::USI_FLAGS;
        if(clear & t85::USISIF) u.start_hold = false;
        const uint8_t count = mask & t85::USICNT;
        usisr = uint8_t(((usisr & ~clear) & ~count) | (x & count));
        return true;
    }
    if(ptr != t.usicr) return false;
    // USICLK and USITC read zero (p. 118); USICLK is kept as the counter
    // clock select of the external clock modes (Table 15-2).
    constexpr uint8_t stored = uint8_t(~(t85::USICLK | t85::USITC));
    data[ptr] = uint8_t((data[ptr] & ~(mask & stored)) | (x & mask & stored));
    if(mask & t85::USICLK) u.usiclk = (x & t85::USICLK) != 0;
    if(!tiny85_usi_stopped())
    {
        const uint8_t usicr = data[ptr];
        const uint8_t strobe = x & mask;
        // USITC toggles PORTB2 whatever DDRB2 (p. 118); the pad edge, if any,
        // is an external clock edge at the next boundary. With USICS1 and
        // USICLK it clocks the counter itself.
        if(strobe & t85::USITC)
        {
            data[t.portb] ^= t85::USI_SCL;
            if((usicr & t85::USICS1) && u.usiclk) tiny85_usi_count();
        }
        // USICLK with USICS = 00: a software clock of both, with the DI
        // sampled before this instruction (Table 15-2; p. 118).
        if((strobe & t85::USICLK) && !(usicr & (t85::USICS1 | t85::USICS0)))
        {
            tiny85_usi_shift();
            tiny85_usi_count();
        }
    }
    tiny85_usi_latch();
    return true;
}

// One pad change of USCK/SCL or DI/SDA, from u.pads to `next`.
void atmega32u4_t::tiny85_usi_edge(uint8_t next)
{
    const tiny_regs_t& t = tiny();
    auto& u = tiny85_usi;
    const uint8_t changed = uint8_t(u.pads ^ next);
    u.pads = next;
    const uint8_t usicr = data[t.usicr];
    auto& usisr = data[t.usisr];
    const bool two_wire = (usicr & t85::USIWM1) != 0;
    const bool scl = (next & t85::USI_SCL) != 0;
    if(changed & t85::USI_SDA)
    {
        // Start and stop conditions, two-wire mode only (15.3.5, p. 113;
        // p. 116): SDA falling or rising while SCL is high.
        if(two_wire && scl)
            usisr |= (next & t85::USI_SDA) ? t85::USIPF : t85::USISIF;
        return;
    }
    // The SCL fall after a start condition engages the hold (Figure 15-6).
    if(two_wire && !scl && (usisr & t85::USISIF)) u.start_hold = true;
    // The clock edge logic needs clkI/O: awake or in Idle (facts 12.1).
    if(!(sleep328p && sleep328p_mode != 0))
    {
        // Any USCK edge sets USISIF in three-wire mode and with the outputs
        // off (p. 115).
        if(!two_wire) usisr |= t85::USISIF;
        if(usicr & t85::USICS1)
        {
            // Data on the rising edge in mode 0, the falling one in mode 1;
            // the counter on both edges unless USICLK selects USITC
            // (Table 15-2, p. 118).
            if(scl != ((usicr & t85::USICS0) != 0)) tiny85_usi_shift();
            if(!u.usiclk) tiny85_usi_count();
        }
    }
    tiny85_usi_latch();
}

// The pads (port B levels before the synchronizer) at an instruction
// boundary. When SCL and SDA both changed since the last call, the SDA change
// is taken while SCL is low: after an SCL fall, before an SCL rise (the SDA
// delay of 15.3.5, p. 113; facts 12.1). True when the USI saw a change, so
// its outputs may have changed.
bool atmega32u4_t::tiny85_usi_pads(uint8_t pads)
{
    auto& u = tiny85_usi;
    pads &= t85::USI_SCL | t85::USI_SDA;
    if(!u.pads_valid || tiny85_usi_stopped())
    {
        u.pads = pads;
        u.pads_valid = true;
        return false;
    }
    const uint8_t changed = uint8_t(u.pads ^ pads);
    if(!changed) return false;
    if(changed == (t85::USI_SCL | t85::USI_SDA))
    {
        const uint8_t sda_first = uint8_t((u.pads & ~t85::USI_SDA) | (pads & t85::USI_SDA));
        const uint8_t scl_first = uint8_t((u.pads & ~t85::USI_SCL) | (pads & t85::USI_SCL));
        tiny85_usi_edge((pads & t85::USI_SCL) ? sda_first : scl_first);
    }
    tiny85_usi_edge(pads);
    return true;
}

// Timer0 Compare Match as the USI clock (USICS = 01, Table 15-2), channel A
// (facts 12.1): both USIDR and the counter.
void atmega32u4_t::tiny85_usi_timer0_match()
{
    const tiny_regs_t& t = tiny();
    if((data[t.usicr] & (t85::USICS1 | t85::USICS0)) != t85::USICS0 || tiny85_usi_stopped()) return;
    tiny85_usi_shift();
    tiny85_usi_count();
    tiny85_usi_latch();
}

// DO on PB1 in three-wire mode (Table 10-5: PVOV = OC0B + OC1A + DO), -1
// when the USI does not drive the pin's value.
int atmega32u4_t::tiny85_usi_output(unsigned gpio) const
{
    const tiny_regs_t& t = tiny();
    if(gpio != t85::USI_DO_GPIO || (data[t.usicr] & t85::USIWM) != t85::USIWM0) return -1;
    return tiny85_usi.latch ? 1 : 0;
}

// SDA (PB0) and SCL (PB2) in two-wire mode: 1 when the pin is pulled low, 0
// when it is released, without a pull-up (Table 10-5: DDOV = (NOT SDA + NOT
// PORTB0) x DDB0 and (USI_SCL_HOLD + NOT PORTB2) x DDB2, PVOV = 0, PUOV =
// 0); -1 when the USI does not own the pin.
int atmega32u4_t::tiny85_usi_open_drain(unsigned gpio) const
{
    const tiny_regs_t& t = tiny();
    if(!(data[t.usicr] & t85::USIWM1)) return -1;
    const uint8_t ddr = data[t.ddrb], port = data[t.portb];
    if(gpio == t85::USI_SDA_GPIO)
        return (ddr & t85::USI_SDA) && (!tiny85_usi.latch || !(port & t85::USI_SDA)) ? 1 : 0;
    if(gpio == t85::USI_SCL_GPIO)
        return (ddr & t85::USI_SCL) && (tiny85_usi_scl_hold() || !(port & t85::USI_SCL)) ? 1 : 0;
    return -1;
}

// USI_START (USISIE and USISIF) or USI_OVF (USIOIE and USIOIF) requested
// (p. 115-117).
bool atmega32u4_t::tiny85_usi_requests(bool overflow) const
{
    const tiny_regs_t& t = tiny();
    const uint8_t usicr = data[t.usicr], usisr = data[t.usisr];
    return overflow ? (usicr & t85::USIOIE) && (usisr & t85::USIOIF) :
        (usicr & t85::USISIE) && (usisr & t85::USISIF);
}

}
