#include "absim_atmega32u4.hpp"
#include <cassert>
#include <memory>

using namespace absim;
namespace addr = reg::addr;

// CPU-only profile test. Does not enable the incomplete Mega host ABI.
static void put_word(atmega32u4_t& c, uint32_t pc, uint16_t word)
{
    c.prog.at(pc * 2) = uint8_t(word);
    c.prog.at(pc * 2 + 1) = uint8_t(word >> 8);
}

static void set_z(atmega32u4_t& c, uint16_t z)
{
    c.gpr(30) = uint8_t(z);
    c.gpr(31) = uint8_t(z >> 8);
}

static uint32_t step(atmega32u4_t& c)
{
    return c.advance_cycle();
}

int main()
{
    auto storage = std::make_unique<atmega32u4_t>();
    auto& c = *storage;
    c.device = avr_device_t::atmega2560;
    c.fuse_hi = 0xdf; // Application reset.
    c.fuse_lo = 0xff;
    c.reset();
    c.no_merged = true;
    assert(c.program_size() == 0x40000);
    assert(c.data_size() == 0x2200);
    assert(c.eeprom_size() == 0x1000);
    assert(c.sp() == 0x21ff);
    c.st(0x0200, 0x34);
    c.st(0x21ff, 0x12);
    c.st(0x2200, 0x56);
    assert(c.ld(0x2200) == 0);
    c.st(0x5b, 0xff); // RAMPZ[1:0]
    c.st(0x5c, 0xff); // EIND[0]
    assert(c.ld(0x5b) == 3 && c.ld(0x5c) == 1);
    c.st(0x5d, 0xff);
    c.st(0x5e, 0xff);
    assert(c.sp() == 0x3fff); // SP has 14 implemented bits.
    c.soft_reset();
    assert(c.ld(0x0200) == 0x34 && c.ld(0x21ff) == 0x12);
    assert(c.sp() == 0x21ff && c.ld(0x5b) == 0 && c.ld(0x5c) == 0);
    // EEPROM addressing beyond the 328P/32U4 range must not alias to 0.
    c.st(addr::EEARL, 0xff);
    c.st(addr::EEARH, 0xff);
    assert(c.ld(addr::EEARH) == 0x0f);
    c.st(addr::EEDR, 0x69);
    c.st(addr::EECR, 4);
    c.st(addr::EECR, 2);
    c.cycle_count += 16 * 3400;
    c.update_eeprom();
    assert(c.eeprom[0xfff] == 0x69 && c.eeprom[0x3ff] == 0xff);
    c.soft_reset();
    assert(c.eeprom[0xfff] == 0x69);

    // Decode an actual four-byte CALL whose target and return address are
    // both above 128 KiB, then exercise an interrupt and RETI there.
    put_word(c, 0x11000, 0x940f);
    put_word(c, 0x11001, 0x1040); // CALL 0x11040 (word address)
    put_word(c, 0x11040, 0x9508); // RET
    put_word(c, 0x0002, 0x9518); // RETI
    put_word(c, 0x11002, 0x9007); // ELPM r0,Z+
    put_word(c, 0x11003, 0x95d8); // ELPM r0,Z
    put_word(c, 0x11004, 0x9519); // EICALL
    put_word(c, 0x11005, 0x9419); // EIJMP
    put_word(c, 0x11006, 0x95c8); // LPM r0,Z
    c.prog[0x1ffff] = 0xa5;
    c.prog[0x20000] = 0x5a;
    c.prog[0] = 0x71;
    c.last_addr = c.program_size();
    c.decode();
    c.pc = 0x11000;
    assert(step(c) == 5 && c.pc == 0x11040);
    assert(c.sp() == 0x21fc);
    assert(c.data[0x21ff] == 2 && c.data[0x21fe] == 0x10 && c.data[0x21fd] == 1);
    assert(step(c) == 5 && c.pc == 0x11002 && c.sp() == 0x21ff);
    c.data[addr::SREG] = 0x80;
    uint8_t flag = 1;
    assert(c.check_interrupt(2, 1, flag));
    assert(c.pc == 2 && c.sp() == 0x21fc && c.wakeup_cycles == 5 && flag == 0);
    for(unsigned i = 0; i < 5; ++i) step(c);
    assert(step(c) == 5 && c.pc == 0x11002 && c.sp() == 0x21ff);
    assert(c.data[addr::SREG] & 0x80);
    set_z(c, 0xffff);
    c.st(0x5b, 1);
    assert(step(c) == 3 && c.gpr(0) == 0xa5 && c.z_word() == 0 && c.ld(0x5b) == 2);
    assert(step(c) == 3 && c.gpr(0) == 0x5a);
    set_z(c, 0x1040);
    c.st(0x5c, 1);
    assert(step(c) == 4 && c.pc == 0x11040);
    assert(step(c) == 5 && c.pc == 0x11005);
    set_z(c, 0x1006);
    assert(step(c) == 2 && c.pc == 0x11006);
    set_z(c, 0);
    assert(step(c) == 3 && c.gpr(0) == 0x71); // LPM ignores RAMPZ.

    // USART0/2/3 addresses overlap 32U4 Timer4/USB, but are not those
    // peripherals on the Mega. They must have no 32U4 handlers.
    for(auto p : {0xc0, 0xc1, 0xc6, 0xd0, 0xd6, 0x130, 0x136})
    {
        assert(c.data_address_valid(p));
        assert(!c.st_handlers[p] && !c.ld_handlers[p]);
    }
    assert(!c.data_address_valid(0xd8)); // USBCON is absent.
    c.st(0xd8, 0xff);
    assert(c.ld(0xd8) == 0);

    // Independent 16-bit counters, compare flags and PRR1 clock gates.
    c.soft_reset();
    c.st(0xa9, 0); c.st(0xa8, 4);
    c.st(0x129, 0); c.st(0x128, 7);
    c.st(0xa1, 1); c.st(0x121, 1);
    c.cycle_count += 10;
    c.update_sync_timers();
    assert(c.timer4mega.tcnt >= 9 && c.timer5.tcnt >= 9);
    assert(c.ld(0x39) & 2);
    assert(c.ld(0x3a) & 2);
    c.st(0x39, 2);
    assert(!(c.ld(0x39) & 2) && (c.ld(0x3a) & 2));
    c.st(0x65, 0x10);
    auto frozen = c.timer4mega.tcnt;
    auto running = c.timer5.tcnt;
    c.cycle_count += 20;
    c.update_sync_timers();
    assert(c.timer4mega.tcnt == frozen && c.timer5.tcnt > running);
    // Timer5 compare interrupt has its own vector, not 32U4 Timer4.
    c.st(0x73, 2);
    c.data[addr::SREG] = c.prev_sreg = 0x80;
    c.pc = 0x11000;
    c.check_all_interrupts();
    assert(c.pc == 94 && c.sp() == 0x21fc);

    // A buffered PWM compare update is not transferred by clock gating.
    c.soft_reset();
    c.st(0x44, 3); c.st(0x47, 64); c.st(0x45, 5);
    c.st(0x80, 1); c.st(0x89, 0); c.st(0x88, 64); c.st(0x81, 13);
    c.st(0x47, 192);
    c.st(0x89, 0); c.st(0x88, 192);
    assert(c.timer0.ocrNa == 64 && c.timer1.ocrNa == 64);
    c.st(0x64, 0x28);
    c.st(0x47, 17); c.st(0x89, 1); c.st(0x88, 17);
    c.cycle_count += 400000;
    c.update_sync_timers();
    assert(c.timer0.ocrNa == 64 && c.timer1.ocrNa == 64);
    c.st(0x64, 0);
    assert(c.timer0.ocrNa == 64 && c.timer1.ocrNa == 64);
    assert(c.ld(0x47) == 192 && c.ld(0x88) == 192);
    c.cycle_count += 300000;
    c.update_sync_timers();
    assert(c.timer0.ocrNa == 192 && c.timer1.ocrNa == 192);

    // MUX5 is bit 3 on Mega, not bit 5 as on 32U4.
    c.soft_reset();
    c.jumperly_adc = [](atmega32u4_t&, uint32_t mux, uint32_t ref) -> uint16_t {
        assert(mux == 0x27 && ref == 1);
        return 0x321;
    };
    c.st(addr::ADMUX, 0x47);
    c.st(addr::ADCSRB, 8);
    c.st(addr::ADCSRA, 0xc7);
    assert(c.adc_latched_mux == 0x27 && c.adc_busy);
    c.cycle_count = c.adc328p_sample_cycle;
    c.update_adc();
    c.cycle_count = c.adc328p_end_cycle;
    c.update_adc();
    assert(c.ld(addr::ADCL) == 0x21 && c.ld(addr::ADCH) == 3);
    assert((c.ld(addr::ADCSRA) & 0x50) == 0x10);
    // Timer0 compare A auto-trigger: MUX5 must not alter ADTS.
    c.soft_reset();
    c.st(addr::ADMUX, 0x47);
    c.st(addr::ADCSRB, 0x0b); // MUX5 + ADTS=3
    c.st(addr::ADCSRA, 0xa7);
    assert(!c.adc_busy);
    c.data[addr::TIFR0] |= 2;
    c.adc328p_poll_trigger();
    assert(c.adc_busy && c.adc_latched_mux == 0x27);
    c.cycle_count = c.adc328p_sample_cycle;
    c.update_adc();
    c.cycle_count = c.adc328p_end_cycle;
    c.update_adc();
    assert(!c.adc_busy && c.ld(addr::ADCL) == 0x21 && c.ld(addr::ADCH) == 3);
    c.adc328p_poll_trigger();
    assert(!c.adc_busy); // held flag does not retrigger
    c.st(addr::TIFR0, 2);
    c.adc328p_poll_trigger();
    c.data[addr::TIFR0] |= 2;
    c.adc328p_poll_trigger();
    assert(c.adc_busy);
    c.soft_reset();
    // Extended GPIO PIN writes toggle PORT, not the physical input latch.
    for(unsigned pin : {0x20u, 0x23u, 0x26u, 0x29u, 0x2cu, 0x2fu, 0x32u,
                        0x100u, 0x103u, 0x106u, 0x109u})
    {
        c.data[pin] = 0;
        c.st(pin+2, 0x12);
        c.st(pin, 0x03);
        assert(c.ld(pin+2) == 0x11 && c.ld(pin) == 0);
    }
    // INT4 low-level wakes from power-down, vectors independently of EIFR.
    c.st(addr::EIMSK, 0x10);
    c.data[addr::PINE] = 0;
    c.st(addr::SMCR, 5);
    c.enter_sleep328p();
    assert(c.sleep328p && !c.active);
    c.data[addr::SREG] = c.prev_sreg = 0x80;
    c.pc = 0x11000;
    c.check_all_interrupts();
    assert(c.pc == 10 && !c.sleep328p && c.sp() == 0x21fc);
    c.soft_reset();
    c.jumperly_i2c = [](atmega32u4_t&, uint32_t op, uint32_t arg) -> uint32_t {
        if(op == 0) { assert(arg == 0x80 || arg == 0x81); return 1; }
        if(op == 1) { assert(arg == 0x35); return 1; }
        if(op == 2) { assert(arg == 0); return 0x67; }
        assert(op == 3); return 1;
    };
    auto twi = [&](uint8_t command, uint8_t expected) {
        c.st(addr::TWCR, command);
        assert(c.twi_busy);
        c.cycle_count = c.twi_done_cycle;
        c.update_twi();
        assert((c.ld(addr::TWSR) & 0xf8) == expected);
    };
    twi(0xa5, 0x08);
    c.data[addr::SREG] = c.prev_sreg = 0x80;
    c.pc = 0x11000;
    c.check_all_interrupts();
    assert(c.pc == 78 && c.sp() == 0x21fc && (c.ld(addr::TWCR) & 0x80));
    c.st(addr::TWDR, 0x80);
    twi(0x85, 0x18);
    c.st(addr::TWDR, 0x35);
    twi(0x85, 0x28);
    twi(0xa5, 0x10);
    c.st(addr::TWDR, 0x81);
    twi(0x85, 0x40);
    twi(0x85, 0x58);
    assert(c.ld(addr::TWDR) == 0x67);
    twi(0x95, 0xf8);
    assert(!c.twi_started && !(c.ld(addr::TWCR) & 0x10));
    c.soft_reset();
    c.st(addr::SPCR, 0x50);
    c.st(addr::SPSR, 1);
    c.st(addr::SPDR, 0x35);
    assert(c.spi_busy && c.spi_done_cycle == c.cycle_count + 16);
    c.spi_datain_byte = 0x67;
    c.cycle_count = c.spi_done_cycle;
    c.update_spi();
    assert(!c.spi_busy && (c.ld(addr::SPSR) & 0x80));
    assert(c.ld(addr::SPDR) == 0x67 && !(c.ld(addr::SPSR) & 0x80));
    c.st(addr::SPDR, 0x42);
    assert(c.spi_busy && c.spi_data_byte == 0x42);
    return 0;
}
