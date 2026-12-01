#include "absim_atmega32u4.hpp"
#include <cassert>
#include <memory>
#include <type_traits>
#include <bitsery/bitsery.h>
#include <bitsery/adapter/buffer.h>
#include <bitsery/traits/vector.h>

using namespace absim;
namespace addr = reg::addr;

static std::array<uint8_t, 65536> xmem_test_ram{};
static uint16_t xmem_seen_address = 0;
static int xmem_test_access(atmega32u4_t&, uint16_t address, bool write, uint8_t value)
{
    xmem_seen_address = address;
    if(write) xmem_test_ram[address] = value;
    return xmem_test_ram[address];
}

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

static uint16_t sbi(uint8_t io, uint8_t bit)
{
    return uint16_t(0x9a00 | (uint16_t(io) << 3) | bit);
}

static uint16_t cbi(uint8_t io, uint8_t bit)
{
    return uint16_t(0x9800 | (uint16_t(io) << 3) | bit);
}

static uint32_t step(atmega32u4_t& c)
{
    return c.advance_cycle();
}

static void timer16_snapshot_regression()
{
    using timer_t = atmega32u4_t::timer16_t;
    timer_t source{};
    source.ocA = true;
    source.ocB = false;
    source.ocC = true;
    source.capture_pin_level = true;
    source.capture_comparator_level = false;
    source.capture_last_level = true;
    source.capture_initialized = true;
    source.capture_pending = true;
    source.capture_pending_level = false;
    source.capture_pending_cycle = 0x123456789abull;

    std::vector<uint8_t> bytes;
    bitsery::Serializer<bitsery::OutputBufferAdapter<std::vector<uint8_t>>> writer(bytes);
    writer(source);
    bytes.resize(writer.adapter().writtenBytesCount());

    timer_t restored{};
    bitsery::Deserializer<bitsery::InputBufferAdapter<std::vector<uint8_t>>> reader(
        bytes.begin(), bytes.end());
    reader(restored);
    assert(reader.adapter().error() == bitsery::ReaderError::NoError);
    assert(reader.adapter().isCompletedSuccessfully());
    assert(restored.ocA && !restored.ocB && restored.ocC);
    assert(restored.capture_pin_level && !restored.capture_comparator_level);
    assert(restored.capture_last_level && restored.capture_initialized);
    assert(restored.capture_pending && !restored.capture_pending_level);
    assert(restored.capture_pending_cycle == source.capture_pending_cycle);
}

int main()
{
    timer16_snapshot_regression();
    static_assert(arduboy_t::NUM_INSTRS == 131072);
    static_assert(std::is_same_v<decltype(arduboy_profiler_hotspot_t{}.begin), uint32_t>);
    arduboy_debugger_state_t debug_state;
    debug_state.breakpoints.set(0x10000);
    assert(debug_state.breakpoints.test(0x10000));
    arduboy_profiler_state_t profiler_state;
    profiler_state.counts.resize(131072);
    profiler_state.counts[0x10000] = 123;
    profiler_state.hotspots.resize(131072);
    profiler_state.hotspots[0x10000] = {123, 0x10000, 0x10001};
    assert(profiler_state.counts[0x10000] == 123);
    assert(profiler_state.hotspots[0x10000].begin == 0x10000);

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
    static_assert(savedata_t::MAX_EEPROM_BYTES == 4096);
    assert(c.sp() == 0x21ff);
    c.pushed_at_least_once = true;
    c.stack_check = 0; // A minimal HEX/ELF image may have no initialized data sections.
    c.autobreaks.reset();
    c.check_stack_overflow(0x0200);
    assert(!c.autobreaks.test(AB_STACK_OVERFLOW));
    c.check_stack_overflow(0x01ff);
    assert(c.autobreaks.test(AB_STACK_OVERFLOW)); // ATmega2560 SRAM starts at 0x0200.
    c.autobreaks.reset();
    c.pushed_at_least_once = false;
    c.st(0x0200, 0x34);
    c.st(0x21ff, 0x12);
    c.st(0x2200, 0x56);
    assert(c.ld(0x2200) == 0);
    c.xmem_access = xmem_test_access;
    c.st(0x74, 0xa9); // lower one wait, upper two waits; boundary 0x4000
    c.st(0x75, 0x79); // reserved bits read zero, XMM=1
    assert(c.ld(0x75) == 1);
    c.st(0x2200, 0x56);
    assert(c.xmem_extra_cycles == 2);
    assert(c.ld(0xa200) == 0x56);
    assert(c.xmem_extra_cycles == 5);
    c.st(0x74, 0);
    assert(c.ld(0x2200) == 0);
    c.st(addr::SPH, 0xff);
    assert(c.ld(addr::SPH) == 0xff); // Mega implements all eight SPH bits, with or without XMEM.
    c.st(0x74, 0x80);
    c.st(0x75, 0x01); // Release PC7 as a GPIO address bit.
    c.data[0x27] = 0x80; // DDRC7 output.
    c.data[0x28] = 0x80; // PORTC7 high drives A15 high.
    c.st(0x2200, 0x5a);
    assert(xmem_seen_address == 0xa200);
    c.data[0x27] = 0;
    c.data[0x28] = 0;
    c.data[0x26] = 0x80; // Input PC7 high also supplies A15.
    c.st(0x2200, 0xa5);
    assert(xmem_seen_address == 0xa200);
    c.data[0x26] = 0;
    c.st(0x2200, 0x3c);
    assert(xmem_seen_address == 0x2200);

    // SRL selects the lower-sector upper boundary; the exact boundary is upper.
    for(unsigned srl = 2; srl <= 7; ++srl) {
        for(unsigned waits = 0; waits <= 3; ++waits) {
            c.st(0x74, uint8_t(0x80 | (srl << 4) | waits));
            c.xmem_extra_cycles = 0;
            c.ld(uint16_t(srl * 0x2000 - 1));
            assert(c.xmem_extra_cycles == 1 + waits);
            c.st(0x74, uint8_t(0x80 | (srl << 4) | (waits << 2)));
            c.xmem_extra_cycles = 0;
            c.ld(uint16_t(srl * 0x2000));
            assert(c.xmem_extra_cycles == 1 + waits);
        }
    }
    for(unsigned srl = 0; srl <= 1; ++srl) {
        for(unsigned waits = 0; waits <= 3; ++waits) {
            c.st(0x74, uint8_t(0x80 | (srl << 4) | (waits << 2)));
            c.xmem_extra_cycles = 0;
            c.ld(0x2200);
            assert(c.xmem_extra_cycles == 1 + waits);
        }
    }
    // DS40002211A Table 9-4: XMM releases PC7 first, all of Port C at 0b111.
    constexpr uint16_t table_9_4[8] = {0xffff, 0x7fff, 0x3fff, 0x1fff, 0x0fff, 0x07ff, 0x03ff, 0x00ff};
    for(unsigned xmm = 0; xmm <= 7; ++xmm) {
        c.st(0x75, uint8_t(xmm));
        const uint16_t expected_mask = table_9_4[xmm];
        assert(c.xmem_address_mask() == expected_mask);
        c.data[0x27] = 0xff;
        c.data[0x28] = 0xff;
        const uint8_t released = uint8_t(~(expected_mask >> 8));
        const uint16_t expected_address = uint16_t((0x2200 & expected_mask) |
            (uint16_t(released) << 8));
        assert(c.xmem_bus_address(0x2200) == expected_address);
    }

    // The stack pointer remains 16-bit and PUSH/POP use the attached XMEM bus.
    c.st(0x74, 0x80); // No wait-states for the stack access below.
    c.st(0x75, 0);
    c.st(0x5b, 3); // RAMPZ remains independent of the stack pointer high byte.
    c.st(addr::SPH, 0x22);
    c.st(addr::SPL, 0x01);
    assert(c.ld(0x5b) == 3 && c.sp() == 0x2201);
    c.xmem_extra_cycles = 0;
    c.push(0x6d);
    assert(c.sp() == 0x2200 && c.xmem_extra_cycles == 1);
    assert(c.pop() == 0x6d && c.sp() == 0x2201 && c.xmem_extra_cycles == 2);

    // XMBK holds the last value driven on AD7:0 when no memory device responds:
    // a read cycle drives the low address byte first (Figure 9-3), not old data.
    c.xmem_access = nullptr;
    c.st(0x75, 0x80);
    c.st(0x2234, 0x5a);
    assert(c.ld(0x2234) == 0x34);
    assert(c.ld(0x2377) == 0x77);
    c.st(0x75, 0x00);
    assert(c.ld(0x2234) == 0xff);
    c.soft_reset();
    c.st(0x5b, 0xff); // RAMPZ[1:0]
    c.st(0x5c, 0xff); // EIND[0]
    assert(c.ld(0x5b) == 3 && c.ld(0x5c) == 1);

    // SBI/CBI are single-bit writes, not generic read-modify-write, on
    // every Mega PINx toggle register and all six W1C timer flag registers.
    for(uint16_t pin : {0x20u, 0x23u, 0x26u, 0x29u, 0x2cu, 0x2fu, 0x32u})
    {
        c.soft_reset();
        c.no_merged = true;
        c.data[pin] = 0x02;       // an unrelated input bit currently reads HIGH
        c.data[pin + 1] = 0x01;   // only bit zero is an output
        c.data[pin + 2] = 0;
        put_word(c, 0, sbi(uint8_t(pin - 0x20), 0));
        c.last_addr = 2;
        c.decode();
        c.pc = 0;
        assert(step(c) == 2);
        assert(c.data[pin + 2] == 1); // unrelated PIN bit did not toggle PORT

        c.soft_reset();
        c.no_merged = true;
        c.data[pin] = 0x02;
        c.data[pin + 1] = 0x03;
        c.data[pin + 2] = 0x03;
        put_word(c, 0, cbi(uint8_t(pin - 0x20), 0));
        c.last_addr = 2;
        c.decode();
        c.pc = 0;
        assert(step(c) == 2);
        assert(c.data[pin + 2] == 3); // CBI writes zero to PINx: no toggle
    }
    for(uint16_t tifr = 0x35; tifr <= 0x3a; ++tifr)
    {
        c.soft_reset();
        c.no_merged = true;
        c.data[tifr] = 3;
        put_word(c, 0, sbi(uint8_t(tifr - 0x20), 1));
        c.last_addr = 2;
        c.decode();
        c.pc = 0;
        assert(step(c) == 2);
        assert(c.data[tifr] == 1); // SBI clears only the selected W1C flag

        c.soft_reset();
        c.no_merged = true;
        c.data[tifr] = 3;
        put_word(c, 0, cbi(uint8_t(tifr - 0x20), 1));
        c.last_addr = 2;
        c.decode();
        c.pc = 0;
        assert(step(c) == 2);
        assert(c.data[tifr] == 3); // CBI writes zero: no W1C flags are cleared
    }

    // A write that survives RESET retains its oscillator deadline when the
    // CKDIV8 fuse is programmed. The queue is expressed in CPU cycles.
    c.fuse_lo = 0x7f;
    c.reset();
    assert(c.clock_divider() == 8);
    c.eeprom[0] = 0xff;
    c.data[addr::EEARL] = 0;
    c.data[addr::EEARH] = 0;
    c.data[addr::EEDR] = 0x5a;
    c.st(addr::EECR, reg::bit::EECR::EEMPE);
    c.st(addr::EECR, reg::bit::EECR::EEPE);
    assert(c.eeprom_program_cycles == 16 * 3400);
    c.cycle_count += 1000;
    c.update_eeprom(); // 8,000 oscillator cycles elapsed.
    assert(c.eeprom_program_cycles == 16 * 3400 - 8000);
    c.soft_reset(false);
    const uint64_t eeprom_deadline = c.cycle_count +
        (uint64_t(c.eeprom_program_cycles) + c.clock_divider() - 1) / c.clock_divider();
    assert(c.peripheral_queue.scheduled_cycle(PQ_EEPROM) == eeprom_deadline);
    c.cycle_count = eeprom_deadline - 1;
    c.update_eeprom();
    assert(c.eeprom_program_cycles == 8);
    c.cycle_count = eeprom_deadline;
    c.update_eeprom();
    assert(c.eeprom_program_cycles == 0 && c.eeprom[0] == 0x5a);

    // Continue the SRAM-retention assertions after the isolated fuse/reset test.
    c.st(0x0200, 0x34);
    c.st(0x21ff, 0x12);
    c.st(0x5d, 0xff);
    c.st(0x5e, 0xff);
    assert(c.sp() == 0xffff); // SPH implements SP15:8 even without attached XMEM.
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
