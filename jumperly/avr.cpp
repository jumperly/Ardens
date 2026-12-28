#include "absim_atmega32u4.hpp"
#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstring>
#include <deque>

namespace {
using namespace absim;
namespace addr = reg::addr;
struct Pin { uint16_t reg; uint8_t bit; };
struct Pwm {
    double frequency = 0, duty = 0;
    bool operator==(const Pwm& b) const { return frequency == b.frequency && duty == b.duty; }
    bool operator!=(const Pwm& b) const { return !(*this == b); }
};
constexpr Pin pins[] = {
    {addr::PIND,2},{addr::PIND,3},{addr::PIND,1},{addr::PIND,0},
    {addr::PIND,4},{addr::PINC,6},{addr::PIND,7},{addr::PINE,6},
    {addr::PINB,4},{addr::PINB,5},{addr::PINB,6},{addr::PINB,7},
    {addr::PIND,6},{addr::PINC,7},{addr::PINB,3},{addr::PINB,1},
    {addr::PINB,2},{addr::PINB,0},{addr::PINF,7},{addr::PINF,6},
    {addr::PINF,5},{addr::PINF,4},{addr::PINF,1},{addr::PINF,0},
    {},{},{},{},{},{},{addr::PIND,5},
};
constexpr uint8_t ports[] = {addr::PINB,addr::PINC,addr::PIND,addr::PINE,addr::PINF};
constexpr uint8_t ports328[] = {addr::PINB,addr::PINC,addr::PIND};
// Arduino standard/eightanaloginputs numbering. ADC6/7 have no digital pads.
constexpr Pin pins328p[] = {
    {addr::PIND,0},{addr::PIND,1},{addr::PIND,2},{addr::PIND,3},
    {addr::PIND,4},{addr::PIND,5},{addr::PIND,6},{addr::PIND,7},
    {addr::PINB,0},{addr::PINB,1},{addr::PINB,2},{addr::PINB,3},
    {addr::PINB,4},{addr::PINB,5},{addr::PINC,0},{addr::PINC,1},
    {addr::PINC,2},{addr::PINC,3},{addr::PINC,4},{addr::PINC,5},
};
// Jumperly GPIO numbering for the tiny packages (ATtiny13A, ATtiny85): PB0
// through PB5, PINB at data address 0x36 on both.
constexpr Pin pins_tiny[] = {
    {0x36,0},{0x36,1},{0x36,2},{0x36,3},{0x36,4},{0x36,5},
};
// Arduino AVR core variants/mega/pins_arduino.h.
constexpr Pin pins2560[] = {
    {0x2c,0},{0x2c,1},{0x2c,4},{0x2c,5},{0x32,5},{0x2c,3},{0x100,3},{0x100,4},
    {0x100,5},{0x100,6},{0x23,4},{0x23,5},{0x23,6},{0x23,7},{0x103,1},{0x103,0},
    {0x100,1},{0x100,0},{0x29,3},{0x29,2},{0x29,1},{0x29,0},{0x20,0},{0x20,1},
    {0x20,2},{0x20,3},{0x20,4},{0x20,5},{0x20,6},{0x20,7},{0x26,7},{0x26,6},
    {0x26,5},{0x26,4},{0x26,3},{0x26,2},{0x26,1},{0x26,0},{0x29,7},{0x32,2},
    {0x32,1},{0x32,0},{0x109,7},{0x109,6},{0x109,5},{0x109,4},{0x109,3},{0x109,2},
    {0x109,1},{0x109,0},{0x23,3},{0x23,2},{0x23,1},{0x23,0},{0x2f,0},{0x2f,1},
    {0x2f,2},{0x2f,3},{0x2f,4},{0x2f,5},{0x2f,6},{0x2f,7},{0x106,0},{0x106,1},
    {0x106,2},{0x106,3},{0x106,4},{0x106,5},{0x106,6},{0x106,7},
};
constexpr uint16_t ports2560[] = {0x20,0x23,0x26,0x29,0x2c,0x2f,0x32,0x100,0x103,0x106,0x109};
struct Avr {
    enum Bus : uint32_t { NONE, I2C, SPI, ADC, RESET };
    atmega32u4_t cpu{};
    std::array<uint8_t,70> inputs{};
    std::vector<uint8_t> xmem_sram; // explicitly attached memory, not board SRAM

    std::array<int32_t,18> analog_mv{};
    std::array<uint8_t,11> pin_sync_target{};
    std::array<uint8_t,11> pin_sync_sample{};
    std::array<uint64_t,11> pin_sync_due{};
    std::array<bool,11> pin_sync_pending{};
    std::array<uint8_t,7> alt_sync_stage1{};
    std::array<uint8_t,7> alt_sync_stage2{};
    std::array<uint8_t,7> alt_sync_sample{};
    std::array<uint8_t,7> alt_sync_input{};
    uint64_t alt_sync_last_cycle = 0;
    bool alt_sync_clock_running = true;
    // The input path has come to rest: nothing has changed since
    // `inputs_epoch` was first seen, every synchronizer stage holds the level
    // of its pad and no filtered edge waits. Until the epoch moves on, another
    // pass over the pads would leave everything as it is (refresh_inputs).
    static constexpr uint64_t INPUTS_SETTLE_CYCLES = 8;
    bool inputs_settled = false;
    uint32_t inputs_epoch = 0;
    uint64_t inputs_since_cycle = 0;
    uint8_t last_pinb = 0, last_pinc = 0, last_pind = 0, last_pine = 0;
    uint8_t last_pinj = 0, last_pink = 0, last_pinl = 0;
    size_t serial_pos = 0;
    struct Uart {
        std::deque<uint16_t> uart_tx, uart_rx, uart_rx_fifo;
        int uart_rx_shift = -1;
        uint64_t tx_done = 0, uart_prev_cycle = 0, rx_next_cycle = 0;
        int tx_shift = -1, tx_buffer = -1;
    };
    std::array<Uart,4> uarts{};
    std::deque<uint8_t> usb_rx;
    uint64_t oscillator_cycles = 0;
    bool halted = false;
    Bus pending = NONE, ready = NONE;
    uint32_t arg0 = 0, arg1 = 0, result = 0;
    bool i2c_active = false;
    // A held TWI host byte is independent of the legacy, CPU-blocking
    // ADC/SPI host request. The core can continue executing instructions,
    // timers and watchdog while the slave firmware stretches SCL.
    bool twi_host_detached = false;
    uint32_t twi_host_phase = 0;
    uint32_t twi_host_generation = 0;
    uint32_t twi_host_op = 0, twi_host_arg = 0;
    uint32_t spi_master_abort_epoch = 0;
    // Resets of a tiny chip (power-on, external, watchdog, brown-out), for the
    // host: it lets go of what the firmware had open on the pins.
    uint32_t reset_count = 0;
    // The start-up time after a reset (avr_startup_delay), in cycles of the
    // undivided clock still to pass. The chip stands in reset meanwhile: no
    // instruction runs, no peripheral has a clock, the pins stay released.
    bool startup_delay = false;
    uint64_t startup_left = 0;
    // What the supply current of the chip depends on. Each use has a counter of
    // the cycles of the undivided clock it has lasted (avr_use_cycles); the host,
    // which knows the supply, turns them into a current.
    enum Use : uint32_t {
        USE_RUN = 0,
        USE_SLEEP = 1, // + the mode by its SM bits, 0 to 7
        USE_STARTUP = 9,
        // The tiny chips alone, a board with an ATmega takes many times more
        // than these: what is on beside the CPU, in a sleep mode as well.
        USE_ADC = 10,
        USE_WATCHDOG = 11,
        USE_COMPARATOR = 12,
        USE_MODULE = 13, // + the PRR bit of a module that has its clock
        USES = 17,
    };
    std::array<uint64_t,USES> use_cycles{};
    uint32_t use_set = 0;
    uint64_t use_since = 0;
    // A supply too low for the clock, on a tiny chip (avr_late_lines). What the
    // flash and the SRAM give comes on lines that have to be up at 1 by the end
    // of the period. One that is late reads 0: first those that were 0 in the
    // word before, with still less supply the others as well (FDTC 2011,
    // doi:10.1109/FDTC.2011.9; the volts are the host's).
    struct LateLines {
        // More losses for one line than any wait drawn (`draw`) lets pass.
        static constexpr double CERTAIN = 64;
        // The mean number of losses for one line and one read, by CLKPS: of a
        // line that has to rise, and of one that was up.
        std::array<double,9> rising{};
        std::array<double,9> kept{};
        // Some rate above is not 0, or the program has gone wrong: the chip runs
        // by step_unsound() then, and by the plain step of the core without.
        bool unsound = false;
        bool possible = false;
        // A line has been lost since the last reset. Nothing but a reset puts
        // the program right.
        bool derailed = false;
        uint64_t lost = 0; // since the chip was made
        // The losses still to pass, on the average, before the next one. The
        // chance is the chip's own, not of the host: one run is like another.
        uint64_t random = 0;
        double wait = 0;
        // The last word of the flash that was on the lines, and the address of the one
        // after it, which is fetched while the instruction runs.
        uint16_t word = 0;
        uint32_t next = 0;
        LateLines() { wait = draw(); }
        // Exponentially distributed with the mean of 1 (splitmix64, 53 bits): at
        // most 36.8.
        double draw() {
            random += 0x9e3779b97f4a7c15u;
            uint64_t z = random;
            z = (z ^ (z >> 30)) * 0xbf58476d1ce4e5b9u;
            z = (z ^ (z >> 27)) * 0x94d049bb133111ebu;
            z ^= z >> 31;
            return -std::log(double((z >> 11) + 1) * 0x1p-53);
        }
        void seed(uint32_t value) {
            random = value;
            wait = draw();
        }
        void judge() { unsound = possible || derailed; }
        // The instruction at `pc` runs.
        void fetched(uint32_t pc, bool two_words, uint32_t mask) {
            next = (pc + (two_words ? 2 : 1)) & mask;
        }
    };
    LateLines late;
    explicit Avr(avr_device_t device = avr_device_t::atmega32u4) {
        cpu.device = device;
        inputs.fill(2);
        // Leonardo PB0/SS is wired to the active-low RX LED, not a header.
        // Its passive LED/resistor path holds it high when no firmware output
        // drives it. It is not a routable circuit GPIO or a slave-select net.
        if(cpu.is_32u4()) inputs[17] = 1;
        analog_mv.fill(-1);
        cpu.fuse_lo = 0xff;
        // BOOTRST not programmed: the application starts at every reset. A
        // board with a bootloader programs it (avr_set_fuse_high).
        cpu.fuse_hi = cpu.is_32u4() ? 0xd9 : 0xdf;
        cpu.fuse_ext = cpu.is_32u4() ? 0xcb : 0xfd;
        cpu.lock = 0xff;
        if(cpu.is_tiny13a()) {
            // Factory 0x6A with EESAVE (bit 6) programmed: MicroCore 2.5.2's
            // default "EEPROM retained" (boards.txt `13.menu.eeprom.keep`,
            // `eesave_bit=0`) in the 1.2 MHz low fuse `0b0{eesave_bit}101010`
            // its every upload writes.
            cpu.fuse_lo = 0x2a;
            cpu.fuse_hi = 0xff;
            cpu.fuse_ext = 0xff;
        }
        if(cpu.is_tiny85()) {
            // Factory fuses, 2586Q Tables 20-3 to 20-5 (p. 148-149), with
            // EESAVE (high fuse bit 3) programmed as ATTinyCore 1.5.2's "Burn
            // Bootloader" writes it for the default "EEPROM retained" and
            // B.O.D. disabled (boards.txt `attinyx5.bootloader.high_fuses=
            // 0b1101{eesave_bit}{bod_bits}`, `eesave_bit=0`, `bod_bits=111`).
            cpu.fuse_lo = 0x62;
            cpu.fuse_hi = 0xd7;
            cpu.fuse_ext = 0xff;
        }
        cpu.prog.fill(0xff);
        cpu.reset();
        cpu.jumperly_owner = this;
        cpu.xmem_access = [](atmega32u4_t& c, uint16_t addr, bool write, uint8_t value) -> int {
            auto& ram = static_cast<Avr*>(c.jumperly_owner)->xmem_sram;
            if(ram.empty()) return -1;
            // Physical SRAM of a selected power-of-two size ignores excess address bits.
            auto& cell = ram[addr & (ram.size() - 1)];
            if(write) cell = value;
            return cell;
        };
        cpu.no_merged = true;
        cpu.jumperly_i2c = [](atmega32u4_t& c, uint32_t, uint32_t) {
            return static_cast<Avr*>(c.jumperly_owner)->take_result(I2C);
        };
        cpu.jumperly_adc = [](atmega32u4_t& c, uint32_t, uint32_t) {
            return uint16_t(static_cast<Avr*>(c.jumperly_owner)->take_result(ADC));
        };
        cpu.jumperly_gate = [](atmega32u4_t& c, pqueue_type type) {
            return static_cast<Avr*>(c.jumperly_owner)->gate(type);
        };
        cpu.jumperly_reset = [](atmega32u4_t& c) {
            auto* a = static_cast<Avr*>(c.jumperly_owner);
            a->reset_ports(true);
            a->begin_startup(false);
        };
        reset_ports();
    }
    unsigned uart_port() const { return cpu.is_32u4() ? 1 : 0; }
    bool has_uart(unsigned port) const {
        if(cpu.is_tiny()) return false;
        return cpu.is_2560() ? port < 4 : port == uart_port();
    }
    unsigned uart_base(unsigned port) const {
        constexpr unsigned bases[] = {0xc0,0xc8,0xd0,0x130};
        return bases[port];
    }
    static unsigned uart_from_reg(unsigned reg) {
        return reg >= 0x130 ? 3 : (reg - 0xc0) / 8;
    }
    bool uart_output_pending() const {
        for(auto const& u : uarts) if(!u.uart_tx.empty()) return true;
        return false;
    }
    unsigned spi_ss() const { return cpu.is_2560() ? 53 : cpu.is_328p() ? 10 : 17; }
    uint32_t board_led_level(unsigned led) const {
        // Stock Leonardo Rev3d LEDs are powered from 5V through resistors:
        // RX is sunk at PB0/SS and TX at PD5. Arduino AVR core 1.8.6
        // TX_RX_LED_INIT enables DDRB0/DDRD5; RXLED1/TXLED1 pull PORT low.
        // Input (including reset), high output and the 328P have no sink.
        if(!cpu.is_32u4()) return 0;
        const uint8_t ddr = led == 0 ? addr::DDRB : addr::DDRD;
        const uint8_t mask = led == 0 ? uint8_t(1) : uint8_t(1u << 5);
        if(led > 1) return 0;
        return (cpu.data[ddr] & mask) && !(cpu.data[ddr + 1] & mask) ? 1u : 0u;
    }
    unsigned pin_count() const {
        return cpu.is_tiny() ? std::size(pins_tiny) : cpu.is_2560() ? std::size(pins2560) :
            cpu.is_328p() ? std::size(pins328p) : std::size(pins);
    }
    Pin pin(unsigned gpio) const {
        if(gpio >= pin_count()) return {};
        return cpu.is_tiny() ? pins_tiny[gpio] : cpu.is_2560() ? pins2560[gpio] :
            cpu.is_328p() ? pins328p[gpio] : pins[gpio];
    }
    unsigned pin_sync_count() const {
        return cpu.is_tiny() ? 0 : cpu.is_2560() ? std::size(ports2560) : cpu.is_328p() ?
            std::size(ports328) : std::size(ports);
    }
    uint32_t pin_sync_reg(unsigned index) const {
        return cpu.is_2560() ? ports2560[index] : cpu.is_328p() ?
            ports328[index] : ports[index];
    }
    int pin_sync_index(uint32_t reg) const {
        for(unsigned i=0; i<pin_sync_count(); ++i)
            if(pin_sync_reg(i) == reg) return int(i);
        return -1;
    }
    void request(Bus kind, uint32_t x = 0, uint32_t y = 0) {
        pending = kind;
        arg0 = x;
        arg1 = y;
        cpu.jumperly_blocked = true;
    }
    uint32_t take_result(Bus kind) {
        if(ready != kind) return 0;
        ready = NONE;
        return result;
    }
    bool twi_host_valid() const {
        return twi_host_detached && cpu.program_loaded && cpu.twi_busy &&
            uint32_t(cpu.twi_pending) == twi_host_phase &&
            cpu.jumperly_twi_epoch == twi_host_generation &&
            (cpu.data[addr::TWCR] & 4) && !(cpu.data[addr::PRR0] & 0x80);
    }
    bool detach_twi_host() {
        if(pending != I2C || !cpu.twi_busy ||
           cpu.twi_pending == atmega32u4_t::TWI_PENDING_NONE) return false;
        ++cpu.jumperly_pad_epoch;
        twi_host_detached = true;
        cpu.jumperly_twi_host_detached = true;
        twi_host_phase = uint32_t(cpu.twi_pending);
        twi_host_generation = cpu.jumperly_twi_epoch;
        twi_host_op = arg0;
        twi_host_arg = arg1;
        pending = NONE;
        cpu.jumperly_blocked = false;
        // The guest may now run normally. Re-arm only THIS TWI completion
        // after the host obtains the deferred ACK/data; never drop the event.
        cpu.peripheral_queue.reschedule(UINT64_MAX, PQ_TWI);
        return true;
    }
    bool complete_twi_host(uint32_t value) {
        if(!twi_host_valid() || pending != NONE || ready != NONE) return false;
        ++cpu.jumperly_pad_epoch;
        twi_host_detached = false;
        cpu.jumperly_twi_host_detached = false;
        ready = I2C;
        result = value;
        if(twi_host_op == 0) i2c_active = value != 0;
        if(twi_host_op == 3) i2c_active = false;
        cpu.peripheral_queue.reschedule(cpu.cycle_count, PQ_TWI);
        // Consume once with ready=I2C; gate() must never reissue this byte.
        cpu.advance_peripherals();
        return true;
    }
    bool gate(pqueue_type type) {
        // A request is issued before the peripheral event is popped or mutates registers.
        // Once answered, the same event runs once; no guest instruction is replayed.
        // The guest may restart exactly the same TWI phase while its former
        // host byte is detached. Leave this new event queued until JS cancels
        // the invalid old token; never issue a second host callback yet.
        if(type == PQ_TWI && twi_host_detached) return false;
        if(type == PQ_TWI && cpu.twi_busy && cpu.cycle_count >= cpu.twi_done_cycle) {
            if(ready == I2C) return true;
            switch(cpu.twi_pending) {
            case atmega32u4_t::TWI_PENDING_ADDRESS:
                request(I2C, 0, (cpu.twi_address << 1) | cpu.twi_reading); break;
            case atmega32u4_t::TWI_PENDING_WRITE:
                request(I2C, 1, cpu.data[addr::TWDR]); break;
            case atmega32u4_t::TWI_PENDING_READ:
                request(I2C, 2, !!(cpu.data[addr::TWCR] & 0x40)); break;
            case atmega32u4_t::TWI_PENDING_STOP:
                request(I2C, 3); break;
            default: break;
            }
        } else if(type == PQ_ADC && cpu.is_tiny() && cpu.tiny_adc_busy &&
            !(cpu.data[cpu.tiny().prr] & cpu.tiny().pradc) &&
            !cpu.tiny_adc_sampled && ready != ADC) {
            // Every tiny conversion asks the host, which resolves the
            // references (VCC is the board's supply), differential pairs and
            // internal channels.
            request(ADC, cpu.tiny_adc_request_mux(), cpu.tiny_adc_request_refs());
        } else if(type == PQ_ADC && cpu.adc_busy && ready != ADC) {
            if(!cpu.adc328p_sampled)
                request(ADC, cpu.adc_latched_mux, cpu.adc328p_admux >> 6);
        }
        return pending == NONE;
    }
    void complete(uint32_t value) {
        Bus kind = pending;
        if(kind == NONE) return;
        ++cpu.jumperly_pad_epoch;
        pending = NONE;
        cpu.jumperly_blocked = false;
        if(kind == I2C || kind == ADC) {
            ready = kind;
            result = value;
            if(kind == I2C) {
                if(arg0 == 0) i2c_active = value != 0;
                if(arg0 == 3) i2c_active = false;
            }
        } else if(kind == SPI) {
            cpu.spi_datain_byte = uint8_t(value);
            if(cpu.data[addr::SPCR] & 0x20)
                cpu.spi_datain_byte = reverse_bits(cpu.spi_datain_byte);
        }
        // Resume only due peripheral events. A second request at the same cycle can
        // be serviced by the host before the next instruction runs.
        cpu.advance_peripherals();
    }
    // The uses of this moment, one bit each.
    uint32_t uses() const {
        const bool asleep = cpu.sleep328p;
        const uint32_t state = startup_left != 0 ? uint32_t(USE_STARTUP) :
            asleep ? USE_SLEEP + cpu.sleep328p_mode : uint32_t(USE_RUN);
        uint32_t set = 1u << state;
        // What a chip takes in reset is told as a whole (2586Q Figure 22-51).
        if(!cpu.is_tiny() || state == USE_STARTUP) return set;
        const tiny_regs_t& t = cpu.tiny();
        if(cpu.data[t.adcsra] & 0x80) set |= 1u << USE_ADC; // ADEN
        if(cpu.data[t.wdtcr] & 0x48) set |= 1u << USE_WATCHDOG; // WDTIE, WDE
        // ACD is 0; Power-down turns the comparator off by itself (2586Q 7.4.2).
        if(!(cpu.data[t.acsr] & 0x80) && !(asleep && cpu.sleep328p_mode == 2))
            set |= 1u << USE_COMPARATOR;
        // Without clkI/O, in the modes below Idle, no module has a clock, but for
        // the ADC: what that one takes there is all in USE_ADC.
        if(state == USE_RUN || state == USE_SLEEP)
            set |= uint32_t(~cpu.data[t.prr] & t.prr_mask) << USE_MODULE;
        return set;
    }
    // Puts the time since the last call down to the uses it has had.
    void settle_uses() {
        const uint64_t lasted = oscillator_cycles - use_since;
        if(lasted == 0) return;
        use_since = oscillator_cycles;
        for(uint32_t use = 0; use < USES; ++use)
            if((use_set >> use) & 1) use_cycles[use] += lasted;
    }
    void watch_uses() {
        const uint32_t now = uses();
        if(now == use_set) return;
        settle_uses();
        use_set = now;
    }
    // "After all reset sources have gone inactive, a delay counter is invoked,
    // stretching the internal reset" (DS40002061B 11.1, p. 56; the same words in
    // 2549Q, 7766J, 2586Q and DS40002307A), whatever the reset was. Its length is
    // what the fuses of the boards select, by the typical numbers for 5 V.
    uint64_t startup_cycles(bool power_on) const {
        const uint64_t ms = cpu.source_clock_hz() / 1000u;
        // Low fuse 0x2A: the RC oscillator, SUT = 10 (DS40002307A Table 6-5).
        if(cpu.is_tiny13a()) return 14 + 64 * ms;
        if(cpu.is_tiny85())
            // Low fuse 0xF1: the PLL, SUT = 11 (2586Q Table 6-5; the last 4 ms
            // come with a power-on reset alone). 0x62 and 0xE2: the RC
            // oscillator, SUT = 10 (Table 6-7).
            return cpu.tiny85_pll_clock() ? 14 + 16384 + (power_on ? 68 : 64) * ms : 14 + 64 * ms;
        // Low fuse 0xFF: the crystal, CKSEL0 = 1, SUT = 11 (DS40002061B Table
        // 9-4, 2549Q Table 10-4, 7766J Table 6-4).
        return 14 + 16384 + 65 * ms;
    }
    void begin_startup(bool power_on) {
        startup_left = startup_delay ? startup_cycles(power_on) : 0;
    }
    // Lets the start-up time run, up to `budget` cycles of it. An EEPROM write
    // the reset found under way is completed by its own oscillator meanwhile,
    // in 3.4 ms (DS40002061B 8.4.2: "the write operation will be completed").
    void pass_startup(uint64_t budget) {
        const uint64_t passed = std::min(startup_left, budget);
        startup_left -= passed;
        oscillator_cycles += passed;
        if(startup_left == 0) finish_eeprom_write();
    }
    // Completes a byte the guest started to program; false without one.
    bool finish_eeprom_write() {
        if(cpu.is_tiny()) {
            if(!cpu.tiny_eeprom_write_pending) return false;
            cpu.tiny_eeprom_done_cycle = cpu.cycle_count;
            cpu.update_tiny_eeprom();
            return true;
        }
        if(cpu.eeprom_program_cycles == 0) return false;
        cpu.eeprom_program_cycles = 0;
        cpu.data[reg::addr::EECR] &= uint8_t(~reg::bit::EECR::EEPE);
        cpu.eeprom_write_addr &= uint32_t(cpu.eeprom_size() - 1);
        cpu.eeprom[cpu.eeprom_write_addr] = uint8_t(cpu.eeprom_write_data);
        cpu.eeprom_busy = cpu.eeprom_clear_eempe_cycles != 0;
        cpu.eeprom_modified = true;
        cpu.eeprom_dirty = true;
        cpu.eeprom_modified_bytes.set(cpu.eeprom_write_addr);
        return true;
    }
    void reset_ports(bool notify_host = false) {
        ++cpu.jumperly_pad_epoch;
        if(cpu.is_tiny()) {
            const tiny_regs_t& t = cpu.tiny();
            ++spi_master_abort_epoch;
            twi_host_detached = false;
            cpu.jumperly_twi_host_detached = false;
            i2c_active = false;
            pending = ready = NONE;
            cpu.jumperly_blocked = false;
            cpu.data[t.pinb] = 0;
            cpu.tiny_pad_levels = 0;
            cpu.data[t.ddrb] = 0;
            cpu.data[t.portb] = 0;
            cpu.data[addr::SPL] = uint8_t(cpu.data_size() - 1); // RAMEND
            if(t.sph_mask) cpu.data[addr::SPH] = uint8_t((cpu.data_size() - 1) >> 8);
            cpu.timer0.ocA = cpu.timer0.ocB = false;
            pin_sync_target.fill(0);
            pin_sync_sample.fill(0);
            pin_sync_due.fill(0);
            pin_sync_pending.fill(false);
            alt_sync_stage1.fill(0);
            alt_sync_stage2.fill(0);
            alt_sync_sample.fill(0);
            alt_sync_input.fill(0);
            alt_sync_last_cycle = cpu.cycle_count;
            serial_pos = 0;
            halted = false;
            late.derailed = false;
            late.word = 0;
            late.next = 0;
            late.judge();
            cpu.serial_bytes.clear();
            usb_rx.clear();
            refresh_tiny_inputs();
            // A T0 level that held through the reset is no edge (2586Q
            // 11.3.3, p. 67: a stable T0 gives no false clock pulse).
            cpu.tiny_t0_sync = (cpu.tiny_pad_levels & t.t0_bit) ? 7 : 0;
            if(notify_host) ++reset_count;
            return;
        }
        ++spi_master_abort_epoch;
        twi_host_detached = false;
        cpu.jumperly_twi_host_detached = false;
        bool stop_i2c = i2c_active && notify_host;
        i2c_active = false;
        pending = ready = NONE;
        cpu.jumperly_blocked = false;
        cpu.data[addr::PORTB] = cpu.data[addr::PORTD] = 0;
        pin_sync_target.fill(0);
        pin_sync_sample.fill(0);
        pin_sync_due.fill(0);
        pin_sync_pending.fill(false);
        alt_sync_stage1.fill(0);
        alt_sync_stage2.fill(0);
        alt_sync_sample.fill(0);
        alt_sync_input.fill(0);
        alt_sync_last_cycle = cpu.cycle_count;
        alt_sync_clock_running = timer328p_clk_io_running(cpu);
        for(unsigned i=0; i<pin_sync_count(); ++i) cpu.data[pin_sync_reg(i)] = 0;
        cpu.data[addr::SPL] = 0xff;
        cpu.data[addr::SPH] = uint8_t((cpu.data_size() - 1) >> 8);
        cpu.ld_handlers[addr::PIND] = nullptr;
        cpu.serial_bytes.clear();
        usb_rx.clear();
        last_pinb = last_pinc = last_pind = last_pine = 0;
        last_pinj = last_pink = last_pinl = 0;
        cpu.st_handlers[addr::EIFR] = cpu.st_handlers[addr::PCIFR] =
            [](atmega32u4_t& c,uint16_t p,uint8_t v) { c.data[p] &= ~v; };
        for(unsigned port=0; port<4; ++port) {
            if(!has_uart(port)) continue;
            auto& u = uarts[port];
            u = Uart{};
            u.uart_prev_cycle = u.rx_next_cycle = cpu.cycle_count;
            auto b = uart_base(port);
            cpu.data[b] = 0x20;
            cpu.data[b+2] = 0x06;
            if(cpu.is_2560()) {
                cpu.st_handlers[b+2] = cpu.st_handlers[b+4] = cpu.st_handlers[b+5] =
                    [](atmega32u4_t& c,uint16_t p,uint8_t v) {
                        auto& a = *static_cast<Avr*>(c.jumperly_owner);
                        auto port = uart_from_reg(p);
                        if(a.uart_power_reduced(port)) return;
                        c.data[p] = p == a.uart_base(port)+5 ? v & 0x0f : v;
                    };
            }
            cpu.st_handlers[b] = [](atmega32u4_t& c,uint16_t p,uint8_t v) {
                auto& a = *static_cast<Avr*>(c.jumperly_owner);
                if(c.is_2560() && a.uart_power_reduced(uart_from_reg(p))) return;
                c.data[p] = (c.data[p] & 0xfc & ~(v & 0x40)) | (v & 3);
            };
            cpu.st_handlers[b+1] = [](atmega32u4_t& c,uint16_t p,uint8_t v) {
                auto& a = *static_cast<Avr*>(c.jumperly_owner);
                if(c.is_2560() && a.uart_power_reduced(uart_from_reg(p))) return;
                auto& u = a.uarts[uart_from_reg(p)];
                v = (v & ~2) | (c.data[p] & 2);
                c.data[p] = v;
                if(!(v & 0x10)) {
                    u.uart_rx.clear();
                    u.uart_rx_fifo.clear();
                    u.uart_rx_shift = -1;
                    c.data[p-1] &= ~0x9c;
                }
                c.schedule_interrupt_check();
            };
            cpu.st_handlers[b+6] = [](atmega32u4_t& c,uint16_t p,uint8_t v) {
                auto& a = *static_cast<Avr*>(c.jumperly_owner);
                auto port = uart_from_reg(p);
                auto& u = a.uarts[port];
                auto b = a.uart_base(port);
                if(!(c.data[b+1] & 8)) return;
                if(!(c.data[b] & 0x20) || a.uart_clock_gated(port)) return;
                c.data[b] &= ~0x20;
                u.tx_buffer = v & a.uart_data_mask(port);
                if(a.uart_data_bits(port) == 9)
                    u.tx_buffer |= (c.data[b+1] & 1) << 8;
                a.service_uart(port);
            };
            cpu.ld_handlers[b+6] = [](atmega32u4_t& c,uint16_t p) {
                auto& a = *static_cast<Avr*>(c.jumperly_owner);
                auto port = uart_from_reg(p);
                auto& u = a.uarts[port];
                if(c.is_2560() && a.uart_power_reduced(port)) return uint8_t(0);
                if(u.uart_rx_fifo.empty()) return uint8_t(0);
                uint8_t v = uint8_t(u.uart_rx_fifo.front());
                u.uart_rx_fifo.pop_front();
                if(u.uart_rx_shift >= 0) {
                    u.uart_rx_fifo.push_back(uint16_t(u.uart_rx_shift));
                    u.uart_rx_shift = -1;
                }
                a.uart_rx_status(port);
                c.schedule_interrupt_check();
                return v;
            };
        }
        serial_pos = 0;
        halted = false;
        if(stop_i2c) request(RESET);
    }
    void refresh_tiny_inputs() {
        if(!cpu.is_tiny()) return;
        const tiny_regs_t& t = cpu.tiny();
        const uint8_t ddr = cpu.data[t.ddrb];
        const uint8_t port = cpu.data[t.portb];
        uint8_t pinb = 0;
        for(unsigned gpio = 0; gpio < 6; ++gpio) {
            const uint8_t mask = uint8_t(1u << gpio);
            const bool reset_pin = gpio == 5 && !cpu.RSTDISBL();
            bool high = false;
            // The ATtiny85 RESET input has its digital input off (2586Q
            // 10.3.1), so PINB5 reads zero there.
            const int open_drain = cpu.is_tiny85() ? cpu.tiny85_usi_open_drain(gpio) : -1;
            if(reset_pin) high = t.reset_pin_in_pinb && inputs[gpio] != 0;
            // USI two-wire SDA and SCL: pulled low, or released without a
            // pull-up to the level of the bus (2586Q Table 10-5).
            else if(open_drain >= 0) high = !open_drain && inputs[gpio] == 1;
            else if(ddr & mask) {
                // PINB reads the physical alternate output, PWM or not.
                const int level = tiny_output_level(gpio);
                high = level >= 0 ? level != 0 : (port & mask) != 0;
            }
            else if(inputs[gpio] == 1) high = true;
            else if(inputs[gpio] == 0) high = false;
            else high = !(cpu.data[t.mcucr] & 0x40) && (port & mask); // PUD disables all pull-ups.
            if(high) pinb |= mask;
        }

        // Pin change and INT0 logic see the pad. PINB is the synchronizer
        // output, one system clock behind it (DS40002307A and 2586Q 10.2.4): an
        // OUT/SBI changes the pad at the end of its instruction, so the IN
        // right after it still reads the previous sample, as does a level a
        // circuit returns in reply to that pad change.
        const uint8_t old = cpu.tiny_pad_levels;
        cpu.tiny_pad_levels = pinb;
        if(pin_sync_pending[0] && cpu.cycle_count >= pin_sync_due[0]) {
            pin_sync_sample[0] = pin_sync_target[0];
            pin_sync_pending[0] = false;
        }
        if(pinb != pin_sync_target[0]) {
            pin_sync_target[0] = pinb;
            pin_sync_due[0] = cpu.cycle_count + 1;
            pin_sync_pending[0] = true;
        }
        cpu.data[t.pinb] = pin_sync_sample[0];
        uint8_t pcmsk = cpu.data[t.pcmsk];
        if(!cpu.RSTDISBL()) pcmsk &= ~0x20;
        if((old ^ pinb) & pcmsk) cpu.data[t.gifr] |= 0x20;

        // INTF0 is always cleared in the low-level mode, whose request is the
        // live pin level (check_all_interrupts). Edges are sampled by clkI/O,
        // which ADC Noise Reduction and Power-down stop (8126 and 2586Q 9.2,
        // 9.3.3).
        const uint8_t int0 = t.int0_bit;
        const uint8_t sense = cpu.data[t.mcucr] & 3;
        const bool int0_changed = ((old ^ pinb) & int0) != 0;
        if(sense == 0)
            cpu.data[t.gifr] &= uint8_t(~0x40);
        else if(int0_changed && !(cpu.sleep328p && cpu.sleep328p_mode != 0) &&
           (sense == 1 ||
            (sense == 2 && (old & int0) && !(pinb & int0)) ||
            (sense == 3 && !(old & int0) && (pinb & int0))))
            cpu.data[t.gifr] |= 0x40;
    }
    bool uart_power_reduced(unsigned port) const {
        if(port == 0) return (cpu.data[addr::PRR0] & 2) != 0;
        return (cpu.data[addr::PRR1] & (1u << (port - 1))) != 0;
    }
    bool uart_clock_gated(unsigned port) const {
        return uart_power_reduced(port) || (cpu.sleep328p && cpu.sleep328p_mode != 0);
    }
    uint32_t baud_divisor(unsigned port) const {
        uint32_t factor = (cpu.data[uart_base(port) + 2] & 0xc0) ? 2 :
            (cpu.data[uart_base(port)] & 2 ? 8 : 16);
        return factor *
            (1 + cpu.data[uart_base(port) + 4] + ((cpu.data[uart_base(port) + 5] & 15) << 8));
    }
    unsigned uart_data_bits(unsigned port) const {
        unsigned b = uart_base(port), size = ((cpu.data[b+1] & 4) ? 4 : 0) |
            ((cpu.data[b+2] >> 1) & 3);
        return size <= 3 ? 5 + size : size == 7 ? 9 : 8;
    }
    uint8_t uart_data_mask(unsigned port) const { return uint8_t((1u << std::min(8u, uart_data_bits(port))) - 1); }
    uint32_t uart_frame_cycles(unsigned port) const {
        uint8_t ctrl = cpu.data[uart_base(port)+2];
        unsigned bits = (ctrl & 0xc0) == 0xc0 ? 8 :
            1 + uart_data_bits(port) + ((ctrl & 0x20) ? 1 : 0) + ((ctrl & 8) ? 2 : 1);
        return baud_divisor(port) * bits;
    }
    void uart_rx_status(unsigned port) {
        auto& u = uarts[port];
        auto& status = cpu.data[uart_base(port)];
        status &= ~0x9c;
        cpu.data[uart_base(port)+1] &= ~2;
        if(!u.uart_rx_fifo.empty()) {
            status |= 0x80 | (uint8_t(u.uart_rx_fifo.front() >> 8) & 0x1c);
            cpu.data[uart_base(port)+1] |= (u.uart_rx_fifo.front() >> 7) & 2;
            cpu.data[uart_base(port) + 6] = uint8_t(u.uart_rx_fifo.front());
        }
    }
    void service_uart(unsigned port) {
        auto& u = uarts[port];
        auto& status = cpu.data[uart_base(port)];
        uint64_t elapsed = cpu.cycle_count - u.uart_prev_cycle;
        u.uart_prev_cycle = cpu.cycle_count;
        if(u.tx_shift < 0 && u.tx_buffer < 0 && u.uart_rx.empty()) {
            // Nothing on either line: only a stopped clock holds back the receiver.
            if(uart_clock_gated(port)) u.rx_next_cycle += elapsed;
            return;
        }
        if(uart_clock_gated(port)) {
            if(u.tx_shift >= 0) u.tx_done += elapsed;
            u.rx_next_cycle += elapsed;
            return;
        }
        bool changed = false;
        if(u.tx_shift >= 0 && cpu.cycle_count >= u.tx_done) {
            u.uart_tx.push_back(uint16_t(u.tx_shift));
            u.tx_shift = -1;
            changed = true;
        }
        if(u.tx_shift < 0 && u.tx_buffer >= 0) {
            u.tx_shift = u.tx_buffer;
            u.tx_buffer = -1;
            u.tx_done = cpu.cycle_count + uart_frame_cycles(port);
            status |= 0x20;
            changed = true;
        } else if(u.tx_shift < 0 && changed) status |= 0x40;
        {
            if(!u.uart_rx.empty() && (cpu.data[uart_base(port) + 1] & 0x10) &&
                cpu.cycle_count >= u.rx_next_cycle) {
                uint16_t v = u.uart_rx.front() & uart_data_mask(port);
                if(uart_data_bits(port) == 9) v |= u.uart_rx.front() & 0x100;
                u.uart_rx.pop_front();
                u.rx_next_cycle = cpu.cycle_count + uart_frame_cycles(port);
                // Byte-level host ingress represents valid frames (no FE/UPE).
                // MPCM ignores data frames while waiting for a ninth-bit address.
                if(!(uart_data_bits(port) == 9 && (status & 1) && !(v & 0x100))) {
                    // Two unread FIFO entries plus one completed shift-register frame.
                    // A subsequent frame overruns only if all three are occupied.
                    if(u.uart_rx_fifo.size() < 2) u.uart_rx_fifo.push_back(v);
                    else {
                        if(u.uart_rx_shift >= 0) v |= 0x0800;
                        u.uart_rx_shift = v;
                    }
                    uart_rx_status(port);
                    changed = true;
                }
            }
        }
        if(changed) {
            // The ATmega2560 drives TXD while a frame is on its way (drive()).
            ++cpu.jumperly_pad_epoch;
            cpu.schedule_interrupt_check();
        }
    }
    void service_usb() {
        // A missing VBUS detaches the native USB host. Discard both directions
        // while detached so bytes typed into the virtual monitor cannot leak
        // into a later enumeration and stale TX cannot be read after unplug.
        if(!cpu.usb.host.attached) {
            usb_rx.clear();
            cpu.serial_bytes.clear();
            serial_pos = 0;
            return;
        }
        if(usb_rx.empty() || !cpu.usb.host.control_line_state_set ||
            !usb_link_active(cpu)) return;
        auto& ep = cpu.usb.endpoints[2];
        if(!usb_ep_configured(ep) || usb_ep_in(ep) || usb_ep_type(ep) != USB_EPTYPE_BULK) return;
        std::array<uint8_t, 256> packet{};
        uint16_t count = uint16_t(std::min<size_t>(usb_rx.size(), ep.size));
        for(uint16_t i = 0; i < count; ++i) packet[i] = usb_rx[i];
        if(!usb_deliver_out_packet(cpu, 2, packet.data(), count, USB_EPTYPE_BULK)) return;
        for(uint16_t i = 0; i < count; ++i) usb_rx.pop_front();
    }
    bool spi_enabled() const {
        return (cpu.data[addr::SPCR] & 0x40) &&
            !(cpu.data[addr::PRR0] & reg::bit::PRR0::PRSPI);
    }
    struct Timer4Output {
        unsigned channel = 0; // 1=A, 2=B, 3=D; zero means no Timer4 mux.
        bool complementary = false;
    };
    bool timer4_pwm6() const {
        return !cpu.is_328p() && !cpu.is_2560() &&
            (cpu.data[addr::TCCR4A] & 0x02) && (cpu.data[addr::TCCR4D] & 0x02);
    }
    Timer4Output timer4_output(unsigned gpio) const {
        if(cpu.is_328p()) return {};
        const uint8_t a = cpu.data[addr::TCCR4A];
        const uint8_t c = cpu.data[addr::TCCR4C];
        if(timer4_pwm6()) {
            // ATmega16U4/32U4 7766J, section 15.8.4 and table 15-4:
            // all six pins use OCW4A, but each pair has its own COM enable
            // and each pin has an independent, immediate OC4OE override.
            const uint8_t oe = cpu.data[addr::TCCR4E];
            if(!(a & 0xc0)) return {};
            if(gpio == 5  && (oe & 0x01)) return {1, true};
            if(gpio == 13 && (oe & 0x02)) return {1, false};
            if(gpio == 9  && (a & 0x30) && (oe & 0x04)) return {2, true};
            if(gpio == 10 && (a & 0x30) && (oe & 0x08)) return {2, false};
            if(gpio == 12 && (c & 0x0c) && (oe & 0x10)) return {3, true};
            if(gpio == 6  && (c & 0x0c) && (oe & 0x20)) return {3, false};
            return {};
        }
        if(gpio == 13 && (a & 0xc0)) return {1, false}; // PC7 / OC4A.
        if(gpio == 5 && (a & 0xc0) == 0x40 && (a & 0x02)) return {1, true}; // PC6.
        if(gpio == 10 && (a & 0x30)) return {2, false}; // PB6 / OC4B.
        if(gpio == 9 && (a & 0x30) == 0x10 && (a & 0x01)) return {2, true}; // PB5.
        if(gpio == 6 && (c & 0x0c)) return {3, false}; // PD7 / OC4D.
        if(gpio == 12 && (c & 0x0c) == 0x04 && (c & 0x01)) return {3, true}; // PD6.
        return {};
    }
    uint32_t spi_slave_state() const {
        if(cpu.is_tiny()) return 0;
        if(!spi_enabled() || (cpu.data[addr::SPCR] & 0x10) ||
            (cpu.sleep328p && cpu.sleep328p_mode != 0)) return 0;
        const uint8_t miso_bit = cpu.is_328p() ? 4 : 3;
        // For 32U4 a low PB0 is only injectable at silicon-test level;
        // stock Leonardo has no externally wired SS contact.
        const unsigned ss = spi_ss();
        return 1u | ((cpu.data[addr::DDRB] & (1u << miso_bit)) ? 2u : 0u) |
            (inputs[ss] == 0 ? 4u : 0u);
    }
    // At the byte-start barrier, latch both shift registers. The incoming byte
    // stays invisible to SPDR until the byte-end barrier.
    int32_t spi_slave_begin(uint8_t wire) {
        if(cpu.is_tiny()) return -1;
        auto state = spi_slave_state();
        if((state & 5) != 5 || cpu.spi_slave_busy) return -1;
        ++cpu.jumperly_pad_epoch;
        bool lsb = cpu.data[addr::SPCR] & 0x20;
        cpu.spi_slave_rx = lsb ? reverse_bits(wire) : wire;
        cpu.spi_slave_busy = true;
        if(!(state & 2)) return -1;
        return lsb ? reverse_bits(cpu.spi_slave_tx) : cpu.spi_slave_tx;
    }
    void spi_slave_complete() {
        if(cpu.is_tiny()) return;
        if(!cpu.spi_slave_busy) return;
        ++cpu.jumperly_pad_epoch;
        cpu.spi_slave_busy = false;
        if((spi_slave_state() & 5) != 5) return;
        cpu.data[addr::SPDR] = cpu.spi_slave_rx;
        // The shifted-in byte remains in the shift register if software does
        // not preload a new transmit byte before the next exchange.
        cpu.spi_slave_tx = cpu.spi_slave_rx;
        cpu.data[addr::SPSR] |= 0x80;
        cpu.schedule_interrupt_check();
    }
    bool twi_owns(unsigned gpio) const {
        return (cpu.data[addr::TWCR] & 4) &&
            !(cpu.data[addr::PRR0] & 0x80) &&
            (gpio == (cpu.is_2560() ? 21u : cpu.is_328p() ? 19u : 3u) ||
             gpio == (cpu.is_2560() ? 20u : cpu.is_328p() ? 18u : 2u));
    }
    // The compare output level on tiny port B pin `gpio`, -1 when no timer
    // drives it: Timer0's OC0A on PB0 and OC0B on PB1 when COM0x is set
    // and, on the ATtiny85, Timer1's OC1A (PB1), OC1B (PB4) and their
    // inverses (PB0, PB3). Two sources on one pin give their OR, the port
    // override value of 2586Q Tables 10-4 and 10-5 (p. 63).
    int tiny_compare_level(unsigned gpio) const {
        const tiny_regs_t& t = cpu.tiny();
        int level = -1;
        if(gpio == 0 && ((cpu.data[t.tccr0a] >> 6) & 3)) level = cpu.timer0.ocA;
        if(gpio == 1 && ((cpu.data[t.tccr0a] >> 4) & 3)) level = cpu.timer0.ocB;
        if(cpu.is_tiny85()) {
            const int timer1 = cpu.tiny85_timer1_output(gpio);
            if(timer1 >= 0 && level != 1) level = timer1;
        }
        return level;
    }
    // The alternate output level on tiny port B pin `gpio`, -1 when none: the
    // compare outputs and, in ATtiny85 USI three-wire mode, DO on PB1 (PVOV =
    // OC0B + OC1A + DO, 2586Q Table 10-5).
    int tiny_output_level(unsigned gpio) const {
        int level = tiny_compare_level(gpio);
        if(cpu.is_tiny85()) {
            const int usi = cpu.tiny85_usi_output(gpio);
            if(usi >= 0 && level != 1) level = usi;
        }
        return level;
    }
    uint32_t drive(unsigned gpio) const {
        if(cpu.is_tiny()) {
            if(gpio >= 6) return 0;
            const tiny_regs_t& t = cpu.tiny();
            const uint8_t mask = uint8_t(1u << gpio);
            if(gpio == 5 && !cpu.RSTDISBL()) return 3; // RESET input has a pull-up.
            // USI two-wire mode: SDA and SCL only pull low or are released,
            // with the pull-ups off (2586Q Table 15-1, Table 10-5).
            if(cpu.is_tiny85()) {
                const int open_drain = cpu.tiny85_usi_open_drain(gpio);
                if(open_drain >= 0) return open_drain ? 1 : 0;
            }
            if(cpu.data[t.ddrb] & mask) {
                bool high = (cpu.data[t.portb] & mask) != 0;
                // A periodic Timer1 output reaches the host through pwm();
                // drive() keeps PORT then, as refresh_inputs() does on the
                // ATmega chips, so that each latch edge is not a GPIO event.
                // PINB still reads the latch (refresh_tiny_inputs).
                const bool timer1_pwm = cpu.is_tiny85() &&
                    cpu.tiny85_timer1_pwm(gpio).frequency != 0 && pwm(gpio).frequency != 0;
                const int level = timer1_pwm ? -1 : tiny_output_level(gpio);
                if(level >= 0) high = level != 0;
                return high ? 2 : 1;
            }
            return (!(cpu.data[t.mcucr] & 0x40) && (cpu.data[t.portb] & mask)) ? 3 : 0;
        }
        auto p = pin(gpio);
        if(!p.reg) return 0;
        auto mask = 1u << p.bit;
        // Only idle/boundary bus levels are visible through this instruction-level ABI.
        // ALE/RD/WR pulses within the instruction require a phased electrical bus.
        if(cpu.xmem_enabled()) {
            // AD7:0 are released between transactions; PORTAn still selects the
            // pull-up (DS40002211A Table 13-4/13-5: PUOV = ~(WR|ADA) & PORTAn & ~PUD).
            // The XMBK keeper level is not exported to the electrical engine.
            if(p.reg == 0x20)
                return (cpu.data[0x22] & mask) && !(cpu.data[addr::MCUCR] & 0x10) ? 3 : 0;
            if(p.reg == 0x26 && ((cpu.xmem_address_mask() >> 8) & mask))
                return (cpu.xmem_last_address & (mask << 8)) ? 2 : 1;
            if(p.reg == 0x32 && p.bit <= 2) return p.bit == 2 ? 1 : 2;
        }
        bool high = cpu.data[p.reg+2] & mask;
        // TWEN overrides both DDR and PORT output drivers. PORT still selects
        // the optional weak pull-up; a released line never drives push-pull.
        if(twi_owns(gpio)) {
            const bool scl = gpio == (cpu.is_2560() ? 21u : cpu.is_328p() ? 19u : 3u);
            if(scl ? cpu.twi_pull_scl_low : cpu.twi_pull_sda_low) return 1;
            return high && !(cpu.data[addr::MCUCR] & 0x10) ? 3 : 0;
        }
        constexpr unsigned rx2560[] = {0,19,17,15};
        constexpr unsigned tx2560[] = {1,18,16,14};
        for(unsigned port=0; port<4; ++port) {
            if(!has_uart(port) || (!cpu.is_2560() && uart_power_reduced(port))) continue;
            unsigned rx = cpu.is_2560() ? rx2560[port] : 0;
            unsigned tx = cpu.is_2560() ? tx2560[port] : 1;
            if(gpio == tx && ((cpu.data[uart_base(port)+1] & 8) ||
                (cpu.is_2560() && (uarts[port].tx_shift >= 0 || uarts[port].tx_buffer >= 0)))) return 2;
            if(gpio == rx && (cpu.data[uart_base(port)+1] & 0x10))
                return high && !(cpu.data[addr::MCUCR] & 0x10) ? 3 : 0;
        }
        if(spi_enabled() && (cpu.is_2560() ? (gpio >= 50 && gpio <= 53) :
            cpu.is_328p() ? (gpio >= 10 && gpio <= 13) : (gpio >= 14 && gpio <= 16))) {
            const unsigned ss = spi_ss();
            const unsigned miso = cpu.is_2560() ? 50 : cpu.is_328p() ? 12 : 14;
            const unsigned mosi = cpu.is_2560() ? 51 : cpu.is_328p() ? 11 : 16;
            const unsigned sck = cpu.is_2560() ? 52 : cpu.is_328p() ? 13 : 15;
            bool master = cpu.data[addr::SPCR] & 0x10;
            auto input = [&]() { return high && !(cpu.data[addr::MCUCR] & 0x10) ? 3u : 0u; };
            if(master) {
                if(gpio == miso) return input();
                if(gpio == sck && (cpu.data[addr::DDRB] & mask))
                    return cpu.data[addr::SPCR] & 8 ? 2 : 1; // SCK idle CPOL.
                if(gpio == mosi && (cpu.data[addr::DDRB] & mask))
                    return cpu.spi_data_byte & 0x80 ? 2 : 1; // byte-level MOSI.
            } else {
                if(gpio != miso) return input(); // MOSI, SCK forced inputs.
                if(inputs[ss] != 0) return 0; // deselected MISO always hi-Z.
                if(!(cpu.data[addr::DDRB] & mask)) return input();
                auto tx = cpu.spi_slave_tx;
                bool lsb = cpu.data[addr::SPCR] & 0x20;
                return tx & (lsb ? 1 : 0x80) ? 2 : 1;
            }
        }
        if(cpu.data[p.reg+1] & mask) {
            // Non-PWM output-compare modes use the timer output latch, not PORT.
            auto compare = compare_output(gpio);
            if(compare >= 0) high = compare != 0;
            return high ? 2 : 1;
        }
        return high && !(cpu.data[addr::MCUCR] & 0x10) ? 3 : 0;
    }
    bool timer_pwm_clock_running(unsigned gpio, bool timer4 = false) const {
        if(cpu.data[addr::GTCCR] & 0x80) return false;
        if(!cpu.is_328p()) {
            if(cpu.sleep328p && cpu.sleep328p_mode != 0) return false;
            if(timer4)
                return !(cpu.data[addr::PRR1] & 0x10) && cpu.timer4.divider != 0;
            if(gpio == 3 || gpio == 11)
                return !(cpu.data[addr::PRR0] & 0x20) && cpu.timer0.divider != 0;
            if(gpio == 9 || gpio == 10)
                return !(cpu.data[addr::PRR0] & 8) && cpu.timer1.divider != 0;
            if(gpio == 5)
                return !(cpu.data[addr::PRR1] & 8) && cpu.timer3.divider != 0;
            return false;
        }
        bool timer2 = gpio == 3 || gpio == 11;
        if(cpu.sleep328p && cpu.sleep328p_mode != 0 &&
           !(timer2 && (cpu.sleep328p_mode == 3 || cpu.sleep328p_mode == 7))) return false;
        if(timer2) return !(cpu.data[addr::PRR0] & 0x40) &&
            !(cpu.data[addr::ASSR] & 0x20) && cpu.timer2.divider != 0;
        if(gpio == 5 || gpio == 6)
            return !(cpu.data[addr::PRR0] & 0x20) && cpu.timer0.divider != 0;
        if(gpio == 9 || gpio == 10)
            return !(cpu.data[addr::PRR0] & 8) && cpu.timer1.divider != 0;
        return false;
    }
    int compare_output_channel(unsigned gpio, bool include_pwm = false,
        bool oc1c = false) const {
        unsigned control = 0, shift = 0;
        unsigned wgm = 0;
        bool level = false, pwmMode = false;
        const Timer4Output timer4 = timer4_output(gpio);
        if(timer4.channel != 0) {
            if(cpu.data[addr::PRR1] & 0x10) return -1;
            if(cpu.timer4_deadtime_enabled(timer4.channel - 1)) {
                const auto& pair = cpu.timer4.dead_pairs[timer4.channel - 1];
                bool level = timer4.complementary ? pair.complement : pair.primary;
                return int(level != bool(cpu.data[addr::TCCR4B] & 0x80));
            }
            if(timer4_pwm6() || timer4.channel == 1) {
                control = addr::TCCR4A;
                shift = 6;
                level = cpu.timer4.ocA;
                pwmMode = (cpu.data[control] & 0x02) != 0;
            } else if(timer4.channel == 2) {
                control = addr::TCCR4A;
                shift = 4;
                level = cpu.timer4.ocB;
                pwmMode = (cpu.data[control] & 0x01) != 0;
            } else {
                control = addr::TCCR4C;
                shift = 2;
                level = cpu.timer4.ocD;
                pwmMode = (cpu.data[control] & 0x01) != 0;
            }
            wgm = cpu.data[addr::TCCR4D] & 3;
        }
        if(!cpu.is_328p()) {
            auto const* t8 = &cpu.timer0;
            auto const* t16 = &cpu.timer1;
            if(timer4.channel == 0 && (gpio == 3 || (gpio == 11 && !oc1c))) {
                control = addr::TCCR0A;
                shift = gpio == 11 ? 6 : 4;
                level = gpio == 11 ? t8->ocA : t8->ocB;
                pwmMode = t8->phase_correct || t8->fast_pwm;
                wgm = (cpu.data[addr::TCCR0A] & 3) | ((cpu.data[addr::TCCR0B] >> 1) & 4);
            }
            if(timer4.channel == 0 && (gpio == 5 || gpio == 9 || gpio == 10 ||
                (gpio == 11 && oc1c))) {
                t16 = gpio == 5 ? &cpu.timer3 : &cpu.timer1;
                control = gpio == 5 ? addr::TCCR3A : addr::TCCR1A;
                shift = gpio == 10 ? 4 : gpio == 11 ? 2 : 6;
                level = gpio == 10 ? t16->ocB : gpio == 11 ? t16->ocC : t16->ocA;
                pwmMode = t16->phase_correct || t16->fast_pwm;
                wgm = (cpu.data[control] & 3) | ((cpu.data[control + 1] >> 1) & 12);
            }
            if(control == 0) return -1;
        } else if(gpio == 5 || gpio == 6) {
            control = addr::TCCR0A; shift = gpio == 6 ? 6 : 4;
            auto& t = cpu.timer0;
            level = gpio == 6 ? t.ocA : t.ocB;
            pwmMode = t.phase_correct || t.fast_pwm;
            wgm = (cpu.data[addr::TCCR0A] & 3) | ((cpu.data[addr::TCCR0B] >> 1) & 4);
        } else if(gpio == 9 || gpio == 10) {
            control = addr::TCCR1A; shift = gpio == 9 ? 6 : 4;
            auto& t = cpu.timer1;
            level = gpio == 9 ? t.ocA : t.ocB;
            pwmMode = t.phase_correct || t.fast_pwm;
            wgm = (cpu.data[addr::TCCR1A] & 3) | ((cpu.data[addr::TCCR1B] >> 1) & 12);
        } else if(gpio == 3 || gpio == 11) {
            control = addr::TCCR2A; shift = gpio == 11 ? 6 : 4;
            auto& t = cpu.timer2;
            level = gpio == 11 ? t.ocA : t.ocB;
            pwmMode = t.phase_correct || t.fast_pwm;
            wgm = (cpu.data[addr::TCCR2A] & 3) | ((cpu.data[addr::TCCR2B] >> 1) & 4);
        } else return -1;
        unsigned com = (cpu.data[control] >> shift) & 3;
        if(!com) return -1;
        if(timer4.channel != 0) {
            if(timer4.complementary) {
                if(!pwmMode || (com != 1 && !timer4_pwm6())) return -1;
                level = !level;
            } else if(pwmMode && com == 1) {
                // Timer4 COM=01 in PWM mode connects the primary and
                // complementary outputs; it is not the toggle mode used by
                // the ordinary AVR timers.
            }
            if(pwmMode && (com == 1 || timer4_pwm6()) && (cpu.data[addr::TCCR4B] & 0x80))
                level = !level;
        } else if(pwmMode && com == 1) {
            bool toggle = shift == 6 &&
                (control == addr::TCCR1A || control == addr::TCCR3A ?
                (wgm == 9 || wgm == 11 || wgm == 14 || wgm == 15) : (wgm == 5 || wgm == 7));
            if(!toggle) return -1;
        }
        return (include_pwm || !pwmMode ||
            !timer_pwm_clock_running(oc1c ? 9 : gpio, timer4.channel != 0)) ? int(level) : -1;
    }
    // Mega PWM channels from Arduino AVR variants/mega/pins_arduino.h and
    // Microchip DS40002211A alternate pin functions. D13 shares OC0A/OC1C.
    struct MegaCompare {
        uint32_t divider = 0, top = 0, compare = 0, com = 0, wgm = 0;
        bool phase = false, fast = false, level = false, toggle = false, running = false;
    };
    MegaCompare mega_compare(unsigned gpio, bool oc1c = false) const {
        MegaCompare out;
        unsigned n = 0, channel = 0;
        switch(gpio) {
        case 2: n=3; channel=1; break;
        case 3: n=3; channel=2; break;
        case 4: n=0; channel=1; break;
        case 5: n=3; break;
        case 6: n=4; break;
        case 7: n=4; channel=1; break;
        case 8: n=4; channel=2; break;
        case 9: n=2; channel=1; break;
        case 10: n=2; break;
        case 11: n=1; break;
        case 12: n=1; channel=1; break;
        case 13: n=oc1c ? 1 : 0; channel=oc1c ? 2 : 0; break;
        case 44: n=5; channel=2; break;
        case 45: n=5; channel=1; break;
        case 46: n=5; break;
        default: return out;
        }
        bool gated = (cpu.data[addr::GTCCR] & 0x80) != 0 ||
            (cpu.sleep328p && cpu.sleep328p_mode != 0 &&
             !(n == 2 && (cpu.sleep328p_mode == 3 || cpu.sleep328p_mode == 7)));
        if(n == 0 || n == 2) {
            auto const& t = n == 0 ? cpu.timer0 : cpu.timer2;
            auto base = n == 0 ? addr::TCCR0A : addr::TCCR2A;
            gated |= (cpu.data[addr::PRR0] & (n == 0 ? 0x20 : 0x40)) != 0;
            out = {t.divider,t.top,channel ? t.ocrNb : t.ocrNa,
                uint32_t((cpu.data[base] >> (channel ? 4 : 6)) & 3),
                uint32_t((cpu.data[base] & 3) | ((cpu.data[base+1] >> 1) & 4)),
                t.phase_correct,t.fast_pwm,channel ? t.ocB : t.ocA};
            out.toggle = channel == 0 && (out.wgm == 5 || out.wgm == 7);
            gated |= n == 2 && (cpu.data[addr::ASSR] & 0x20);
        } else {
            auto const& t = n == 1 ? cpu.timer1 : n == 3 ? cpu.timer3 : n == 4 ? cpu.timer4mega : cpu.timer5;
            gated |= (cpu.data[t.prr_addr] & t.prr_mask) != 0;
            auto b = t.base_addr;
            out = {t.divider,t.top,channel == 0 ? t.ocrNa : channel == 1 ? t.ocrNb : t.ocrNc,
                uint32_t((cpu.data[b] >> (6 - 2*channel)) & 3),
                uint32_t((cpu.data[b] & 3) | ((cpu.data[b+1] >> 1) & 12)),
                t.phase_correct,t.fast_pwm,channel == 0 ? t.ocA : channel == 1 ? t.ocB : t.ocC};
            out.toggle = channel == 0 && (out.wgm == 9 || out.wgm == 11 || out.wgm == 14 || out.wgm == 15);
        }
        out.running = !gated && out.divider != 0;
        return out;
    }
    int mega_compare_level(unsigned gpio, bool include_pwm, bool oc1c = false) const {
        auto c = mega_compare(gpio, oc1c);
        if(!c.com || ((c.fast || c.phase) && c.com == 1 && !c.toggle)) return -1;
        return include_pwm || !(c.fast || c.phase) || !c.running ? int(c.level) : -1;
    }
    Pwm mega_pwm_channel(unsigned gpio, bool oc1c = false) const {
        auto p = pin(gpio);
        if(!p.reg || !(cpu.data[p.reg+1] & (1u << p.bit))) return {};
        auto c = mega_compare(gpio, oc1c);
        if(!c.running || !c.top || !(c.fast || c.phase)) return {};
        double clock = 16000000.0 / cpu.clock_divider();
        double period = c.phase ? 2.0*c.top : c.top+1.0;
        if(c.com == 1 && c.toggle) return {clock/(2*c.divider*period),0.5};
        if(c.com < 2) return {};
        double duty = c.phase ? double(c.compare)/c.top : (c.compare+1.0)/(c.top+1.0);
        duty = std::min(duty,1.0);
        return {clock/(c.divider*period),c.com == 3 ? 1-duty : duty};
    }
    int mega_compare_output(unsigned gpio, bool include_pwm) const {
        if(gpio != 13) return mega_compare_level(gpio,include_pwm);
        const int a = mega_compare_level(13,true), c = mega_compare_level(13,true,true);
        if(a < 0) return mega_compare_level(13,include_pwm,true);
        if(c < 0) return mega_compare_level(13,include_pwm);
        bool or_mode = cpu.data[addr::PORTB] & 0x80;
        if(!include_pwm) {
            bool pa = mega_pwm_channel(13).frequency != 0;
            bool pc = mega_pwm_channel(13,true).frequency != 0;
            if(!pa && (or_mode ? a != 0 : a == 0)) return a;
            if(!pc && (or_mode ? c != 0 : c == 0)) return c;
            if(pa || pc) return -1;
        }
        return or_mode ? (a || c) : (a && c);
    }
    Pwm mega_pwm(unsigned gpio) const {
        if(gpio != 13) return mega_pwm_channel(gpio);
        auto a = mega_pwm_channel(13), c = mega_pwm_channel(13,true);
        int la = mega_compare_level(13,true), lc = mega_compare_level(13,true,true);
        if(la < 0) return c;
        if(lc < 0) return a;
        bool or_mode = cpu.data[addr::PORTB] & 0x80;
        if(!a.frequency) return (or_mode ? la != 0 : la == 0) ? Pwm{} : c;
        if(!c.frequency) return (or_mode ? lc != 0 : lc == 0) ? Pwm{} : a;
        return {std::max(a.frequency,c.frequency),or_mode ? 1-(1-a.duty)*(1-c.duty) : a.duty*c.duty};
    }
    int compare_output(unsigned gpio, bool include_pwm = false) const {
        if(twi_owns(gpio)) return -1;
        if(cpu.is_2560()) return mega_compare_output(gpio, include_pwm);
        if(cpu.is_328p() || gpio != 11)
            return compare_output_channel(gpio, include_pwm);

        // ATmega32U4 7766J, Output Compare Modulator (OCM1C0A): PB7/D11 is
        // shared by OC0A and OC1C. PORTB7 selects AND (0) or OR (1) when
        // both compare outputs are connected; a lone channel drives directly.
        const int oc0a = compare_output_channel(11, true);
        const int oc1c = compare_output_channel(11, true, true);
        if(oc0a < 0) return compare_output_channel(11, include_pwm, true);
        if(oc1c < 0) return compare_output_channel(11, include_pwm);

        const bool or_mode = (cpu.data[addr::PORTB] & 0x80) != 0;
        if(!include_pwm) {
            const bool pwm0 = (cpu.timer0.fast_pwm || cpu.timer0.phase_correct) &&
                timer_pwm_clock_running(11);
            const bool pwm1 = (cpu.timer1.fast_pwm || cpu.timer1.phase_correct) &&
                timer_pwm_clock_running(9);
            // A static low masks AND, a static high masks OR.
            if(!pwm0 && (or_mode ? oc0a != 0 : oc0a == 0)) return oc0a;
            if(!pwm1 && (or_mode ? oc1c != 0 : oc1c == 0)) return oc1c;
            if(pwm0 || pwm1) return -1; // Host PWM drives this pin.
        }
        return or_mode ? (oc0a || oc1c) : (oc0a && oc1c);
    }
    Pwm pwm_channel(unsigned gpio, bool oc1c = false) const {
        if(spi_enabled() && cpu.is_328p() && gpio == 11) return {};
        if(cpu.is_328p() && !timer_pwm_clock_running(gpio)) return {};
        if(!cpu.is_328p() && cpu.sleep328p && cpu.sleep328p_mode != 0) return {};
        const Timer4Output timer4 = timer4_output(gpio);
        if(timer4.channel && cpu.timer4_deadtime_enabled(timer4.channel - 1) &&
            cpu.data[addr::DT4]) return {};
        if(!cpu.is_328p() && !timer_pwm_clock_running(oc1c ? 9 : gpio,
            timer4.channel != 0)) return {};
        if(drive(gpio) == 0 || drive(gpio) == 3) return {};
        uint32_t divider = 0, top = 0, compare = 0, com = 0;
        double compare_value = 0;
        bool phase = false, fast = false;
        double clock = 16000000.0 / cpu.clock_divider();
        if(cpu.is_328p()) {
            if(gpio == 5 || gpio == 6) {
                if(cpu.data[addr::PRR0] & 0x20) return {};
                auto& t = cpu.timer0;
                divider = t.divider; top = t.top; phase = t.phase_correct; fast = t.fast_pwm;
                compare = gpio == 6 ? t.ocrNa : t.ocrNb;
                com = (cpu.data[addr::TCCR0A] >> (gpio == 6 ? 6 : 4)) & 3;
            } else if(gpio == 9 || gpio == 10) {
                if(cpu.data[addr::PRR0] & 8) return {};
                auto& t = cpu.timer1;
                divider = t.divider; top = t.top; phase = t.phase_correct; fast = t.fast_pwm;
                compare = gpio == 9 ? t.ocrNa : t.ocrNb;
                com = (cpu.data[addr::TCCR1A] >> (gpio == 9 ? 6 : 4)) & 3;
            } else if(gpio == 3 || gpio == 11) {
                if((cpu.data[addr::PRR0] & 0x40) || (cpu.data[addr::ASSR] & 0x20)) return {};
                auto& t = cpu.timer2;
                divider = t.divider; top = t.top; phase = t.phase_correct; fast = t.fast_pwm;
                compare = gpio == 11 ? t.ocrNa : t.ocrNb;
                com = (cpu.data[addr::TCCR2A] >> (gpio == 11 ? 6 : 4)) & 3;
            }
        } else if(timer4.channel != 0) {
            if(cpu.data[addr::PRR1] & 0x10) return {};
            auto& t = cpu.timer4;
            divider = t.divider; top = t.top; phase = t.phase_correct; fast = !phase;
            if(timer4_pwm6() || timer4.channel == 1) {
                if(!(cpu.data[addr::TCCR4A] & 0x02)) return {};
                compare = t.ocrNa;
                com = (cpu.data[addr::TCCR4A] >> 6) & 3;
            } else if(timer4.channel == 2) {
                if(!(cpu.data[addr::TCCR4A] & 0x01)) return {};
                compare = t.ocrNb;
                com = (cpu.data[addr::TCCR4A] >> 4) & 3;
            } else {
                if(!(cpu.data[addr::TCCR4C] & 0x01)) return {};
                compare = t.ocrNd;
                com = (cpu.data[addr::TCCR4C] >> 2) & 3;
            }
            compare_value = t.enhc ? double(compare) / 2.0 : double(compare);
            if(timer4.complementary && com != 1 && !timer4_pwm6()) return {};
            if(cpu.pll_num12) clock *= cpu.pll_num12 * cpu.clock_divider() / 12.0;
        } else if(gpio == 11 && oc1c) {
            if(cpu.data[addr::PRR0] & 8) return {};
            auto& t = cpu.timer1;
            divider = t.divider; top = t.top; phase = t.phase_correct; fast = t.fast_pwm;
            compare = t.ocrNc;
            com = (cpu.data[addr::TCCR1A] >> 2) & 3;
        } else if(gpio == 3 || gpio == 11) {
            if(cpu.data[addr::PRR0] & 0x20) return {};
            auto& t = cpu.timer0;
            divider = t.divider; top = t.top; phase = t.phase_correct; fast = t.fast_pwm;
            compare = gpio == 3 ? t.ocrNb : t.ocrNa;
            com = (cpu.data[addr::TCCR0A] >> (gpio == 3 ? 4 : 6)) & 3;
        } else if(gpio == 5 || gpio == 9 || gpio == 10) {
            auto& t = gpio == 5 ? cpu.timer3 : cpu.timer1;
            if(cpu.data[t.prr_addr] & t.prr_mask) return {};
            divider = t.divider; top = t.top; phase = t.phase_correct; fast = t.fast_pwm;
            compare = gpio == 10 ? t.ocrNb : t.ocrNa;
            com = (cpu.data[t.base_addr] >> (gpio == 10 ? 4 : 6)) & 3;
        } else if(gpio == 6 || gpio == 13) {
            if(cpu.data[addr::PRR1] & 0x10) return {};
            auto& t = cpu.timer4;
            if(gpio == 6) {
                if(!(cpu.data[addr::TCCR4C] & 1)) return {};
                com = (cpu.data[addr::TCCR4C] >> 2) & 3;
                compare = t.ocrNd;
            } else {
                if(!(cpu.data[addr::TCCR4A] & 2)) return {};
                com = cpu.data[addr::TCCR4A] >> 6;
                compare = t.ocrNa;
            }
            divider = t.divider; top = t.top; phase = t.phase_correct; fast = !phase;
            if(cpu.pll_num12) clock *= cpu.pll_num12 * cpu.clock_divider() / 12.0;
        }
        // Timer0/2 Fast PWM mode 7 (OCRnA TOP): a toggling OCnA produces
        // one output edge per timer period. The output frequency is half
        // the PWM carrier, with 50% duty (7766J Section 13.6.3).
        if(divider && com == 1 && fast &&
           (cpu.is_328p() ?
            ((gpio == 6 && (cpu.data[addr::TCCR0A] & 3) == 3 && (cpu.data[addr::TCCR0B] & 8)) ||
             (gpio == 11 && (cpu.data[addr::TCCR2A] & 3) == 3 && (cpu.data[addr::TCCR2B] & 8))) :
            (gpio == 11 && (cpu.data[addr::TCCR0A] & 3) == 3 && (cpu.data[addr::TCCR0B] & 8))))
            return {clock / (2.0 * divider * (top + 1.0)), 0.5};
        // OC0A may also toggle in phase-correct WGM5, with a counter
        // period of 2*TOP timer ticks and one toggle per counter period.
        if(divider && com == 1 && phase && top &&
           (cpu.is_328p() ?
            ((gpio == 6 && (cpu.data[addr::TCCR0A] & 3) == 1 && (cpu.data[addr::TCCR0B] & 8)) ||
             (gpio == 11 && (cpu.data[addr::TCCR2A] & 3) == 1 && (cpu.data[addr::TCCR2B] & 8))) :
            (gpio == 11 && (cpu.data[addr::TCCR0A] & 3) == 1 && (cpu.data[addr::TCCR0B] & 8))))
            return {clock / (4.0 * divider * top), 0.5};
        // Timer1/3 permit OCnA toggle in Fast PWM modes 14/15
        // (ICRn/OCRnA TOP) and phase/frequency correct modes 9/11.
        // In WGM9/11, OCRnA is TOP: it is visited once in the full up/down
        // cycle (2*TOP ticks), giving one toggle per cycle, not two.
        if((gpio == 9 || (!cpu.is_328p() && gpio == 5)) && divider && com == 1)
        {
            uint32_t const control = gpio == 5 ? addr::TCCR3A : addr::TCCR1A;
            uint32_t wgm = (cpu.data[control] & 3) |
                ((cpu.data[control + 1] >> 1) & 12);
            if((wgm == 14 || wgm == 15) && fast)
                return {clock / (2.0 * divider * (top + 1.0)), 0.5};
            if((wgm == 9 || wgm == 11) && phase && top)
                return {clock / (4.0 * divider * top), 0.5};
        }
        if(!divider || !top || (com < 2 && !(timer4.channel != 0 && com == 1)) ||
            (!fast && !phase)) return {};
        double period = phase ? 2.0 * top : top + 1.0;
        double duty = timer4.channel != 0 ?
            (phase ? compare_value / top : compare_value / (top + 1.0)) :
            (phase ? double(compare) / top : (compare + 1.0) / (top + 1.0));
        duty = std::min(duty, 1.0);
        if(com == 3) duty = 1 - duty;
        if(timer4.channel != 0 && (com == 1 || timer4_pwm6())) {
            if(timer4.complementary) duty = 1 - duty;
            if(cpu.data[addr::TCCR4B] & 0x80) duty = 1 - duty;
        }
        return {clock / (divider * period), duty};
    }
    // Timer0's PWM on tiny PB0 (OC0A) or PB1 (OC0B).
    Pwm tiny_timer0_pwm(unsigned gpio) const {
        const tiny_regs_t& t = cpu.tiny();
        if(gpio > 1) return {};
        const uint8_t tccra = cpu.data[t.tccr0a];
        const uint8_t tccrb = cpu.data[t.tccr0b];
        const uint8_t wgm = uint8_t((tccra & 3) | ((tccrb >> 1) & 4));
        const uint8_t com = (tccra >> (gpio == 0 ? 6 : 4)) & 3;
        const uint32_t divider = cpu.timer0.divider;
        const uint32_t top = cpu.timer0.top;
        if(!divider) return {};
        const double clock = double(cpu.source_clock_hz()) / cpu.clock_divider();
        const bool fast = wgm == 3 || wgm == 7;
        const bool phase = wgm == 1 || wgm == 5;
        if(com == 1 && gpio == 0 && (wgm == 0 || wgm == 2 || wgm == 7))
            return {clock / (2.0 * divider * (fast ? top + 1.0 : phase ? 2.0 * top : top + 1.0)), 0.5};
        if(com < 2 || (!fast && !phase)) return {};
        // The compare values in use: PWM modes double buffer OCR0x.
        const double compare = gpio == 0 ? cpu.timer0.ocrNa : cpu.timer0.ocrNb;
        const double duty = phase ? compare / top : (compare + 1.0) / (top + 1.0);
        return {clock / (divider * (phase ? 2.0 * top : top + 1.0)),
            std::clamp(com == 3 ? 1.0 - duty : duty, 0.0, 1.0)};
    }
    Pwm pwm(unsigned gpio) const {
        if(cpu.is_tiny()) {
            const tiny_regs_t& t = cpu.tiny();
            if(gpio >= 6 || !(cpu.data[t.ddrb] & (1u << gpio))) return {};
            const Pwm timer0 = tiny_timer0_pwm(gpio);
            if(!cpu.is_tiny85()) return timer0;
            const int level1 = cpu.tiny85_timer1_output(gpio);
            if(level1 < 0) return timer0;
            const auto p1 = cpu.tiny85_timer1_pwm(gpio);
            const Pwm timer1{p1.frequency, p1.duty};
            const uint8_t com0 = gpio == 0 ? (cpu.data[t.tccr0a] >> 6) & 3 :
                gpio == 1 ? (cpu.data[t.tccr0a] >> 4) & 3 : 0;
            if(!com0) return timer1;
            // Timer0 and Timer1 on one pin give their OR (2586Q Tables 10-4
            // and 10-5, p. 63). A held level masks the other output (high) or
            // leaves it (low). Two carriers are independent and the host has
            // one (frequency, duty) per pad: the faster carrier is kept with
            // the OR of the mean duties, as for OC0A/OC1C on the ATmega32U4.
            if(timer0.frequency == 0)
                return (gpio == 0 ? cpu.timer0.ocA : cpu.timer0.ocB) ? Pwm{} : timer1;
            if(timer1.frequency == 0) return level1 ? Pwm{} : timer0;
            return {std::max(timer0.frequency, timer1.frequency),
                1 - (1 - timer0.duty) * (1 - timer1.duty)};
        }
        if(twi_owns(gpio)) return {};
        if(cpu.is_2560()) return mega_pwm(gpio);
        if(cpu.is_328p() || gpio != 11) return pwm_channel(gpio);
        const int oc0a = compare_output_channel(11, true);
        const int oc1c = compare_output_channel(11, true, true);
        if(oc0a < 0) return oc1c < 0 ? Pwm{} : pwm_channel(11, true);
        if(oc1c < 0) return pwm_channel(11);

        const bool or_mode = (cpu.data[addr::PORTB] & 0x80) != 0;
        const Pwm a = pwm_channel(11);
        const Pwm c = pwm_channel(11, true);
        if(a.frequency == 0)
            return (or_mode ? oc0a != 0 : oc0a == 0) ? Pwm{} : c;
        if(c.frequency == 0)
            return (or_mode ? oc1c != 0 : oc1c == 0) ? Pwm{} : a;

        // When GTCCR synchronizes Timer0 and Timer1, equal-frequency channels
        // can be phase-locked. Their high windows are correlated, not
        // independent: same-polarity AND/OR is min/max duty; opposite polarity
        // uses the complementary-window intersection/union. Only fall back to
        // the mean-duty approximation when carrier phase cannot be represented.
        const auto& t0 = cpu.timer0;
        const auto& t1 = cpu.timer1;
        const bool phase_aligned = a.frequency == c.frequency &&
            t0.divider == t1.divider && t0.top == t1.top && t0.tcnt == t1.tcnt &&
            t0.fast_pwm == t1.fast_pwm && t0.phase_correct == t1.phase_correct &&
            t0.count_down == t1.count_down;
        const uint32_t com0 = (cpu.data[addr::TCCR0A] >> 6) & 3;
        const uint32_t com1 = (cpu.data[addr::TCCR1A] >> 2) & 3;
        if(phase_aligned && com0 >= 2 && com1 >= 2)
        {
            double duty;
            if(com0 == com1)
                duty = or_mode ? std::max(a.duty, c.duty) : std::min(a.duty, c.duty);
            else
                duty = or_mode ? std::min(1.0, a.duty + c.duty) :
                    std::max(0.0, a.duty + c.duty - 1.0);
            return {a.frequency, duty};
        }

        // The host exposes only one (frequency, duty) per pad. Independent
        // carriers cannot be represented exactly: retain the faster carrier
        // and their mean AND/OR duty. PINB7 readback above still uses the actual
        // Boolean combination of both hardware latches.
        const double duty = or_mode ? 1 - (1 - a.duty) * (1 - c.duty) :
            a.duty * c.duty;
        return {std::max(a.frequency, c.frequency), duty};
    }
    std::array<Pwm,15> pwms() const {
        if(cpu.is_tiny()) {
            std::array<Pwm,15> result{};
            result[0] = pwm(0);
            result[1] = pwm(1);
            // Timer1's OC1B and its inverse (ATtiny85 PB4, PB3).
            if(cpu.is_tiny85()) {
                result[3] = pwm(3);
                result[4] = pwm(4);
            }
            return result;
        }
        if(cpu.is_2560()) return {pwm(2),pwm(3),pwm(4),pwm(5),pwm(6),pwm(7),pwm(8),
            pwm(9),pwm(10),pwm(11),pwm(12),pwm(13),pwm(44),pwm(45),pwm(46)};
        return {pwm(3),pwm(5),pwm(6),pwm(9),pwm(10),pwm(11),pwm(13)};
    }
    // Tiny comparator inputs from the board's analog inputs (4 AIN0, 5 AIN1,
    // 0-3 ADC0-ADC3 for ACME); the comparison is the core's.
    void refresh_tiny_comparator() {
        if(!cpu.is_tiny()) return;
        cpu.tiny_comparator_update(analog_mv[t85::AIN0_INPUT],
            analog_mv[cpu.tiny_comparator_negative()]);
    }
    // ATtiny85 USI pad edges at the instruction boundary (absim_tiny85.hpp),
    // after the inputs the host set since the last one. A change the USI sees
    // may change its own outputs (latch, SCL hold): the pads are refreshed
    // (refresh_tiny_inputs) and shown to the USI again, for at most two
    // rounds, each made only when the USI saw a change in the one before.
    void refresh_tiny85_usi() {
        if(!cpu.is_tiny85()) return;
        for(unsigned pass = 0; pass < 2 && cpu.tiny85_usi_pads(cpu.tiny_pad_levels); ++pass)
            refresh_tiny_inputs();
    }
    void refresh_comparator() {
        if(cpu.sleep328p && cpu.sleep328p_mode != 0) return;
        auto& acsr = cpu.data[addr::ACSR];
        if(acsr & 0x80) return; // ACO is not updated while disabled.
        auto mv = [&](unsigned channel, unsigned gpio) {
            if(analog_mv[channel] >= 0) return analog_mv[channel];
            if(gpio >= pin_count()) return int32_t(0);
            auto p = pin(gpio);
            return int32_t((cpu.data[p.reg] & (1u << p.bit)) ? 5000 : 0);
        };
        const bool p328 = cpu.is_328p();
        int32_t positive = acsr & 0x40 ? 1100 : cpu.is_2560() ? 0 : p328 ? mv(8, 6) : mv(14, 7);
        // 32U4 has AIN0 on PE6/D7 and internal bandgap at the negative
        // input by default (7766J 23.2), unlike 328P's AIN1 pad.
        int32_t negative = cpu.is_2560() ? mv(17, 5) : p328 ? mv(9, 7) : 1100;
        if((cpu.data[addr::ADCSRB] & 0x40) && !(cpu.data[addr::ADCSRA] & 0x80) &&
           !(cpu.data[addr::PRR0] & 1)) {
            unsigned mux = cpu.data[addr::ADMUX] & 7;
            if(cpu.is_2560() && (cpu.data[addr::ADCSRB] & 8)) mux += 8;
            static constexpr unsigned leo_adc[] = {23,22,31,31,21,20,19,18};
            negative = mv(mux, cpu.is_2560() ? 54 + mux : p328 ? (mux < 6 ? 14 + mux : pin_count()) : leo_adc[mux]);
        }
        bool before = (acsr & 0x20) != 0, high = positive > negative;
        if(before == high) {
            return;
        }
        ++cpu.jumperly_pad_epoch;
        acsr = uint8_t((acsr & ~0x20) | (high ? 0x20 : 0));
        unsigned mode = acsr & 3;
        if(mode == 0 || (mode == 2 && !high) || (mode == 3 && high)) {
            acsr |= 0x10;
            cpu.schedule_interrupt_check();
        }
    }
    // Advance already sampled alternate-function inputs before servicing
    // timer events at the end of a multi-cycle instruction. A capture must
    // see TCNT at its own sample clock, not a later compare/overflow clock.
    void advance_alt_sync() {
        if(inputs_at_rest()) {
            // Every stage holds the level of its pad: only the clock moves on.
            alt_sync_last_cycle = cpu.cycle_count;
            return;
        }
        if(alt_sync_clock_running) {
            while(alt_sync_last_cycle < cpu.cycle_count) {
                const auto previous = alt_sync_sample;
                for(unsigned i=0; i<alt_sync_sample.size(); ++i) {
                    alt_sync_sample[i] = alt_sync_stage2[i];
                    alt_sync_stage2[i] = alt_sync_stage1[i];
                    // refresh_inputs() runs immediately before the next CPU cycle.
                    // The pad level captured at the preceding call is therefore
                    // the value sampled by each elapsed clkI/O edge.
                    alt_sync_stage1[i] = alt_sync_input[i];
                }
                ++alt_sync_last_cycle;
                const uint64_t sample_cycle = alt_sync_last_cycle;
                // An edge may clock a timer, capture it or fault its outputs.
                if(previous != alt_sync_sample) ++cpu.jumperly_pad_epoch;
                if(previous[0] != alt_sync_sample[0])
                    cpu.timer_external_clock_edge(0, alt_sync_sample[0] != 0, sample_cycle, true);
                if(previous[1] != alt_sync_sample[1])
                    cpu.timer_external_clock_edge(
                        cpu.is_2560() ? 5 : 1, alt_sync_sample[1] != 0, sample_cycle, true);
                if(cpu.is_2560()) {
                    cpu.timer4_capture_sample(alt_sync_sample[2] != 0, sample_cycle, true);
                    cpu.timer5_capture_sample(alt_sync_sample[3] != 0, sample_cycle, true);
                    cpu.timer1_capture_sample(alt_sync_sample[5] != 0, false, sample_cycle, true);
                    cpu.timer1_capture_sample(alt_sync_sample[4] != 0, true, sample_cycle, true);
                } else if(cpu.is_328p()) {
                    cpu.timer1_capture_sample(alt_sync_sample[2] != 0, false, sample_cycle, true);
                    cpu.timer1_capture_sample(alt_sync_sample[4] != 0, true, sample_cycle, true);
                } else {
                    cpu.timer1_capture_sample(alt_sync_sample[2] != 0, false, sample_cycle, true);
                    cpu.timer3_capture_sample(alt_sync_sample[3] != 0, sample_cycle, true);
                    cpu.timer1_capture_sample(alt_sync_sample[4] != 0, true, sample_cycle, true);
                    cpu.timer4_fault_sample(alt_sync_sample[6] != 0, alt_sync_sample[4] != 0, sample_cycle);
                }
            }
        }
    }
    // The pads change without a step of the epoch: the external memory bus
    // (ATmega2560) shows the last address, and OC0A with OC1C on one pad
    // (ATmega32U4) compare the counters themselves (pwm()).
    bool pads_unsteady() const {
        return cpu.xmem_enabled() || (cpu.is_32u4() &&
            (cpu.data[addr::TCCR0A] & 0xc0) && (cpu.data[addr::TCCR1A] & 0x0c));
    }
    bool inputs_at_rest() const {
        return inputs_settled && inputs_epoch == cpu.jumperly_pad_epoch;
    }
    // An enabled pin interrupt is looked at on every instruction: its flag or,
    // for a low-level request, its pad may have waited for SREG.I.
    void request_pin_interrupts() {
        if(((cpu.data[addr::SREG] & 0x80) || cpu.sleep328p) &&
           (cpu.data[addr::EIMSK] ||
            (cpu.data[addr::PCIFR] & cpu.data[addr::PCICR])))
            cpu.schedule_interrupt_check();
    }
    void refresh_inputs() {
        if(cpu.is_tiny()) {
            refresh_tiny_inputs();
            return;
        }
        if(inputs_at_rest()) {
            alt_sync_last_cycle = cpu.cycle_count;
            request_pin_interrupts();
            return;
        }
        if(inputs_epoch != cpu.jumperly_pad_epoch) {
            inputs_epoch = cpu.jumperly_pad_epoch;
            inputs_since_cycle = cpu.cycle_count;
        }
        std::array<uint8_t,11> pin_targets{};
        for(unsigned gpio=0; gpio<pin_count(); ++gpio) {
            auto p = pin(gpio);
            if(!p.reg) continue;
            const int sync_index = pin_sync_index(p.reg);
            if(sync_index < 0) continue;
            auto d = drive(gpio);
            // PINx reads the physical OC output even when PWM overrides PORTx.
            // Keep the ABI's drive()/outputs() stable: sending each high-frequency
            // PWM latch edge as a separate GPIO event would defeat host PWM drive.
            auto oc = !(cpu.is_328p() && spi_enabled() && gpio >= 11 && gpio <= 13)
                ? compare_output(gpio, true) : -1;
            if((d == 2 && oc != 0) || (d == 1 && oc == 1) ||
               (d != 1 && d != 2 &&
                (inputs[gpio] == 1 || (inputs[gpio] == 2 && d == 3))))
                pin_targets[sync_index] |= uint8_t(1u << p.bit);
        }
        // The digital input synchronizer samples at the next system clock.
        // Commit a sample that was captured on the preceding clock before
        // observing the current pad level: otherwise a one-clock pulse that
        // returns low at this edge would overwrite the pending high sample.
        // An OUT changes the physical pad at the end of its instruction, so
        // the immediately following IN still sees the previous sample; a NOP
        // allows the new level to reach PINx. PWM/host pin state remains immediate.
        for(unsigned i=0; i<pin_sync_count(); ++i) {
            if(pin_sync_pending[i] && cpu.cycle_count >= pin_sync_due[i]) {
                pin_sync_sample[i] = pin_sync_target[i];
                pin_sync_pending[i] = false;
            }
            if(pin_targets[i] != pin_sync_target[i]) {
                pin_sync_target[i] = pin_targets[i];
                pin_sync_due[i] = cpu.cycle_count + 1;
                pin_sync_pending[i] = true;
            }
            cpu.data[pin_sync_reg(i)] = pin_sync_sample[i];
        }
        refresh_comparator();
        // Timer external-clock inputs, input-capture pins and the comparator
        // capture route have their own
        // alternate-function synchronizers. They sample the physical pad,
        // not PINx's CPU-visible sample, and have a 2.5-3.5 clkI/O-cycle path
        // (7766J §§10.3, 12.3, 14.5.1). Shift once per elapsed system clock so
        // a one-clock pulse survives even when the next guest instruction is
        // two cycles long.
        auto physical_level = [&](uint32_t pin_reg, uint8_t mask) -> uint8_t {
            const int index = pin_sync_index(pin_reg);
            return index >= 0 && (pin_targets[unsigned(index)] & mask) ? 1 : 0;
        };
        std::array<uint8_t,7> alt_targets{};
        if(cpu.is_2560()) {
            alt_targets = {
                physical_level(addr::PIND, 0x80), // T0 / PD7.
                physical_level(0x109, 0x04), // T5 / PL2.
                physical_level(0x109, 0x01), // ICP4 / PL0.
                physical_level(0x109, 0x02), // ICP5 / PL1.
                uint8_t((cpu.data[addr::ACSR] >> 5) & 1), // ACIC / ACO.
                physical_level(addr::PIND, 0x10), // ICP1 / PD4.
            };
        } else if(cpu.is_328p()) {
            alt_targets = {
                physical_level(addr::PIND, 0x10), // T0 / PD4.
                physical_level(addr::PIND, 0x20), // T1 / PD5.
                physical_level(addr::PINB, 0x01), // ICP1 / PB0.
                0,
                uint8_t((cpu.data[addr::ACSR] >> 5) & 1), // ACIC / ACO.
                0,
            };
        } else {
            alt_targets = {
                physical_level(addr::PIND, 0x80), // T0 / PD7.
                physical_level(addr::PIND, 0x40), // T1 / PD6.
                physical_level(addr::PIND, 0x10), // ICP1 / PD4.
                physical_level(addr::PINC, 0x80), // ICP3 / PC7.
                uint8_t((cpu.data[addr::ACSR] >> 5) & 1), // ACIC / ACO.
                0,
            };
        }
        if(cpu.is_32u4()) alt_targets[6] = physical_level(addr::PIND, 1);
        const bool alt_clock_running = timer328p_clk_io_running(cpu);
        advance_alt_sync();
        // clkI/O stops in ADC-noise-reduction and deeper sleep modes. Preserve
        // the synchronizer stages, but do not shift through sleep cycles. On
        // wake, rebase at the first live clock and resume sampling the current
        // physical level; this keeps pulses wholly inside sleep from becoming
        // stale timer/capture events.
        if(!alt_clock_running || !alt_sync_clock_running)
            alt_sync_last_cycle = cpu.cycle_count;
        alt_sync_clock_running = alt_clock_running;
        alt_sync_input = alt_targets;
        // DIDR disconnects the digital input buffer, not the physical sample,
        // output driver or analog comparator path. Mask the CPU-visible PINx
        // value after synchronization so enabling/disabling DIDR is immediate
        // and clearing DIDR restores the most recently synchronized level.
        if(cpu.is_2560()) {
            cpu.data[0x2f] &= uint8_t(~cpu.data[addr::DIDR0]);
            cpu.data[0x106] &= uint8_t(~cpu.data[addr::DIDR2]);
            cpu.data[addr::PINE] &= uint8_t(~((cpu.data[addr::DIDR1] & 3) << 2));
        } else if(cpu.is_328p()) {
            cpu.data[addr::PINC] &= uint8_t(~(cpu.data[addr::DIDR0] & 0x3f));
            cpu.data[addr::PIND] &= uint8_t(~((cpu.data[addr::DIDR1] & 3) << 6));
        } else {
            cpu.data[addr::PINF] &= uint8_t(~(cpu.data[addr::DIDR0] & 0xf3));
            const auto didr2 = cpu.data[addr::DIDR2];
            cpu.data[addr::PIND] &= uint8_t(~(((didr2 & 1) << 4) | ((didr2 & 6) << 5)));
            cpu.data[addr::PINB] &= uint8_t(~((didr2 & 0x38) << 1));
            if(cpu.data[addr::DIDR1] & 1) cpu.data[addr::PINE] &= uint8_t(~0x40);
        }
        auto pd = cpu.data[addr::PIND], pe = cpu.data[addr::PINE], pb = cpu.data[addr::PINB];
        const unsigned ss = spi_ss();
        if((cpu.data[addr::SPCR] & 0x50) == 0x50 &&
            !(cpu.data[addr::DDRB] & (cpu.is_328p() ? 4u : 1u)) &&
            inputs[ss] == 0 && !(cpu.data[addr::PRR0] & 4) &&
            (!cpu.sleep328p || cpu.sleep328p_mode == 0)) {
            // Both AVR chips have a hardware mode-fault input. Leonardo's
            // PB0/SS is internal to the RX LED circuit, not exposed by ICSP.
            ++cpu.jumperly_pad_epoch;
            cpu.data[addr::SPCR] &= ~0x10;
            cpu.data[addr::SPSR] |= 0x80;
            if(cpu.spi_busy) ++spi_master_abort_epoch;
            cpu.spi_busy = false;
            cpu.spi_slave_busy = false;
            cpu.spi_flag_cycle = UINT64_MAX;
            cpu.peripheral_queue.reschedule(UINT64_MAX, PQ_SPI);
            cpu.schedule_interrupt_check();
        }
        auto irq = [&](unsigned bit, unsigned mode, bool before, bool now) {
            if(mode == 0) {
                cpu.data[addr::EIFR] &= uint8_t(~(1u << bit));
                return;
            }
            if(cpu.sleep328p && cpu.sleep328p_mode != 0 &&
               (cpu.is_328p() || (cpu.is_2560() ? bit >= 4 : bit == 6)))
                return; // 32U4 INT3:0 retain asynchronous edge wake sensing.
            if((mode == 1 && before != now) ||
               (mode == 2 && before && !now) || (mode == 3 && !before && now))
                cpu.data[addr::EIFR] |= uint8_t(1u << bit);
        };
        auto pc = cpu.data[addr::PINC];
        if(cpu.is_2560()) {
            const auto pj = cpu.data[0x103], pk = cpu.data[0x106], pl = cpu.data[0x109];
            // PCINT8=PE0, PCINT9..15=PJ0..6, PCINT16..23=PK0..7.
            auto changed = uint8_t(((last_pine ^ pe) & 1) | ((last_pinj ^ pj) << 1));
            if((cpu.data[addr::PCICR] & 2) && (changed & cpu.data[addr::PCMSK1])) cpu.data[addr::PCIFR] |= 2;
            if((cpu.data[addr::PCICR] & 4) && ((last_pink ^ pk) & cpu.data[addr::PCMSK2])) cpu.data[addr::PCIFR] |= 4;
            last_pinj = pj; last_pink = pk; last_pinl = pl;
            for(unsigned n=0; n<4; ++n)
                irq(n, (cpu.data[addr::EICRA] >> (2*n)) & 3,
                    last_pind & (1u << n), pd & (1u << n));
            for(unsigned n=4; n<8; ++n)
                irq(n, (cpu.data[addr::EICRB] >> (2*(n-4))) & 3,
                    last_pine & (1u << n), pe & (1u << n));
        } else if(cpu.is_328p()) {
            for(unsigned n=0; n<2; ++n)
                irq(n, (cpu.data[addr::EICRA] >> (2*n)) & 3,
                    last_pind & (1u << (n+2)), pd & (1u << (n+2)));
            if((cpu.data[addr::PCICR] & 2) && ((last_pinc ^ pc) & cpu.data[addr::PCMSK1])) cpu.data[addr::PCIFR] |= 2;
            if((cpu.data[addr::PCICR] & 4) && ((last_pind ^ pd) & cpu.data[addr::PCMSK2])) cpu.data[addr::PCIFR] |= 4;
        } else {
            for(unsigned n=0; n<4; ++n)
                irq(n, (cpu.data[addr::EICRA] >> (2*n)) & 3,
                    last_pind & (1u << n), pd & (1u << n));
            irq(6, (cpu.data[addr::EICRB] >> 4) & 3, last_pine & 0x40, pe & 0x40);
        }
        if((cpu.is_32u4() || (cpu.data[addr::PCICR] & 1)) &&
            ((last_pinb ^ pb) & cpu.data[addr::PCMSK0])) cpu.data[addr::PCIFR] |= 1;
        last_pinb = pb; last_pinc = pc; last_pind = pd; last_pine = pe;
        // Three synchronizer stages and the four cycles of a capture's noise
        // canceler or of a Timer4 fault's fit into the settling time.
        inputs_settled = cpu.cycle_count - inputs_since_cycle >= INPUTS_SETTLE_CYCLES &&
            !pads_unsteady() &&
            std::none_of(pin_sync_pending.begin(), pin_sync_pending.end(),
                [](bool waiting) { return waiting; }) &&
            (!alt_sync_clock_running || (alt_sync_sample == alt_sync_input &&
                alt_sync_stage2 == alt_sync_input && alt_sync_stage1 == alt_sync_input));
        request_pin_interrupts();
    }
    std::array<uint8_t,70> outputs() const {
        std::array<uint8_t,70> v{};
        if(!cpu.is_32u4()) {
            for(unsigned i=0; i<pin_count(); ++i) v[i] = uint8_t(drive(i));
            return v;
        }
        unsigned i=0;
        for(auto p : ports) {
            v[i++] = cpu.data[p+1];
            v[i++] = cpu.data[p+2];
        }
        v[i] = cpu.data[addr::MCUCR] & 0x10;
        return v;
    }
    // What the host sees of the pads, worked out again only when something that
    // goes into it may have changed.
    struct PadView {
        std::array<uint8_t,70> outputs{};
        std::array<Pwm,15> pwms{};
        uint32_t spi_slave = 0;
        bool operator!=(PadView const& other) const {
            return outputs != other.outputs || pwms != other.pwms ||
                spi_slave != other.spi_slave;
        }
    };
    PadView view;
    uint32_t view_epoch = 0;
    bool view_ready = false;
    bool view_stale() const {
        return !view_ready || view_epoch != cpu.jumperly_pad_epoch || pads_unsteady();
    }
    PadView const& pad_view() {
        if(view_stale()) {
            view = {outputs(), pwms(), spi_slave_state()};
            view_epoch = cpu.jumperly_pad_epoch;
            view_ready = true;
        }
        return view;
    }
    uint16_t program_word(uint32_t address) const {
        const uint32_t at = (address & cpu.pc_mask()) * 2;
        return uint16_t(cpu.prog[at] | (cpu.prog[at + 1] << 8));
    }
    // `word` as the chip reads it from lines that have `before` on them.
    uint16_t read_lines(uint16_t word, uint16_t before) {
        const unsigned clkps = std::min<unsigned>(cpu.data[cpu.tiny().clkpr] & 15, 8);
        const double rising = late.rising[clkps], kept = late.kept[clkps];
        if(rising == 0 && kept == 0) return word;
        uint16_t read = word;
        for(uint16_t left = word; left != 0; left &= uint16_t(left - 1)) {
            const uint16_t line = uint16_t(left & -left);
            const double losses = (before & line) ? kept : rising;
            if(losses < late.wait) {
                late.wait -= losses;
                continue;
            }
            read &= uint16_t(~line);
            ++late.lost;
            if(losses < LateLines::CERTAIN) late.wait = late.draw();
        }
        if(read != word) {
            late.derailed = true;
            late.judge();
        }
        return read;
    }
    // What an instruction has just loaded from the SRAM loses its late lines on
    // the way: a register, or the return address. What the data bus had on it
    // before is not known and taken as 0.
    void read_loaded(avr_instr_t const& i) {
        uint8_t loaded = 0;
        switch(i.func) {
        case INSTR_RET:
        case INSTR_RETI:
            cpu.pc = read_lines(uint16_t(cpu.pc), 0);
            return;
        case INSTR_LDS:
            loaded = i.dst;
            break;
        case INSTR_LDD_Y:
        case INSTR_LDD_Z:
        case INSTR_LD_X:
        case INSTR_LD_Y:
        case INSTR_LD_Z:
        case INSTR_LD_X_INC:
        case INSTR_LD_Y_INC:
        case INSTR_LD_Z_INC:
        case INSTR_LD_X_DEC:
        case INSTR_LD_Y_DEC:
        case INSTR_LD_Z_DEC:
        case INSTR_POP:
            loaded = i.src;
            break;
        default:
            return;
        }
        if(cpu.just_read >= cpu.sram_start() && cpu.just_read < cpu.data_size())
            cpu.data[loaded] = uint8_t(read_lines(cpu.data[loaded], 0));
    }
    // One step of a chip that may read its memories wrong, or whose program has
    // gone wrong since the last reset. Without a lost line it is the plain step.
    // The arithmetic, the addresses, LPM and the registers hold much longer.
    void step_unsound() {
        if(!cpu.advance_peripherals()) return;
        if(!cpu.active) {
            cpu.advance_cycle(); // Asleep, or on the way to an interrupt.
            return;
        }
        const uint32_t pc = cpu.pc;
        const uint16_t first = program_word(pc), second = program_word(pc + 1);
        // A jump and an interrupt throw the word away that was fetched after the
        // last instruction.
        const uint16_t before = pc == late.next ? late.word : program_word(late.next);
        const uint16_t opcode = read_lines(first, before);
        avr_instr_t i = opcode == first ? cpu.decoded_prog[pc] : cpu.decode_words(opcode, second);
        const bool two_words = instr_is_two_words(i);
        if(two_words) {
            const uint16_t operand = read_lines(second, first);
            if(operand != second) i = cpu.decode_words(opcode, operand);
        }
        late.word = two_words ? second : first;
        late.fetched(pc, two_words, cpu.pc_mask());
        // What is no instruction, erased flash among it, runs as a NOP. In a
        // program that has been read right it is a fault of the firmware and
        // stops the core (AB_UNKNOWN_INSTR).
        if(i.func == INSTR_UNKNOWN && late.derailed) i.func = INSTR_NOP;
        const avr_instr_t stored = cpu.decoded_prog[pc];
        cpu.decoded_prog[pc] = i;
        cpu.advance_cycle();
        cpu.decoded_prog[pc] = stored;
        read_loaded(i);
    }
    uint32_t run_tiny(uint32_t budget) {
        if(!cpu.RSTDISBL() && inputs[5] == 0) return 0;
        if(!cpu.program_loaded || pending != NONE) return 0;
        const uint64_t start = oscillator_cycles;
        const auto before = outputs();
        const auto pwm_before = pwms();
        while(!halted && oscillator_cycles - start < budget) {
            watch_uses();
            if(startup_left != 0) {
                pass_startup(budget - (oscillator_cycles - start));
                continue;
            }
            refresh_tiny_inputs();
            refresh_tiny85_usi();
            refresh_tiny_comparator();
            const uint64_t previous = cpu.cycle_count;
            const uint32_t divider = cpu.clock_divider();
            if(late.unsound) step_unsound();
            else cpu.advance_cycle();
            const uint64_t elapsed = cpu.cycle_count - previous;
            oscillator_cycles += elapsed * divider;
            if(cpu.autobreaks.test(AB_UNKNOWN_INSTR) || cpu.autobreaks.test(AB_OOB_PC) ||
               (elapsed == 0 && pending == NONE)) {
                halted = true;
                break;
            }
            if(pending != NONE || !cpu.advance_peripherals()) break;
            refresh_tiny_inputs();
            refresh_tiny85_usi();
            refresh_tiny_comparator();
            if(before != outputs() || pwm_before != pwms()) break;
        }
        return uint32_t(oscillator_cycles - start);
    }
};
}

extern "C" {
Avr* avr_new() { return new Avr(); }
Avr* avr_new_device(uint32_t device) {
    if(device > uint32_t(avr_device_t::attiny85)) return nullptr;
    return new Avr(static_cast<avr_device_t>(device));
}
void avr_delete(Avr* a) { delete a; }
int avr_load(Avr* a, const uint8_t* data, uint32_t len) {
    if(len != a->cpu.program_size()) return 0;
    std::memcpy(a->cpu.prog.data(),data,len);
    a->cpu.last_addr = len;
    a->cpu.decode();
    a->cpu.program_loaded = true;
    a->cpu.soft_reset(true);
    a->cpu.data[addr::MCUSR] |= reg::bit::MCUSR::PORF;
    a->reset_ports();
    a->begin_startup(true);
    // The attached SRAM shares the board supply: a new image is a power-on.
    std::fill(a->xmem_sram.begin(), a->xmem_sram.end(), uint8_t(0));
    return 1;
}
// `cause`: the flags of MCUSR the reset sets - PORF (1) a power-on, which loses
// the SRAM, EXTRF (2) the RESET pin, BORF (4) a brown-out, which keeps it. A
// RESET still low when the supply came up adds its flag to that of the
// power-on. 0 is the RESET pin.
void avr_reset(Avr* a, uint32_t cause) {
    const uint8_t flags = uint8_t(cause) & (reg::bit::MCUSR::PORF |
        reg::bit::MCUSR::EXTRF | reg::bit::MCUSR::BORF);
    const bool power_on = (flags & reg::bit::MCUSR::PORF) != 0;
    a->cpu.soft_reset(power_on);
    a->cpu.data[addr::MCUSR] |= flags != 0 ? flags : reg::bit::MCUSR::EXTRF;
    a->reset_ports();
    a->begin_startup(power_on);
    // External SRAM is powered from the board 5 V rail: it keeps its contents
    // over a warm reset and is cleared like internal SRAM after power loss.
    if(power_on) std::fill(a->xmem_sram.begin(), a->xmem_sram.end(), uint8_t(0));
}
// Whether the chip waits its start-up time after a reset, as it does on a board
// (Avr::startup_cycles). Off at first: the program then starts with the first
// cycle, which a test that counts cycles wants. Set it before avr_load.
void avr_startup_delay(Avr* a, uint32_t on) {
    a->startup_delay = on != 0;
    if(!a->startup_delay) a->startup_left = 0;
}
// Whether the chip still waits that time: its program has not started and
// reads no pin.
uint32_t avr_in_startup(Avr* a) { return a->startup_left != 0; }
// Whether the chip of a board with a bootloader (BOOTRST programmed) is in its
// boot section: the bootloader runs, or will at the end of the start-up time.
uint32_t avr_in_boot_section(Avr* a) {
    return a->cpu.BOOTRST() && a->cpu.pc >= a->cpu.bootloader_address();
}
void avr_usb_vbus(Avr* a, uint32_t connected, uint32_t signal_transition) {
    if(!a->cpu.is_32u4()) return;
    a->cpu.set_usb_vbus(connected != 0, signal_transition != 0);
    if(!connected) {
        a->usb_rx.clear();
        a->cpu.serial_bytes.clear();
        a->serial_pos = 0;
    }
}
// Optional transaction-level SRAM device; default is physically unpopulated.
uint32_t avr_xmem_sram(Avr* a, uint32_t size) {
    if(!a->cpu.is_2560() || size > 65536 || (size && (size & (size - 1)))) return 0;
    a->xmem_sram.assign(size, 0);
    return 1;
}
void avr_usb_suspend(Avr* a, uint32_t suspended) {
    if(a->cpu.is_32u4()) a->cpu.set_usb_suspend(suspended != 0);
}
int avr_usb_host_read(Avr* a, uint32_t endpoint, uint8_t* bytes, uint32_t capacity) {
    if(!a->cpu.is_32u4() || endpoint >= 7 || capacity > 512) return -1;
    return a->cpu.usb_host_read(uint8_t(endpoint), bytes, uint16_t(capacity));
}
uint32_t avr_usb_host_write(Avr* a, uint32_t endpoint, uint8_t const* bytes, uint32_t length) {
    if(!a->cpu.is_32u4() || endpoint >= 7 || length > 512) return 0;
    return a->cpu.usb_host_write(uint8_t(endpoint), bytes, uint16_t(length)) ? 1u : 0u;
}
// A supply too low for the clock, on a tiny chip: at the CLKPS setting `clkps` (0
// to 8) a line of the flash or the SRAM that has to rise to 1 is lost, and reads
// 0, `rising` times on the average for one line and one read, one that was up in
// the word before `kept` times (Avr::LateLines). The host, which knows the
// supply, tells it anew when that changes; a new chip loses none. 0 for an
// ATmega and for a reserved setting.
uint32_t avr_late_lines(Avr* a, uint32_t clkps, double rising, double kept) {
    if(!a->cpu.is_tiny() || clkps >= a->late.rising.size()) return 0;
    const auto rate = [](double losses) {
        return losses > 0 ? std::min(losses, Avr::LateLines::CERTAIN) : 0.0;
    };
    a->late.rising[clkps] = rate(rising);
    a->late.kept[clkps] = rate(kept);
    const auto some = [](double losses) { return losses != 0; };
    const bool possible = std::any_of(a->late.rising.begin(), a->late.rising.end(), some) ||
        std::any_of(a->late.kept.begin(), a->late.kept.end(), some);
    if(possible && !a->late.unsound) {
        // The plain step keeps no account of the lines: the last instruction
        // tells what is on them.
        const uint32_t ran = a->cpu.executing_instr_pc & a->cpu.pc_mask();
        a->late.fetched(ran, instr_is_two_words(a->cpu.decoded_prog[ran]), a->cpu.pc_mask());
        a->late.word = a->program_word(a->late.next - 1);
    }
    a->late.possible = possible;
    a->late.judge();
    return 1;
}
// Whether a line has been lost since the last reset: the program has gone wrong,
// whatever the supply does now.
uint32_t avr_derailed(Avr* a) { return a->late.derailed; }
// How many lines the chip has lost since it was made.
double avr_lines_lost(Avr* a) { return double(a->late.lost); }
// Where the chances of this chip begin (0 in a new one): the same seed, the same
// run. A reset leaves them where they are.
void avr_seed(Avr* a, uint32_t seed) { a->late.seed(seed); }
double avr_cycles(Avr* a) { return double(a->oscillator_cycles); }
// How many of these cycles the chip has spent at `use` (Avr::Use) since it was
// made.
double avr_use_cycles(Avr* a, uint32_t use) {
    if(use >= Avr::USES) return 0;
    a->settle_uses();
    return double(a->use_cycles[use]);
}
double avr_instructions(Avr* a) { return double(a->cpu.jumperly_instructions); }
uint32_t avr_program_size(Avr* a) { return uint32_t(a->cpu.program_size()); }
uint32_t avr_data_size(Avr* a) { return uint32_t(a->cpu.data_size()); }
uint32_t avr_eeprom_size(Avr* a) { return uint32_t(a->cpu.eeprom_size()); }
// The EEPROM as the host keeps it between runs (the chip's EEPROM keeps its
// contents without power; a bootloader or an ISP upload with EESAVE leaves it).
// avr_eeprom_read copies the chip's whole EEPROM into `out` and returns its
// size, 0 when `capacity` is smaller. avr_eeprom_write takes a whole EEPROM
// image of exactly the chip's size (0 otherwise) and clears the changed flag;
// a write the guest started and has not finished goes on over it. A byte the
// guest programs sets the flag; avr_eeprom_take_changed returns it and clears
// it.
uint32_t avr_eeprom_read(Avr* a, uint8_t* out, uint32_t capacity) {
    uint32_t size = uint32_t(a->cpu.eeprom_size());
    if(capacity < size) return 0;
    std::memcpy(out, a->cpu.eeprom.data(), size);
    return size;
}
uint32_t avr_eeprom_write(Avr* a, uint8_t const* data, uint32_t len) {
    if(len != uint32_t(a->cpu.eeprom_size())) return 0;
    std::memcpy(a->cpu.eeprom.data(), data, len);
    a->cpu.eeprom_dirty = false;
    return 1;
}
uint32_t avr_eeprom_take_changed(Avr* a) {
    bool changed = a->cpu.eeprom_dirty;
    a->cpu.eeprom_dirty = false;
    return changed ? 1u : 0u;
}
// avr_eeprom_finish_write completes a byte the guest started to program and
// the chip has not finished yet (an ATmega write takes 1.8 or 3.4 ms), as its
// self-timed programming does: the host calls it when a run ends, so a Reset
// or a Stop right after EEPROM.write() keeps the byte. It sets the changed
// flag and returns 1 when it completed a write, 0 without one.
uint32_t avr_eeprom_finish_write(Avr* a) { return a->finish_eeprom_write() ? 1u : 0u; }
uint32_t avr_fuse_low(Avr* a) { return a->cpu.fuse_lo; }
// The ATtiny85's low fuse as ATTinyCore 1.5.2's "Burn Bootloader" programs it
// for its clock menu (boards.txt:345-352, 377-380): 0x62 the factory 1 MHz
// (the 8 MHz RC oscillator with CKDIV8), 0xE2 8 MHz (the RC oscillator
// undivided), 0xF1 16 MHz (the PLL clock, CKSEL = 0001; 2586Q 6.2.2, Table
// 6-4, p. 26). Fuses are programmed while no firmware runs: only before
// avr_load, and the chip comes up with them as after a power-on. 0 for any
// other value, another chip or a loaded program.
int avr_set_fuse_low(Avr* a, uint32_t value) {
    if(!a->cpu.is_tiny85() || a->cpu.program_loaded) return 0;
    if(value != 0x62 && value != 0xe2 && value != 0xf1) return 0;
    a->cpu.fuse_lo = uint8_t(value);
    a->cpu.soft_reset(true);
    a->reset_ports();
    return 1;
}
uint32_t avr_fuse_high(Avr* a) { return a->cpu.fuse_hi; }
// The high fuse of an ATmega on a board with a bootloader: BOOTRST and
// BOOTSZ1:0 (bits 2:0, 7766J Table 28-4; the same in the ATmega328P and the
// ATmega2560) select where the chip starts after a reset. 0 for another bit, a
// tiny chip or a loaded program (avr_set_fuse_low).
int avr_set_fuse_high(Avr* a, uint32_t value) {
    if(a->cpu.is_tiny() || a->cpu.program_loaded) return 0;
    if((value ^ a->cpu.fuse_hi) & ~uint32_t(7)) return 0;
    a->cpu.fuse_hi = uint8_t(value);
    a->cpu.soft_reset(true);
    a->reset_ports();
    return 1;
}
uint32_t avr_signature_byte(Avr* a, uint32_t index) {
    return index < 3 ? a->cpu.signature_byte(uint8_t(index)) : 0;
}
uint32_t avr_clock_divider(Avr* a) { return a->cpu.clock_divider(); }
uint32_t avr_clock_hz(Avr* a) {
    return a->cpu.source_clock_hz() / a->cpu.clock_divider();
}
uint32_t avr_data_address_valid(Avr* a, uint32_t address) {
    return address <= 0xffff && a->cpu.data_address_valid(uint16_t(address)) ? 1u : 0u;
}
uint32_t avr_data_read(Avr* a, uint32_t address) {
    return address <= 0xffff ? a->cpu.ld(uint16_t(address)) : 0;
}
uint32_t avr_gpio_state(Avr* a, uint32_t gpio) { return a->drive(gpio); }
uint32_t avr_board_led_level(Avr* a, uint32_t led) { return a->board_led_level(led); }
double avr_pwm_freq(Avr* a, uint32_t gpio) { return a->pwm(gpio).frequency; }
double avr_pwm_duty(Avr* a, uint32_t gpio) { return a->pwm(gpio).duty; }
void avr_gpio_input(Avr* a, uint32_t gpio, uint32_t level) {
    if(gpio < a->pin_count() && level <= 2) {
        const uint8_t previous = a->inputs[gpio];
        a->inputs[gpio] = uint8_t(level);
        if(previous != level) ++a->cpu.jumperly_pad_epoch;
        if(a->cpu.is_tiny()) {
            if(gpio == 5 && !a->cpu.RSTDISBL() && level == 0 && previous != 0) {
                a->cpu.data[a->cpu.tiny().mcusr] |= reg::bit::MCUSR::EXTRF;
                a->cpu.soft_reset(false);
            }
            a->refresh_tiny_inputs();
            return;
        }
        if(gpio == a->spi_ss() && level != 0)
            a->cpu.spi_slave_busy = false;
    }
}
uint32_t avr_spi_slave_state(Avr* a) { return a->spi_slave_state(); }
int32_t avr_spi_slave_begin(Avr* a, uint32_t byte) { return a->spi_slave_begin(uint8_t(byte)); }
void avr_spi_slave_complete(Avr* a) { a->spi_slave_complete(); }
void avr_spi_slave_cancel(Avr* a) { a->cpu.spi_slave_busy = false; }
uint32_t avr_spi_master_abort_epoch(Avr* a) { return a->spi_master_abort_epoch; }
uint32_t avr_reset_count(Avr* a) { return a->reset_count; }
uint32_t avr_twi_slave_claims(Avr* a, uint32_t address, uint32_t read) {
    auto& c = a->cpu;
    if(c.is_tiny()) return 0;
    // TWI address match is an asynchronous wake source in all 328P sleep modes.
    // Leave the vector-48 wake filtering to check_328p_interrupts().
    if(!c.program_loaded || address > 0x7f || (address == 0 && read)) return 0;
    if(c.twi_mode == c.TWI_MODE_MASTER_RX || c.twi_mode == c.TWI_MODE_MASTER_TX) return 0;
    return c.twi_slave_can_address(uint8_t(address), address == 0) ? 1u : 0u;
}
uint32_t avr_twi_slave_ready(Avr* a) { return !a->cpu.is_tiny() && a->cpu.twi_slave_ready() ? 1u : 0u; }
uint32_t avr_twi_slave_address(Avr* a, uint32_t address, uint32_t read) {
    if(a->cpu.is_tiny()) return 0;
    ++a->cpu.jumperly_pad_epoch;
    return a->cpu.twi_slave_address(uint8_t(address), read != 0, address == 0) ? 1u : 0u;
}
uint32_t avr_twi_slave_write(Avr* a, uint32_t byte) {
    if(a->cpu.is_tiny()) return 0;
    if(!(a->cpu.data[addr::TWCR] & 4) || (a->cpu.data[addr::PRR0] & 0x80)) return 0;
    ++a->cpu.jumperly_pad_epoch;
    return a->cpu.twi_slave_write(uint8_t(byte)) ? 1u : 0u;
}
uint32_t avr_twi_slave_read(Avr* a, uint32_t master_ack) {
    if(a->cpu.is_tiny()) return 0;
    ++a->cpu.jumperly_pad_epoch;
    return a->cpu.twi_slave_read(master_ack != 0);
}
void avr_twi_slave_stop(Avr* a) {
    if(a->cpu.is_tiny()) return;
    ++a->cpu.jumperly_pad_epoch;
    a->cpu.twi_slave_stop();
}
uint32_t avr_twi_host_detach(Avr* a) { return !a->cpu.is_tiny() && a->detach_twi_host() ? 1u : 0u; }
uint32_t avr_twi_host_pending(Avr* a) { return !a->cpu.is_tiny() && a->twi_host_valid() ? 1u : 0u; }
uint32_t avr_twi_host_complete(Avr* a, uint32_t value) {
    if(a->cpu.is_tiny()) return 0;
    return a->complete_twi_host(value) ? 1u : 0u;
}
void avr_twi_host_abort(Avr* a) {
    if(a->cpu.is_tiny()) return;
    a->twi_host_detached = false;
    a->cpu.jumperly_twi_host_detached = false;
}
void avr_analog_input(Avr* a, uint32_t channel, int32_t millivolts) {
    if(channel >= (a->cpu.is_tiny() ? 6u : a->analog_mv.size())) return;
    const int32_t level = std::clamp(millivolts, -1, 20000);
    if(a->analog_mv[channel] != level) ++a->cpu.jumperly_pad_epoch;
    a->analog_mv[channel] = level;
}
int avr_uart_take(Avr* a, uint32_t port) {
    if(a->has_uart(port)) {
        auto& q = a->uarts[port].uart_tx;
        if(q.empty()) return -1;
        int v = q.front();
        q.pop_front();
        return v;
    }
    if(port != 3 || !a->cpu.is_32u4()) return -1;
    auto& bytes = a->cpu.serial_bytes;
    if(a->serial_pos < bytes.size()) return bytes[a->serial_pos++];
    bytes.clear(); a->serial_pos = 0;
    return -1;
}
void avr_uart_write(Avr* a, uint32_t port, uint32_t byte) {
    if(port == 3 && a->cpu.is_32u4()) {
        if(a->cpu.usb.bus_state == USB_BUS_CONNECTED && a->cpu.usb.host.attached &&
            a->cpu.data[addr::USBCON] & reg::bit::USBCON::USBE &&
            !(a->cpu.data[addr::UDCON] & reg::bit::UDCON::DETACH))
            a->usb_rx.push_back(uint8_t(byte));
        return;
    }
    if(!a->has_uart(port) || a->uart_clock_gated(port)) return;
    if(a->cpu.data[a->uart_base(port) + 1] & 0x10) {
        auto& q = a->uarts[port].uart_rx;
        if(q.size() < 1024) q.push_back(uint16_t(byte & 0x1ff));
        else a->cpu.data[a->uart_base(port)] |= 0x08;
    }
}
uint32_t avr_uart_baud_port(Avr* a, uint32_t port) {
    if(!a->has_uart(port) || a->uart_clock_gated(port)) return 0;
    return (a->cpu.data[a->uart_base(port) + 1] & 0x18) ?
        16000000u / a->cpu.clock_divider() / a->baud_divisor(port) : 0;
}
uint32_t avr_uart_baud(Avr* a) {
    return avr_uart_baud_port(a, a->uart_port());
}
uint32_t avr_run(Avr* a, uint32_t budget) {
    auto& c = a->cpu;
    if(c.is_tiny()) return a->run_tiny(budget);
    auto start = a->oscillator_cycles;
    if(!c.program_loaded || a->pending != Avr::NONE) return 0;
    const Avr::PadView before = a->pad_view();
    auto spi_abort_before = a->spi_master_abort_epoch;
    while(!a->halted && a->oscillator_cycles-start < budget) {
        a->watch_uses();
        if(a->startup_left != 0) {
            a->pass_startup(budget - (a->oscillator_cycles - start));
            continue;
        }
        for(unsigned port=0; port<4; ++port) if(a->has_uart(port)) a->service_uart(port);
        if(c.is_32u4()) a->service_usb();
        a->refresh_inputs();
        auto previous = c.cycle_count;
        auto divider = c.clock_divider();
        auto spi = c.spi_transmit_zero_cycle;
        bool spi_was_busy = c.spi_busy;
        c.advance_cycle();
        a->advance_alt_sync();
        a->oscillator_cycles += (c.cycle_count - previous) * divider;
        // The 32U4 fast-SPI RX deadline is one cycle before its retained
        // transmit-zero boundary. Completing normally there is NOT a
        // cancellation; only a stop before spi_done_cycle aborts the peer.
        if(spi_was_busy && !c.spi_busy && c.cycle_count < c.spi_done_cycle)
            ++a->spi_master_abort_epoch;
        // Return at the guest instruction boundary before a new peripheral
        // request can be issued. JS cancels the stale old token first.
        if(a->twi_host_detached && !a->twi_host_valid()) break;
        if(a->pending == Avr::NONE && c.spi_busy && spi != c.spi_transmit_zero_cycle) {
            // The master itself completes on its existing peripheral deadline;
            // the circuit uses the remaining oscillator cycles to finish the slave.
            // End at the actual shift/RX deadline. On fast ATmega32U4 this
            // precedes the retained FX zero-byte boundary by one CPU cycle.
            auto remaining = c.spi_done_cycle > c.cycle_count
                ? (c.spi_done_cycle - c.cycle_count) * divider : 0;
            a->request(Avr::SPI, c.spi_data_byte, uint32_t(remaining));
        }
        if(a->pending == Avr::NONE && a->i2c_active &&
            (!(c.data[addr::TWCR] & 4) || (c.data[addr::PRR0] & 0x80))) {
            a->i2c_active = false;
            a->request(Avr::RESET);
        }
        c.sound_buffer.clear();
        if(c.autobreaks.test(AB_UNKNOWN_INSTR) || c.autobreaks.test(AB_OOB_PC) ||
           (c.cycle_count == previous && a->pending == Avr::NONE)) {
            a->halted = true;
            break;
        }
        // Discover transactions even at the last instruction of the budget. The
        // engine can then stop other MCUs at this time, rather than discovering a
        // zero-progress request at the start of the next slice.
        if(!c.advance_peripherals()) break;
        if((a->view_stale() && a->pad_view() != before) ||
            spi_abort_before != a->spi_master_abort_epoch ||
            c.serial_bytes.size() > a->serial_pos || a->uart_output_pending()) break;
    }
    return uint32_t(a->oscillator_cycles-start);
}
uint32_t avr_bus_kind(Avr* a) { return a->pending; }
uint32_t avr_bus_arg0(Avr* a) { return a->arg0; }
uint32_t avr_bus_arg1(Avr* a) { return a->arg1; }
void avr_bus_complete(Avr* a, uint32_t value) { a->complete(value); }
int avr_halted(Avr* a) { return a->halted; }
}
