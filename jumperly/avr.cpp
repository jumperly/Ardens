#include "absim_atmega32u4.hpp"
#include <cstdlib>
#include <cstring>
#include <deque>

namespace {
using namespace absim;
namespace addr = reg::addr;
struct Pin { uint8_t reg, bit; };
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
// Arduino standard/eightanaloginputs numbering. ADC6/7 have no digital pads.
constexpr Pin pins328p[] = {
    {addr::PIND,0},{addr::PIND,1},{addr::PIND,2},{addr::PIND,3},
    {addr::PIND,4},{addr::PIND,5},{addr::PIND,6},{addr::PIND,7},
    {addr::PINB,0},{addr::PINB,1},{addr::PINB,2},{addr::PINB,3},
    {addr::PINB,4},{addr::PINB,5},{addr::PINC,0},{addr::PINC,1},
    {addr::PINC,2},{addr::PINC,3},{addr::PINC,4},{addr::PINC,5},
};
struct Avr {
    enum Bus : uint32_t { NONE, I2C, SPI, ADC, RESET };
    atmega32u4_t cpu{};
    std::array<uint8_t,31> inputs{};
    uint8_t last_pinb = 0, last_pinc = 0, last_pind = 0, last_pine = 0;
    size_t serial_pos = 0;
    std::deque<uint8_t> uart_tx, uart_rx, usb_rx;
    uint64_t tx_done = 0;
    int tx_shift = -1;
    int tx_buffer = -1;
    bool halted = false;
    Bus pending = NONE, ready = NONE;
    uint32_t arg0 = 0, arg1 = 0, result = 0;
    bool i2c_active = false;
    explicit Avr(avr_device_t device = avr_device_t::atmega32u4) {
        cpu.device = device;
        inputs.fill(2);
        cpu.fuse_lo = 0xff;
        cpu.fuse_hi = cpu.is_328p() ? 0xdf : 0xd9; // Direct application reset.
        cpu.fuse_ext = cpu.is_328p() ? 0xfd : 0xcb;
        cpu.prog.fill(0xff);
        cpu.reset();
        cpu.jumperly_owner = this;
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
            static_cast<Avr*>(c.jumperly_owner)->reset_ports(true);
        };
        reset_ports();
    }
    unsigned uart_port() const { return cpu.is_328p() ? 0 : 1; }
    unsigned pin_count() const { return cpu.is_328p() ? std::size(pins328p) : std::size(pins); }
    Pin pin(unsigned gpio) const {
        if(gpio >= pin_count()) return {};
        return cpu.is_328p() ? pins328p[gpio] : pins[gpio];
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
    bool gate(pqueue_type type) {
        // A request is issued before the peripheral event is popped or mutates registers.
        // Once answered, the same event runs once; no guest instruction is replayed.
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
        } else if(type == PQ_ADC && cpu.adc_busy && ready != ADC) {
            uint32_t prescaler = std::max(2u, 1u << (cpu.data[addr::ADCSRA] & 7));
            uint32_t elapsed = uint32_t(cpu.cycle_count - cpu.adc_prev_cycle);
            uint32_t ticks = (cpu.adc_prescaler_cycle + elapsed) / prescaler;
            if(cpu.adc_cycle + ticks >= 13) {
                uint32_t mux = cpu.adc_mux();
                request(ADC, mux, cpu.data[addr::ADMUX] >> 6);
            }
        }
        return pending == NONE;
    }
    void complete(uint32_t value) {
        Bus kind = pending;
        if(kind == NONE) return;
        pending = NONE;
        cpu.jumperly_blocked = false;
        if(kind == I2C || kind == ADC) {
            ready = kind;
            result = value;
            if(kind == I2C) {
                if(arg0 == 0) i2c_active = true;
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
    void reset_ports(bool notify_host = false) {
        bool stop_i2c = i2c_active && notify_host;
        i2c_active = false;
        pending = ready = NONE;
        cpu.jumperly_blocked = false;
        cpu.data[addr::PORTB] = cpu.data[addr::PORTD] = 0;
        cpu.data[addr::SPL] = 0xff;
        cpu.data[addr::SPH] = cpu.is_328p() ? 0x08 : 0x0a;
        cpu.ld_handlers[addr::PIND] = nullptr;
        cpu.serial_bytes.clear();
        uart_tx.clear(); uart_rx.clear(); usb_rx.clear();
        tx_shift = tx_buffer = -1;
        tx_done = 0;
        cpu.data[cpu.uart_base()] = 0x20;
        cpu.data[cpu.uart_base() + 2] = 0x06;
        last_pinb = last_pinc = last_pind = last_pine = 0;
        cpu.st_handlers[addr::EIFR] = cpu.st_handlers[addr::PCIFR] =
            [](atmega32u4_t& c,uint16_t p,uint8_t v) { c.data[p] &= ~v; };
        cpu.st_handlers[cpu.uart_base()] = [](atmega32u4_t& c,uint16_t p,uint8_t v) {
            c.data[p] = (c.data[p] & 0xfc & ~(v & 0x40)) | (v & 3);
        };
        cpu.st_handlers[cpu.uart_base() + 1] = [](atmega32u4_t& c,uint16_t p,uint8_t v) {
            c.data[p] = v;
            if(!(v & 0x10)) {
                static_cast<Avr*>(c.jumperly_owner)->uart_rx.clear();
                c.data[c.uart_base()] &= ~0x98;
            }
            c.schedule_interrupt_check();
        };
        cpu.st_handlers[cpu.uart_base() + 6] = [](atmega32u4_t& c,uint16_t p,uint8_t v) {
            auto& a = *static_cast<Avr*>(c.jumperly_owner);
            if(!(c.data[c.uart_base() + 1] & 8)) return;
            c.data[c.uart_base()] &= ~0x60;
            a.tx_buffer = v;
            a.service_uart();
        };
        cpu.ld_handlers[cpu.uart_base() + 6] = [](atmega32u4_t& c,uint16_t p) {
            uint8_t v = c.data[p];
            c.data[c.uart_base()] &= ~0x98;
            return v;
        };
        serial_pos = 0;
        halted = false;
        if(stop_i2c) request(RESET);
    }
    uint32_t baud_divisor() const {
        return (cpu.data[cpu.uart_base()] & 2 ? 8 : 16) *
            (1 + cpu.data[cpu.uart_base() + 4] + ((cpu.data[cpu.uart_base() + 5] & 15) << 8));
    }
    void service_uart() {
        auto& status = cpu.data[cpu.uart_base()];
        bool changed = false;
        if(tx_shift >= 0 && cpu.cycle_count >= tx_done) {
            uart_tx.push_back(uint8_t(tx_shift));
            tx_shift = -1;
            changed = true;
        }
        if(tx_shift < 0 && tx_buffer >= 0) {
            tx_shift = tx_buffer;
            tx_buffer = -1;
            tx_done = cpu.cycle_count + baud_divisor() * 10; // 8N1
            status |= 0x20;
            changed = true;
        } else if(tx_shift < 0 && changed) status |= 0x40;
        if(!uart_rx.empty() && (cpu.data[cpu.uart_base() + 1] & 0x10) && !(status & 0x80)) {
            cpu.data[cpu.uart_base() + 6] = uart_rx.front();
            uart_rx.pop_front();
            status |= 0x80;
            changed = true;
        }
        if(changed) cpu.schedule_interrupt_check();
    }
    void service_usb() {
        if(usb_rx.empty() || !cpu.usb.host.control_line_state_set) return;
        auto& ep = cpu.usb.endpoints[2];
        if(!usb_ep_configured(ep) || usb_ep_in(ep) || usb_ep_type(ep) != USB_EPTYPE_BULK) return;
        auto& bank = usb_current_bank(ep);
        if(bank.ready) return;
        while(!usb_rx.empty() && bank.length < ep.size && bank.length < bank.data.size()) {
            bank.data[bank.length++] = usb_rx.front();
            usb_rx.pop_front();
        }
        bank.ready = true;
        bank.offset = 0;
        ep.ueintx |= reg::bit::UEINTX::RXOUTI | reg::bit::UEINTX::FIFOCON;
        usb_update_endpoint_interrupts(cpu);
    }
    uint32_t drive(unsigned gpio) const {
        auto p = pin(gpio);
        if(!p.reg) return 0;
        auto mask = 1u << p.bit;
        bool high = cpu.data[p.reg+2] & mask;
        if(cpu.data[p.reg+1] & mask) {
            // Non-PWM output-compare modes use the timer output latch, not PORT.
            if(cpu.is_328p()) {
                auto compare = compare_output(gpio);
                if(compare >= 0) high = compare != 0;
            }
            return high ? 2 : 1;
        }
        return high && !(cpu.data[addr::MCUCR] & 0x10) ? 3 : 0;
    }
    int compare_output(unsigned gpio) const {
        unsigned control = 0, shift = 0;
        bool level = false, pwmMode = false, powered = true;
        if(gpio == 5 || gpio == 6) {
            control = addr::TCCR0A; shift = gpio == 6 ? 6 : 4;
            auto& t = cpu.timer0;
            level = gpio == 6 ? t.ocA : t.ocB;
            pwmMode = t.phase_correct || t.fast_pwm;
            powered = !(cpu.data[addr::PRR0] & 0x20);
        } else if(gpio == 9 || gpio == 10) {
            control = addr::TCCR1A; shift = gpio == 9 ? 6 : 4;
            auto& t = cpu.timer1;
            level = gpio == 9 ? t.ocA : t.ocB;
            pwmMode = t.phase_correct || t.fast_pwm;
            powered = !(cpu.data[addr::PRR0] & 8);
        } else if(gpio == 3 || gpio == 11) {
            control = addr::TCCR2A; shift = gpio == 11 ? 6 : 4;
            auto& t = cpu.timer2;
            level = gpio == 11 ? t.ocA : t.ocB;
            pwmMode = t.phase_correct || t.fast_pwm;
            powered = !(cpu.data[addr::PRR0] & 0x40);
        } else return -1;
        return powered && !pwmMode && ((cpu.data[control] >> shift) & 3) ? int(level) : -1;
    }
    Pwm pwm(unsigned gpio) const {
        if(drive(gpio) == 0 || drive(gpio) == 3) return {};
        uint32_t divider = 0, top = 0, compare = 0, com = 0;
        bool phase = false, fast = false;
        double clock = 16000000;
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
            if(cpu.pll_num12) clock *= cpu.pll_num12 / 12.0;
        }
        // Fast PWM mode 7 (OCRnA as TOP): OCnA may toggle at each
        // compare match. Its output period is twice the timer period.
        if(cpu.is_328p() && divider && com == 1 && fast &&
           ((gpio == 6 && (cpu.data[addr::TCCR0A] & 3) == 3 && (cpu.data[addr::TCCR0B] & 8)) ||
            (gpio == 11 && (cpu.data[addr::TCCR2A] & 3) == 3 && (cpu.data[addr::TCCR2B] & 8))))
            return {clock / (2.0 * divider * (top + 1.0)), 0.5};
        if(!divider || !top || com < 2 || (!fast && !phase)) return {};
        double period = phase ? 2.0 * top : top + 1.0;
        double duty = phase ? double(compare) / top : (compare + 1.0) / (top + 1.0);
        duty = std::min(duty, 1.0);
        return {clock / (divider * period), com == 3 ? 1 - duty : duty};
    }
    std::array<Pwm,7> pwms() const {
        return {pwm(3),pwm(5),pwm(6),pwm(9),pwm(10),pwm(11),pwm(13)};
    }
    void refresh_inputs() {
        for(auto p : ports) cpu.data[p] = 0;
        for(unsigned gpio=0; gpio<pin_count(); ++gpio) {
            auto p = pin(gpio);
            if(!p.reg) continue;
            auto d = drive(gpio);
            if(d == 2 || (d != 1 && (inputs[gpio] == 1 || (inputs[gpio] == 2 && d == 3))))
                cpu.data[p.reg] |= uint8_t(1u << p.bit);
        }
        auto pd = cpu.data[addr::PIND], pe = cpu.data[addr::PINE], pb = cpu.data[addr::PINB];
        auto irq = [&](unsigned bit, unsigned mode, bool before, bool now) {
            if(mode == 0) {
                cpu.data[addr::EIFR] &= uint8_t(~(1u << bit));
                return;
            }
            if((mode == 1 && before != now) ||
               (mode == 2 && before && !now) || (mode == 3 && !before && now))
                cpu.data[addr::EIFR] |= uint8_t(1u << bit);
        };
        auto pc = cpu.data[addr::PINC];
        if(cpu.is_328p()) {
            for(unsigned n=0; n<2; ++n)
                irq(n, (cpu.data[addr::EICRA] >> (2*n)) & 3,
                    last_pind & (1u << (n+2)), pd & (1u << (n+2)));
            if((last_pinc ^ pc) & cpu.data[addr::PCMSK1]) cpu.data[addr::PCIFR] |= 2;
            if((last_pind ^ pd) & cpu.data[addr::PCMSK2]) cpu.data[addr::PCIFR] |= 4;
        } else {
            for(unsigned n=0; n<4; ++n)
                irq(n, (cpu.data[addr::EICRA] >> (2*n)) & 3,
                    last_pind & (1u << n), pd & (1u << n));
            irq(6, (cpu.data[addr::EICRB] >> 4) & 3, last_pine & 0x40, pe & 0x40);
        }
        if((last_pinb ^ pb) & cpu.data[addr::PCMSK0]) cpu.data[addr::PCIFR] |= 1;
        last_pinb = pb; last_pinc = pc; last_pind = pd; last_pine = pe;
        if((cpu.data[addr::SREG] & 0x80) &&
           (cpu.data[addr::EIMSK] ||
            (cpu.data[addr::PCIFR] & cpu.data[addr::PCICR])))
            cpu.schedule_interrupt_check();
    }
    std::array<uint8_t,31> outputs() const {
        std::array<uint8_t,31> v{};
        if(cpu.is_328p()) {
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
};
}

extern "C" {
Avr* avr_new() { return new Avr(); }
Avr* avr_new_device(uint32_t device) {
    if(device > uint32_t(avr_device_t::atmega328p)) return nullptr;
    return new Avr(static_cast<avr_device_t>(device));
}
void avr_delete(Avr* a) { delete a; }
int avr_load(Avr* a, const uint8_t* data, uint32_t len) {
    if(len != a->cpu.prog.size()) return 0;
    std::memcpy(a->cpu.prog.data(),data,len);
    a->cpu.last_addr = uint16_t(len);
    a->cpu.decode();
    a->cpu.program_loaded = true;
    a->cpu.soft_reset(true);
    a->cpu.data[addr::MCUSR] |= reg::bit::MCUSR::PORF;
    a->reset_ports();
    return 1;
}
void avr_reset(Avr* a, uint32_t power_on) {
    a->cpu.soft_reset(power_on != 0);
    a->cpu.data[addr::MCUSR] |= power_on ? reg::bit::MCUSR::PORF : reg::bit::MCUSR::EXTRF;
    a->reset_ports();
}
double avr_cycles(Avr* a) { return double(a->cpu.cycle_count); }
double avr_instructions(Avr* a) { return double(a->cpu.jumperly_instructions); }
uint32_t avr_gpio_state(Avr* a, uint32_t gpio) { return a->drive(gpio); }
double avr_pwm_freq(Avr* a, uint32_t gpio) { return a->pwm(gpio).frequency; }
double avr_pwm_duty(Avr* a, uint32_t gpio) { return a->pwm(gpio).duty; }
void avr_gpio_input(Avr* a, uint32_t gpio, uint32_t level) {
    if(gpio < a->inputs.size() && level <= 2) a->inputs[gpio] = uint8_t(level);
}
int avr_uart_take(Avr* a, uint32_t port) {
    if(port == a->uart_port()) {
        if(a->uart_tx.empty()) return -1;
        int v = a->uart_tx.front();
        a->uart_tx.pop_front();
        return v;
    }
    if(port != 3 || a->cpu.is_328p()) return -1;
    auto& bytes = a->cpu.serial_bytes;
    if(a->serial_pos < bytes.size()) return bytes[a->serial_pos++];
    bytes.clear(); a->serial_pos = 0;
    return -1;
}
void avr_uart_write(Avr* a, uint32_t port, uint32_t byte) {
    if(port == 3 && !a->cpu.is_328p()) a->usb_rx.push_back(uint8_t(byte));
    if(port == a->uart_port() && (a->cpu.data[a->cpu.uart_base() + 1] & 0x10)) {
        // Bound host injection batches (the serial monitor can submit a whole line).
        if(a->uart_rx.size() < 1024) a->uart_rx.push_back(uint8_t(byte));
        else a->cpu.data[a->cpu.uart_base()] |= 0x08;
    }
}
uint32_t avr_uart_baud(Avr* a) {
    return (a->cpu.data[a->cpu.uart_base() + 1] & 0x18) ? 16000000u / a->baud_divisor() : 0;
}
uint32_t avr_run(Avr* a, uint32_t budget) {
    auto& c = a->cpu;
    auto start = c.cycle_count;
    if(!c.program_loaded || a->pending != Avr::NONE) return 0;
    auto before = a->outputs();
    auto pwm_before = a->pwms();
    while(!a->halted && c.cycle_count-start < budget) {
        a->service_uart();
        if(!c.is_328p()) a->service_usb();
        a->refresh_inputs();
        auto previous = c.cycle_count;
        auto spi = c.spi_transmit_zero_cycle;
        c.advance_cycle();
        if(a->pending == Avr::NONE && c.spi_busy && spi != c.spi_transmit_zero_cycle)
            a->request(Avr::SPI, c.spi_data_byte);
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
        if(before != a->outputs() || pwm_before != a->pwms() ||
            c.serial_bytes.size() > a->serial_pos || !a->uart_tx.empty()) break;
    }
    return uint32_t(c.cycle_count-start);
}
uint32_t avr_bus_kind(Avr* a) { return a->pending; }
uint32_t avr_bus_arg0(Avr* a) { return a->arg0; }
uint32_t avr_bus_arg1(Avr* a) { return a->arg1; }
void avr_bus_complete(Avr* a, uint32_t value) { a->complete(value); }
int avr_halted(Avr* a) { return a->halted; }
}
