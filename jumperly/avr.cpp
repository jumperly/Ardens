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
    std::array<int32_t,15> analog_mv{};
    uint8_t last_pinb = 0, last_pinc = 0, last_pind = 0, last_pine = 0;
    size_t serial_pos = 0;
    std::deque<uint16_t> uart_tx, uart_rx;
    std::deque<uint8_t> usb_rx;
    std::deque<uint16_t> uart_rx_fifo;
    int uart_rx_shift = -1;
    uint64_t tx_done = 0;
    uint64_t uart_prev_cycle = 0, rx_next_cycle = 0;
    uint64_t oscillator_cycles = 0;
    int tx_shift = -1;
    int tx_buffer = -1;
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
    explicit Avr(avr_device_t device = avr_device_t::atmega32u4) {
        cpu.device = device;
        inputs.fill(2);
        // Leonardo PB0/SS is wired to the active-low RX LED, not a header.
        // Its passive LED/resistor path holds it high when no firmware output
        // drives it. It is not a routable circuit GPIO or a slave-select net.
        if(!cpu.is_328p()) inputs[17] = 1;
        analog_mv.fill(-1);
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
    uint32_t board_led_level(unsigned led) const {
        // Stock Leonardo Rev3d LEDs are powered from 5V through resistors:
        // RX is sunk at PB0/SS and TX at PD5. Arduino AVR core 1.8.6
        // TX_RX_LED_INIT enables DDRB0/DDRD5; RXLED1/TXLED1 pull PORT low.
        // Input (including reset), high output and the 328P have no sink.
        if(cpu.is_328p()) return 0;
        const uint8_t ddr = led == 0 ? addr::DDRB : addr::DDRD;
        const uint8_t mask = led == 0 ? uint8_t(1) : uint8_t(1u << 5);
        if(led > 1) return 0;
        return (cpu.data[ddr] & mask) && !(cpu.data[ddr + 1] & mask) ? 1u : 0u;
    }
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
    bool twi_host_valid() const {
        return twi_host_detached && cpu.program_loaded && cpu.twi_busy &&
            uint32_t(cpu.twi_pending) == twi_host_phase &&
            cpu.jumperly_twi_epoch == twi_host_generation &&
            (cpu.data[addr::TWCR] & 4) && !(cpu.data[addr::PRR0] & 0x80);
    }
    bool detach_twi_host() {
        if(pending != I2C || !cpu.twi_busy ||
           cpu.twi_pending == atmega32u4_t::TWI_PENDING_NONE) return false;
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
        } else if(type == PQ_ADC && cpu.adc_busy && ready != ADC) {
            if(!cpu.adc328p_sampled)
                request(ADC, cpu.adc_latched_mux, cpu.adc328p_admux >> 6);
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
    void reset_ports(bool notify_host = false) {
        ++spi_master_abort_epoch;
        twi_host_detached = false;
        cpu.jumperly_twi_host_detached = false;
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
        uart_rx_fifo.clear();
        uart_rx_shift = -1;
        tx_shift = tx_buffer = -1;
        tx_done = 0;
        uart_prev_cycle = rx_next_cycle = cpu.cycle_count;
        cpu.data[cpu.uart_base()] = 0x20;
        cpu.data[cpu.uart_base() + 2] = 0x06;
        last_pinb = last_pinc = last_pind = last_pine = 0;
        cpu.st_handlers[addr::EIFR] = cpu.st_handlers[addr::PCIFR] =
            [](atmega32u4_t& c,uint16_t p,uint8_t v) { c.data[p] &= ~v; };
        cpu.st_handlers[cpu.uart_base()] = [](atmega32u4_t& c,uint16_t p,uint8_t v) {
            c.data[p] = (c.data[p] & 0xfc & ~(v & 0x40)) | (v & 3);
        };
        cpu.st_handlers[cpu.uart_base() + 1] = [](atmega32u4_t& c,uint16_t p,uint8_t v) {
            auto& a = *static_cast<Avr*>(c.jumperly_owner);
            v = (v & ~2) | (c.data[p] & 2); // RXB8 is read-only
            c.data[p] = v;
            if(!(v & 0x10)) {
                a.uart_rx.clear();
                a.uart_rx_fifo.clear();
                a.uart_rx_shift = -1;
                c.data[c.uart_base()] &= ~0x9c;
            }
            c.schedule_interrupt_check();
        };
        cpu.st_handlers[cpu.uart_base() + 6] = [](atmega32u4_t& c,uint16_t p,uint8_t v) {
            auto& a = *static_cast<Avr*>(c.jumperly_owner);
            if(!(c.data[c.uart_base() + 1] & 8)) return;
            if(!(c.data[c.uart_base()] & 0x20) || a.uart_clock_gated()) return;
            c.data[c.uart_base()] &= ~0x20;
            a.tx_buffer = v & a.uart_data_mask();
            if(a.uart_data_bits() == 9)
                a.tx_buffer |= (c.data[c.uart_base()+1] & 1) << 8;
            a.service_uart();
        };
        cpu.ld_handlers[cpu.uart_base() + 6] = [](atmega32u4_t& c,uint16_t) {
            auto& a = *static_cast<Avr*>(c.jumperly_owner);
            if(a.uart_rx_fifo.empty()) return uint8_t(0);
            uint8_t v = uint8_t(a.uart_rx_fifo.front());
            a.uart_rx_fifo.pop_front();
            if(a.uart_rx_shift >= 0) {
                a.uart_rx_fifo.push_back(uint16_t(a.uart_rx_shift));
                a.uart_rx_shift = -1;
            }
            a.uart_rx_status();
            c.schedule_interrupt_check();
            return v;
        };
        serial_pos = 0;
        halted = false;
        if(stop_i2c) request(RESET);
    }
    bool uart_power_reduced() const {
        return cpu.is_328p() ? (cpu.data[addr::PRR0] & 2) != 0 : (cpu.data[addr::PRR1] & 1) != 0;
    }
    bool uart_clock_gated() const {
        return uart_power_reduced() || (cpu.sleep328p && cpu.sleep328p_mode != 0);
    }
    uint32_t baud_divisor() const {
        uint32_t factor = (cpu.data[cpu.uart_base() + 2] & 0xc0) ? 2 :
            (cpu.data[cpu.uart_base()] & 2 ? 8 : 16);
        return factor *
            (1 + cpu.data[cpu.uart_base() + 4] + ((cpu.data[cpu.uart_base() + 5] & 15) << 8));
    }
    unsigned uart_data_bits() const {
        unsigned b = cpu.uart_base(), size = ((cpu.data[b+1] & 4) ? 4 : 0) |
            ((cpu.data[b+2] >> 1) & 3);
        return size <= 3 ? 5 + size : size == 7 ? 9 : 8;
    }
    uint8_t uart_data_mask() const { return uint8_t((1u << std::min(8u, uart_data_bits())) - 1); }
    uint32_t uart_frame_cycles() const {
        uint8_t ctrl = cpu.data[cpu.uart_base()+2];
        unsigned bits = (ctrl & 0xc0) == 0xc0 ? 8 :
            1 + uart_data_bits() + ((ctrl & 0x20) ? 1 : 0) + ((ctrl & 8) ? 2 : 1);
        return baud_divisor() * bits;
    }
    void uart_rx_status() {
        auto& status = cpu.data[cpu.uart_base()];
        status &= ~0x9c;
        cpu.data[cpu.uart_base()+1] &= ~2;
        if(!uart_rx_fifo.empty()) {
            status |= 0x80 | (uint8_t(uart_rx_fifo.front() >> 8) & 0x1c);
            cpu.data[cpu.uart_base()+1] |= (uart_rx_fifo.front() >> 7) & 2;
            cpu.data[cpu.uart_base() + 6] = uint8_t(uart_rx_fifo.front());
        }
    }
    void service_uart() {
        auto& status = cpu.data[cpu.uart_base()];
        uint64_t elapsed = cpu.cycle_count - uart_prev_cycle;
        uart_prev_cycle = cpu.cycle_count;
        if(uart_clock_gated()) {
            if(tx_shift >= 0) tx_done += elapsed;
            rx_next_cycle += elapsed;
            return;
        }
        bool changed = false;
        if(tx_shift >= 0 && cpu.cycle_count >= tx_done) {
            uart_tx.push_back(uint16_t(tx_shift));
            tx_shift = -1;
            changed = true;
        }
        if(tx_shift < 0 && tx_buffer >= 0) {
            tx_shift = tx_buffer;
            tx_buffer = -1;
            tx_done = cpu.cycle_count + uart_frame_cycles();
            status |= 0x20;
            changed = true;
        } else if(tx_shift < 0 && changed) status |= 0x40;
        {
            if(!uart_rx.empty() && (cpu.data[cpu.uart_base() + 1] & 0x10) &&
                cpu.cycle_count >= rx_next_cycle) {
                uint16_t v = uart_rx.front() & uart_data_mask();
                if(uart_data_bits() == 9) v |= uart_rx.front() & 0x100;
                uart_rx.pop_front();
                rx_next_cycle = cpu.cycle_count + uart_frame_cycles();
                // Byte-level host ingress represents valid frames (no FE/UPE).
                // MPCM ignores data frames while waiting for a ninth-bit address.
                if(!(uart_data_bits() == 9 && (status & 1) && !(v & 0x100))) {
                    // Two unread FIFO entries plus one completed shift-register frame.
                    // A subsequent frame overruns only if all three are occupied.
                    if(uart_rx_fifo.size() < 2) uart_rx_fifo.push_back(v);
                    else {
                        if(uart_rx_shift >= 0) v |= 0x0800;
                        uart_rx_shift = v;
                    }
                    uart_rx_status();
                    changed = true;
                }
            }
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
    bool spi_enabled() const {
        return (cpu.data[addr::SPCR] & 0x40) &&
            !(cpu.data[addr::PRR0] & reg::bit::PRR0::PRSPI);
    }
    uint32_t spi_slave_state() const {
        if(!spi_enabled() || (cpu.data[addr::SPCR] & 0x10) ||
            (cpu.sleep328p && cpu.sleep328p_mode != 0)) return 0;
        const uint8_t miso_bit = cpu.is_328p() ? 4 : 3;
        // For 32U4 a low PB0 is only injectable at silicon-test level;
        // stock Leonardo has no externally wired SS contact.
        const unsigned ss = cpu.is_328p() ? 10 : 17;
        return 1u | ((cpu.data[addr::DDRB] & (1u << miso_bit)) ? 2u : 0u) |
            (inputs[ss] == 0 ? 4u : 0u);
    }
    // At the byte-start barrier, latch both shift registers. The incoming byte
    // stays invisible to SPDR until the byte-end barrier.
    int32_t spi_slave_begin(uint8_t wire) {
        auto state = spi_slave_state();
        if((state & 5) != 5 || cpu.spi_slave_busy) return -1;
        bool lsb = cpu.data[addr::SPCR] & 0x20;
        cpu.spi_slave_rx = lsb ? reverse_bits(wire) : wire;
        cpu.spi_slave_busy = true;
        if(!(state & 2)) return -1;
        return lsb ? reverse_bits(cpu.spi_slave_tx) : cpu.spi_slave_tx;
    }
    void spi_slave_complete() {
        if(!cpu.spi_slave_busy) return;
        cpu.spi_slave_busy = false;
        if((spi_slave_state() & 5) != 5) return;
        cpu.data[addr::SPDR] = cpu.spi_slave_rx;
        // The shifted-in byte remains in the shift register if software does
        // not preload a new transmit byte before the next exchange.
        cpu.spi_slave_tx = cpu.spi_slave_rx;
        cpu.data[addr::SPSR] |= 0x80;
        cpu.schedule_interrupt_check();
    }
    uint32_t drive(unsigned gpio) const {
        auto p = pin(gpio);
        if(!p.reg) return 0;
        // Hardware TWI pulls these open-drain pins low even if GPIO DDR is input.
        if((cpu.data[addr::TWCR] & 4) && !(cpu.data[addr::PRR0] & 0x80)) {
            if(gpio == (cpu.is_328p() ? 19u : 3u) && cpu.twi_pull_scl_low) return 1;
            if(gpio == (cpu.is_328p() ? 18u : 2u) && cpu.twi_pull_sda_low) return 1;
        }
        auto mask = 1u << p.bit;
        bool high = cpu.data[p.reg+2] & mask;
        if(!uart_power_reduced()) {
            // USART overrides the port direction. The host transports complete
            // frames, so TXD is represented by its idle level, not bit pulses.
            if(gpio == 1 && (cpu.data[cpu.uart_base()+1] & 8)) return 2;
            if(gpio == 0 && (cpu.data[cpu.uart_base()+1] & 0x10))
                return high && !(cpu.data[addr::MCUCR] & 0x10) ? 3 : 0;
        }
        if(spi_enabled() && (cpu.is_328p() ?
            (gpio >= 10 && gpio <= 13) : (gpio >= 14 && gpio <= 16))) {
            const unsigned ss = cpu.is_328p() ? 10 : 17;
            const unsigned miso = cpu.is_328p() ? 12 : 14;
            const unsigned mosi = cpu.is_328p() ? 11 : 16;
            const unsigned sck = cpu.is_328p() ? 13 : 15;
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
    bool timer_pwm_clock_running(unsigned gpio) const {
        if(cpu.data[addr::GTCCR] & 0x80) return false;
        if(!cpu.is_328p()) {
            if(cpu.sleep328p && cpu.sleep328p_mode != 0) return false;
            if(gpio == 3 || gpio == 11)
                return !(cpu.data[addr::PRR0] & 0x20) && cpu.timer0.divider != 0;
            if(gpio == 6 || gpio == 13)
                return !(cpu.data[addr::PRR1] & 0x10) && cpu.timer4.divider != 0;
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
        if(!cpu.is_328p()) {
            auto const* t8 = &cpu.timer0;
            auto const* t16 = &cpu.timer1;
            if(gpio == 6 || gpio == 13) {
                if(cpu.data[addr::PRR1] & 0x10) return -1;
                bool const a = gpio == 13;
                control = a ? addr::TCCR4A : addr::TCCR4C;
                shift = a ? 6 : 2;
                level = a ? cpu.timer4.ocA : cpu.timer4.ocD;
                pwmMode = (cpu.data[control] & (a ? 2 : 1)) != 0;
            }
            if(gpio == 3 || (gpio == 11 && !oc1c)) {
                control = addr::TCCR0A;
                shift = gpio == 11 ? 6 : 4;
                level = gpio == 11 ? t8->ocA : t8->ocB;
                pwmMode = t8->phase_correct || t8->fast_pwm;
                wgm = (cpu.data[addr::TCCR0A] & 3) | ((cpu.data[addr::TCCR0B] >> 1) & 4);
            }
            if(gpio == 5 || gpio == 9 || gpio == 10 || (gpio == 11 && oc1c)) {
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
        if(pwmMode && com == 1) {
            bool toggle = shift == 6 &&
                (control == addr::TCCR1A || control == addr::TCCR3A ?
                (wgm == 9 || wgm == 11 || wgm == 14 || wgm == 15) : (wgm == 5 || wgm == 7));
            if(!toggle) return -1;
        }
        return (include_pwm || !pwmMode ||
            !timer_pwm_clock_running(oc1c ? 9 : gpio)) ? int(level) : -1;
    }
    int compare_output(unsigned gpio, bool include_pwm = false) const {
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
        if(!cpu.is_328p() && !timer_pwm_clock_running(oc1c ? 9 : gpio)) return {};
        if(drive(gpio) == 0 || drive(gpio) == 3) return {};
        uint32_t divider = 0, top = 0, compare = 0, com = 0;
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
        if(!divider || !top || com < 2 || (!fast && !phase)) return {};
        double period = phase ? 2.0 * top : top + 1.0;
        double duty = phase ? double(compare) / top : (compare + 1.0) / (top + 1.0);
        duty = std::min(duty, 1.0);
        return {clock / (divider * period), com == 3 ? 1 - duty : duty};
    }
    Pwm pwm(unsigned gpio) const {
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

        // The host exposes only one (frequency, duty) per pad. Independent
        // Timer0/Timer1 PWM carriers cannot be represented exactly: retain
        // the faster carrier and their mean AND/OR duty. PINB7 readback above
        // still uses the actual Boolean combination of both hardware latches.
        const double duty = or_mode ? 1 - (1 - a.duty) * (1 - c.duty) :
            a.duty * c.duty;
        return {std::max(a.frequency, c.frequency), duty};
    }
    std::array<Pwm,7> pwms() const {
        return {pwm(3),pwm(5),pwm(6),pwm(9),pwm(10),pwm(11),pwm(13)};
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
        int32_t positive = acsr & 0x40 ? 1100 : p328 ? mv(8, 6) : mv(14, 7);
        // 32U4 has AIN0 on PE6/D7 and internal bandgap at the negative
        // input by default (7766J 23.2), unlike 328P's AIN1 pad.
        int32_t negative = p328 ? mv(9, 7) : 1100;
        if((cpu.data[addr::ADCSRB] & 0x40) && !(cpu.data[addr::ADCSRA] & 0x80) &&
           !(cpu.data[addr::PRR0] & 1)) {
            unsigned mux = cpu.data[addr::ADMUX] & 7;
            static constexpr unsigned leo_adc[] = {23,22,31,31,21,20,19,18};
            negative = mv(mux, p328 ? (mux < 6 ? 14 + mux : pin_count()) : leo_adc[mux]);
        }
        bool before = (acsr & 0x20) != 0, high = positive > negative;
        if(before == high) {
            cpu.timer1_capture_edge(high);
            return;
        }
        acsr = uint8_t((acsr & ~0x20) | (high ? 0x20 : 0));
        unsigned mode = acsr & 3;
        if(mode == 0 || (mode == 2 && !high) || (mode == 3 && high)) {
            acsr |= 0x10;
            cpu.schedule_interrupt_check();
        }
        cpu.timer1_capture_edge(high);
    }
    void refresh_inputs() {
        for(auto p : ports) cpu.data[p] = 0;
        for(unsigned gpio=0; gpio<pin_count(); ++gpio) {
            auto p = pin(gpio);
            if(!p.reg) continue;
            auto d = drive(gpio);
            // PINx reads the physical OC output even when PWM overrides PORTx.
            // Keep the ABI's drive()/outputs() stable: sending each high-frequency
            // PWM latch edge as a separate GPIO event would defeat host PWM drive.
            auto oc = !(cpu.is_328p() && spi_enabled() && gpio >= 11 && gpio <= 13)
                ? compare_output(gpio, true) : -1;
            if((d == 2 && oc != 0) || (d == 1 && oc == 1) ||
               (d != 1 && d != 2 &&
                (inputs[gpio] == 1 || (inputs[gpio] == 2 && d == 3))))
                cpu.data[p.reg] |= uint8_t(1u << p.bit);
        }
        refresh_comparator();
        if(cpu.is_328p()) {
            // DIDR disconnects the digital input buffer, not the output driver
            // or the comparator/ADC analog signal.
            cpu.data[addr::PINC] &= uint8_t(~(cpu.data[addr::DIDR0] & 0x3f));
            cpu.data[addr::PIND] &= uint8_t(~((cpu.data[addr::DIDR1] & 3) << 6));
        } else {
            cpu.data[addr::PINF] &= uint8_t(~(cpu.data[addr::DIDR0] & 0xf3));
            const auto didr2 = cpu.data[addr::DIDR2];
            cpu.data[addr::PIND] &= uint8_t(~(((didr2 & 1) << 4) | ((didr2 & 6) << 5)));
            cpu.data[addr::PINB] &= uint8_t(~((didr2 & 0x38) << 1));
            if(cpu.data[addr::DIDR1] & 1) cpu.data[addr::PINE] &= ~0x40;
        }
        auto pd = cpu.data[addr::PIND], pe = cpu.data[addr::PINE], pb = cpu.data[addr::PINB];
        const unsigned ss = cpu.is_328p() ? 10 : 17;
        if((cpu.data[addr::SPCR] & 0x50) == 0x50 &&
            !(cpu.data[addr::DDRB] & (cpu.is_328p() ? 4u : 1u)) &&
            inputs[ss] == 0 && !(cpu.data[addr::PRR0] & 4) &&
            (!cpu.sleep328p || cpu.sleep328p_mode == 0)) {
            // Both AVR chips have a hardware mode-fault input. Leonardo's
            // PB0/SS is internal to the RX LED circuit, not exposed by ICSP.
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
               (cpu.is_328p() || bit == 6))
                return; // 32U4 INT3:0 retain asynchronous edge wake sensing.
            if((mode == 1 && before != now) ||
               (mode == 2 && before && !now) || (mode == 3 && !before && now))
                cpu.data[addr::EIFR] |= uint8_t(1u << bit);
        };
        auto pc = cpu.data[addr::PINC];
        if(cpu.is_328p()) {
            // T0=PD4/D4, T1=PD5/D5. External clock selection CSn=6/7
            // counts the selected pin edge, independently of the CPU prescaler.
            if((last_pind ^ pd) & 0x10)
                cpu.timer_external_clock_edge(0, (pd & 0x10) != 0);
            if((last_pind ^ pd) & 0x20)
                cpu.timer_external_clock_edge(1, (pd & 0x20) != 0);
            // ICP1=PB0/D8; this call also drains a pending four-clock
            // noise-canceler capture when the pin remains stable.
            cpu.timer1_capture_sample((pb & 1) != 0);
            for(unsigned n=0; n<2; ++n)
                irq(n, (cpu.data[addr::EICRA] >> (2*n)) & 3,
                    last_pind & (1u << (n+2)), pd & (1u << (n+2)));
            if((cpu.data[addr::PCICR] & 2) && ((last_pinc ^ pc) & cpu.data[addr::PCMSK1])) cpu.data[addr::PCIFR] |= 2;
            if((cpu.data[addr::PCICR] & 4) && ((last_pind ^ pd) & cpu.data[addr::PCMSK2])) cpu.data[addr::PCIFR] |= 4;
        } else {
            // ATmega32U4: T0=PD7/D6, T1=PD6/D12,
            // ICP1=PD4/D4, ICP3=PC7/D13 (datasheet 7766J).
            if((last_pind ^ pd) & 0x80)
                cpu.timer_external_clock_edge(0, (pd & 0x80) != 0);
            if((last_pind ^ pd) & 0x40)
                cpu.timer_external_clock_edge(1, (pd & 0x40) != 0);
            cpu.timer1_capture_sample((pd & 0x10) != 0);
            cpu.timer3_capture_sample((pc & 0x80) != 0);
            for(unsigned n=0; n<4; ++n)
                irq(n, (cpu.data[addr::EICRA] >> (2*n)) & 3,
                    last_pind & (1u << n), pd & (1u << n));
            irq(6, (cpu.data[addr::EICRB] >> 4) & 3, last_pine & 0x40, pe & 0x40);
        }
        if((!cpu.is_328p() || (cpu.data[addr::PCICR] & 1)) &&
            ((last_pinb ^ pb) & cpu.data[addr::PCMSK0])) cpu.data[addr::PCIFR] |= 1;
        last_pinb = pb; last_pinc = pc; last_pind = pd; last_pine = pe;
        if(((cpu.data[addr::SREG] & 0x80) || cpu.sleep328p) &&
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
double avr_cycles(Avr* a) { return double(a->oscillator_cycles); }
double avr_instructions(Avr* a) { return double(a->cpu.jumperly_instructions); }
uint32_t avr_gpio_state(Avr* a, uint32_t gpio) { return a->drive(gpio); }
uint32_t avr_board_led_level(Avr* a, uint32_t led) { return a->board_led_level(led); }
double avr_pwm_freq(Avr* a, uint32_t gpio) { return a->pwm(gpio).frequency; }
double avr_pwm_duty(Avr* a, uint32_t gpio) { return a->pwm(gpio).duty; }
void avr_gpio_input(Avr* a, uint32_t gpio, uint32_t level) {
    if(gpio < a->inputs.size() && level <= 2) {
        a->inputs[gpio] = uint8_t(level);
        if(gpio == (a->cpu.is_328p() ? 10u : 17u) && level != 0)
            a->cpu.spi_slave_busy = false;
    }
}
uint32_t avr_spi_slave_state(Avr* a) { return a->spi_slave_state(); }
int32_t avr_spi_slave_begin(Avr* a, uint32_t byte) { return a->spi_slave_begin(uint8_t(byte)); }
void avr_spi_slave_complete(Avr* a) { a->spi_slave_complete(); }
void avr_spi_slave_cancel(Avr* a) { a->cpu.spi_slave_busy = false; }
uint32_t avr_spi_master_abort_epoch(Avr* a) { return a->spi_master_abort_epoch; }
uint32_t avr_twi_slave_claims(Avr* a, uint32_t address, uint32_t read) {
    auto& c = a->cpu;
    // TWI address match is an asynchronous wake source in all 328P sleep modes.
    // Leave the vector-48 wake filtering to check_328p_interrupts().
    if(!c.program_loaded || address > 0x7f || (address == 0 && read)) return 0;
    if(c.twi_mode == c.TWI_MODE_MASTER_RX || c.twi_mode == c.TWI_MODE_MASTER_TX) return 0;
    return c.twi_slave_can_address(uint8_t(address), address == 0) ? 1u : 0u;
}
uint32_t avr_twi_slave_ready(Avr* a) { return a->cpu.twi_slave_ready() ? 1u : 0u; }
uint32_t avr_twi_slave_address(Avr* a, uint32_t address, uint32_t read) {
    return a->cpu.twi_slave_address(uint8_t(address), read != 0, address == 0) ? 1u : 0u;
}
uint32_t avr_twi_slave_write(Avr* a, uint32_t byte) {
    if(!(a->cpu.data[addr::TWCR] & 4) || (a->cpu.data[addr::PRR0] & 0x80)) return 0;
    return a->cpu.twi_slave_write(uint8_t(byte)) ? 1u : 0u;
}
uint32_t avr_twi_slave_read(Avr* a, uint32_t master_ack) {
    return a->cpu.twi_slave_read(master_ack != 0);
}
void avr_twi_slave_stop(Avr* a) { a->cpu.twi_slave_stop(); }
uint32_t avr_twi_host_detach(Avr* a) { return a->detach_twi_host() ? 1u : 0u; }
uint32_t avr_twi_host_pending(Avr* a) { return a->twi_host_valid() ? 1u : 0u; }
uint32_t avr_twi_host_complete(Avr* a, uint32_t value) {
    return a->complete_twi_host(value) ? 1u : 0u;
}
void avr_twi_host_abort(Avr* a) {
    a->twi_host_detached = false;
    a->cpu.jumperly_twi_host_detached = false;
}
void avr_analog_input(Avr* a, uint32_t channel, int32_t millivolts) {
    if(channel < a->analog_mv.size())
        a->analog_mv[channel] = std::clamp(millivolts, -1, 20000);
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
    if(a->uart_clock_gated()) return;
    if(port == a->uart_port() && (a->cpu.data[a->cpu.uart_base() + 1] & 0x10)) {
        // Bound host injection batches (the serial monitor can submit a whole line).
        if(a->uart_rx.size() < 1024)
            a->uart_rx.push_back(uint16_t(byte & 0x1ff));
        else a->cpu.data[a->cpu.uart_base()] |= 0x08;
    }
}
uint32_t avr_uart_baud(Avr* a) {
    if(a->uart_clock_gated()) return 0;
    return (a->cpu.data[a->cpu.uart_base() + 1] & 0x18) ?
        16000000u / a->cpu.clock_divider() / a->baud_divisor() : 0;
}
uint32_t avr_run(Avr* a, uint32_t budget) {
    auto& c = a->cpu;
    auto start = a->oscillator_cycles;
    if(!c.program_loaded || a->pending != Avr::NONE) return 0;
    auto before = a->outputs();
    auto pwm_before = a->pwms();
    auto spi_before = a->spi_slave_state();
    auto spi_abort_before = a->spi_master_abort_epoch;
    while(!a->halted && a->oscillator_cycles-start < budget) {
        a->service_uart();
        if(!c.is_328p()) a->service_usb();
        a->refresh_inputs();
        auto previous = c.cycle_count;
        auto divider = c.clock_divider();
        auto spi = c.spi_transmit_zero_cycle;
        bool spi_was_busy = c.spi_busy;
        c.advance_cycle();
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
        if(before != a->outputs() || pwm_before != a->pwms() || spi_before != a->spi_slave_state() ||
            spi_abort_before != a->spi_master_abort_epoch ||
            c.serial_bytes.size() > a->serial_pos || !a->uart_tx.empty()) break;
    }
    return uint32_t(a->oscillator_cycles-start);
}
uint32_t avr_bus_kind(Avr* a) { return a->pending; }
uint32_t avr_bus_arg0(Avr* a) { return a->arg0; }
uint32_t avr_bus_arg1(Avr* a) { return a->arg1; }
void avr_bus_complete(Avr* a, uint32_t value) { a->complete(value); }
int avr_halted(Avr* a) { return a->halted; }
}
