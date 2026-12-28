#pragma once

#ifndef NOMINMAX
#define NOMINMAX
#endif

#include <vector>
#include <array>
#include <bitset>
#include <memory>
#include <string>
#include <vector>
#include <map>
#include <unordered_map>
#include <deque>
#include <istream>
#include <ostream>
#include <algorithm>
#include <limits>

#include <stdint.h>
#include <string.h>
#include <assert.h>

#include <bitsery/brief_syntax.h>

#include "absim_config.hpp"

#include "absim_instructions.hpp"
#include "absim_regs.hpp"
#include "absim_pqueue.hpp"

#ifdef ARDENS_LLVM
namespace llvm
{
class DWARFContext;
namespace object { class ObjectFile; }
}
#endif

namespace absim
{

enum usb_bus_state_t
{
    USB_BUS_DISCONNECTED,
    USB_BUS_CONNECTED,
};

enum autobreak_t
{
    // special autobreak for the "break" instruction
    AB_BREAK,

    AB_STACK_OVERFLOW,
    AB_NULL_DEREF,
    AB_NULL_REL_DEREF,
    AB_OOB_DEREF,
    AB_OOB_EEPROM,
    AB_OOB_IJMP,
    AB_OOB_PC,
    AB_UNKNOWN_INSTR,
    AB_SPI_WCOL,
    AB_FX_BUSY,

    AB_NUM
};

struct int_vector_info_t
{
    char const* name;
    char const* desc;
};
extern std::array<int_vector_info_t, 43> const INT_VECTOR_INFO;
extern std::array<int_vector_info_t, 10> const TINY13A_INT_VECTOR_INFO;
extern std::array<int_vector_info_t, 15> const TINY85_INT_VECTOR_INFO;

struct twi_wire_state_t
{
    bool scl_low;
    bool sda_low;
    bool scl;
    bool sda;
};

struct arduboy_t;
struct atmega32u4_t;

struct i2c_bus_participant_t
{
    bool drive_scl_low = false;
    bool drive_sda_low = false;
};

struct i2c_bus_t
{
    std::vector<i2c_bus_participant_t const*> participants;

    void clear();
    void attach(i2c_bus_participant_t const* participant);
    twi_wire_state_t resolve() const;
};

struct i2c_message_t
{
    enum class kind_t : uint8_t
    {
        START,
        ADDRESS,
        WRITE_BYTE,
        READ_REQUEST,
        READ_RESPONSE,
        MASTER_ACK,
        REPEATED_START,
        STOP,
        ABORT,
        BUS_RESET,
        RESPONSE,
    };

    kind_t kind = kind_t::RESPONSE;
    uint8_t from = 0xff;
    uint8_t to = 0xff;
    uint8_t address = 0;
    uint8_t data = 0xff;
    uint32_t transaction_id = 0;
    bool read = false;
    bool master_ack = false;
    bool ack = false;
};

struct i2c_transport_t
{
    virtual ~i2c_transport_t() = default;
    virtual void send_i2c_message(i2c_message_t const& message) = 0;
    virtual bool receive_i2c_message(uint8_t endpoint, i2c_message_t& message) = 0;
};

struct i2c_remote_endpoint_t
{
    virtual ~i2c_remote_endpoint_t() = default;
    virtual bool claims_address(uint8_t address, bool general_call) const = 0;
    virtual bool can_address(uint8_t address, bool general_call) const = 0;
    virtual bool address(uint8_t address, bool read, bool general_call) = 0;
    virtual bool write_byte(uint8_t data) = 0;
    virtual uint8_t read_byte(bool master_ack) = 0;
    virtual void stop() = 0;
};

// Transaction-level link adapter. Local TWI code sees an open-drain bus and
// clock stretching; this adapter turns local byte phases into ordered I2C
// messages that can be backed by an in-process or network transport.
struct i2c_link_adapter_t
{
    static constexpr uint8_t MAX_ENDPOINTS = 128;
    static constexpr uint8_t BROADCAST_ENDPOINT = 0xff;

    struct result_t
    {
        bool pending = false;
        bool ack = false;
        uint8_t data = 0xff;
    };

    virtual ~i2c_link_adapter_t() = default;

    void disconnect();
    void sync_bus_lines();
    void refresh_bus_lines();
    void update_bus_lines();

    void on_local_start(uint8_t endpoint, bool repeated);
    result_t request_address_ack(uint8_t endpoint, uint8_t address, bool read);
    result_t request_write_ack(uint8_t endpoint, uint8_t address, uint8_t data);
    result_t request_read_byte(uint8_t endpoint, uint8_t address, bool master_ack);
    void on_local_stop(uint8_t endpoint);

protected:
    enum pending_op_t : uint8_t
    {
        I2C_PENDING_NONE,
        I2C_PENDING_ADDRESS,
        I2C_PENDING_WRITE,
        I2C_PENDING_READ,
    };

    struct endpoint_t
    {
        bool active = false;
        uint8_t id = BROADCAST_ENDPOINT;
        std::vector<uint8_t> targets;
        std::vector<i2c_message_t> pending_responses;
        std::vector<uint8_t> pending_targets;
        pending_op_t pending_op = I2C_PENDING_NONE;
        uint32_t pending_transaction_id = 0;
        uint8_t pending_address = 0;
        uint8_t pending_data = 0xff;
        bool pending_read = false;
        bool pending_master_ack = false;
        bool pumping = false;
    };

    std::array<endpoint_t, MAX_ENDPOINTS> endpoints;
    uint8_t num_endpoints = 0;
    bool updating_lines = false;
    uint32_t next_transaction_id = 1;

    uint8_t attach_endpoint();
    bool endpoint_active(uint8_t endpoint) const;

    // Called by disconnect() after all endpoints have been detached and the
    // base protocol state has been cleared. A subclass should use this to drop
    // transport-only state such as in-process packet queues, socket buffers, or
    // mirrored remote endpoint metadata. It must not call back into the base
    // cable or assume any endpoint ids are still active.
    virtual void reset_transport() {}

    // Called once for each active endpoint during disconnect(), before that
    // endpoint's base state is cleared. A process-local implementation should
    // detach any local CPU/TWI adapter and release external line levels. A
    // network implementation should unregister the endpoint from its local
    // adapter table and may notify the remote transport, but should tolerate
    // being called while packets are still buffered.
    virtual void detach_endpoint(uint8_t endpoint) { (void)endpoint; }

    // Return the local cycle count to use when this endpoint samples the cable
    // wires. The base uses the returned cycle to ask every other endpoint what
    // it is driving at that observer-relative moment. Return false when the
    // endpoint has no local wire observer in this process; the base will skip
    // setting external line levels for that endpoint during refresh_bus_lines().
    virtual bool endpoint_sample_cycle(uint8_t endpoint, uint64_t& cycle) = 0;

    // Report the open-drain SCL/SDA drive state asserted by this endpoint at
    // sample_cycle, where sample_cycle is the observing endpoint's local cycle
    // count. Implementations should set state.scl_low/state.sda_low to the
    // actively-driven-low levels and state.scl/state.sda to their inverse wire
    // levels. Return false if the endpoint's drive state is unknown or not
    // represented in this process; the base will treat it as not driving.
    virtual bool endpoint_drive_state(
        uint8_t endpoint, uint64_t sample_cycle, twi_wire_state_t& state) = 0;

    // Apply the aggregate external cable levels visible to this endpoint. The
    // arguments mean another endpoint on the cable is pulling that line low.
    // A local CPU adapter should store these as external SCL/SDA inputs. A
    // remote-only endpoint may ignore this hook, because its process will
    // compute its own local wire inputs.
    virtual void endpoint_set_external_lines(
        uint8_t endpoint, bool scl_low, bool sda_low) = 0;

    // Return true while this endpoint has pending local TWI work that must be
    // advanced for an in-flight transaction to make progress, such as TWINT
    // being set for an interrupt handler or a scheduled TWI byte completing.
    // The base calls endpoint_pump_cycle() repeatedly while this is true.
    // Remote endpoints should normally return false and make progress by
    // receiving/sending packets through the transport instead.
    virtual bool endpoint_needs_pump(uint8_t endpoint) = 0;

    // Advance one small unit of local endpoint work. For a local Arduboy this
    // usually means advancing the CPU enough for pending TWI interrupts and
    // peripheral updates to run. This hook may cause more packets to be queued
    // or consumed, but it should not block on network I/O.
    virtual void endpoint_pump_cycle(uint8_t endpoint) = 0;

    // Return true if this endpoint currently claims the given 7-bit I2C address,
    // even if it is not ready to ACK right now. The base uses this to distinguish
    // an unowned address from a busy owned address, and to detect contested
    // nonzero addresses. For address 0, general_call tells the implementation
    // whether the transaction is the standard general-call path.
    virtual bool endpoint_claims_address(
        uint8_t endpoint, uint8_t address, bool general_call) = 0;

    // Return true if this endpoint is ready to ACK an address phase for the
    // given 7-bit address. This should imply endpoint_claims_address() is true,
    // but also account for local readiness such as TWI enable, ACK enable, power
    // state, and any emulated clock-stretch/busy condition.
    virtual bool endpoint_can_address(
        uint8_t endpoint, uint8_t address, bool general_call) = 0;

    // Deliver an addressed slave transaction to this endpoint. read is true for
    // SLA+R and false for SLA+W. Return true to ACK the address phase or false
    // to NACK it. If this returns true, the endpoint should update its local TWI
    // state as though hardware had accepted the address and should be prepared
    // for subsequent endpoint_write(), endpoint_read(), or endpoint_stop() calls.
    virtual bool endpoint_address(
        uint8_t endpoint, uint8_t address, bool read, bool general_call) = 0;

    // Deliver one data byte from the current master to an endpoint that ACKed a
    // write address phase. Return true if the endpoint ACKs this byte. A false
    // return is a data NACK and ends useful writes for the current transaction
    // from the master's perspective.
    virtual bool endpoint_write(uint8_t endpoint, uint8_t data) = 0;

    // Fetch one data byte from an endpoint that ACKed a read address phase.
    // master_ack is the ACK bit the master will send after receiving the byte;
    // false means the master is NACKing the byte and generally ending the read.
    // Return 0xff if no local endpoint can provide data.
    virtual uint8_t endpoint_read(uint8_t endpoint, bool master_ack) = 0;

    // Notify this endpoint that the current addressed transaction ended with a
    // STOP. Implementations should update slave receive/transmit state and run
    // any stop-condition behavior, but should not send a RESPONSE packet because
    // STOP packets are one-way notifications in the cable protocol.
    virtual void endpoint_stop(uint8_t endpoint) = 0;

    // Queue message for delivery to message.to. BROADCAST_ENDPOINT means the
    // transport should enqueue or transmit a copy to every active endpoint other
    // than message.from. This function must be non-blocking with respect to
    // remote peers; if the underlying transport is asynchronous, buffer the
    // message and let receive_message() surface responses later.
    virtual void send_message(i2c_message_t const& message) = 0;

    // Try to receive the next message addressed to endpoint. Return true and
    // fill message when one is available; return false immediately when none is
    // ready. FIFO ordering per sender/receiver pair is required.
    virtual bool receive_message(uint8_t endpoint, i2c_message_t& message) = 0;

private:
    void reset_endpoint(endpoint_t& endpoint);
    void poll_messages();
    bool drain_messages_once();
    void handle_message(uint8_t endpoint, i2c_message_t const& message);
    void pump_endpoint(uint8_t endpoint);
    std::vector<uint8_t> route_address_targets(
        uint8_t endpoint, uint8_t address, bool& address_busy);
    void begin_request(
        endpoint_t& endpoint,
        pending_op_t op,
        std::vector<uint8_t> const& targets,
        i2c_message_t const& message);
    result_t finish_request(endpoint_t& endpoint);
};

struct local_i2c_transaction_bridge_t : i2c_link_adapter_t
{
    void connect(std::vector<arduboy_t*> const& devices);
    uint64_t take_pumped_cycles(arduboy_t const* device);

protected:
    void reset_transport() override;
    void send_message(i2c_message_t const& message) override;
    bool receive_message(uint8_t endpoint, i2c_message_t& message) override;

private:
    std::array<arduboy_t*, MAX_ENDPOINTS> local_devices{};
    std::array<uint64_t, MAX_ENDPOINTS> local_pumped_cycles{};
    std::array<std::deque<i2c_message_t>, MAX_ENDPOINTS> queues;

    void detach_endpoint(uint8_t endpoint) override;
    bool endpoint_sample_cycle(uint8_t endpoint, uint64_t& cycle) override;
    bool endpoint_drive_state(
        uint8_t endpoint, uint64_t sample_cycle, twi_wire_state_t& state) override;
    void endpoint_set_external_lines(
        uint8_t endpoint, bool scl_low, bool sda_low) override;

protected:
    void endpoint_pump_cycle(uint8_t endpoint) override;

private:
    bool endpoint_needs_pump(uint8_t endpoint) override;
    bool endpoint_claims_address(
        uint8_t endpoint, uint8_t address, bool general_call) override;
    bool endpoint_can_address(
        uint8_t endpoint, uint8_t address, bool general_call) override;
    bool endpoint_address(
        uint8_t endpoint, uint8_t address, bool read, bool general_call) override;
    bool endpoint_write(uint8_t endpoint, uint8_t data) override;
    uint8_t endpoint_read(uint8_t endpoint, bool master_ack) override;
    void endpoint_stop(uint8_t endpoint) override;
    arduboy_t* local_device(uint8_t endpoint) const;
    atmega32u4_t* local_cpu(uint8_t endpoint) const;
};

struct avr_instr_t
{
    uint32_t word;
    uint8_t src;
    uint8_t dst;
    uint8_t func;

    // extra data for merged instructions
    uint8_t m0;
    uint8_t m1;
    uint8_t m2;
};

// The instruction engine is shared by the supported AVR profiles. Retain the upstream
// type name for compatibility with the native Ardens frontend.
enum class avr_device_t : uint32_t {
    atmega32u4 = 0,
    atmega328p = 1,
    atmega2560 = 2,
    attiny13a = 3,
    attiny85 = 4,
};

// Register layout of the blocks the tiny AVR profiles share: port B, INT0
// and pin change interrupts, Timer0, EEPROM, watchdog, sleep, the clock
// prescaler and the ADC. Shared tiny code reads every address, flag bit and
// vector that differs between the chips from this table (tiny()). Addresses
// are data-space addresses (I/O address + 0x20).
struct tiny_regs_t
{
    // A register the chip does not have. NONE is 0, the data address of r0,
    // so a NONE field may only be compared where the pointer is already
    // known to be an I/O address: the tiny chain in st(), which runs for
    // 0x20-0x5f only. The tiny checks in ld() see every data address, and
    // data[field] would hit r0: everywhere else test the field for NONE
    // first.
    static constexpr uint16_t NONE = 0;

    // Port B and pin interrupts.
    uint16_t pinb, ddrb, portb, pcmsk, didr0;
    uint16_t gimsk, gifr, mcucr, mcusr;
    // Timer0; TIMSK and TIFR may be shared with another timer.
    uint16_t tccr0a, tccr0b, tcnt0, ocr0a, ocr0b, timsk, tifr, gtccr;
    // EEPROM.
    uint16_t eecr, eedr, eearl, eearh;
    // System control.
    uint16_t wdtcr, clkpr, prr, bodcr, osccal, spmcsr;
    // ADC and analog comparator.
    uint16_t admux, adcsra, adcsrb, adcl, adch, acsr;

    // Timer0 bits in TIFR (and the same positions in TIMSK).
    uint8_t ocf0a, ocf0b, tov0;
    // Timer1 bits in TIFR and TIMSK, 0 on a chip without Timer1, and every
    // timer bit of the two registers.
    uint8_t ocf1a, ocf1b, tov1, timer_flags;
    // Data addresses of the first and last Timer1, PLL and dead time
    // register (absim_tiny85.hpp); 0 on a chip without them.
    uint16_t timer1_first, timer1_last;
    // USI registers (absim_tiny85.hpp); NONE on a chip without the USI.
    uint16_t usicr, usisr, usidr, usibr;
    // PRR bits; prusi is 0 on a chip without the USI.
    uint8_t prtim0, pradc, prusi;
    // INT0 pad as a port B bit mask.
    uint8_t int0_bit;
    // T0 pad as a port B bit mask; 0 when the external Timer0 clock is not
    // modelled, so CS0 = 110 and 111 leave the timer without a clock.
    uint8_t t0_bit;
    // MUX bits in ADMUX.
    uint8_t mux_mask;
    // Reference selection bits in ADMUX whose change makes the next conversion
    // take 25 ADC clocks; 0 on a chip whose datasheet has no such rule.
    uint8_t refs_restart_mask;
    // Implemented ADCSRB bits; the rest read zero.
    uint8_t adcsrb_mask;
    // Implemented bits of registers whose layout differs; the rest read zero.
    uint8_t admux_mask, didr0_mask, prr_mask, gtccr_mask, osccal_mask,
        mcucr_mask, timsk_mask, spmcsr_mask;
    // SP bits in SPH; 0 when the chip has no SPH and SP is SPL alone.
    uint8_t sph_mask;
    // DDRB and PORTB bits a write reaches (and PINB bits that toggle PORTB)
    // while PB5 is the RESET input.
    uint8_t reset_portb_mask;
    // Whether PINB5 follows the RESET pad while PB5 is the RESET input;
    // otherwise the digital input is off and PINB5 reads zero.
    bool reset_pin_in_pinb;
    // OSCCAL after reset (factory calibration byte).
    uint8_t osccal_reset;
    // Interrupt vector numbers (word addresses).
    uint8_t int0_vect, pcint0_vect, tim0_ovf_vect, ee_rdy_vect, ana_comp_vect,
        tim0_compa_vect, tim0_compb_vect, wdt_vect, adc_vect;
    // Timer1 vectors; 0 (never requested) on a chip without Timer1.
    uint8_t tim1_compa_vect, tim1_ovf_vect, tim1_compb_vect;
    // USI vectors; 0 (never requested) on a chip without the USI.
    uint8_t usi_start_vect, usi_ovf_vect;

    // Flash and data space (registers, I/O and SRAM) sizes in bytes.
    uint16_t program_size, data_size;
    uint8_t signature[3];
    // EEPROM address bits, EEARH:EEARL.
    uint16_t eeprom_mask;
    // Undivided system clock source.
    uint32_t oscillator_hz;
    // Undivided system clock when the low fuse selects the PLL (CKSEL =
    // 0001); 0 on a chip without that clock option.
    uint32_t pll_clock_hz;
};

// ATtiny13A, DS40002307A (8126): register summary, interrupt vectors and the
// factory 9.6 MHz RC oscillator.
constexpr tiny_regs_t tiny13a_regs()
{
    tiny_regs_t r{};
    r.pinb = 0x36; r.ddrb = 0x37; r.portb = 0x38;
    r.pcmsk = 0x35; r.didr0 = 0x34;
    r.gimsk = 0x5b; r.gifr = 0x5a; r.mcucr = 0x55; r.mcusr = 0x54;
    r.tccr0a = 0x4f; r.tccr0b = 0x53; r.tcnt0 = 0x52;
    r.ocr0a = 0x56; r.ocr0b = 0x49;
    r.timsk = 0x59; r.tifr = 0x58; r.gtccr = 0x48;
    r.eecr = 0x3c; r.eedr = 0x3d; r.eearl = 0x3e; r.eearh = tiny_regs_t::NONE;
    r.usicr = r.usisr = r.usidr = r.usibr = tiny_regs_t::NONE;
    r.wdtcr = 0x41; r.clkpr = 0x46; r.prr = 0x45; r.bodcr = 0x50;
    r.osccal = 0x51; r.spmcsr = 0x57;
    r.admux = 0x27; r.adcsra = 0x26; r.adcsrb = 0x23;
    r.adcl = 0x24; r.adch = 0x25; r.acsr = 0x28;

    r.ocf0a = 0x04; r.ocf0b = 0x08; r.tov0 = 0x02;
    r.timer_flags = 0x0e;
    r.prtim0 = 0x02; r.pradc = 0x01;
    r.int0_bit = 0x02; // PB1
    r.t0_bit = 0x04; // PB2 (12.3)
    r.mux_mask = 0x03; // MUX1:0 (14.12.1)
    // 14.12.1 describes REFS0 without a longer conversion after its change.
    r.refs_restart_mask = 0;
    r.adcsrb_mask = 0x47; // ACME and ADTS2:0 (14.12.4)
    // DIDR0 bits 5:0 (ADC0D, ADC2D, ADC3D, ADC1D, AIN1D, AIN0D): 13.2.3, p. 87.
    r.admux_mask = 0x63; r.didr0_mask = 0x3f; r.prr_mask = 0x03;
    r.gtccr_mask = 0x80; r.osccal_mask = 0x7f; r.mcucr_mask = 0x7b;
    r.timsk_mask = 0x0e; r.spmcsr_mask = 0x1f;
    r.sph_mask = 0; // No SPH.
    r.reset_portb_mask = 0x1f;
    r.reset_pin_in_pinb = true;
    r.osccal_reset = 0x6d; // Nominal 9.6 MHz calibration; per-die trim is unavailable.
    r.int0_vect = 1; r.pcint0_vect = 2; r.tim0_ovf_vect = 3; r.ee_rdy_vect = 4;
    r.ana_comp_vect = 5; r.tim0_compa_vect = 6; r.tim0_compb_vect = 7;
    r.wdt_vect = 8; r.adc_vect = 9;

    r.program_size = 0x400; r.data_size = 0xa0;
    r.signature[0] = 0x1e; r.signature[1] = 0x90; r.signature[2] = 0x07;
    r.eeprom_mask = 0x3f; // 64 bytes
    r.oscillator_hz = 9600000;
    return r;
}

// ATtiny85, 2586Q: register summary (23, p. 200) with the register
// descriptions it points to, interrupt vectors (Table 9-1, p. 48), memories
// (5.1-5.3, p. 15-16), signature (Table 20-7, p. 150) and the factory 8 MHz
// RC oscillator (Table 6-1, p. 25).
constexpr tiny_regs_t tiny85_regs()
{
    tiny_regs_t r{};
    r.pinb = 0x36; r.ddrb = 0x37; r.portb = 0x38;
    r.pcmsk = 0x35; r.didr0 = 0x34;
    r.gimsk = 0x5b; r.gifr = 0x5a; r.mcucr = 0x55; r.mcusr = 0x54;
    r.tccr0a = 0x4a; r.tccr0b = 0x53; r.tcnt0 = 0x52;
    r.ocr0a = 0x49; r.ocr0b = 0x48;
    r.timsk = 0x59; r.tifr = 0x58; r.gtccr = 0x4c;
    r.eecr = 0x3c; r.eedr = 0x3d; r.eearl = 0x3e; r.eearh = 0x3f;
    r.usicr = 0x2d; r.usisr = 0x2e; r.usidr = 0x2f; r.usibr = 0x30; // 15.5, p. 115-116
    r.wdtcr = 0x41; r.clkpr = 0x46; r.prr = 0x40; r.bodcr = tiny_regs_t::NONE;
    r.osccal = 0x51; r.spmcsr = 0x57;
    r.admux = 0x27; r.adcsra = 0x26; r.adcsrb = 0x23;
    r.adcl = 0x24; r.adch = 0x25; r.acsr = 0x28;

    // TIFR and TIMSK are shared with Timer1 (11.9.7-11.9.8, p. 81;
    // 12.3.7-12.3.8, p. 92-93).
    r.ocf0a = 0x10; r.ocf0b = 0x08; r.tov0 = 0x02;
    r.ocf1a = 0x40; r.ocf1b = 0x20; r.tov1 = 0x04;
    r.timer_flags = 0x7e;
    r.timer1_first = 0x43; r.timer1_last = 0x50; // DTPS1 ... TCCR1 (23, p. 200)
    r.prtim0 = 0x04; r.pradc = 0x01; r.prusi = 0x02; // 7.5.2, p. 38
    r.int0_bit = 0x04; // PB2 (Table 10-3, p. 60)
    r.t0_bit = 0x04; // PB2 (Table 10-3, p. 60; 11.3.3, p. 67)
    r.mux_mask = 0x0f; // MUX3:0 (17.13.1, p. 134)
    r.refs_restart_mask = 0xd0; // REFS1, REFS0 and REFS2 (17.13.1, p. 134)
    r.adcsrb_mask = 0xe7; // BIN, ACME, IPR and ADTS2:0; bits 4:3 read zero (17.13.4, p. 138)
    r.admux_mask = 0xff; r.didr0_mask = 0x3f; r.prr_mask = 0x0f;
    // GTCCR (12.3.2, p. 90-91): TSM, PWM1B and COM1B1:0 are stored; FOC1B,
    // FOC1A and PSR1 read zero. PSR0 is handled as on the ATtiny13A.
    r.gtccr_mask = 0xf0;
    r.osccal_mask = 0xff;
    // BODS and BODSE are stored as written: a modelling choice. 7.5.1
    // (p. 37) sets BODS by a timed sequence with BODSE and clears it three
    // clock cycles later; the sequence and the self-clear are not modelled
    // (BOD is off with the factory fuses).
    r.mcucr_mask = 0xff;
    r.timsk_mask = 0x7e;
    r.spmcsr_mask = 0x3f; // RSIG, CTPB, RFLB, PGWRT, PGERS, SPMEN (19.9.1, p. 145)
    r.sph_mask = 0x03; // SP9:8 (23, p. 200)
    // DDB5 and PORTB5 stay R/W register bits (10.4.2-10.4.3, p. 64), but the
    // RESET input has its output driver and digital input off (10.3.1, p. 60).
    r.reset_portb_mask = 0x3f;
    r.reset_pin_in_pinb = false;
    // "Device Specific Calibration Value" (6.5.1, p. 31): the 25 C curve of
    // Figure 22-42 (p. 194) crosses 8.0 MHz near 0x67 in the CAL7 = 0 range.
    r.osccal_reset = 0x67;
    r.int0_vect = 1; r.pcint0_vect = 2; r.tim0_ovf_vect = 5; r.ee_rdy_vect = 6;
    r.ana_comp_vect = 7; r.adc_vect = 8; r.tim0_compa_vect = 10;
    r.tim0_compb_vect = 11; r.wdt_vect = 12;
    r.tim1_compa_vect = 3; r.tim1_ovf_vect = 4; r.tim1_compb_vect = 9;
    r.usi_start_vect = 13; r.usi_ovf_vect = 14;

    r.program_size = 0x2000; r.data_size = 0x260;
    r.signature[0] = 0x1e; r.signature[1] = 0x93; r.signature[2] = 0x0b;
    r.eeprom_mask = 0x1ff; // 512 bytes
    r.oscillator_hz = 8000000;
    // The 64 MHz PLL divided by four (6.2.2, Table 6-4, p. 26).
    r.pll_clock_hz = 16000000;
    return r;
}

struct atmega32u4_t
{
    static constexpr size_t PROG_SIZE_BYTES = 32 * 1024;
    static constexpr size_t BOOTLOADER_FLASH_BYTES = 3 * 1024;
    static constexpr size_t PROGRAM_FLASH_BYTES =
        PROG_SIZE_BYTES - BOOTLOADER_FLASH_BYTES;
    static constexpr size_t DATA_SIZE_BYTES = 2560 + 256;

#ifdef ARDENS_JUMPERLY
    static constexpr size_t MAX_PROG_SIZE_BYTES = 256 * 1024;
    static constexpr size_t MAX_DATA_SIZE_BYTES = 0x2200;
    static constexpr size_t MAX_EEPROM_SIZE_BYTES = 4096;
#else
    static constexpr size_t MAX_PROG_SIZE_BYTES = PROG_SIZE_BYTES;
    static constexpr size_t MAX_DATA_SIZE_BYTES = DATA_SIZE_BYTES;
    static constexpr size_t MAX_EEPROM_SIZE_BYTES = 1024;
#endif
    std::array<uint8_t, MAX_DATA_SIZE_BYTES> data;
    avr_device_t device = avr_device_t::atmega32u4;
    bool is_328p() const { return device == avr_device_t::atmega328p; }
    // The tiny profiles share port B, INT0 and pin change interrupts,
    // Timer0, the ADC, EEPROM, the watchdog, sleep and the clock prescaler.
    // Neither chip has a UART, an SPI or TWI module or USB. The analog
    // comparator, the ADC auto trigger and timing, Timer1, the PLL and the
    // USI of the ATtiny85 belong in absim_tiny85.hpp; the ATtiny13A
    // comparator is not modelled. Flash self-programming is not modelled.
    bool is_tiny13a() const { return device == avr_device_t::attiny13a; }
    bool is_tiny85() const { return device == avr_device_t::attiny85; }
    // Any tiny profile: the shared tiny code paths, which read the chip's
    // register layout from tiny().
    bool is_tiny() const { return is_tiny13a() || is_tiny85(); }
    const tiny_regs_t& tiny() const
    {
        static constexpr tiny_regs_t regs13a = tiny13a_regs();
        static constexpr tiny_regs_t regs85 = tiny85_regs();
        return is_tiny85() ? regs85 : regs13a;
    }
    bool is_2560() const {
#ifdef ARDENS_JUMPERLY
        return device == avr_device_t::atmega2560;
#else
        return false;
#endif
    }
    bool is_32u4() const { return device == avr_device_t::atmega32u4; }
    size_t program_size() const { return is_tiny() ? tiny().program_size : is_2560() ? 0x40000 : PROG_SIZE_BYTES; }
    size_t data_size() const { return is_tiny() ? tiny().data_size : is_2560() ? 0x2200 : is_328p() ? 0x900 : DATA_SIZE_BYTES; }
    size_t eeprom_size() const { return is_tiny() ? size_t(tiny().eeprom_mask) + 1 : is_2560() ? 4096 : 1024; }
    size_t sram_start() const { return is_tiny() ? 0x60 : is_2560() ? 0x200 : 0x100; }
    uint32_t pc_mask() const { return uint32_t(program_size() / 2 - 1); }
    uint8_t reset_cause_mask() const { return is_tiny() || is_328p() ? 0x0f : is_2560() ? 0x1f : 0x3f; }
    // WDTCSR, or the tiny WDTCR with the same bit layout.
    uint16_t watchdog_csr_addr() const { return is_tiny() ? tiny().wdtcr : reg::addr::WDTCSR; }
    // The backing store is sized for the largest supported AVR5. The 328P
    // must not expose the extra 512 bytes or the 32U4-only I/O registers.
    bool data_address_valid(uint16_t ptr) const
    {
        if(ptr >= data_size()) return false;
        if(is_tiny13a())
        {
            if(ptr < 0x20 || (ptr >= 0x60 && ptr <= 0x9f)) return true;
            switch(ptr)
            {
            case 0x23: // ADCSRB
            case 0x24: // ADCL
            case 0x25: // ADCH
            case 0x26: // ADCSRA
            case 0x27: // ADMUX
            case 0x28: // ACSR
            case 0x34: // DIDR0
            case 0x35: // PCMSK
            case 0x36: // PINB
            case 0x37: // DDRB
            case 0x38: // PORTB
            case 0x3c: // EECR
            case 0x3d: // EEDR
            case 0x3e: // EEARL
            case 0x41: // WDTCR
            case 0x45: // PRR
            case 0x46: // CLKPR
            case 0x48: // GTCCR
            case 0x49: // OCR0B
            case 0x4e: // DWDR
            case 0x4f: // TCCR0A
            case 0x50: // BODCR
            case 0x51: // OSCCAL
            case 0x52: // TCNT0
            case 0x53: // TCCR0B
            case 0x54: // MCUSR
            case 0x55: // MCUCR
            case 0x56: // OCR0A
            case 0x57: // SPMCSR
            case 0x58: // TIFR0
            case 0x59: // TIMSK0
            case 0x5a: // GIFR
            case 0x5b: // GIMSK
            case 0x5d: // SPL
            case 0x5f: // SREG
                return true;
            default:
                return false;
            }
        }
        if(is_tiny85())
        {
            // 2586Q register summary (23, p. 200): every I/O address is a
            // register except I/O 0x00-0x02, 0x09-0x0c, 0x19-0x1b, 0x36 and
            // 0x3c.
            if(ptr < 0x20 || ptr >= 0x60) return true;
            switch(ptr)
            {
            case 0x20: case 0x21: case 0x22:
            case 0x29: case 0x2a: case 0x2b: case 0x2c:
            case 0x39: case 0x3a: case 0x3b:
            case 0x56:
            case 0x5c:
                return false;
            default:
                return true;
            }
        }
        if(is_2560())
        {
            // ATmega2560 register summary; avr-libc iomxx0_1.h.
            if(ptr < 0x20 || ptr >= 0x200) return true;
            return (ptr >= 0x20 && ptr <= 0x48) ||
                (ptr >= 0x4a && ptr <= 0x4e) || ptr == 0x50 || ptr == 0x51 ||
                (ptr >= 0x53 && ptr <= 0x55) || ptr == 0x57 ||
                (ptr >= 0x5b && ptr <= 0x61) || (ptr >= 0x64 && ptr <= 0x66) ||
                (ptr >= 0x68 && ptr <= 0x75) || (ptr >= 0x78 && ptr <= 0x82) ||
                (ptr >= 0x84 && ptr <= 0x8d) || (ptr >= 0x90 && ptr <= 0x92) ||
                (ptr >= 0x94 && ptr <= 0x9d) || (ptr >= 0xa0 && ptr <= 0xa2) ||
                (ptr >= 0xa4 && ptr <= 0xad) || (ptr >= 0xb0 && ptr <= 0xb4) ||
                ptr == 0xb6 || (ptr >= 0xb8 && ptr <= 0xbd) ||
                (ptr >= 0xc0 && ptr <= 0xd6 && (ptr & 7) != 3 && (ptr & 7) != 7) ||
                (ptr >= 0x100 && ptr <= 0x10b) || (ptr >= 0x120 && ptr <= 0x122) ||
                (ptr >= 0x124 && ptr <= 0x12d) || (ptr >= 0x130 && ptr <= 0x136 && ptr != 0x133);
        }
        if(!is_328p() || ptr < 0x20 || ptr >= 0x100) return true;
        return (ptr >= 0x23 && ptr <= 0x2b) ||
            (ptr >= 0x35 && ptr <= 0x37) ||
            (ptr >= 0x3b && ptr <= 0x48) || ptr == 0x4a || ptr == 0x4b ||
            (ptr >= 0x4c && ptr <= 0x4e) || ptr == 0x50 ||
            ptr == 0x53 || ptr == 0x54 || ptr == 0x55 || ptr == 0x57 ||
            (ptr >= 0x5d && ptr <= 0x61) || ptr == 0x64 || ptr == 0x66 ||
            (ptr >= 0x68 && ptr <= 0x69) || (ptr >= 0x6b && ptr <= 0x70) ||
            (ptr >= 0x78 && ptr <= 0x7c) || (ptr >= 0x7e && ptr <= 0x82) ||
            (ptr >= 0x84 && ptr <= 0x8b) || (ptr >= 0xb0 && ptr <= 0xb4) ||
            ptr == 0xb6 || (ptr >= 0xb8 && ptr <= 0xbd) ||
            (ptr >= 0xc0 && ptr <= 0xc2) || (ptr >= 0xc4 && ptr <= 0xc6);
    }
    uint8_t uart_base() const { return is_328p() ? 0xc0 : reg::addr::UCSR1A; }
    uint32_t adc_mux() const
    {
        if(is_tiny()) return data[tiny().admux] & tiny().mux_mask;
        if(is_2560()) return (data[reg::addr::ADMUX] & 31) |
            ((data[reg::addr::ADCSRB] & 8) << 2);
        return is_328p() ? data[reg::addr::ADMUX] & 15 :
            (data[reg::addr::ADMUX] & 31) | (data[reg::addr::ADCSRB] & 32);
    }

    // Jumperly host transaction hooks.
    uint32_t (*jumperly_i2c)(atmega32u4_t&, uint32_t, uint32_t) = nullptr;
    uint16_t (*jumperly_adc)(atmega32u4_t&, uint32_t, uint32_t) = nullptr;
    bool (*jumperly_gate)(atmega32u4_t&, pqueue_type) = nullptr;
    void (*jumperly_reset)(atmega32u4_t&) = nullptr;
    bool jumperly_blocked = false;
    bool jumperly_twi_host_detached = false;
    uint32_t jumperly_twi_epoch = 0;
    void* jumperly_owner = nullptr;
    uint64_t jumperly_instructions = 0;
    // Grows with everything that can change what the pads show or what the
    // input path makes of them: a store into an I/O register (st), a peripheral
    // event, a change of the sleep mode, a change by the host. While it stands
    // still the host keeps the pad states it has worked out (avr.cpp).
    uint32_t jumperly_pad_epoch = 0;

    // ATmega2560 XMEM transaction-level attachment; never alias internal SRAM.
    // The host callback receives the address driven on the enabled address lines.
    int (*xmem_access)(atmega32u4_t&, uint16_t, bool, uint8_t) = nullptr;
    unsigned xmem_extra_cycles = 0;
    uint16_t xmem_last_address = 0;
    bool xmem_enabled() const { return is_2560() && (data[0x74] & 0x80); }
    uint16_t xmem_address_mask() const {
        unsigned n = data[0x75] & 7;
        return uint16_t(n == 7 ? 0xffu : (0xffffu >> n));
    }
    uint16_t xmem_bus_address(uint16_t ptr) const {
        const uint16_t address_mask = xmem_address_mask();
        const uint8_t released = uint8_t(~(address_mask >> 8));
        const uint8_t ddr = data[reg::addr::DDRC];
        const uint8_t port = data[reg::addr::PORTC];
        const uint8_t pin = data[reg::addr::PINC];
        // XMM releases the high Port C pins back to GPIO. Their resolved
        // pad levels still form the high address bits seen by external RAM.
        const uint8_t gpio = uint8_t((port & ddr) | (pin & ~ddr));
        return uint16_t((ptr & address_mask) | (uint16_t(gpio & released) << 8));
    }
    uint8_t xmem_transfer(uint16_t ptr, bool write, uint8_t value) {
        unsigned srl = (data[0x74] >> 4) & 7;
        bool lower = srl >= 2 && ptr < srl * 0x2000u;
        unsigned waits = (data[0x74] >> (lower ? 0 : 2)) & 3;
        // External SRAM costs one extra cycle per byte before the SRW waits.
        xmem_extra_cycles += 1 + waits;
        xmem_last_address = xmem_bus_address(ptr);
        int result = xmem_access ? xmem_access(*this, xmem_last_address, write, value) : -1;
        if(result >= 0) return uint8_t(result);
        // No device answers. Every read cycle starts with the AVR driving the low
        // address byte on AD7:0 before releasing it (DS40002211A Figure 9-3,
        // Tables 13-4/13-5), so the XMBK bus keeper holds that byte (9.4.2).
        // Without the keeper the floating bus is approximated as 0xFF.
        return (data[0x75] & 0x80) ? uint8_t(xmem_last_address) : 0xff;
    }

    inline uint8_t& gpr(uint8_t n)
    {
        assert(n < 32);
        return data[n];
    }

    uint32_t just_read;
    uint32_t just_written;
    bool io_reg_accessed;

    using ld_handler_t = uint8_t(*)(atmega32u4_t& cpu, uint16_t ptr);
    using st_handler_t = void(*)(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    std::array<ld_handler_t, 512> ld_handlers;
    std::array<st_handler_t, 512> st_handlers;

    template<bool merged>
    ARDENS_FORCEINLINE uint8_t ld(uint16_t ptr)
    {
        check_deref(ptr);
        if(!merged)
            just_read = ptr;
        if(xmem_enabled() && ptr >= data_size())
            return xmem_transfer(ptr, false, 0);
        if(!data_address_valid(ptr)) return 0;
        if(is_tiny())
        {
            const tiny_regs_t& t = tiny();
            if(ptr == t.adcl)
            {
                tiny_adc_low_read = true;
                return data[ptr];
            }
            if(ptr == t.wdtcr)
                return ld_handle_wdtcsr(*this, ptr); // WDCE clears four cycles after it is set.
            if(is_tiny85() && ptr == t.usisr)
                return tiny85_usi_status(); // USIDC follows the SDA pin (absim_tiny85.hpp).
            if(ptr == t.adch)
            {
                // The ADCH read lets the next result into the data registers
                // (DS40002307A 14.3; 2586Q 17.3, p. 124).
                tiny_adc_low_read = false;
                return data[ptr];
            }
        }
        if(ptr < ld_handlers.size())
        {
            if(merged)
                io_reg_accessed = true;
            if(ld_handlers[ptr])
                return ld_handlers[ptr](*this, ptr);
        }
        return data_address_valid(ptr) ? data[ptr] : 0x00;
    }
    ARDENS_FORCEINLINE uint8_t ld(uint16_t ptr) { return ld<false>(ptr); }
    template<bool merged>
    ARDENS_FORCEINLINE void st(uint16_t ptr, uint8_t x)
    {
        check_deref(ptr);
        if(!merged)
            just_written = ptr;
        if(xmem_enabled() && ptr >= data_size()) {
            xmem_transfer(ptr, true, x); return;
        }
        if(!data_address_valid(ptr)) return;
        if(is_tiny())
        {
            const tiny_regs_t& t = tiny();
            // Registers and SRAM have no side effects. The checks below hold
            // only I/O addresses, so a NONE (0) field never matches.
            if(ptr < 0x20 || ptr >= sram_start())
            {
                data[ptr] = x;
                return;
            }
            if(ptr == t.adcl || ptr == t.adch) // ADC result registers are read-only.
                return;
            if(ptr == t.adcsra)
            {
                uint8_t old = data[ptr];
                uint8_t value = x & 0xef;
                if(!(x & 0x10)) value |= old & 0x10;
                if(tiny_adc_busy && (old & 0x40)) value |= 0x40;
                if(!(old & 0x80) && (value & 0x80))
                {
                    tiny_adc_first = true;
                    // The prescaler counts from ADEN (DS40002307A 14.4; 2586Q
                    // 17.5, p. 125).
                    tiny_analog.clock_origin = cycle_count;
                }
                if(!(value & 0x80))
                {
                    value &= ~0x40;
                    tiny_adc_busy = false;
                    peripheral_queue.reschedule(UINT64_MAX, PQ_ADC);
                }
                data[ptr] = value;
                if((value & 0x80) && (x & 0x40) && !(old & 0x40))
                    start_tiny_adc();
                tiny_adc_poll_trigger();
                return;
            }
            // ATtiny85 Timer1, PLL and dead time registers, the ADC and
            // comparator registers of both chips, and the ATtiny85 USI
            // (absim_tiny85.hpp).
            if(ptr >= t.timer1_first && ptr <= t.timer1_last && st_tiny85_timer1(ptr, x))
                return;
            if(st_tiny_analog(ptr, x))
                return;
            if(is_tiny85() && st_tiny85_usi(ptr, x, 0xff))
                return;
            if(ptr == t.didr0) x &= t.didr0_mask;
            else if(ptr == t.pcmsk) x &= 0x3f;
            else if(ptr == t.pinb) // PINB toggles PORTB.
            {
                data[t.portb] ^= x & (RSTDISBL() ? 0x3f : t.reset_portb_mask);
                return;
            }
            else if(ptr == t.ddrb || ptr == t.portb) x &= RSTDISBL() ? 0x3f : t.reset_portb_mask;
            else if(ptr == reg::addr::SPH) x &= t.sph_mask;
            else if(ptr == t.eecr)
            {
                st_handle_tiny_eecr(*this, ptr, x);
                return;
            }
            else if(ptr == t.eearl) x &= uint8_t(t.eeprom_mask);
            // EEAR8 is EEARH bit 0, bits 7:1 read zero (2586Q 5.5.1, p. 20).
            else if(ptr == t.eearh) x &= uint8_t(t.eeprom_mask >> 8);
            else if(ptr == t.wdtcr) // Timed sequence.
            {
                st_handle_wdtcsr(*this, ptr, x);
                return;
            }
            else if(ptr == t.prr) x &= t.prr_mask;
            else if(ptr == t.clkpr)
            {
                st_handle_clkpr(*this, ptr, x);
                return;
            }
            else if(ptr == t.gtccr)
            {
                if(x & 1) tiny_timer_prescaler_cycle = 0; // PSR0
                x &= t.gtccr_mask;
            }
            else if(ptr == t.tccr0a) x &= 0xf3;
            else if(ptr == t.bodcr) x &= 0x03;
            else if(ptr == t.osccal) x &= t.osccal_mask;
            else if(ptr == t.tcnt0) // The write blocks the next timer clock's matches (11.5.2).
                timer0.compare_block_next_tick = true;
            else if(ptr == t.tccr0b)
            {
                // 11.9.2: FOC0A/FOC0B force the compare output in normal and
                // CTC mode only, without the flag or the counter clear; they
                // read as zero.
                const uint8_t wgm = uint8_t((data[t.tccr0a] & 3) | ((x >> 1) & 4));
                if(wgm == 0 || wgm == 2)
                {
                    auto force = [](bool& output, uint8_t com) {
                        if(com == 1) output = !output;
                        else if(com == 2) output = false;
                        else if(com == 3) output = true;
                    };
                    if(x & 0x80) force(timer0.ocA, (data[t.tccr0a] >> 6) & 3);
                    if(x & 0x40) force(timer0.ocB, (data[t.tccr0a] >> 4) & 3);
                }
                x &= 0x0f;
            }
            else if(ptr == t.mcusr) // Flags are write-zero-to-clear.
            {
                data[ptr] &= x & 0x0f;
                return;
            }
            else if(ptr == t.mcucr) x &= t.mcucr_mask;
            else if(ptr == t.spmcsr)
            {
                st_handle_spmcsr(*this, ptr, x);
                return;
            }
            else if(ptr == t.tifr || ptr == t.gifr) // Write-one-to-clear.
            {
                data[ptr] &= ~x;
                // A cleared trigger flag can rise again in this step.
                tiny_adc_poll_trigger();
                return;
            }
            else if(ptr == t.timsk) x &= t.timsk_mask;
            else if(ptr == t.gimsk) x &= 0x60;
            data[ptr] = x;
            return;
        }
        // Every I/O register but the stack pointer and SREG, the USB
        // controller of the ATmega32U4, whose pads are no GPIO, and a DDRx or
        // PORTx (up to PORTG, 0x34) that is given the value it has.
        if(ptr < sram_start() && ptr >= 0x20 &&
           (ptr < reg::addr::SPL || ptr > reg::addr::SREG) &&
           !(ptr <= 0x34 && (ptr - 0x20) % 3 != 0 && data[ptr] == x) &&
           !(is_32u4() && ptr >= reg::addr::UHWCON && ptr <= reg::addr::UEINT))
            ++jumperly_pad_epoch;
        if(ptr < st_handlers.size())
        {
            if(merged)
                io_reg_accessed = true;
            if(st_handlers[ptr])
                return st_handlers[ptr](*this, ptr, x);
        }
        // ATmega32U4 implements RAMPZ0 only (iom32u4.h); ATmega2560
        // implements RAMPZ1:0 for its 256 KiB Flash. Reserved bits read zero.
        if(ptr == 0x5b && !is_328p()) x &= is_2560() ? 3 : 1; // RAMPZ
        if(is_2560())
        {
            if(ptr == 0x5c) x &= 1; // EIND
            if(ptr == 0x75) x &= 0x87;
            if(ptr == reg::addr::EEARH) x &= 0x0f;
        }
        if(data_address_valid(ptr)) data[ptr] = x;
    }
    ARDENS_FORCEINLINE void st(uint16_t ptr, uint8_t x) { st<false>(ptr, x); }

    template<bool merged>
    ARDENS_FORCEINLINE uint8_t ld_ior(uint8_t n)
    {
        return ld<merged>(n + 32);
    }
    ARDENS_FORCEINLINE uint8_t ld_ior(uint8_t n) { return ld_ior<false>(n); }
    template<bool merged>
    ARDENS_FORCEINLINE void st_ior(uint8_t n, uint8_t x)
    {
        st<merged>(n + 32, x);
    }
    ARDENS_FORCEINLINE void st_ior(uint8_t n, uint8_t x) { st_ior<false>(n, x); }

    ARDENS_FORCEINLINE uint16_t gpr_word(uint8_t n)
    {
#if defined(ARDENS_LE)
        assert(n % 2 == 0);
        return *reinterpret_cast<uint16_t const*>(&data[n]);
#else
        uint16_t lo = gpr(n + 0);
        uint16_t hi = gpr(n + 1);
        return lo + hi * 256;
#endif
    }

    ARDENS_FORCEINLINE uint16_t w_word() { return gpr_word(24); }
    ARDENS_FORCEINLINE uint16_t x_word() { return gpr_word(26); }
    ARDENS_FORCEINLINE uint16_t y_word() { return gpr_word(28); }
    ARDENS_FORCEINLINE uint16_t z_word() { return gpr_word(30); }

    // false if the cpu is sleeping
    bool active;
    uint8_t wakeup_cycles; // for tracking interrupt wakeup delay
    bool just_interrupted;
    bool sleep328p = false;
    uint8_t sleep328p_mode = 0;
    uint64_t sleep328p_start_cycle = 0;
    std::array<uint64_t,3> sleep328p_paused{};
    uint64_t clkpr_unlock_until = 0;
    uint64_t watchdog_unlock_until = 0;
    uint32_t clock_divider() const {
        return 1u << std::min<unsigned>(data[is_tiny() ? tiny().clkpr : reg::addr::CLKPR] & 15, 8);
    }
    // The undivided system clock that CLKPR divides: the 16 MHz crystal of
    // the ATmega boards, the tiny chip's RC oscillator, or the ATtiny85's
    // PLL when its low fuse selects it.
    uint32_t source_clock_hz() const
    {
        if(!is_tiny()) return 16000000u;
        return tiny85_pll_clock() ? tiny().pll_clock_hz : tiny().oscillator_hz;
    }
    // CKSEL = 0001: the PLL is the ATtiny85's system clock (2586Q Table 6-1,
    // p. 25; 6.2.2, p. 26). The low fuse changes only before a program is
    // loaded (avr_set_fuse_low), so this holds for a whole run.
    bool tiny85_pll_clock() const { return is_tiny85() && CLKSEL() == 0x1; }
    void enter_sleep328p();
    void leave_sleep328p();
    bool sleep328p_wake_allowed(uint8_t vector) const;
    static void st_handle_clkpr(atmega32u4_t&, uint16_t, uint8_t);
    static uint8_t ld_handle_clkpr(atmega32u4_t&, uint16_t);
    static uint8_t ld_handle_wdtcsr(atmega32u4_t&, uint16_t);

    // SP bits in SPH: all of them, or the tiny chip's (none on a chip
    // without SPH).
    ARDENS_FORCEINLINE uint8_t sph_mask() const
    {
        return is_tiny() ? tiny().sph_mask : 0xff;
    }

    ARDENS_FORCEINLINE uint16_t sp() const
    {
        return (uint16_t)data[reg::addr::SPL] |
            ((uint16_t)(data[reg::addr::SPH] & sph_mask()) << 8);
    }

    uint32_t min_stack; // lowest value for SP
    uint32_t stack_check; // max allowable value for SP
    bool pushed_at_least_once;

    std::bitset<AB_NUM> autobreaks;
    std::bitset<AB_NUM> enabled_autobreaks;
    //autobreak_t autobreak;
    //std::array<bool, AB_NUM> enable_autobreaks;
    ARDENS_FORCEINLINE void autobreak(autobreak_t t)
    {
        (void)t;
#ifndef ARDENS_NO_DEBUGGER
        autobreaks.set(t);
#endif
    }
    ARDENS_FORCEINLINE bool should_autobreak() const
    {
#ifndef ARDENS_NO_DEBUGGER
        return autobreaks.any() && (autobreaks & enabled_autobreaks).any();
#else
        return false;
#endif
    }
    ARDENS_FORCEINLINE bool should_autobreak_gui() const
    {
#ifndef ARDENS_NO_DEBUGGER
        auto ab = autobreaks;
        ab.reset(AB_BREAK);
        return (ab & enabled_autobreaks).any();
#else
        return false;
#endif
    }

    ARDENS_FORCEINLINE void check_deref(uint16_t addr)
    {
        (void)addr;
#ifndef ARDENS_NO_DEBUGGER
        if(addr == 0)
            autobreak(AB_NULL_DEREF);
        else if(addr >= data_size() && !xmem_enabled())
            autobreak(AB_OOB_DEREF);
#endif
    }

    ARDENS_FORCEINLINE void check_stack_overflow(uint16_t tsp)
    {
        (void)tsp;
#ifndef ARDENS_NO_DEBUGGER
        if(!pushed_at_least_once) return;
        // check min stack
        min_stack = std::min<uint32_t>(min_stack, tsp);
        if(tsp < std::max<uint32_t>(stack_check, uint32_t(sram_start())))
            autobreak(AB_STACK_OVERFLOW);
#endif
    }

    ARDENS_FORCEINLINE void check_stack_overflow()
    {
#ifndef ARDENS_NO_DEBUGGER
        check_stack_overflow(sp());
#endif
    }

    ARDENS_FORCEINLINE void push(uint8_t x)
    {
        uint16_t tsp = sp();
        st(tsp, x);
        --tsp;
        data[reg::addr::SPL] = uint8_t(tsp >> 0);
        if(uint8_t mask = sph_mask()) data[reg::addr::SPH] = uint8_t(tsp >> 8) & mask;
        pushed_at_least_once = true;
        check_stack_overflow(tsp);
    }

    ARDENS_FORCEINLINE uint8_t pop()
    {
        uint16_t tsp = sp();
        ++tsp;
        uint8_t x = ld(tsp);
        data[reg::addr::SPL] = uint8_t(tsp >> 0);
        if(uint8_t mask = sph_mask()) data[reg::addr::SPH] = uint8_t(tsp >> 8) & mask;
        return x;
    }

    void push_pc(uint32_t address)
    {
        push(uint8_t(address));
        push(uint8_t(address >> 8));
        if(is_2560()) push(uint8_t(address >> 16));
    }
    uint32_t pop_pc()
    {
        uint32_t high = is_2560() ? uint32_t(pop()) << 16 : 0;
        uint32_t mid = uint32_t(pop()) << 8;
        return (high | mid | pop()) & (is_2560() || is_tiny() ? pc_mask() : 0xffffu);
    }

    std::array<uint8_t, MAX_PROG_SIZE_BYTES> prog; // program flash memory
    std::array<uint8_t, MAX_EEPROM_SIZE_BYTES> eeprom; // EEPROM
    std::bitset<MAX_EEPROM_SIZE_BYTES> eeprom_modified_bytes;
    bool eeprom_modified;
    bool eeprom_dirty;

    // SREG after previous instruction (used for interrupt bit)
    uint8_t prev_sreg;

    uint32_t pc;                       // word program counter

    uint32_t executing_instr_pc;

    static constexpr size_t MAX_STACK_FRAMES = 1280;
    struct stack_frame_t 
    {
        uint64_t cycle;
        uint32_t pc;
        uint16_t sp;
    };
    std::array<stack_frame_t, MAX_STACK_FRAMES> stack_frames;
    uint32_t num_stack_frames;
    ARDENS_FORCEINLINE void push_stack_frame(uint32_t ret_addr)
    {
        (void)ret_addr;
#ifndef ARDENS_NO_DEBUGGER
        if(num_stack_frames < stack_frames.size())
            stack_frames[num_stack_frames++] = { cycle_count, ret_addr, sp() };
#endif
    }
    ARDENS_FORCEINLINE void pop_stack_frame()
    {
#ifndef ARDENS_NO_DEBUGGER
        auto tsp = sp();
        while(num_stack_frames > 0)
        {
            auto f = stack_frames[num_stack_frames - 1];
            if(f.sp > tsp) break;
            --num_stack_frames;
        }
#endif
    }

    static constexpr int MAX_INSTR_CYCLES = 5;

    uint32_t last_addr;
    uint32_t num_instrs;
    uint32_t num_instrs_total;
    bool no_merged;
    std::array<avr_instr_t, MAX_PROG_SIZE_BYTES / 2> decoded_prog;
    std::array<avr_instr_t, MAX_PROG_SIZE_BYTES / 2> merged_prog; // decoded and merged instrs
    std::array<disassembled_instr_t, MAX_PROG_SIZE_BYTES / 2> disassembled_prog;
    bool program_loaded;
    bool decoded;
    void decode();
    // The instruction in the words w0 and w1 (the second only counts for one of
    // two words), as this device knows it.
    avr_instr_t decode_words(uint16_t w0, uint16_t w1) const;
    void merge_instrs();
    size_t addr_to_disassembled_index(uint32_t addr);

    // Port C of an Arduboy only drives its speaker, so PINC follows the latch.
    // A host works PINC out from the pads, as every PINx (avr.cpp).
    void latch_to_pinc()
    {
        if(jumperly_owner == nullptr) data[reg::addr::PINC] = data[reg::addr::PORTC];
    }
    static void st_handle_pin(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void mega_ext_st(atmega32u4_t&, uint16_t, uint8_t);
    static void st_handle_ddrd(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void st_handle_port(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);

    static void st_handle_prr0(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void st_handle_prr1(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void st_handle_gtccr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);

    pqueue peripheral_queue;

    static void st_handler_timsk(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);

    // timer0/1/3 shared synchronous timer domain
    struct timer_sync_t
    {
        uint64_t prev_update_cycle;
        uint64_t next_update_cycle;
        uint32_t prescaler_cycle;
        template<class A> void serialize(A& a)
        {
            a(prev_update_cycle, next_update_cycle, prescaler_cycle);
        }
    };
    timer_sync_t timer_sync;

    // timer0
    struct timer8_t
    {
        uint64_t next_update_cycle;
        uint32_t divider;
        uint32_t top;
        uint32_t tov;
        uint32_t tcnt;
        uint32_t ocrNa;
        uint32_t ocrNb;
        uint32_t ocrNa_buffer;
        uint32_t ocrNb_buffer;
        bool phase_correct;
        bool fast_pwm;
        bool count_down;
        bool update_ocrN_at_top;
        bool compare_block_next_tick;
        bool ocA = false, ocB = false;
        template<class A> void serialize(A& a)
        {
            a(next_update_cycle);
            a(divider);
            a(top, tov, tcnt, ocrNa, ocrNb);
            a(ocrNa_buffer, ocrNb_buffer);
            a(phase_correct, fast_pwm, count_down);
            a(update_ocrN_at_top, compare_block_next_tick);
        }
    };
    timer8_t timer0;
    timer8_t timer2{};
    uint32_t timer2_prescaler_cycle = 0;
    uint32_t tiny_timer_prescaler_cycle = 0;
    // T0 synchronizer and edge detector stages, bit 0 the newest sample.
    uint8_t tiny_t0_sync = 0;
    void update_tiny_timer(uint32_t cycles);
    // ATtiny85 Timer1 with its PLL clock and the dead time generator
    // (2586Q 12, 14); the behaviour is in absim_tiny85.hpp.
    struct tiny85_timer1_t
    {
        uint64_t last_cycle;  // CPU cycle Timer1 is accounted up to
        uint64_t pck_rem;     // PCK remainder, in 1/source_clock_hz() units
        uint32_t prescaler;   // 14-bit prescaler, in T1CK clocks
        uint32_t to_event;    // timer clocks until the next counter event
        uint8_t ocr1a, ocr1b; // compare values in use (PWM latches them)
        bool oc1a, oc1b;      // OC1A and OC1B ahead of the dead time generator
    };
    struct tiny85_pwm_t { double frequency, duty; };
    tiny85_timer1_t tiny85_t1{};
    void tiny85_timer1_reset();
    void tiny85_timer1_update();
    void tiny85_timer1_clock();
    void tiny85_timer1_schedule();
    bool st_tiny85_timer1(uint16_t ptr, uint8_t x);
    int tiny85_timer1_output(unsigned gpio) const;
    tiny85_pwm_t tiny85_timer1_pwm(unsigned gpio) const;
    // ADC and analog comparator of both tiny chips (DS40002307A 13, 14;
    // 2586Q 16, 17) beyond the conversion engine; absim_tiny85.hpp.
    struct tiny_analog_t
    {
        uint64_t clock_origin; // CPU cycle the ADC prescaler counts from (ADEN, trigger)
        uint16_t result;       // conversion result the data registers present
        bool trigger_high;     // auto trigger signal at the last poll
        bool refs_changed;     // REFS written: the next conversion takes 25 ADC clocks
        bool aco_valid;        // ACO holds a comparison made since the reset
    };
    tiny_analog_t tiny_analog{};
    void tiny_analog_reset();
    void tiny_adc_show();
    uint32_t tiny_adc_request_mux() const;
    uint32_t tiny_adc_request_refs() const;
    bool st_tiny_analog(uint16_t ptr, uint8_t x);
    bool tiny_adc_trigger_level() const;
    void tiny_adc_poll_trigger();
    bool tiny_comparator_active() const;
    unsigned tiny_comparator_negative() const;
    void tiny_comparator_update(int32_t ain0_mv, int32_t negative_mv);
    // ATtiny85 USI at pin level (2586Q 15); absim_tiny85.hpp.
    struct tiny85_usi_t
    {
        uint8_t pads;    // USCK/SCL and DI/SDA pad levels last seen (port B mask)
        bool pads_valid; // pads holds a sample (not yet after a reset)
        bool usiclk;     // USICLK as written: with USICS1 the counter clock select
        bool latch;      // output latch: USIDR bit 7 for DO or SDA
        bool start_hold; // start detector SCL hold (Figure 15-6)
    };
    tiny85_usi_t tiny85_usi{};
    void tiny85_usi_reset();
    bool st_tiny85_usi(uint16_t ptr, uint8_t x, uint8_t mask);
    uint8_t tiny85_usi_status() const;
    bool tiny85_usi_pads(uint8_t pads);
    void tiny85_usi_timer0_match();
    int tiny85_usi_output(unsigned gpio) const;
    int tiny85_usi_open_drain(unsigned gpio) const;
    bool tiny85_usi_requests(bool overflow) const;
    bool tiny85_usi_stopped() const;
    bool tiny85_usi_scl_hold() const;
    void tiny85_usi_edge(uint8_t next);
    void tiny85_usi_shift();
    void tiny85_usi_count();
    void tiny85_usi_latch();
    // Called by the board adapter with the synchronizer's actual sample cycle,
    // not the later instruction boundary at which the host observes it.
    void timer_external_clock_edge(unsigned timer_number, bool rising,
        uint64_t sample_cycle = UINT64_MAX, bool clock_running = true);
    void timer1_capture_sample(bool level, bool from_comparator = false,
        uint64_t sample_cycle = UINT64_MAX, bool clock_running = true);
    void timer3_capture_sample(bool level, uint64_t sample_cycle = UINT64_MAX,
        bool clock_running = true);
    void timer4_capture_sample(bool level, uint64_t sample_cycle = UINT64_MAX,
        bool clock_running = true);
    void timer5_capture_sample(bool level, uint64_t sample_cycle = UINT64_MAX,
        bool clock_running = true);
    // Comparator calls this on every ACO change; ACIC source selection is checked here.
    void timer1_capture_edge(bool high);
    static void timer2_handle_st_regs(atmega32u4_t&, uint16_t, uint8_t);
    static void timer2_handle_st_tcnt(atmega32u4_t&, uint16_t, uint8_t);
    static void timer2_handle_st_tifr(atmega32u4_t&, uint16_t, uint8_t);
    static void timer2_handle_st_assr(atmega32u4_t&, uint16_t, uint8_t);
    static void timer0_handle_st_regs(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void timer0_handle_st_tifr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void timer0_handle_st_tcnt(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static uint8_t timer0_handle_ld_tcnt(atmega32u4_t& cpu, uint16_t ptr);
    void update_sync_timers();
    void update_timer0();

    // timer 1 or 3
    struct timer16_t
    {
        uint64_t next_update_cycle;
        uint32_t divider;
        uint32_t top;
        uint32_t tov;
        uint32_t tcnt;
        uint32_t ocrNa;
        uint32_t ocrNb;
        uint32_t ocrNc;
        uint32_t ocrNa_buffer;
        uint32_t ocrNb_buffer;
        uint32_t ocrNc_buffer;
        uint32_t icrN;
        uint32_t tifrN_addr;
        uint32_t timskN_addr;
        uint32_t prr_addr;
        uint32_t prr_mask;
        uint32_t base_addr;
        uint32_t com3a;
        uint8_t temp; // reg for 16-bit access
        uint8_t delayed_tifr_flags;
        bool phase_correct;
        bool count_down;
        bool update_ocrN_at_top;
        bool update_ocrN_at_bottom;
        bool fast_pwm;
        bool top_source_icr;
        bool compare_block_next_tick;
        bool ocA = false, ocB = false, ocC = false;
        bool capture_pin_level = false, capture_comparator_level = false;
        bool capture_last_level = false, capture_initialized = false;
        bool capture_pending = false, capture_pending_level = false;
        uint64_t capture_pending_cycle = 0;
        template<class A> void serialize(A& a)
        {
            a(next_update_cycle);
            a(divider);
            a(top, tov, tcnt, ocrNa, ocrNb, ocrNc);
            a(ocrNa_buffer, ocrNb_buffer, ocrNc_buffer, icrN);
            a(tifrN_addr, timskN_addr, prr_addr, prr_mask, base_addr);
            a(com3a, temp, delayed_tifr_flags);
            a(phase_correct, count_down);
            a(update_ocrN_at_top, update_ocrN_at_bottom);
            a(fast_pwm, top_source_icr, compare_block_next_tick);
            // These are live hardware states, not derivable from the guest
            // registers alone. Preserve pending synchronized capture samples
            // and output latches across save-state/time-travel restoration.
            a(ocA, ocB, ocC);
            a(capture_pin_level, capture_comparator_level);
            a(capture_last_level, capture_initialized);
            a(capture_pending, capture_pending_level, capture_pending_cycle);
        }
    };
    static void timer1_handle_st_regs(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void timer3_handle_st_regs(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void timer1_handle_st_tifr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void timer3_handle_st_tifr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static uint8_t timer1_handle_ld_regs(atmega32u4_t& cpu, uint16_t ptr);
    static uint8_t timer3_handle_ld_regs(atmega32u4_t& cpu, uint16_t ptr);
    void update_timer1();
    void update_timer3();

    timer16_t timer1;
    timer16_t timer3;
    timer16_t timer4mega{};
    timer16_t timer5{};
    static void mega_timer45_st(atmega32u4_t&, uint16_t, uint8_t);
    static uint8_t mega_timer45_ld(atmega32u4_t&, uint16_t);
    static void mega_timer45_tifr(atmega32u4_t&, uint16_t, uint8_t);

    // timer 4
    struct timer10_t
    {
        uint64_t prev_update_cycle;
        uint64_t next_update_cycle;
        uint32_t source_cycle;
        uint32_t divider_cycle;
        uint32_t divider;
        uint32_t top;
        uint32_t tov;
        uint32_t tcnt;
        uint32_t ocrNa_next;
        uint32_t ocrNb_next;
        uint32_t ocrNc_next;
        uint32_t ocrNd_next;
        uint32_t ocrNa;
        uint32_t ocrNb;
        uint32_t ocrNc;
        uint32_t ocrNd;
        uint32_t com4a;
        uint8_t tc4h_latch;
        bool tlock;
        bool enhc;
        bool phase_correct;
        bool count_down;
        bool update_ocrN_at_top;
        bool update_ocrN_at_bottom;
        uint8_t update_ocrN_at_top_mask;
        uint8_t update_ocrN_at_bottom_mask;
        bool tlock_release_pending;
        bool compare_block_next_tick;
        bool tcnt_write_pending;
        bool tcnt_write_pending_seen;
        bool ocA = false, ocB = false, ocD = false;
        uint32_t start_delay_cycles;
        uint32_t tcnt_write_value;
        struct dead_pair_t {
            bool active = false, raw = false, primary = false, complement = false;
            uint32_t pending = 0;
            template<class A> void serialize(A& a) {
                a(active, raw, primary, complement, pending);
            }
        };
        std::array<dead_pair_t,3> dead_pairs{};
        bool fault_level = false, fault_pending = false;
        uint64_t fault_due = 0;
        template<class A> void serialize(A& a)
        {
            a(prev_update_cycle, next_update_cycle);
            a(source_cycle, divider_cycle, divider);
            a(top, tov, tcnt);
            a(ocrNa, ocrNa_next);
            a(ocrNb, ocrNb_next);
            a(ocrNc, ocrNc_next);
            a(ocrNd, ocrNd_next);
            a(com4a, tc4h_latch);
            a(tlock, enhc, phase_correct, count_down);
            a(update_ocrN_at_top, update_ocrN_at_bottom);
            a(update_ocrN_at_top_mask, update_ocrN_at_bottom_mask);
            a(tlock_release_pending);
            a(compare_block_next_tick, tcnt_write_pending, tcnt_write_pending_seen);
            a(start_delay_cycles);
            a(tcnt_write_value);
            a(ocA, ocB, ocD);
            for(auto& pair : dead_pairs) a(pair);
            a(fault_level, fault_pending, fault_due);
        }
    };
    static void timer4_handle_st_ocrN(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void timer4_handle_st_regs(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void timer4_handle_st_tifr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static uint8_t timer4_handle_ld_tcnt(atmega32u4_t& cpu, uint16_t ptr);
    void update_timer4();
    void timer4_fault_sample(bool pin, bool comparator, uint64_t sample_cycle);
    bool timer4_deadtime_enabled(unsigned channel) const;
    timer10_t timer4;

    // LEDs
    uint8_t led_tx() const;
    uint8_t led_rx() const;
    void led_rgb(uint8_t& r, uint8_t& g, uint8_t& b) const;

    // PLL
    uint64_t pll_prev_cycle;
    uint64_t pll_lock_cycle;
    uint32_t pll_num12; // numerator /12 of pll cycles per main cycle
    bool pll_busy;
    void update_pll();
    void pll_schedule();
    static void pll_handle_st_pllcsr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);

    // SPI
    bool spsr_read_after_transmit; // pending SPIF acknowledgment
    bool spi_busy;
    bool spi_wcol_read; // pending WCOL acknowledgment
    bool spi_fast_transfer; // F_CPU/2 timing captured when the transfer starts
    bool spi_data_latched;
    // ATmega328P slave shift register and separate receive buffer (SPDR).
    bool spi_slave_busy;
    uint8_t spi_slave_tx;
    uint8_t spi_slave_rx;
    uint8_t spi_data_byte;
    uint8_t spi_datain_byte;
    uint64_t spi_done_cycle;
    uint64_t spi_transmit_zero_cycle; // retained boundary for same-cycle writes
    uint64_t spi_flag_cycle; // delayed SPIF can overlap the next transfer
    uint32_t spi_clock_cycles;
    void update_spi();
    static void spi_handle_st_spcr_or_spsr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void spi_handle_st_spdr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static uint8_t spi_handle_ld_spsr(atmega32u4_t& cpu, uint16_t ptr);
    static uint8_t spi_handle_ld_spdr(atmega32u4_t& cpu, uint16_t ptr);

    // TWI
    enum
    {
        TWI_MODE_IDLE,
        TWI_MODE_MASTER_TX,
        TWI_MODE_MASTER_RX,
        TWI_MODE_SLAVE_RX,
        TWI_MODE_SLAVE_TX,
    };
    enum
    {
        TWI_PENDING_NONE,
        TWI_PENDING_START,
        TWI_PENDING_STOP,
        TWI_PENDING_ADDRESS,
        TWI_PENDING_WRITE,
        TWI_PENDING_READ,
    };
    i2c_link_adapter_t* twi_adapter;
    uint8_t twi_adapter_endpoint;
    uint64_t twi_prev_cycle;
    uint64_t twi_done_cycle;
    uint8_t twi_mode;
    uint8_t twi_pending;
    uint8_t twi_status;
    uint8_t twi_address;
    bool twi_busy;
    bool twi_started;
    bool twi_repeated_start;
    bool twi_reading;
    bool twi_general_call;
    bool twi_pull_scl_low;
    bool twi_pull_sda_low;
    bool twi_external_scl_low;
    bool twi_external_sda_low;
    void update_twi();
    void twi_schedule(uint8_t pending, uint32_t cycles);
    void twi_finish_status(uint8_t status);
    uint32_t twi_byte_cycles() const;
    void twi_handle_prr0(uint8_t x);
    twi_wire_state_t twi_wire_state() const;
    twi_wire_state_t twi_drive_state() const;
    twi_wire_state_t twi_drive_state_at(uint64_t sample_cycle) const;
    void set_twi_external_lines(bool scl_low, bool sda_low);
    void attach_i2c_adapter(i2c_link_adapter_t* link, uint8_t endpoint);
    static uint8_t twi_handle_ld_pind(atmega32u4_t& cpu, uint16_t ptr);
    bool twi_slave_claims_address(uint8_t address, bool general_call) const;
    bool twi_slave_can_address(uint8_t address, bool general_call) const;
    bool twi_slave_ready() const;
    bool twi_slave_address(uint8_t address, bool read, bool general_call);
    bool twi_slave_write(uint8_t data);
    uint8_t twi_slave_read(bool master_ack);
    void twi_slave_stop();
    static void twi_handle_st_twcr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void twi_handle_st_twsr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void twi_handle_st_twdr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void twi_handle_st_twar_or_twamr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);

    // EEPROM
    uint64_t eeprom_prev_cycle;
    uint32_t eeprom_clear_eempe_cycles;
    uint32_t eeprom_write_addr;
    uint32_t eeprom_write_data;
    uint32_t eeprom_program_cycles;
    bool eeprom_busy;
    void update_eeprom();
    static void eeprom_handle_st_eecr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);

    // ADC
    uint64_t adc_prev_cycle;
    uint32_t adc_prescaler_cycle;
    uint32_t adc_cycle;
    uint32_t adc_ref;
    uint32_t adc_result;
    uint32_t adc_seed;
    bool adc_busy;
    bool adc_nondeterminism;

    // The tiny chips' ADC and EEPROM use different register addresses and
    // timing from the larger AVR profiles, so their small state machines are
    // kept separate from the shared peripheral models.
    // Tiny pad levels before the PINB synchronizer (8126 and 2586Q 10.2.4).
    uint8_t tiny_pad_levels = 0;
    bool tiny_adc_busy = false;
    bool tiny_adc_sampled = false;
    bool tiny_adc_first = true;
    bool tiny_adc_low_read = false;
    uint8_t tiny_adc_mux = 0;
    uint8_t tiny_adc_admux = 0;
    uint16_t tiny_adc_sample = 0;
    uint64_t tiny_adc_sample_cycle = 0;
    uint64_t tiny_adc_end_cycle = 0;
    // `triggered`: an auto trigger edge; `continuous`: free running, right
    // after the previous conversion. Both shape the ATtiny85 timing only.
    void start_tiny_adc(bool triggered = false, bool continuous = false);
    void update_tiny_adc();
    static void st_handle_tiny_eecr(atmega32u4_t&, uint16_t, uint8_t);
    // EEARH:EEARL within the EEPROM; the ATtiny13A has EEARL only.
    uint16_t tiny_eeprom_address() const
    {
        const tiny_regs_t& t = tiny();
        uint16_t address = data[t.eearl];
        if(t.eearh != tiny_regs_t::NONE) address |= uint16_t(data[t.eearh] << 8);
        return uint16_t(address & t.eeprom_mask);
    }
    uint64_t tiny_eeprom_master_enable_until = 0;
    uint64_t tiny_eeprom_done_cycle = 0;
    uint16_t tiny_eeprom_pending_addr = 0;
    uint8_t tiny_eeprom_pending_data = 0xff;
    uint8_t tiny_eeprom_pending_mode = 0;
    bool tiny_eeprom_write_pending = false;
    void update_tiny_eeprom();

    // ATmega328P ADC: separate sample-and-hold and conversion-complete events.
    bool adc328p_first = true;
    bool adc328p_sampled = false;
    bool adc328p_locked = false;
    bool adc328p_trigger_high = false;
    uint64_t adc328p_clock_origin = 0;
    uint64_t adc328p_sample_cycle = 0;
    uint64_t adc328p_end_cycle = 0;
    uint8_t adc328p_admux = 0;
    uint8_t adc_latched_mux = 0;
    uint16_t adc328p_sample = 0;
    void adc328p_start(bool triggered, bool continuous = false);
    void adc328p_update();
    void adc328p_poll_trigger();
    bool adc328p_trigger_level() const;
    static void adc328p_st_adcsrb(atmega32u4_t&, uint16_t, uint8_t);
    static uint8_t adc328p_ld_result(atmega32u4_t&, uint16_t);
    static void adc328p_st_admux(atmega32u4_t&, uint16_t, uint8_t);
    static void adc328p_ignore_result_write(atmega32u4_t&, uint16_t, uint8_t);
    static void adc328p_st_acsr(atmega32u4_t&, uint16_t, uint8_t);
    void update_adc();
    void adc_schedule();
    void adc_handle_prr0(uint8_t x);
    static void adc_st_handle_adcsra(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);

    // sound
    static constexpr int SOUND_CYCLES = 320;
    static constexpr int16_t SOUND_GAIN = 2000;
    uint64_t sound_prev_cycle;
    uint32_t sound_cycle;
    uint32_t sound_enabled; // bitmask of pins 1 and 2
    bool sound_pwm;
    int16_t sound_pwm_val;
    std::vector<int16_t> sound_buffer;
    static void sound_st_handler_ddrc(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    void update_sound();

    // serial / USB
    std::vector<uint8_t> serial_bytes;
    struct usb_bank_t
    {
        std::array<uint8_t, 512> data;
        uint16_t length;
        uint16_t offset;
        bool ready;

        template<class A> void serialize(A& a)
        {
            a(data, length, offset, ready);
        }
    };
    struct usb_endpoint_t
    {
        uint8_t ueintx;
        uint8_t ueconx;
        uint8_t uecfg0x;
        uint8_t uecfg1x;
        uint8_t uesta0x;
        uint8_t uesta1x;
        uint8_t ueienx;
        uint8_t uebclx;
        uint8_t uebchx;
        std::array<usb_bank_t, 2> banks;
        uint16_t size;
        uint16_t dpram_offset;
        uint8_t bank_count;
        uint8_t cpu_bank;
        uint8_t host_bank;
        bool allocated;

        template<class A> void serialize(A& a)
        {
            a(ueintx, ueconx);
            a(uesta0x, uesta1x);
            a(uecfg0x, uecfg1x);
            a(ueienx, uebclx, uebchx);
            a(banks, size, dpram_offset, bank_count, cpu_bank, host_bank, allocated);
        }
    };
    struct usb_control_transfer_t
    {
        enum stage_t : uint8_t
        {
            STAGE_IDLE,
            STAGE_SETUP,
            STAGE_DATA_IN,
            STAGE_DATA_OUT,
            STAGE_STATUS_IN,
            STAGE_STATUS_OUT,
        };

        std::array<uint8_t, 8> setup;
        std::array<uint8_t, 64> out_data;
        uint16_t out_length;
        uint16_t out_offset;
        uint16_t in_expected;
        uint16_t in_drained;
        uint8_t request;
        uint8_t stage;
        bool active;

        template<class A> void serialize(A& a)
        {
            a(setup, out_data, out_length, out_offset);
            a(in_expected, in_drained, request, stage, active);
        }
    };
    struct usb_fake_host_t
    {
        enum phase_t : uint8_t
        {
            PHASE_IDLE,
            PHASE_SET_ADDRESS,
            PHASE_DEVICE_DESCRIPTOR,
            PHASE_CONFIGURATION_HEADER,
            PHASE_CONFIGURATION_DESCRIPTOR,
            PHASE_SET_CONFIGURATION,
            PHASE_SET_LINE_ENCODING,
            PHASE_SET_CONTROL_LINE_STATE,
            PHASE_ENUMERATED,
        };

        uint64_t next_cycle;
        uint8_t phase;
        uint8_t address;
        bool attached;
        bool reset_sent;
        bool configured;
        bool line_encoding_set;
        bool control_line_state_set;
        bool cdc_present;
        uint8_t hid_in_mask;
        uint8_t hid_out_mask;
        std::array<uint8_t, 7> hid_interval;
        uint16_t configuration_length;
        uint16_t descriptor_length;
        std::array<uint8_t, 512> descriptor;

        template<class A> void serialize(A& a)
        {
            a(next_cycle, phase, address, attached, reset_sent);
            a(configured, line_encoding_set, control_line_state_set);
            a(cdc_present, hid_in_mask, hid_out_mask, hid_interval);
            a(configuration_length, descriptor_length, descriptor);
        }
    };
    struct usb_state_t
    {
        enum device_phase_t : uint8_t
        {
            DEVICE_DETACHED,
            DEVICE_ATTACHED,
            DEVICE_DEFAULT,
            DEVICE_ADDRESSED,
            DEVICE_CONFIGURED,
        };
        usb_bus_state_t bus_state = USB_BUS_CONNECTED;
        std::array<usb_endpoint_t, 8> endpoints;
        std::array<usb_bank_t, 7> hid_in_packets;
        usb_control_transfer_t control;
        usb_fake_host_t host;
        std::array<uint8_t, 832> dpram;
        uint64_t next_sof_cycle;
        uint64_t next_reset_cycle;
        uint64_t next_update_cycle;
        uint64_t next_suspend_cycle;
        uint64_t next_resume_cycle;
        uint16_t frame_number;
        uint8_t selected_endpoint;
        uint8_t uerst;
        uint8_t device_phase;
        bool suspended;
        bool host_suspend_requested;

        template<class A> void serialize(A& a)
        {
            a(bus_state, endpoints, hid_in_packets, control, host, dpram);
            a(next_sof_cycle, next_reset_cycle, next_update_cycle);
            a(next_suspend_cycle, next_resume_cycle);
            a(frame_number, selected_endpoint, uerst, device_phase);
            a(suspended, host_suspend_requested);
        }
    };
    usb_state_t usb;
    static void usb_st_handler(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static uint8_t usb_ld_handler(atmega32u4_t& cpu, uint16_t ptr);
    void set_usb_vbus(bool connected, bool signal_transition = true);
    void set_usb_suspend(bool suspended);
    int usb_host_read(uint8_t endpoint, uint8_t* data, uint16_t capacity);
    bool usb_host_write(uint8_t endpoint, uint8_t const* data, uint16_t length);
    void update_usb();
    void reset_usb();

    // SPM
    uint64_t spm_prev_cycle;
    bool spm_busy;
    uint8_t spm_en_cycles;
    enum
    {
        SPM_OP_NONE,
        SPM_OP_PAGE_LOAD,
        SPM_OP_PAGE_ERASE,
        SPM_OP_PAGE_WRITE,
        SPM_OP_BLB_SET,
        SPM_OP_RWW_EN,
        SPM_OP_SIG_READ,
    };
    uint8_t spm_op;
    uint32_t spm_cycles;
    std::array<uint8_t, 128> spm_buffer;
    static void st_handle_spmcsr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    void execute_spm();
    void update_spm();
    void erase_spm_buffer() { memset(spm_buffer.data(), 0xff, spm_buffer.size()); }

    // watchdog
    uint32_t watchdog_divider;
    uint32_t watchdog_divider_cycle;
    uint64_t watchdog_prev_cycle;
    uint64_t watchdog_next_cycle;
    static void st_handle_mcucr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void st_handle_mcusr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    static void st_handle_wdtcsr(atmega32u4_t& cpu, uint16_t ptr, uint8_t x);
    void update_watchdog_prescaler();
    void update_watchdog();

    void schedule_interrupt_check();
    void check_all_interrupts();
    void check_328p_interrupts();
    void check_2560_interrupts();
    bool check_interrupt(uint8_t vector, uint8_t flag, uint8_t& tifr);

    uint64_t cycle_count;

    // lock bits
    uint8_t lock;

    // fuses
    uint8_t fuse_lo;
    uint8_t fuse_hi;
    uint8_t fuse_ext;

    // ATtiny85 fuses (2586Q Tables 20-3 to 20-5, p. 148-149) keep the
    // ATmega positions for SPIEN, WDTON, EESAVE, CKDIV8, CKOUT, SUT and
    // CKSEL; RSTDISBL is high fuse bit 7 and SELFPRGEN extended fuse bit 0.
    // Neither tiny has a boot section, JTAG, OCD or HWB.
    inline bool HWBE   () const { return !is_tiny() && (fuse_ext & (1 << 3)) == 0; }

    inline bool OCDEN  () const { return !is_tiny() && (fuse_hi & (1 << 7)) == 0; }
    inline bool JTAGEN () const { return !is_tiny() && (fuse_hi & (1 << 6)) == 0; }
    inline bool SPIEN  () const { return is_tiny13a() ? (fuse_lo & (1 << 7)) == 0 : (fuse_hi & (1 << 5)) == 0; }
    inline bool WDTON  () const { return is_tiny13a() ? (fuse_lo & (1 << 5)) == 0 : (fuse_hi & (1 << 4)) == 0; }
    inline bool EESAVE () const { return is_tiny13a() ? (fuse_lo & (1 << 6)) == 0 : (fuse_hi & (1 << 3)) == 0; }
    inline bool BOOTRST() const { return !is_tiny() && (fuse_hi & (1 << 0)) == 0; }
    inline bool RSTDISBL() const
    {
        return is_tiny13a() ? (fuse_hi & 1) == 0 : is_tiny85() && (fuse_hi & (1 << 7)) == 0;
    }
    inline bool SELFPRGEN() const
    {
        return is_tiny13a() ? (fuse_hi & (1 << 4)) == 0 : is_tiny85() ? (fuse_ext & 1) == 0 : true;
    }

    inline bool CKDIV8 () const { return is_tiny13a() ? (fuse_lo & (1 << 4)) == 0 : (fuse_lo & (1 << 7)) == 0; }
    inline bool CKOUT  () const { return !is_tiny13a() && (fuse_lo & (1 << 6)) == 0; }

    inline uint8_t BOOTSZ() const { return is_tiny() ? 0 : (fuse_hi >> 1) & 0x3; }
    inline uint8_t SUT   () const { return is_tiny13a() ? (fuse_lo >> 2) & 0x3 : (fuse_lo >> 4) & 0x3; }
    inline uint8_t CLKSEL() const { return is_tiny13a() ? fuse_lo & 0x3 : fuse_lo & 0xf; }
    inline uint8_t signature_byte(uint8_t index) const
    {
        static constexpr uint8_t mega32u4_signature[] = { 0x1e, 0x95, 0x87 };
        static constexpr uint8_t mega328p_signature[] = { 0x1e, 0x95, 0x0f };
        static constexpr uint8_t mega2560_signature[] = { 0x1e, 0x98, 0x01 };
        if(index >= 3) return 0;
        if(is_tiny()) return tiny().signature[index];
        if(is_2560()) return mega2560_signature[index];
        if(is_328p()) return mega328p_signature[index];
        return mega32u4_signature[index];
    }
    
    inline uint32_t bootloader_address() const
    {
        if(is_tiny()) return 0; // No boot section.
        if(is_2560()) return 0x20000u - (4096u >> BOOTSZ());
        static uint16_t const ADDRS[4] = { 0x3800, 0x3c00, 0x3e00, 0x3f00 };
        return ADDRS[BOOTSZ() & 3];
    }

    void reset();
    void soft_reset(bool power_on = false); // external reset or WDT unless power-on

    // execute at least one cycle (return how many cycles were executed)
    bool advance_peripherals();
    uint32_t advance_cycle();

    // update delayed peripheral states
    void update_all();
};

struct display_t
{
    std::array<uint8_t, 8192> filtered_pixels;
    std::array<uint16_t, 8192> filtered_pixel_counts;

    enum type_t
    {
        SSD1306,
        SSD1309,
        SH1106,
    };
    type_t type;

    // moving average
    static constexpr int MAX_PIXEL_HISTORY = 4;
    std::array<std::array<uint8_t, 8192>, MAX_PIXEL_HISTORY> pixels;
    int pixel_history_index;
    bool enable_filter;

    // physical display RAM
    std::array<uint8_t, 1024> ram;

    // segment driver current at 0xff contrast in mA
    // Arduboy: 195uA (0.195)
    float ref_segment_current;
    float current_limit_slope;
    static constexpr float MAX_DRIVER_CURRENT = 15.f;
    bool enable_current_limiting;
    float prev_row_drive;

    uint8_t contrast;
    bool entire_display_on;
    bool inverse_display;
    bool display_on;
    bool enable_charge_pump;

    // memory addressing mode
    enum class addr_mode
    {
        HORIZONTAL,
        VERTICAL,
        PAGE,
        INVALID
    } addressing_mode;

    // for horizontal or vertical addressing mode
    uint8_t col_start;
    uint8_t col_end;
    uint8_t page_start;
    uint8_t page_end;

    uint8_t mux_ratio;

    uint8_t display_offset;
    uint8_t display_start;

    bool com_scan_direction; // true: right-to-left
    bool alternative_com;
    bool com_remap;
    bool segment_remap;

    // Fosc values for each of the 16 command settings
    uint8_t fosc_index;
    uint8_t divide_ratio;
    uint8_t phase_1;
    uint8_t phase_2;
    uint8_t vcomh_deselect;

    double fosc() const;
    double refresh_rate() const;

    void reset();

    void update_clocking();

    // display refresh state
    uint8_t row;
    uint8_t row_cycle;
    uint8_t cycles_per_row;
    uint64_t ps_per_clk;

    void update_pixels_row();
    void filter_pixels();

    uint64_t ps_rem;

    bool processing_command;
    uint8_t current_command;
    uint8_t command_byte_index;

    // data address state
    uint8_t data_page;
    uint8_t data_col;

    // whether a vsync has just occurred
    bool vsync;

    void send_data(uint8_t byte);
    void send_command(uint8_t byte);

    // advance controller state by a given time
    // returns true if vsync occurred
    bool advance(uint64_t ps);
};

struct w25q128_t
{
    static constexpr size_t NUM_SECTORS = 4096;
    static constexpr size_t SECTOR_BYTES = 4096;
    static constexpr size_t DATA_BYTES = NUM_SECTORS * SECTOR_BYTES;
    static constexpr size_t PAGE_BYTES = 256;
    static constexpr uint32_t NUM_PAGES = uint32_t(DATA_BYTES / PAGE_BYTES);
    static constexpr uint32_t LAST_PAGE = NUM_PAGES - 1;
    static constexpr uint32_t EMPTY_PAGE_SENTINEL = LAST_PAGE;

    struct fx_data_save_layout_t
    {
        size_t data_bytes;
        size_t save_bytes;
        size_t data_offset;
        size_t save_offset;

        bool has_payload() const
        {
            return data_bytes != 0 || save_bytes != 0;
        }

        uint32_t min_page() const
        {
            return has_payload() ?
                uint32_t(data_offset / PAGE_BYTES) :
                EMPTY_PAGE_SENTINEL;
        }
    };

    static bool round_up_bytes(size_t size, size_t align, size_t& rounded)
    {
        if(size > std::numeric_limits<size_t>::max() - (align - 1))
            return true;
        rounded = (size + align - 1) & ~(align - 1);
        return false;
    }

    static bool make_data_save_layout(
        size_t data_size,
        size_t save_size,
        fx_data_save_layout_t& layout)
    {
        size_t data_bytes = 0;
        size_t save_bytes = 0;
        if(round_up_bytes(data_size, PAGE_BYTES, data_bytes) ||
            round_up_bytes(save_size, SECTOR_BYTES, save_bytes) ||
            data_bytes > DATA_BYTES ||
            save_bytes > DATA_BYTES - data_bytes)
        {
            return false;
        }

        layout.data_bytes = data_bytes;
        layout.save_bytes = save_bytes;
        layout.save_offset = DATA_BYTES - save_bytes;
        layout.data_offset = layout.save_offset - data_bytes;
        return true;
    }

    using sector_t = std::array<uint8_t, SECTOR_BYTES>;
    std::array<std::unique_ptr<sector_t>, NUM_SECTORS> sectors;
    std::array<std::unique_ptr<sector_t>, NUM_SECTORS> sectors_modified_data;

    std::bitset<NUM_SECTORS> sectors_modified;
    bool sectors_dirty;

    bool enabled;
    bool woken_up;
    bool write_enabled;
    bool reading_status;
    bool processing_command;
    uint8_t reading;
    uint8_t programming;
    uint8_t erasing_sector;
    uint8_t releasing;
    uint8_t reading_jedec_id;
    uint64_t busy_ps_rem;
    uint32_t current_addr;

    enum
    {
        CMD_NONE,
        CMD_RELEASE_POWER_DOWN,
        CMD_PAGE_PROGRAM,
        CMD_READ_DATA,
        CMD_WRITE_DISABLE,
        CMD_READ_STATUS_REGISTER_1,
        CMD_WRITE_ENABLE,
        CMD_SECTOR_ERASE,
        CMD_JEDEC_ID,
        CMD_UNKNOWN,
        NUM_CMDS,
    };

    uint32_t command;

    uint32_t min_page;
    uint32_t max_page;

    bool busy_error;

    void reset();
    void erase_all_data();
    void set_empty_page_range();
    bool has_empty_page_range() const;

    uint8_t read_byte(size_t addr);
    void write_byte(size_t addr, uint8_t data);
    void program_byte(size_t addr, uint8_t data);
    void write_bytes(size_t addr, uint8_t const* data, size_t bytes);

    void advance(uint64_t ps);

    void set_enabled(bool e);
    uint8_t spi_transceive(uint8_t byte);
    void track_page();
};

struct elf_data_symbol_t
{
    std::string name;
    uint32_t addr;
    uint32_t size;
    uint16_t color_index;
    bool weak;
    bool global;
    bool notype;
    bool object;
};

struct icompare
{
    static char lower(char c)
    {
        if(c >= 'A' && c <= 'Z') return c + 'a' - 'A';
        return c;
    }
    int compare(std::string const& a, std::string const& b) const
    {
        auto sa = a.size();
        auto sb = b.size();
        auto s = (sa < sb ? sa : sb);
        for(size_t i = 0; i < s; ++i)
        {
            char ca = lower(a[i]);
            char cb = lower(b[i]);
            if(ca < cb) return -1;
            if(ca > cb) return 1;
        }
        if(sa < sb) return -1;
        if(sa > sb) return 1;
        return 0;
    }
    bool operator()(std::string const& a, std::string const& b) const
    {
        return compare(a, b) < 0;
    }
};

struct elf_data_t
{

    uint16_t data_begin;
    uint16_t data_end;
    uint16_t bss_begin;
    uint16_t bss_end;
    using map_type = std::map<uint32_t, elf_data_symbol_t>;
    map_type text_symbols;
    map_type data_symbols;
    std::vector<uint32_t> text_symbols_sorted;
    std::vector<uint16_t> data_symbols_sorted;
    std::vector<uint16_t> data_symbols_sorted_size;

    struct source_file_t
    {
        std::string filename;
        std::vector<std::string> lines;
    };

    std::vector<source_file_t> source_files;
    std::unordered_map<std::string, int> source_file_names;
    using source_line = std::pair<int, int>; // file index, line
    std::unordered_map<uint32_t, source_line> source_lines;

    std::vector<disassembled_instr_t> asm_with_source;
    size_t addr_to_disassembled_index(uint32_t addr);

    std::vector<char> fdata;
#ifdef ARDENS_LLVM
    std::unique_ptr<llvm::object::ObjectFile> obj;
    std::unique_ptr<llvm::DWARFContext> dwarf_ctx;
#endif

    struct global_t
    {
        uint64_t cu_offset; // compile unit
        int file, line;
        uint32_t addr;
        uint32_t type; // DIE offset
        bool text;
    };
    std::map<std::string, global_t, icompare> globals;

    ~elf_data_t(); // only exists for unique_ptr's above

};

// game save data
struct savedata_t
{
    static constexpr size_t MAX_EEPROM_BYTES = atmega32u4_t::MAX_EEPROM_SIZE_BYTES;
    static constexpr size_t MAX_FX_SECTORS = w25q128_t::NUM_SECTORS;

    uint64_t game_hash;
    std::vector<uint8_t> eeprom;
    std::map<uint32_t, std::array<uint8_t, 4096>> fx_sectors;
    std::bitset<atmega32u4_t::MAX_EEPROM_SIZE_BYTES> eeprom_modified_bytes;

    template<class A> void serialize(A& a)
    {
        a(game_hash);
        a(bitsery::maxSize(eeprom, MAX_EEPROM_BYTES));
        a(bitsery::maxSize(fx_sectors, MAX_FX_SECTORS));
        a(eeprom_modified_bytes);
    }
    void clear()
    {
        game_hash = 0;
        eeprom.clear();
        fx_sectors.clear();
        eeprom_modified_bytes.reset();
    }
};

struct arduboy_config_t
{
    display_t::type_t display_type = display_t::type_t::SSD1306;
    uint8_t fxport_reg = reg::addr::PORTD;
    uint8_t fxport_mask = reg::bit::PORTD::PORTD1;
    bool bootloader = true;
    bool boot_to_menu = false;
    usb_bus_state_t usb_bus_state = USB_BUS_CONNECTED;
};

static constexpr size_t ARDUBOY_NUM_INSTRS =
    atmega32u4_t::MAX_PROG_SIZE_BYTES / 2;

struct arduboy_profiler_hotspot_t
{
    uint64_t count{};
    uint32_t begin{}, end{};
    template <class A> void serialize(A& a) { a(count, begin, end); }
};

struct arduboy_debugger_input_t
{
    uint64_t cycle{};
    uint8_t pinb{}, pine{}, pinf{};
    bool operator<(arduboy_debugger_input_t const& other) const
    {
        return cycle < other.cycle;
    }
    template <class A> void serialize(A& a) { a(cycle, pinb, pine, pinf); }
};

struct arduboy_debugger_tt_state_t
{
    uint64_t cycle{};
    size_t uncompressed_size{};
    std::vector<uint8_t> state;
    template <class A> void serialize(A& a) { a(cycle, uncompressed_size, state); }
};

struct arduboy_core_state_t
{
    atmega32u4_t cpu{};
    uint64_t ps_rem{};
};

struct arduboy_peripherals_t
{
    display_t display{};
    w25q128_t fx{};
    bool prev_display_reset{};
    uint8_t fxport_reg = reg::addr::PORTD;
    uint8_t fxport_mask = reg::bit::PORTD::PORTD1;
};

struct arduboy_program_state_t
{
    uint64_t game_hash{};
    std::string title;
    std::string device_type;
    std::string orientation; // from .arduboy info.json; consumed by the app after load
    std::string prog_filename;
    std::vector<uint8_t> prog_filedata;
    std::vector<uint8_t> fxdata;
    std::vector<uint8_t> fxsave;
    std::unique_ptr<elf_data_t> elf;
    arduboy_config_t cfg;
    bool flashcart_loaded{};
};

struct arduboy_profiler_state_t
{
    std::vector<uint64_t> counts;
    uint64_t total{};
    uint64_t total_with_sleep{};

    // counts for previous frame
    uint64_t prev_total{};
    uint64_t prev_total_with_sleep{};
    uint64_t prev_frame_cycles{};
    uint32_t total_frames{};
    uint32_t total_ms{};
    uint32_t frame_bytes_total{};
    uint32_t frame_bytes{};
    std::vector<float> frame_cpu_usage;

    // time-based cpu usage
    std::vector<float> ms_cpu_usage_raw;
    std::vector<float> ms_cpu_usage;
    uint64_t prev_total_ms{};
    uint64_t prev_total_with_sleep_ms{};
    uint64_t prev_ms_cycles{};

    bool enabled{};
    
    uint64_t cached_total{};
    uint64_t cached_total_with_sleep{};
    std::vector<arduboy_profiler_hotspot_t> hotspots;
    uint32_t num_hotspots{};
    std::vector<arduboy_profiler_hotspot_t> hotspots_symbol;
};

struct arduboy_debugger_state_t
{
    // breakpoints
    std::bitset<atmega32u4_t::MAX_PROG_SIZE_BYTES / 2> breakpoints;
    std::bitset<atmega32u4_t::DATA_SIZE_BYTES> breakpoints_rd;
    std::bitset<atmega32u4_t::DATA_SIZE_BYTES> breakpoints_wr;
    bool allow_nonstep_breakpoints{};
    uint32_t break_step = 0xffffffff;

    // paused at breakpoint
    bool paused{};

    // time-travel debugging info
    std::vector<arduboy_debugger_input_t> input_history;
    std::vector<arduboy_debugger_tt_state_t> state_history;
    arduboy_debugger_tt_state_t present_state;
};

struct arduboy_save_data_state_t
{
    savedata_t savedata;
    bool dirty{};
};

struct arduboy_t
{
    static constexpr size_t NUM_INSTRS = ARDUBOY_NUM_INSTRS;
    using hotspot_t = arduboy_profiler_hotspot_t;
    using inputs_t = arduboy_debugger_input_t;
    using tt_state_t = arduboy_debugger_tt_state_t;

    arduboy_core_state_t core_state;
    arduboy_peripherals_t peripherals;
    arduboy_program_state_t program_state;
    arduboy_profiler_state_t profiler_state;
    arduboy_debugger_state_t debugger_state;
    arduboy_save_data_state_t save_data_state;

    arduboy_t();
    arduboy_t(arduboy_t const&) = delete;
    arduboy_t& operator=(arduboy_t const&) = delete;
    arduboy_t(arduboy_t&&) = delete;
    arduboy_t& operator=(arduboy_t&&) = delete;

    void update_game_hash();
    void reload_fx();
    elf_data_symbol_t const* symbol_for_prog_addr(uint32_t addr);
    elf_data_symbol_t const* symbol_for_data_addr(uint16_t addr);

    void profiler_build_hotspots();
    void profiler_reset();

    bool load_savedata(std::istream& f);
    void save_savedata(std::ostream& f);

    static constexpr uint64_t STATE_HISTORY_CYCLES = 0x100000;
    static constexpr uint64_t STATE_HISTORY_TOTAL_MS = 60000;
    static constexpr uint64_t STATE_HISTORY_TOTAL_CYCLES =
        STATE_HISTORY_TOTAL_MS * 16000;
    static constexpr uint64_t STATE_HISTORY_TOTAL_RECORDS =
        STATE_HISTORY_TOTAL_CYCLES / STATE_HISTORY_CYCLES;

    // time-travel debugging
    void save_state_to_vector(tt_state_t& state);
    void load_state_from_vector(tt_state_t const& state);
    void update_history();
    void travel_back_to_cycle(uint64_t cycle);
    void travel_back_single_instr(uint64_t min_cycle = 0);
    void travel_back_single_instr_over(uint64_t min_cycle = 0);
    void travel_back_single_instr_out(uint64_t min_cycle = 0);
    void travel_to_present();
    void travel_continue();
    bool is_present_state();

    void reset();

    // advance at least one cycle (returns how many cycles were advanced)
    uint32_t cycle();

    void advance_instr();

    // each cycle is 62.5 ns
    static constexpr uint64_t CYCLE_PS = 62500;
    static constexpr uint64_t PS_BUFFER = CYCLE_PS * 256 * 64;

    // advance by specified number of picoseconds
    // ratio is for display filtering: 1.0 means real time,
    // 0.1 means 10x slower
    void advance(uint64_t ps);

    // returns an error string on error or empty string on success
    std::string load_file(char const* filename, std::istream& f, bool save = false);

    std::string load_bootloader_hex(std::istream& f);
    std::string load_bootloader_hex(uint8_t const* data, size_t size);
    std::string load_flashcart_zip(uint8_t const* data, size_t size);

    // snapshots contain full debugger and device state and are compressed
    bool save_snapshot(std::ostream& f);
    std::string load_snapshot(std::istream& f);

    // savestates only contain device state and are not compressed (e.g., for RetroArch)
    size_t max_savestate_size() const;
    std::string save_savestate(std::ostream& f);
    std::string load_savestate(std::istream& f);

    twi_wire_state_t twi_wire_state() const;
    twi_wire_state_t twi_drive_state() const;
    void set_twi_external_lines(bool scl_low, bool sda_low);
};


ARDENS_FORCEINLINE static uint32_t increase_counter(uint32_t& counter, uint32_t inc, uint32_t top)
{
    uint32_t c = counter + inc;
    uint32_t n = c / top;
    counter = c % top;
    return n;
}

template<class T> size_t array_bytes(T const& a)
{
    return a.size() * sizeof(*a.data());
}

bool compress_zlib(std::vector<uint8_t>& dst, void const* src, size_t src_bytes);
bool uncompress_zlib(std::vector<uint8_t>& dst, void const* src, size_t src_bytes);

}
