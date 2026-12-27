// Native register and firmware regressions for the ATmega32U4 USB device.
// Build with ARDENS_JUMPERLY; this test never uses the shared WASM artifact.
#include "avr.cpp"
#include <cassert>
#include <fstream>
#include <iostream>

using namespace absim;
namespace u = absim::reg;

static void attach(atmega32u4_t& cpu)
{
    cpu.reset();
    cpu.st(u::addr::USBCON, u::bit::USBCON::USBE);
    cpu.st(u::addr::UDCON, 0);
    cpu.usb.host.configured = true;
    cpu.usb.next_reset_cycle = UINT64_MAX;
    cpu.usb.host.next_cycle = UINT64_MAX;
}

static void endpoint(atmega32u4_t& cpu, uint8_t n, uint8_t type,
    uint8_t size_and_banks)
{
    cpu.st(u::addr::UENUM, n);
    cpu.st(u::addr::UECONX, u::bit::UECONX::EPEN);
    cpu.st(u::addr::UECFG0X, type);
    cpu.st(u::addr::UECFG1X, uint8_t(size_and_banks | u::bit::UECFG1X::ALLOC));
}

static void endpoint_sizes()
{
    auto storage = std::make_unique<atmega32u4_t>();
    auto& cpu = *storage;
    attach(cpu);
    endpoint(cpu, 0, 0, 0x40); // EP0 cannot allocate 128 bytes.
    assert(!(cpu.ld(u::addr::UESTA0X) & u::bit::UESTA0X::CFGOK));
    endpoint(cpu, 1, 0xa0, 0x50); // EP1 supports 256-byte bulk IN.
    assert(cpu.ld(u::addr::UESTA0X) & u::bit::UESTA0X::CFGOK);
    endpoint(cpu, 2, 0xa0, 0x40); // EP2 cannot allocate 128 bytes.
    assert(!(cpu.ld(u::addr::UESTA0X) & u::bit::UESTA0X::CFGOK));
    endpoint(cpu, 2, 0xa0, 0x30); // EP2 supports 64 bytes.
    assert(cpu.ld(u::addr::UESTA0X) & u::bit::UESTA0X::CFGOK);
}

static void descriptor_and_hid_in()
{
    auto storage = std::make_unique<atmega32u4_t>();
    auto& cpu = *storage;
    attach(cpu);
    auto& host = cpu.usb.host;
    constexpr uint8_t descriptor[] = {
        9, 2, 34, 0, 1, 1, 0, 0x80, 50,
        9, 4, 0, 0, 1, 3, 1, 1, 0,
        9, 0x21, 0x11, 1, 0, 1, 0x22, 63, 0,
        7, 5, 0x83, 3, 8, 0, 2,
    };
    std::copy(std::begin(descriptor), std::end(descriptor), host.descriptor.begin());
    host.descriptor_length = sizeof(descriptor);
    usb_parse_configuration(host);
    assert(!host.cdc_present);
    assert(host.hid_in_mask == (1u << 3));
    assert(host.hid_interval[3] == 2);

    endpoint(cpu, 3, 0xc1, 0x04); // EP3 interrupt IN, 8 bytes, double bank.
    assert(cpu.ld(u::addr::UESTA0X) & u::bit::UESTA0X::CFGOK);
    cpu.st(u::addr::UEDATX, 'A');
    cpu.st(u::addr::UEINTX, 0xfa); // TXINI cleared first; KILLBK remains clear.
    assert(!cpu.usb.endpoints[3].banks[0].ready);
    cpu.st(u::addr::UEINTX, 0x7a); // FIFOCON cleared: packet commits.
    assert(cpu.usb.endpoints[3].banks[0].ready);
    cpu.st(u::addr::UEDATX, 'B');
    cpu.st(u::addr::UEINTX, 0x7a);
    assert(cpu.usb.endpoints[3].banks[1].ready);
    uint8_t result[8]{};
    cpu.usb.frame_number = 1;
    usb_poll_hid_in(cpu);
    assert(cpu.usb_host_read(3, result, sizeof(result)) == -1);
    cpu.usb.frame_number = 2;
    usb_poll_hid_in(cpu);
    assert(cpu.usb_host_read(3, result, 0) == -2); // Preserve report on short destination.
    assert(cpu.usb_host_read(3, result, sizeof(result)) == 1 && result[0] == 'A');
    cpu.usb.frame_number = 4;
    usb_poll_hid_in(cpu);
    assert(cpu.usb_host_read(3, result, sizeof(result)) == 1 && result[0] == 'B');

    cpu.st(u::addr::UEDATX, 'C');
    cpu.st(u::addr::UEINTX, 0x7a);
    assert(cpu.usb.endpoints[3].banks[cpu.usb.endpoints[3].host_bank].ready);
    cpu.st(u::addr::UEINTX, 0x7f); // KILLBK on IN endpoint.
    cpu.usb.frame_number = 6;
    usb_poll_hid_in(cpu);
    assert(cpu.usb_host_read(3, result, sizeof(result)) == -1);
}

// "TXINI: set by hardware to signal that the current bank is free and can be
// filled" (7766J, UEINTX). LUFA waits for it after the status stage of
// SET_ADDRESS, before it takes the address on (the Caterina bootloader): left
// clear until the next SETUP, that request comes into the wait and is stalled.
static void control_status_in_frees_the_bank()
{
    auto storage = std::make_unique<atmega32u4_t>();
    auto& cpu = *storage;
    attach(cpu);
    endpoint(cpu, 0, 0, 0x30); // EP0, 64 bytes.
    usb_start_control_transfer(
        cpu, { 0x00, 0x05, 0x01, 0x00, 0x00, 0x00, 0x00, 0x00 }, nullptr, 0);
    assert(cpu.ld(u::addr::UEINTX) & u::bit::UEINTX::RXSTPI);
    cpu.st(u::addr::UEINTX, uint8_t(~u::bit::UEINTX::RXSTPI));
    assert(cpu.ld(u::addr::UEINTX) & u::bit::UEINTX::TXINI);
    cpu.st(u::addr::UEINTX, uint8_t(~u::bit::UEINTX::TXINI)); // The zero-length status packet.
    assert(!cpu.usb.control.active);
    assert(cpu.ld(u::addr::UEINTX) & u::bit::UEINTX::TXINI);
}

static void composite_cdc_hid_descriptor()
{
    auto storage = std::make_unique<atmega32u4_t>();
    auto& cpu = *storage;
    attach(cpu);
    auto& host = cpu.usb.host;
    constexpr uint8_t descriptor[] = {
        9, 2, 41, 0, 2, 1, 0, 0x80, 50,
        9, 4, 0, 0, 0, 2, 2, 1, 0, // CDC control interface.
        9, 4, 1, 0, 1, 3, 0, 0, 0, // HID interface.
        7, 5, 0x84, 3, 8, 0, 5, // Interrupt IN EP4 every five frames.
        7, 5, 0x05, 3, 8, 0, 5, // Interrupt OUT EP5.
    };
    std::copy(std::begin(descriptor), std::end(descriptor), host.descriptor.begin());
    host.descriptor_length = sizeof(descriptor);
    usb_parse_configuration(host);
    assert(host.cdc_present);
    assert(host.hid_in_mask == (1u << 4));
    assert(host.hid_out_mask == (1u << 5));
    assert(host.hid_interval[4] == 5);
    endpoint(cpu, 4, 0xc1, 0); // HID interrupt IN, 8 bytes.
    endpoint(cpu, 5, 0xc0, 0); // HID interrupt OUT, 8 bytes.
    assert(usb_host_hid_endpoint(cpu, 4, true));
    assert(usb_host_hid_endpoint(cpu, 5, false));
    assert(!usb_host_hid_endpoint(cpu, 5, true));
    assert(!usb_host_hid_endpoint(cpu, 2, true));
}

static void hid_out_double_bank_and_suspend()
{
    auto storage = std::make_unique<atmega32u4_t>();
    auto& cpu = *storage;
    attach(cpu);
    cpu.usb.host.hid_out_mask = 1u << 4;
    endpoint(cpu, 4, 0xc0, 0x04); // EP4 interrupt OUT, double bank.
    const uint8_t first[] = { 'x', 'y' };
    const uint8_t second[] = { 'z' };
    assert(cpu.usb_host_write(4, first, sizeof(first)));
    assert(cpu.usb_host_write(4, second, sizeof(second)));
    assert(!cpu.usb_host_write(4, second, sizeof(second)));
    assert(cpu.ld(u::addr::UEBCLX) == 2);
    assert(cpu.ld(u::addr::UEDATX) == 'x');
    assert(cpu.ld(u::addr::UEDATX) == 'y');
    cpu.st(u::addr::UEINTX, 0xfb); // RXOUTI must clear before FIFOCON.
    cpu.st(u::addr::UEINTX, 0x7f);
    assert(cpu.ld(u::addr::UEBCLX) == 1);
    assert(cpu.ld(u::addr::UEDATX) == 'z');
    cpu.st(u::addr::UEINTX, 0x7b);
    assert(cpu.usb_host_write(4, first, sizeof(first)));

    cpu.set_usb_suspend(true);
    cpu.cycle_count += USB_SUSPEND_CYCLES;
    cpu.update_usb();
    assert(cpu.usb.suspended);
    assert(cpu.ld(u::addr::UDINT) & u::bit::UDINT::SUSPI);
    assert(!cpu.usb_host_write(4, second, sizeof(second)));
    cpu.set_usb_suspend(false);
    assert(!cpu.usb.suspended);
    assert(cpu.ld(u::addr::UDINT) & u::bit::UDINT::WAKEUPI);
    assert(cpu.ld(u::addr::UDINT) & u::bit::UDINT::EORSMI);
    cpu.set_usb_suspend(true);
    cpu.cycle_count += USB_SUSPEND_CYCLES;
    cpu.update_usb();
    assert(cpu.usb.suspended);
    cpu.st(u::addr::UDCON, u::bit::UDCON::RMWKUP);
    cpu.cycle_count += USB_REMOTE_WAKE_CYCLES;
    cpu.update_usb();
    assert(!cpu.usb.suspended);
    assert(cpu.ld(u::addr::UDINT) & u::bit::UDINT::UPRSMI);
    assert(!(cpu.ld(u::addr::UDCON) & u::bit::UDCON::RMWKUP));
}

static void leonardo_hid_host_requires_parsed_endpoint()
{
    auto storage = std::make_unique<atmega32u4_t>();
    auto& cpu = *storage;
    attach(cpu);
    assert(cpu.usb.host.configuration_length == 0);
    endpoint(cpu, 4, 0xc1, 0);
    cpu.st(u::addr::UEDATX, 'H');
    cpu.st(u::addr::UEINTX, 0x7a);
    cpu.usb.frame_number = 1;
    usb_poll_hid_in(cpu);
    uint8_t bytes[8]{};
    assert(cpu.usb_host_read(4, bytes, sizeof(bytes)) == -1);

    // A parsed HID interrupt-IN endpoint is exposed; descriptorless EP4 is not.
    cpu.usb.host.hid_in_mask = 1u << 4;
    usb_poll_hid_in(cpu);
    assert(cpu.usb_host_read(4, bytes, sizeof(bytes)) == 1 && bytes[0] == 'H');
}

static void synthetic_firmware_hid_packet()
{
    // Synthetic STS/LDI firmware checks endpoint/FIFO register side effects only;
    // real descriptor enumeration and Arduino HID firmware are tested below.
    auto* a = avr_new_device(0);
    assert(a);
    std::array<uint8_t, 32768> flash{};
    flash.fill(0xff);
    std::vector<uint16_t> words;
    auto write = [&](uint16_t address, uint8_t value) {
        words.push_back(uint16_t(0xe000 | ((value & 0xf0) << 4) | (value & 0x0f)));
        words.push_back(0x9300); // STS address, r16.
        words.push_back(address);
    };
    write(u::addr::USBCON, u::bit::USBCON::USBE);
    write(u::addr::UDCON, 0);
    write(u::addr::UENUM, 3);
    write(u::addr::UECONX, u::bit::UECONX::EPEN);
    write(u::addr::UECFG0X, 0xc1);
    write(u::addr::UECFG1X, 0x02);
    write(u::addr::UEDATX, 0x42);
    write(u::addr::UEINTX, 0x7e);
    words.push_back(0xcfff);
    for(size_t i = 0; i < words.size(); ++i)
    {
        flash[2 * i] = uint8_t(words[i]);
        flash[2 * i + 1] = uint8_t(words[i] >> 8);
    }
    assert(avr_load(a, flash.data(), flash.size()));
    assert(avr_run(a, 200) > 0);
    auto& cpu = a->cpu;
    assert(cpu.usb.endpoints[3].banks[0].ready);
    cpu.usb.host.configured = true;
    cpu.usb.host.hid_in_mask = 1u << 3;
    cpu.usb.host.hid_interval[3] = 1;
    cpu.usb.frame_number = 1;
    usb_poll_hid_in(cpu);
    uint8_t report[8]{};
    assert(avr_usb_host_read(a, 3, report, sizeof(report)) == 1);
    assert(report[0] == 0x42);
    avr_delete(a);
}

static void real_leonardo_cdc()
{
    std::ifstream input("../fixtures/bin/leonardo-peripherals.hex");
    assert(input.is_open());
    std::array<uint8_t, 32768> flash{};
    flash.fill(0xff);
    std::string line;
    uint32_t base = 0;
    while(std::getline(input, line))
    {
        if(line.size() < 11 || line[0] != ':') continue;
        auto hex = [&](size_t offset, size_t count) {
            return std::stoul(line.substr(offset, count), nullptr, 16);
        };
        uint32_t length = hex(1, 2);
        uint32_t address = hex(3, 4);
        uint32_t type = hex(7, 2);
        if(type == 4) base = (hex(9, 4) << 16);
        else if(type == 0)
            for(uint32_t i = 0; i < length; ++i)
                if(base + address + i < flash.size())
                    flash[base + address + i] = uint8_t(hex(9 + i * 2, 2));
    }

    auto* a = avr_new_device(0);
    assert(a && avr_load(a, flash.data(), flash.size()));
    std::string cdc, uart;
    for(int i = 0; i < 2500 && uart.find("ready\r\n") == std::string::npos; ++i)
    {
        int kind = avr_bus_kind(a);
        if(kind)
        {
            int reply = kind == 3 ? 512 :
                kind == 2 ? 0x5a : kind == 1 && avr_bus_arg0(a) == 2 ? 0x37 : 1;
            avr_bus_complete(a, reply);
        }
        assert(avr_run(a, 16000) > 0);
        for(int b = avr_uart_take(a, 1); b >= 0; b = avr_uart_take(a, 1))
            uart.push_back(char(b));
        for(int b = avr_uart_take(a, 3); b >= 0; b = avr_uart_take(a, 3))
            cdc.push_back(char(b));
    }
    if(cdc.find("cdc-ready") == std::string::npos)
    {
        auto const& host = a->cpu.usb.host;
        auto const& ep = a->cpu.usb.endpoints[3];
        std::cerr << "CDC missing; phase=" << int(host.phase)
            << " configured=" << host.configured
            << " cdc=" << host.cdc_present
            << " header=" << host.configuration_length
            << " descriptor=" << host.descriptor_length
            << " line=" << host.line_encoding_set
            << " dtr=" << host.control_line_state_set
            << " ep3-configured=" << usb_ep_configured(ep)
            << " ep3-flags=" << int(ep.ueintx)
            << " ep3-bank=" << int(ep.cpu_bank)
            << " ep3-len0=" << ep.banks[0].length
            << " ep3-ready0=" << ep.banks[0].ready
            << " ep3-len1=" << ep.banks[1].length
            << " ep3-ready1=" << ep.banks[1].ready
            << " uart=" << uart << "\n";
    }
    assert(cdc.find("cdc-ready") != std::string::npos);
    assert(uart.find("usb=1") != std::string::npos);
    avr_delete(a);
}

static void real_leonardo_keyboard_hid()
{
    std::ifstream input("../fixtures/bin/leonardo-keyboard-hid.hex");
    assert(input.is_open());
    std::array<uint8_t, 32768> flash{};
    flash.fill(0xff);
    std::string line;
    uint32_t base = 0;
    while(std::getline(input, line))
    {
        if(line.size() < 11 || line[0] != ':') continue;
        auto hex = [&](size_t offset, size_t count) {
            return std::stoul(line.substr(offset, count), nullptr, 16);
        };
        uint32_t length = hex(1, 2);
        uint32_t address = hex(3, 4);
        uint32_t type = hex(7, 2);
        if(type == 4) base = (hex(9, 4) << 16);
        else if(type == 0)
            for(uint32_t i = 0; i < length; ++i)
                if(base + address + i < flash.size())
                    flash[base + address + i] = uint8_t(hex(9 + i * 2, 2));
    }

    auto* a = avr_new_device(0);
    assert(a && avr_load(a, flash.data(), flash.size()));
    std::string serial;
    for(int i = 0; i < 2500 && serial.find("HID-READY") == std::string::npos; ++i)
    {
        assert(avr_run(a, 16000) > 0);
        for(int b = avr_uart_take(a, 1); b >= 0; b = avr_uart_take(a, 1))
            serial.push_back(char(b));
    }
    assert(serial.find("HID-READY") != std::string::npos);

    // Continue running after the UART setup message: USBDevice.attach() and
    // the fake host's EP0 descriptor/configuration transfers happen later.
    for(int i = 0; i < 250 &&
        a->cpu.usb.host.phase != atmega32u4_t::usb_fake_host_t::PHASE_ENUMERATED; ++i) {
        assert(avr_run(a, 16000) > 0);
        for(int b = avr_uart_take(a, 1); b >= 0; b = avr_uart_take(a, 1))
            serial.push_back(char(b));
    }
    if(!a->cpu.usb.host.configured)
        std::cerr << "HID enumeration stalled at phase " << int(a->cpu.usb.host.phase)
            << " config-length=" << a->cpu.usb.host.configuration_length
            << " descriptor-length=" << a->cpu.usb.host.descriptor_length << "\\n";
    if(!(a->cpu.usb.host.hid_in_mask & (1u << 4))) {
        auto const& host = a->cpu.usb.host;
        std::cerr << "HID enumeration phase=" << int(host.phase)
            << " configured=" << host.configured
            << " cdc=" << host.cdc_present
            << " config-length=" << host.configuration_length
            << " descriptor-length=" << host.descriptor_length
            << " descriptor=";
        for(uint16_t i = 0; i < host.descriptor_length; ++i)
            std::cerr << std::hex << int(host.descriptor[i]) << ' ';
        std::cerr << std::dec << "\\n";
    }
    assert(a->cpu.usb.host.configured);
    assert(a->cpu.usb.host.phase == atmega32u4_t::usb_fake_host_t::PHASE_ENUMERATED);
    assert(a->cpu.usb.host.hid_in_mask & (1u << 4));
    assert(usb_ep_configured(a->cpu.usb.endpoints[4]));

    avr_gpio_input(a, 2, 0); // Drive D2 low to press the fixture's simulated keyboard button.
    assert(avr_run(a, 16) > 0);
    assert((a->cpu.data[addr::PIND] & 2) == 0);
    uint8_t report[16]{};
    int count = -1;
    for(int i = 0; i < 300 && count < 0; ++i)
    {
        assert(avr_run(a, 16000) > 0);
        for(int b = avr_uart_take(a, 1); b >= 0; b = avr_uart_take(a, 1))
            serial.push_back(char(b));
        count = avr_usb_host_read(a, 4, report, sizeof(report));
    }
    if(count != 9) {
        auto const& ep = a->cpu.usb.endpoints[4];
        std::cerr << "HID report wait: serial=" << serial
            << " device-phase=" << int(a->cpu.usb.device_phase)
            << " host-phase=" << int(a->cpu.usb.host.phase)
            << " ep-con=" << int(ep.ueconx)
            << " ep-cfg0=" << int(ep.uecfg0x)
            << " ep-cfg1=" << int(ep.uecfg1x)
            << " ep-int=" << int(ep.ueintx)
            << " bank0-length=" << ep.banks[0].length
            << " bank0-ready=" << ep.banks[0].ready
            << " bank1-length=" << ep.banks[1].length
            << " bank1-ready=" << ep.banks[1].ready
            << " host-packet-ready=" << a->cpu.usb.hid_in_packets[4].ready
            << " frame=" << a->cpu.usb.frame_number << "\\n";
    }
    assert(count == 9);
    assert(report[0] == 2); // HID report ID.
    const uint8_t expected[] = { 0, 0, 0x04, 0, 0, 0, 0, 0 };
    assert(std::equal(std::begin(expected), std::end(expected), report + 1));

    for(int i = 0; i < 80 && serial.find("HID-REPORT-SENT") == std::string::npos; ++i)
    {
        assert(avr_run(a, 16000) > 0);
        for(int b = avr_uart_take(a, 1); b >= 0; b = avr_uart_take(a, 1))
            serial.push_back(char(b));
    }
    assert(serial.find("HID-REPORT-SENT") != std::string::npos);
    avr_delete(a);
}

int main()
{
    std::cout << "endpoint sizes\n" << std::flush;
    endpoint_sizes();
    std::cout << "descriptor and HID IN\n" << std::flush;
    descriptor_and_hid_in();
    std::cout << "status stage of a control write\n" << std::flush;
    control_status_in_frees_the_bank();
    std::cout << "composite CDC/HID descriptor\n" << std::flush;
    composite_cdc_hid_descriptor();
    std::cout << "HID OUT and suspend\n" << std::flush;
    hid_out_double_bank_and_suspend();
    std::cout << "Leonardo HID descriptor gating\n" << std::flush;
    leonardo_hid_host_requires_parsed_endpoint();
    std::cout << "synthetic firmware packet\n" << std::flush;
    synthetic_firmware_hid_packet();
    std::cout << "real Leonardo CDC\n" << std::flush;
    real_leonardo_cdc();
    std::cout << "real Leonardo Keyboard HID\n" << std::flush;
    real_leonardo_keyboard_hid();
    std::cout << "USB HID/endpoint/firmware native regressions passed\n";
}
