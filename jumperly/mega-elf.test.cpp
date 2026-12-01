#include "absim_elf_image.hpp"
#include <cassert>
#include <fstream>
#include <iterator>
#include <vector>
#include <array>
#include <iostream>

int main(int argc, char** argv)
{
    assert(argc == 2);
    std::ifstream input(argv[1], std::ios::binary);
    std::vector<char> elf((std::istreambuf_iterator<char>(input)), {});
    std::vector<uint8_t> flash(0x40000, 0xff);
    uint32_t end = 0;
    auto error = absim::avr_elf_flash_image(elf.data(), elf.size(), flash.data(), flash.size(), end);
    if(!error.empty()) std::cerr << error << "\n";
    assert(error.empty());
    // Actual mega-advanced ELF contains a 135178-byte .text PT_LOAD
    // followed by 214 bytes of initialized SRAM data at physical 0x2100a.
    assert(end == 135392);
    uint32_t phoff = uint8_t(elf[28]) | (uint32_t(uint8_t(elf[29])) << 8);
    auto u32 = [&](size_t p) { uint32_t v=0; for(unsigned i=0;i<4;i++) v |= uint32_t(uint8_t(elf[p+i])) << (8*i); return v; };
    uint32_t p = phoff + uint8_t(elf[42]);
    assert(u32(p+12) == 135178 && u32(p+16) == 214);
    assert(std::equal(flash.begin()+135178, flash.begin()+135392,
        reinterpret_cast<const uint8_t*>(elf.data()+u32(p+4))));
    assert(!absim::avr_elf_flash_image(elf.data(), elf.size(), flash.data(), 32768, end).empty());
    assert(!absim::avr_elf_flash_image(elf.data(), 51, flash.data(), flash.size(), end).empty());
    // A noncontiguous LMA must not be silently appended to .text.
    elf[p+12] = char(0x00); elf[p+13] = char(0x40); elf[p+14] = char(0x03); elf[p+15] = 0;
    flash.assign(0x40000, 0xff);
    assert(absim::avr_elf_flash_image(elf.data(), elf.size(), flash.data(), flash.size(), end).empty());
    assert(end == 0x34000 + 214);
    assert(std::equal(flash.begin()+0x34000, flash.begin()+0x34000+214,
        reinterpret_cast<const uint8_t*>(elf.data()+u32(p+4))));
    assert(flash[135178] == 0xff);
    std::cout << "mega ELF PT_LOAD tests passed\n";
}
