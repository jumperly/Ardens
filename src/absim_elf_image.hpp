#pragma once
#include <cstddef>
#include <cstdint>
#include <cstring>
#include <algorithm>
#include <string>

namespace absim {
// ELF32 little-endian AVR executable program image. PT_LOAD physical
// addresses, not section order or SRAM VMAs, locate initialized flash bytes.
inline std::string avr_elf_flash_image(const char* bytes, size_t length,
    uint8_t* flash, size_t capacity, uint32_t& end)
{
    auto u = reinterpret_cast<const uint8_t*>(bytes);
    auto u16 = [&](size_t p) -> uint32_t { return uint32_t(u[p]) | (uint32_t(u[p+1]) << 8); };
    auto u32 = [&](size_t p) -> uint32_t { return u16(p) | (u16(p+2) << 16); };
    if(length < 52 || std::memcmp(u, "\x7f" "ELF", 4) || u[4] != 1 || u[5] != 1 ||
        u16(18) != 83 || u16(16) != 2)
        return "ELF: expected AVR ELF32 executable";
    uint64_t phoff = u32(28);
    uint32_t phentsize = u16(42), phnum = u16(44);
    if(phentsize < 32 || !phnum || phoff + uint64_t(phnum) * phentsize > length)
        return "ELF: invalid program headers";
    // Validate all ranges before writing any bytes.
    uint32_t last = 0;
    for(unsigned pass=0; pass<2; ++pass) {
        for(uint32_t i=0; i<phnum; ++i) {
            size_t p = size_t(phoff + uint64_t(i) * phentsize);
            if(u32(p) != 1) continue;
            uint32_t offset = u32(p+4), physical = u32(p+12);
            uint32_t size = u32(p+16), memsz = u32(p+20);
            if(!size) continue;
            if(size > memsz || uint64_t(offset) + size > length)
                return "ELF: invalid PT_LOAD contents";
            // AVR SRAM/EEPROM/non-flash load spaces start at 0x800000.
            if(physical >= 0x800000) continue;
            uint64_t segment_end = uint64_t(physical) + size;
            if(segment_end > capacity)
                return "ELF: PT_LOAD outside program flash";
            last = std::max(last, uint32_t(segment_end));
            if(pass) std::memcpy(flash + physical, u + offset, size);
        }
        if(!last) return "ELF: no flash PT_LOAD";
    }
    end = last;
    return {};
}
} // namespace absim
