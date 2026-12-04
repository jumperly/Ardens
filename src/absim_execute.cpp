#include "absim.hpp"

#include "absim_instructions.hpp"

// TODO: clean up remaining flags logic

namespace absim
{

instr_func_t const INSTR_MAP[NUM_INSTR] =
{
    instr_unknown,
    instr_rcall,
    instr_call,
    instr_icall,
    instr_ret,
    instr_reti,
    instr_movw,
    instr_mov,
    instr_and,
    instr_or,
    instr_eor,
    instr_clr,
    instr_add,
    instr_adc,
    instr_sub,
    instr_sbc,
    instr_cpi,
    instr_cp,
    instr_cpc,
    instr_out,
    instr_in,
    instr_ldi,
    instr_lpm,
    instr_brbs,
    instr_brbc,
    instr_lds,
    instr_sts,
    instr_ldd_y,
    instr_ldd_z,
    instr_std_y,
    instr_std_z,
    instr_ld_st,
    instr_ld_x,
    instr_ld_y,
    instr_ld_z,
    instr_ld_x_inc,
    instr_ld_y_inc,
    instr_ld_z_inc,
    instr_ld_x_dec,
    instr_ld_y_dec,
    instr_ld_z_dec,
    instr_st_x,
    instr_st_y,
    instr_st_z,
    instr_st_x_inc,
    instr_st_y_inc,
    instr_st_z_inc,
    instr_st_x_dec,
    instr_st_y_dec,
    instr_st_z_dec,
    instr_push,
    instr_pop,
    instr_cpse,
    instr_subi,
    instr_sbci,
    instr_ori,
    instr_andi,
    instr_adiw,
    instr_sbiw,
    instr_bset,
    instr_bclr,
    instr_sbi,
    instr_cbi,
    instr_sbis,
    instr_sbic,
    instr_sbrs,
    instr_sbrc,
    instr_bld,
    instr_bst,
    instr_com,
    instr_neg,
    instr_swap,
    instr_inc,
    instr_dec,
    instr_asr,
    instr_lsr,
    instr_ror,
    instr_sleep,
    instr_mul,
    instr_muls,
    instr_mulsu,
    instr_fmul,
    instr_fmuls,
    instr_fmulsu,
    instr_nop,
    instr_rjmp,
    instr_jmp,
    instr_ijmp,
    instr_wdr,
    instr_spm,
    instr_break,
    instr_elpm,
    instr_eijmp,
    instr_eicall,

    // merged instrs

    instr_merged_out,
    instr_merged_in,
    instr_merged_lds,
    instr_merged_sts,
    instr_merged_ldd_y,
    instr_merged_ldd_z,
    instr_merged_std_y,
    instr_merged_std_z,
    instr_merged_ld_st,
    instr_merged_ld_x,
    instr_merged_ld_y,
    instr_merged_ld_z,
    instr_merged_ld_x_inc,
    instr_merged_ld_y_inc,
    instr_merged_ld_z_inc,
    instr_merged_ld_x_dec,
    instr_merged_ld_y_dec,
    instr_merged_ld_z_dec,
    instr_merged_st_x,
    instr_merged_st_y,
    instr_merged_st_z,
    instr_merged_st_x_inc,
    instr_merged_st_y_inc,
    instr_merged_st_z_inc,
    instr_merged_st_x_dec,
    instr_merged_st_y_dec,
    instr_merged_st_z_dec,
    instr_merged_sbi,
    instr_merged_cbi,
    instr_merged_sbis,
    instr_merged_sbic,

    instr_merged_ldi2,
    instr_merged_dec_brne,
    instr_merged_add_adc,
    instr_merged_sub_sbc,
    instr_merged_cp_cpc,
    instr_merged_subi_sbci,
    instr_merged_delay,
};

bool instr_is_two_words(avr_instr_t i)
{
    return
        i.func == INSTR_CALL ||
        i.func == INSTR_JMP ||
        i.func == INSTR_LDS ||
        i.func == INSTR_STS;
}

bool instr_is_call(avr_instr_t i)
{
    return
        i.func == INSTR_CALL ||
        i.func == INSTR_RCALL ||
        i.func == INSTR_ICALL ||
        i.func == INSTR_EICALL;
}

bool instr_is_ret(avr_instr_t i)
{
    return
        i.func == INSTR_RET ||
        i.func == INSTR_RETI;
}

ARDENS_FORCEINLINE static bool next_instr_is_two_words(atmega32u4_t const& cpu)
{
    if(cpu.pc + 1u >= cpu.program_size() / 2)
        return false;
    return instr_is_two_words(cpu.decoded_prog[cpu.pc + 1]);
}

uint32_t instr_nop(atmega32u4_t& cpu, avr_instr_t i)
{
    (void)i;
    cpu.pc += 1;
    return 1;
}

uint32_t instr_unknown(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.autobreak(AB_UNKNOWN_INSTR);
    (void)i;
    return 1;
}

uint32_t instr_wdr(atmega32u4_t& cpu, avr_instr_t i)
{
    (void)i;
    cpu.watchdog_divider_cycle = 0;
    cpu.watchdog_prev_cycle = cpu.cycle_count;
    cpu.watchdog_next_cycle = cpu.cycle_count +
        (cpu.watchdog_divider + cpu.clock_divider() - 1) / cpu.clock_divider();
    cpu.peripheral_queue.reschedule(cpu.watchdog_next_cycle, PQ_WATCHDOG);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_spm(atmega32u4_t& cpu, avr_instr_t i)
{
    (void)i;
    if(cpu.is_tiny())
    {
        if(cpu.SELFPRGEN())
        {
            cpu.autobreak(AB_UNKNOWN_INSTR); // Self-programming is not modelled.
            return 1;
        }
        cpu.pc += 1;
        return 3; // The factory fuse disables SPM, so the instruction has no effect.
    }
    cpu.execute_spm();
    cpu.pc += 1;
    return 1;
}

uint32_t instr_break(atmega32u4_t& cpu, avr_instr_t i)
{
    (void)i;
    cpu.pc += 1;
    cpu.autobreak(AB_BREAK);
    return 1;
}

ARDENS_FORCEINLINE static void set_flag(atmega32u4_t& cpu, uint8_t mask, uint32_t x)
{
    if(x) cpu.data[reg::addr::SREG] |= mask;
    else cpu.data[reg::addr::SREG] &= ~mask;
}

ARDENS_FORCEINLINE static uint8_t flag_s(uint8_t sreg)
{
    // S |= N ^ V
    sreg |= (((sreg ^ (sreg >> 1)) & 0x4) << 2);
    return sreg;
}

ARDENS_FORCEINLINE static void set_flags_hcv(atmega32u4_t& cpu, uint8_t h, uint8_t c, uint8_t v)
{
    uint8_t sreg = cpu.data[reg::addr::SREG] & ~(reg::bit::SREG::H | reg::bit::SREG::C | reg::bit::SREG::V);

    if(h) sreg |= reg::bit::SREG::H;
    if(c) sreg |= reg::bit::SREG::C;
    if(v) sreg |= reg::bit::SREG::V;

    cpu.data[reg::addr::SREG] = sreg;
}

ARDENS_FORCEINLINE static uint8_t flags_nzs(uint8_t sreg, uint32_t x)
{
    sreg |= ((x & 0x80) >> 5); // N
    if(x == 0) sreg |= reg::bit::SREG::Z; // Z
    sreg = flag_s(sreg);       // S
    return sreg;
}

ARDENS_FORCEINLINE static uint8_t flags_nzs16(uint8_t sreg, uint32_t x)
{
    sreg |= ((x & 0x8000) >> 13); // N
    if(x == 0) sreg |= reg::bit::SREG::Z; // Z
    sreg = flag_s(sreg);       // S
    return sreg;
}

ARDENS_FORCEINLINE static void set_flags_nzs(atmega32u4_t& cpu, uint32_t x)
{
    uint8_t sreg = cpu.data[reg::addr::SREG] & ~(reg::bit::SREG::N | reg::bit::SREG::Z | reg::bit::SREG::S);
    sreg = flags_nzs(sreg, x);
    cpu.data[reg::addr::SREG] = sreg;
}

uint32_t instr_rjmp(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.pc += (int16_t)i.word + 1;
    return 2;
}

uint32_t instr_jmp(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.pc = i.word;
    return 3;
}

uint32_t instr_ijmp(atmega32u4_t& cpu, avr_instr_t i)
{
    (void)i;
    uint16_t z = cpu.z_word();
    if(z >= cpu.last_addr / 2)
    {
        cpu.autobreak(AB_OOB_IJMP);
        if(cpu.enabled_autobreaks.test(AB_OOB_IJMP))
        {
            // cancel instruction so user has a chance for introspection
            return 2;
        }
    }
    cpu.pc = z;
    return 2;
}

uint32_t instr_rcall(atmega32u4_t& cpu, avr_instr_t i)
{
    uint32_t ret_addr = cpu.pc + 1;
    cpu.pc += (int16_t)i.word + 1;
    if(i.word != 0)
        cpu.push_stack_frame(ret_addr);
    cpu.push_pc(ret_addr);
    return cpu.is_2560() ? 4 : 3;
}

uint32_t instr_call(atmega32u4_t& cpu, avr_instr_t i)
{
    uint32_t ret_addr = cpu.pc + 2;
    cpu.pc = i.word;
    cpu.push_stack_frame(ret_addr);
    cpu.push_pc(ret_addr);
    return cpu.is_2560() ? 5 : 4;
}

uint32_t instr_icall(atmega32u4_t& cpu, avr_instr_t i)
{
    uint32_t ret_addr = cpu.pc + 1;
    cpu.pc = cpu.z_word();
    cpu.push_stack_frame(ret_addr);
    cpu.push_pc(ret_addr);
    return cpu.is_2560() ? 4 : 3;
}

uint32_t instr_eijmp(atmega32u4_t& cpu, avr_instr_t i)
{
    (void)i;
    cpu.pc = (uint32_t(cpu.data[0x5c] & 1) << 16) | cpu.z_word();
    return 2;
}

uint32_t instr_eicall(atmega32u4_t& cpu, avr_instr_t i)
{
    uint32_t ret_addr = cpu.pc + 1;
    instr_eijmp(cpu, i);
    cpu.push_stack_frame(ret_addr);
    cpu.push_pc(ret_addr);
    return 4;
}

uint32_t instr_ret(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.pc = cpu.pop_pc();
    cpu.pop_stack_frame();
    return cpu.is_2560() ? 5 : 4;
}

uint32_t instr_reti(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.pc = cpu.pop_pc();
    cpu.data[reg::addr::SREG] |= reg::bit::SREG::I;
    cpu.io_reg_accessed = true;
    cpu.just_written = 0x5f;
    cpu.pop_stack_frame();
    return cpu.is_2560() ? 5 : 4;
}

uint32_t instr_movw(atmega32u4_t& cpu, avr_instr_t i)
{
#if 1
    // endianness doesn't matter here
    uint16_t* dst = reinterpret_cast<uint16_t*>(&cpu.data[0]) + i.dst;
    uint16_t* src = reinterpret_cast<uint16_t*>(&cpu.data[0]) + i.src;
    *dst = *src;
#else
    cpu.gpr(i.dst * 2 + 0) = cpu.gpr(i.src * 2 + 0);
    cpu.gpr(i.dst * 2 + 1) = cpu.gpr(i.src * 2 + 1);
#endif
    cpu.pc += 1;
    return 1;
}

uint32_t instr_mov(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.gpr(i.dst) = cpu.gpr(i.src);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_and(atmega32u4_t& cpu, avr_instr_t i)
{
    uint32_t dst = cpu.gpr(i.dst);
    uint32_t res = dst & cpu.gpr(i.src);
    cpu.gpr(i.dst) = res;
    uint8_t sreg = cpu.data[reg::addr::SREG] & ~(reg::bit::SREG::V | reg::bit::SREG::N | reg::bit::SREG::Z | reg::bit::SREG::S);
    if(res == 0) sreg |= reg::bit::SREG::Z;
    if(res & 0x80) sreg |= (reg::bit::SREG::N | reg::bit::SREG::S);
    cpu.data[reg::addr::SREG] = sreg;
    cpu.pc += 1;
    return 1;
}

uint32_t instr_or(atmega32u4_t& cpu, avr_instr_t i)
{
    uint32_t dst = cpu.gpr(i.dst);
    uint32_t res = dst | cpu.gpr(i.src);
    cpu.gpr(i.dst) = res;
    uint8_t sreg = cpu.data[reg::addr::SREG] & ~(reg::bit::SREG::V | reg::bit::SREG::N | reg::bit::SREG::Z | reg::bit::SREG::S);
    sreg = flags_nzs(sreg, res);
    cpu.data[reg::addr::SREG] = sreg;
    cpu.pc += 1;
    return 1;
}

uint32_t instr_eor(atmega32u4_t& cpu, avr_instr_t i)
{
    uint32_t dst = cpu.gpr(i.dst);
    uint32_t res = dst ^ cpu.gpr(i.src);
    cpu.gpr(i.dst) = res;
    uint8_t sreg = cpu.data[reg::addr::SREG] & ~(reg::bit::SREG::V | reg::bit::SREG::N | reg::bit::SREG::Z | reg::bit::SREG::S);
    if(res == 0) sreg |= reg::bit::SREG::Z;
    if(res & 0x80) sreg |= (reg::bit::SREG::N | reg::bit::SREG::S);
    cpu.data[reg::addr::SREG] = sreg;
    cpu.pc += 1;
    return 1;
}

uint32_t instr_clr(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.gpr(i.dst) = 0;
    uint8_t sreg = cpu.data[reg::addr::SREG];
    sreg &= ~0x1c;
    sreg |= 0x02;
    cpu.data[reg::addr::SREG] = sreg;
    cpu.pc += 1;
    return 1;
}

uint32_t instr_add(atmega32u4_t& cpu, avr_instr_t i)
{
    unsigned dst = cpu.gpr(i.dst);
    unsigned src = cpu.gpr(i.src);
    unsigned res = (dst + src) & 0xff;
    cpu.gpr(i.dst) = (uint8_t)res;

    unsigned dst_xor_src = dst ^ src;
    unsigned hc = (dst | src) ^ (res & dst_xor_src);
    unsigned v = ~dst_xor_src & (dst ^ res);
    unsigned sreg = cpu.data[reg::addr::SREG] & ~reg::bit::SREG::HSVNZC;
    sreg |= (hc & 0x08) << 2;    // H flag
    sreg |= hc >> 7;             // C flag
    sreg |= (v & 0x80) >> 4;     // V flag
    sreg = flags_nzs(sreg, res);
    cpu.data[reg::addr::SREG] = (uint8_t)sreg;

    cpu.pc += 1;
    return 1;
}

uint32_t instr_adc(atmega32u4_t& cpu, avr_instr_t i)
{
    unsigned dst = cpu.gpr(i.dst);
    unsigned src = cpu.gpr(i.src);
    unsigned c = cpu.data[reg::addr::SREG] & 1;
    unsigned res = (dst + src + c) & 0xff;
    cpu.gpr(i.dst) = (uint8_t)res;

    unsigned dst_xor_src = dst ^ src;
    unsigned hc = (dst | src) ^ (res & dst_xor_src);
    unsigned v = ~dst_xor_src & (dst ^ res);
    unsigned sreg = cpu.data[reg::addr::SREG] & ~reg::bit::SREG::HSVNZC;
    sreg |= (hc & 0x08) << 2;    // H flag
    sreg |= hc >> 7;             // C flag
    sreg |= (v & 0x80) >> 4;     // V flag
    sreg = flags_nzs(sreg, res);
    cpu.data[reg::addr::SREG] = (uint8_t)sreg;

    cpu.pc += 1;
    return 1;
}

ARDENS_FORCEINLINE static void sub_flags(atmega32u4_t& cpu, unsigned res, unsigned dst, unsigned src)
{
    unsigned sreg = cpu.data[reg::addr::SREG] & ~reg::bit::SREG::HSVNZC;
    unsigned res_xor_src = res ^ src;
    unsigned hc = (res | src) ^ (dst & res_xor_src);
    unsigned v = ~res_xor_src & (res ^ dst);
    sreg |= (hc & 0x08) << 2;    // H flag
    sreg |= hc >> 7;             // C flag
    sreg |= (v & 0x80) >> 4;     // V flag
    sreg = flags_nzs(sreg, res);
    cpu.data[reg::addr::SREG] = (uint8_t)sreg;
}

ARDENS_FORCEINLINE static void sub_imm(atmega32u4_t& cpu, unsigned rdst, unsigned imm, unsigned c)
{
    unsigned dst = cpu.gpr(rdst);
    unsigned src = imm;
    unsigned res = (dst - src - c) & 0xff;
    cpu.gpr(rdst) = (uint8_t)res;
    sub_flags(cpu, res, dst, src);
}

uint32_t instr_sub(atmega32u4_t& cpu, avr_instr_t i)
{
    sub_imm(cpu, i.dst, cpu.gpr(i.src), 0);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_sbc(atmega32u4_t& cpu, avr_instr_t i)
{
    unsigned sreg = cpu.data[reg::addr::SREG];
    unsigned dst = cpu.gpr(i.dst);
    unsigned src = cpu.gpr(i.src);
    unsigned res = (dst - src - (sreg & reg::bit::SREG::C)) & 0xff;
    cpu.gpr(i.dst) = (uint8_t)res;

    unsigned res_xor_src = res ^ src;
    unsigned hc = (res | src) ^ (dst & res_xor_src);
    unsigned v = ~res_xor_src & (res ^ dst);
    unsigned z = ~sreg & reg::bit::SREG::Z;
    sreg &= ~reg::bit::SREG::HSVNZC;
    sreg |= (hc & 0x08) << 2;    // H flag
    sreg |= hc >> 7;             // C flag
    sreg |= (v & 0x80) >> 4;     // V flag
    res |= z;
    sreg = flags_nzs(sreg, res);
    cpu.data[reg::addr::SREG] = (uint8_t)sreg;

    cpu.pc += 1;
    return 1;
}

uint32_t instr_cpi(atmega32u4_t& cpu, avr_instr_t i)
{
    unsigned dst = cpu.gpr(i.dst);
    unsigned src = i.src;
    unsigned res = (dst - src) & 0xff;
    sub_flags(cpu, res, dst, src);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_cp(atmega32u4_t& cpu, avr_instr_t i)
{
    unsigned dst = cpu.gpr(i.dst);
    unsigned src = cpu.gpr(i.src);
    unsigned res = (dst - src) & 0xff;
    sub_flags(cpu, res, dst, src);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_cpc(atmega32u4_t& cpu, avr_instr_t i)
{
    unsigned sreg = cpu.data[reg::addr::SREG];
    unsigned dst = cpu.gpr(i.dst);
    unsigned src = cpu.gpr(i.src);
    unsigned res = (dst - src - (sreg & reg::bit::SREG::C)) & 0xff;

    unsigned res_xor_src = res ^ src;
    unsigned hc = (res | src) ^ (dst & res_xor_src);
    unsigned v = ~res_xor_src & (res ^ dst);
    unsigned z = ~sreg & reg::bit::SREG::Z;
    sreg &= ~reg::bit::SREG::HSVNZC;
    sreg |= (hc & 0x08) << 2;    // H flag
    sreg |= hc >> 7;             // C flag
    sreg |= (v & 0x80) >> 4;     // V flag
    res |= z;
    sreg = flags_nzs(sreg, res);
    cpu.data[reg::addr::SREG] = (uint8_t)sreg;

    cpu.pc += 1;
    return 1;

}

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_out(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.st_ior<merged>(i.dst, cpu.gpr(i.src));
    cpu.pc += 1;
    return 1;
}
uint32_t instr_out(atmega32u4_t& cpu, avr_instr_t i) { return instr_out<false>(cpu, i); }
uint32_t instr_merged_out(atmega32u4_t& cpu, avr_instr_t i) { return instr_out<true>(cpu, i); }

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_in(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.gpr(i.dst) = cpu.ld_ior<merged>(i.src);
    cpu.pc += 1;
    return 1;
}
uint32_t instr_in(atmega32u4_t& cpu, avr_instr_t i) { return instr_in<false>(cpu, i); }
uint32_t instr_merged_in(atmega32u4_t& cpu, avr_instr_t i) { return instr_in<true>(cpu, i); }

uint32_t instr_ldi(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.gpr(i.dst) = i.src;
    cpu.pc += 1;
    return 1;
}

uint32_t instr_lpm(atmega32u4_t& cpu, avr_instr_t i)
{
    // TODO: handle RWW errors (0x0000 - 0x37ff while RWWSB is set in SPMCSR)
    uint16_t z = cpu.z_word();
    uint8_t res = 0x00;
    if(z < cpu.program_size())
        res = cpu.prog[z];
    if(cpu.spm_en_cycles != 0)
    {
        if(cpu.spm_op == cpu.SPM_OP_BLB_SET)
        {
            // reading fuse or lock bits
            switch(z)
            {
            case 0x0000: res = cpu.fuse_lo; break;
            case 0x0001: res = cpu.lock; break;
            case 0x0002: if(!cpu.is_tiny13a()) res = cpu.fuse_ext; break;
            case 0x0003: res = cpu.fuse_hi; break;
            default:
                break;
            }
        }
        else if(cpu.spm_op == cpu.SPM_OP_SIG_READ && cpu.is_tiny())
        {
            // ATtiny85 device signature imprint table (2586Q Table 20-6,
            // p. 149): signature bytes at 0, 2 and 4, the 8 MHz calibration
            // byte that reset loads into OSCCAL at 1 (20.3.2, p. 150). The
            // 6.4 MHz byte at 3 and the reserved bytes are not modelled and
            // read the flash, as a plain LPM.
            switch(z)
            {
            case 0x0000: res = cpu.tiny().signature[0]; break;
            case 0x0001: res = cpu.tiny().osccal_reset; break;
            case 0x0002: res = cpu.tiny().signature[1]; break;
            case 0x0004: res = cpu.tiny().signature[2]; break;
            default:
                break;
            }
        }
        else if(cpu.spm_op == cpu.SPM_OP_SIG_READ)
        {
            switch(z)
            {
            case 0x0000: res = 0x1e; break;
            case 0x0002: res = cpu.is_2560() ? 0x98 : 0x95; break;
            case 0x0004: res = cpu.is_2560() ? 0x01 : cpu.is_328p() ? 0x0f : 0x87; break;
            case 0x0001: res = 0x6d; break;
            default:
                break;
            }
        }
    }
    cpu.gpr(i.dst) = res;
    // RFLB and SELFPRGEN clear after the LPM (2586Q 19.6.1, p. 143); RSIG
    // and SPMEN are taken to clear the same way.
    if(cpu.is_tiny() && (cpu.spm_op == cpu.SPM_OP_BLB_SET ||
        cpu.spm_op == cpu.SPM_OP_SIG_READ) && cpu.spm_en_cycles)
    {
        cpu.spm_op = cpu.SPM_OP_NONE;
        cpu.spm_en_cycles = 0;
        cpu.spm_busy = false;
        cpu.data[cpu.tiny().spmcsr] = 0;
        cpu.peripheral_queue.reschedule(UINT64_MAX, PQ_SPM);
    }
    cpu.pc += 1;
    if(i.word == 1)
    {
        // post increment z pointer
        ++z;
        cpu.gpr(30) = uint8_t(z >> 0);
        cpu.gpr(31) = uint8_t(z >> 8);
    }
    return 3;
}

uint32_t instr_elpm(atmega32u4_t& cpu, avr_instr_t i)
{
    uint32_t z = (uint32_t(cpu.data[0x5b] & 3) << 16) | cpu.z_word();
    cpu.gpr(i.dst) = cpu.prog[z];
    if(i.word == 1)
    {
        z = (z + 1) & 0x3ffff;
        cpu.gpr(30) = uint8_t(z);
        cpu.gpr(31) = uint8_t(z >> 8);
        cpu.data[0x5b] = uint8_t(z >> 16);
    }
    ++cpu.pc;
    return 3;
}

uint32_t instr_brbs(atmega32u4_t& cpu, avr_instr_t i)
{
    if(cpu.data[reg::addr::SREG] & (1 << i.src))
    {
        cpu.pc += (int16_t)i.word + 1;
        return 2;
    }
    cpu.pc += 1;
    return 1;
}

uint32_t instr_brbc(atmega32u4_t& cpu, avr_instr_t i)
{
    if(!(cpu.data[reg::addr::SREG] & (1 << i.src)))
    {
        cpu.pc += (int16_t)i.word + 1;
        return 2;
    }
    cpu.pc += 1;
    return 1;
}

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_lds(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.gpr(i.dst) = cpu.ld<merged>(i.word);
    cpu.pc += 2;
    return 2;
}
uint32_t instr_lds(atmega32u4_t& cpu, avr_instr_t i) { return instr_lds<false>(cpu, i); }
uint32_t instr_merged_lds(atmega32u4_t& cpu, avr_instr_t i) { return instr_lds<true>(cpu, i); }

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_sts(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.st<merged>(i.word, cpu.gpr(i.src));
    cpu.pc += 2;
    return 2;
}
uint32_t instr_sts(atmega32u4_t& cpu, avr_instr_t i) { return instr_sts<false>(cpu, i); }
uint32_t instr_merged_sts(atmega32u4_t& cpu, avr_instr_t i) { return instr_sts<true>(cpu, i); }

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_ldd_y(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t ptr = cpu.y_word();
    if(ptr == 0)
        cpu.autobreak(AB_NULL_REL_DEREF);
    ptr += i.dst;
    cpu.gpr(i.src) = cpu.ld<merged>(ptr);
    cpu.pc += 1;
    return 2;
}
uint32_t instr_ldd_y(atmega32u4_t& cpu, avr_instr_t i) { return instr_ldd_y<false>(cpu, i); }
uint32_t instr_merged_ldd_y(atmega32u4_t& cpu, avr_instr_t i) { return instr_ldd_y<true>(cpu, i); }

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_ldd_z(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t ptr = cpu.z_word();
    if(ptr == 0)
        cpu.autobreak(AB_NULL_REL_DEREF);
    ptr += i.dst;
    cpu.gpr(i.src) = cpu.ld<merged>(ptr);
    cpu.pc += 1;
    return 2;
}
uint32_t instr_ldd_z(atmega32u4_t& cpu, avr_instr_t i) { return instr_ldd_z<false>(cpu, i); }
uint32_t instr_merged_ldd_z(atmega32u4_t& cpu, avr_instr_t i) { return instr_ldd_z<true>(cpu, i); }

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_std_y(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t ptr = cpu.y_word();
    if(ptr == 0)
        cpu.autobreak(AB_NULL_REL_DEREF);
    ptr += i.dst;
    cpu.st<merged>(ptr, cpu.gpr(i.src));
    cpu.pc += 1;
    return 2;
}
uint32_t instr_std_y(atmega32u4_t& cpu, avr_instr_t i) { return instr_std_y<false>(cpu, i); }
uint32_t instr_merged_std_y(atmega32u4_t& cpu, avr_instr_t i) { return instr_std_y<true>(cpu, i); }

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_std_z(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t ptr = cpu.z_word();
    if(ptr == 0)
        cpu.autobreak(AB_NULL_REL_DEREF);
    ptr += i.dst;
    cpu.st<merged>(ptr, cpu.gpr(i.src));
    cpu.pc += 1;
    return 2;
}
uint32_t instr_std_z(atmega32u4_t& cpu, avr_instr_t i) { return instr_std_z<false>(cpu, i); }
uint32_t instr_merged_std_z(atmega32u4_t& cpu, avr_instr_t i) { return instr_std_z<true>(cpu, i); }

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_ld_st(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t ptr;

    if(i.dst <= 2) ptr = cpu.z_word();
    else if(i.dst <= 10) ptr = cpu.y_word();
    else ptr = cpu.x_word();

    // pre-decrement
    if(i.dst & 0x2)
        --ptr;

    if(!i.word)
        cpu.gpr(i.src) = cpu.ld<merged>(ptr);
    else
        cpu.st<merged>(ptr, cpu.gpr(i.src));

    // post-increment
    if(i.dst & 0x1)
        ++ptr;

    if(i.dst & 0x3)
    {
        // store back
        if(i.dst <= 2)
        {
            cpu.gpr(30) = uint8_t(ptr >> 0);
            cpu.gpr(31) = uint8_t(ptr >> 8);
        }
        else if(i.dst <= 10)
        {
            cpu.gpr(28) = uint8_t(ptr >> 0);
            cpu.gpr(29) = uint8_t(ptr >> 8);
        }
        else
        {
            cpu.gpr(26) = uint8_t(ptr >> 0);
            cpu.gpr(27) = uint8_t(ptr >> 8);
        }
    }

    cpu.pc += 1;
    return 2;
}
uint32_t instr_ld_st(atmega32u4_t& cpu, avr_instr_t i) { return instr_ld_st<false>(cpu, i); }
uint32_t instr_merged_ld_st(atmega32u4_t& cpu, avr_instr_t i) { return instr_ld_st<true>(cpu, i); }

template<bool merged, bool ld, int reg, bool inc, bool dec>
ARDENS_FORCEINLINE static uint32_t instr_super_ld_st(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t ptr;

    if(reg == 2) ptr = cpu.z_word();
    else if(reg == 1) ptr = cpu.y_word();
    else ptr = cpu.x_word();

    // pre-decrement
    if(dec)
        --ptr;

    if(ld)
        cpu.gpr(i.src) = cpu.ld<merged>(ptr);
    else
        cpu.st<merged>(ptr, cpu.gpr(i.src));

    // post-increment
    if(inc)
        ++ptr;

    if(inc || dec)
    {
        // store back
        if(reg == 2)
        {
            cpu.gpr(30) = uint8_t(ptr >> 0);
            cpu.gpr(31) = uint8_t(ptr >> 8);
        }
        else if(reg == 1)
        {
            cpu.gpr(28) = uint8_t(ptr >> 0);
            cpu.gpr(29) = uint8_t(ptr >> 8);
        }
        else
        {
            cpu.gpr(26) = uint8_t(ptr >> 0);
            cpu.gpr(27) = uint8_t(ptr >> 8);
        }
    }

    cpu.pc += 1;
    return 2;
}

uint32_t instr_ld_x    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 1, 0, 0, 0>(cpu, i); }
uint32_t instr_ld_y    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 1, 1, 0, 0>(cpu, i); }
uint32_t instr_ld_z    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 1, 2, 0, 0>(cpu, i); }
uint32_t instr_ld_x_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 1, 0, 1, 0>(cpu, i); }
uint32_t instr_ld_y_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 1, 1, 1, 0>(cpu, i); }
uint32_t instr_ld_z_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 1, 2, 1, 0>(cpu, i); }
uint32_t instr_ld_x_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 1, 0, 0, 1>(cpu, i); }
uint32_t instr_ld_y_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 1, 1, 0, 1>(cpu, i); }
uint32_t instr_ld_z_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 1, 2, 0, 1>(cpu, i); }
uint32_t instr_st_x    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 0, 0, 0, 0>(cpu, i); }
uint32_t instr_st_y    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 0, 1, 0, 0>(cpu, i); }
uint32_t instr_st_z    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 0, 2, 0, 0>(cpu, i); }
uint32_t instr_st_x_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 0, 0, 1, 0>(cpu, i); }
uint32_t instr_st_y_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 0, 1, 1, 0>(cpu, i); }
uint32_t instr_st_z_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 0, 2, 1, 0>(cpu, i); }
uint32_t instr_st_x_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 0, 0, 0, 1>(cpu, i); }
uint32_t instr_st_y_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 0, 1, 0, 1>(cpu, i); }
uint32_t instr_st_z_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<0, 0, 2, 0, 1>(cpu, i); }

uint32_t instr_merged_ld_x    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 1, 0, 0, 0>(cpu, i); }
uint32_t instr_merged_ld_y    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 1, 1, 0, 0>(cpu, i); }
uint32_t instr_merged_ld_z    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 1, 2, 0, 0>(cpu, i); }
uint32_t instr_merged_ld_x_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 1, 0, 1, 0>(cpu, i); }
uint32_t instr_merged_ld_y_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 1, 1, 1, 0>(cpu, i); }
uint32_t instr_merged_ld_z_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 1, 2, 1, 0>(cpu, i); }
uint32_t instr_merged_ld_x_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 1, 0, 0, 1>(cpu, i); }
uint32_t instr_merged_ld_y_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 1, 1, 0, 1>(cpu, i); }
uint32_t instr_merged_ld_z_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 1, 2, 0, 1>(cpu, i); }
uint32_t instr_merged_st_x    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 0, 0, 0, 0>(cpu, i); }
uint32_t instr_merged_st_y    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 0, 1, 0, 0>(cpu, i); }
uint32_t instr_merged_st_z    (atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 0, 2, 0, 0>(cpu, i); }
uint32_t instr_merged_st_x_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 0, 0, 1, 0>(cpu, i); }
uint32_t instr_merged_st_y_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 0, 1, 1, 0>(cpu, i); }
uint32_t instr_merged_st_z_inc(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 0, 2, 1, 0>(cpu, i); }
uint32_t instr_merged_st_x_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 0, 0, 0, 1>(cpu, i); }
uint32_t instr_merged_st_y_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 0, 1, 0, 1>(cpu, i); }
uint32_t instr_merged_st_z_dec(atmega32u4_t& cpu, avr_instr_t i) { return instr_super_ld_st<1, 0, 2, 0, 1>(cpu, i); }

uint32_t instr_push(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.push(cpu.gpr(i.src));
    cpu.pc += 1;
    return 2;
}

uint32_t instr_pop(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.gpr(i.src) = cpu.pop();
    cpu.pc += 1;
    return 2;
}

uint32_t instr_cpse(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t dst = cpu.gpr(i.dst);
    uint16_t src = cpu.gpr(i.src);
    if(src != dst)
    {
        cpu.pc += 1;
        return 1;
    }
    if(next_instr_is_two_words(cpu))
    {
        cpu.pc += 3;
        return 3;
    }
    cpu.pc += 2;
    return 2;
}

uint32_t instr_subi(atmega32u4_t& cpu, avr_instr_t i)
{
    sub_imm(cpu, i.dst, i.src, 0);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_sbci(atmega32u4_t& cpu, avr_instr_t i)
{
    unsigned sreg = cpu.data[reg::addr::SREG];
    unsigned dst = cpu.gpr(i.dst);
    unsigned src = i.src;
    unsigned res = (dst - src - (sreg & reg::bit::SREG::C)) & 0xff;
    cpu.gpr(i.dst) = (uint8_t)res;

    unsigned res_xor_src = res ^ src;
    unsigned hc = (res | src) ^ (dst & res_xor_src);
    unsigned v = ~res_xor_src & (res ^ dst);
    unsigned z = ~sreg & reg::bit::SREG::Z;
    sreg &= ~reg::bit::SREG::HSVNZC;
    sreg |= (hc & 0x08) << 2;    // H flag
    sreg |= hc >> 7;             // C flag
    sreg |= (v & 0x80) >> 4;     // V flag
    res |= z;
    sreg = flags_nzs(sreg, res);
    cpu.data[reg::addr::SREG] = (uint8_t)sreg;

    cpu.pc += 1;
    return 1;
}

uint32_t instr_ori(atmega32u4_t& cpu, avr_instr_t i)
{
    uint32_t dst = cpu.gpr(i.dst);
    uint32_t res = dst | i.src;
    cpu.gpr(i.dst) = res;
    uint8_t sreg = cpu.data[reg::addr::SREG] & ~(reg::bit::SREG::V | reg::bit::SREG::N | reg::bit::SREG::Z | reg::bit::SREG::S);
    if(res == 0) sreg |= reg::bit::SREG::Z;
    if(res & 0x80) sreg |= (reg::bit::SREG::N | reg::bit::SREG::S);
    cpu.data[reg::addr::SREG] = sreg;
    cpu.pc += 1;
    return 1;
}

uint32_t instr_andi(atmega32u4_t& cpu, avr_instr_t i)
{
    uint32_t dst = cpu.gpr(i.dst);
    uint32_t res = dst & i.src;
    cpu.gpr(i.dst) = res;
    uint8_t sreg = cpu.data[reg::addr::SREG] & ~(reg::bit::SREG::V | reg::bit::SREG::N | reg::bit::SREG::Z | reg::bit::SREG::S);
    if(res == 0) sreg |= reg::bit::SREG::Z;
    if(res & 0x80) sreg |= (reg::bit::SREG::N | reg::bit::SREG::S);
    cpu.data[reg::addr::SREG] = sreg;
    cpu.pc += 1;
    return 1;
}

uint32_t instr_adiw(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t src = i.src;
    uint16_t dst = cpu.gpr_word(i.dst);
    uint16_t res = dst + src;
    cpu.gpr(i.dst + 0) = uint8_t(res >> 0);
    cpu.gpr(i.dst + 1) = uint8_t(res >> 8);

    uint8_t sreg = cpu.data[reg::addr::SREG] & ~(reg::bit::SREG::Z | reg::bit::SREG::V | reg::bit::SREG::C | reg::bit::SREG::N | reg::bit::SREG::S);

    if(res == 0) sreg |= reg::bit::SREG::Z;         // Z
    sreg |= (~dst & res & 0x8000) >> 12; // V
    sreg |= (~res & dst & 0x8000) >> 15; // C
    sreg |= (res & 0x8000) >> 13;        // N
    sreg = flag_s(sreg);                 // S

    cpu.data[reg::addr::SREG] = sreg;

    //set_flag(cpu, reg::bit::SREG::Z, res == 0);
    //set_flag(cpu, reg::bit::SREG::V, ~dst & res & 0x8000);
    //set_flag(cpu, reg::bit::SREG::C, ~res & dst & 0x8000);
    //set_flag(cpu, reg::bit::SREG::N, res & 0x8000);
    //set_flag_s(cpu);

    cpu.pc += 1;
    return 2;
}

uint32_t instr_sbiw(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t src = i.src;
    uint16_t dst = cpu.gpr_word(i.dst);
    uint16_t res = dst - src;
    cpu.gpr(i.dst + 0) = uint8_t(res >> 0);
    cpu.gpr(i.dst + 1) = uint8_t(res >> 8);

    // in the AVR instruction set manual (seemingly a typo):
    //set_flag(cpu, reg::bit::SREG::V, res & ~dst & 0x8000);

    uint8_t sreg = cpu.data[reg::addr::SREG] & ~(reg::bit::SREG::Z | reg::bit::SREG::V | reg::bit::SREG::C | reg::bit::SREG::N | reg::bit::SREG::S);

    if(res == 0) sreg |= reg::bit::SREG::Z;         // Z
    sreg |= (dst & ~res & 0x8000) >> 12; // V
    sreg |= (res & ~dst & 0x8000) >> 15; // C
    sreg |= (res & 0x8000) >> 13;        // N
    sreg = flag_s(sreg);                 // S

    cpu.data[reg::addr::SREG] = sreg;

    //set_flag(cpu, reg::bit::SREG::Z, res == 0);
    //set_flag(cpu, reg::bit::SREG::V, dst & ~res & 0x8000);
    //set_flag(cpu, reg::bit::SREG::C, res & ~dst & 0x8000);
    //set_flag(cpu, reg::bit::SREG::N, res & 0x8000);
    //set_flag_s(cpu);

    cpu.pc += 1;
    return 2;
}

uint32_t instr_bset(atmega32u4_t& cpu, avr_instr_t i)
{
    // src: bit, dst: mask
    cpu.data[reg::addr::SREG] |= i.dst;
    cpu.io_reg_accessed = true;
    cpu.pc += 1;
    return 1;
}

uint32_t instr_bclr(atmega32u4_t& cpu, avr_instr_t i)
{
    // src: bit, dst: mask
    cpu.data[reg::addr::SREG] &= i.dst;
    cpu.io_reg_accessed = true;
    cpu.pc += 1;
    return 1;
}

// AVR bit instructions address a single bit, including in write-one-to-clear
// flags and the write-one-to-toggle PIN registers.
// Ordinary register writes (OUT, STS, etc.) still use the full byte.
template<bool merged>
ARDENS_FORCEINLINE static void write_io_bit(atmega32u4_t& cpu, avr_instr_t i, bool set)
{
    const uint16_t data_addr = uint16_t(i.dst) + 32;
    // Mega's PINA/PING and TIFR5 occupy low I/O addresses not present on
    // the shared AVR5 profiles. PINx is write-one-to-toggle and TIFR5 is
    // write-one-to-clear, so SBI/CBI must write only the selected bit just
    // like the other PINx/TIFR registers below (never read-modify-write).
    if(cpu.is_2560() && (data_addr == reg::addr::PINA ||
        data_addr == reg::addr::PING || data_addr == reg::addr::TIFR5))
    {
        cpu.st_ior<merged>(i.dst, set ? i.src : 0);
        return;
    }
    if(cpu.is_tiny())
    {
        // The tiny chips' bit-accessible I/O (0x00-0x1F) has its own map, so
        // the ATmega flag/PIN list below does not apply (on the ATtiny13A
        // those addresses are ADCSRB, ADCSRA, PCMSK, PINB, DDRB, PORTB and
        // EECR). SBI/CBI change only the specified bit (8126 and 2586Q 5.4);
        // on PINB that bit toggles PORTB. ADCSRA keeps a read-modify-write:
        // the ADIF description of both datasheets says SBI and CBI on
        // ADCSRA can disable a pending interrupt (DS40002307A 14.12.2,
        // p. 99; 2586Q 17.13.2, p. 136).
        if(data_addr == cpu.tiny().pinb)
        {
            cpu.st_ior<merged>(i.dst, set ? i.src : 0);
            return;
        }
        // ATtiny85 USISR and USICR: the addressed bit only, so SBI leaves the
        // other write-one-to-clear flags and the USICLK select alone (2586Q
        // register summary note 3, p. 201).
        if(cpu.is_tiny85() && (data_addr == cpu.tiny().usisr || data_addr == cpu.tiny().usicr))
        {
            if(!merged) cpu.just_written = data_addr;
            cpu.st_tiny85_usi(data_addr, set ? i.src : 0, i.src);
            return;
        }
        uint8_t x = cpu.ld_ior<merged>(i.dst);
        // ACSR: ACI (bit 4) is write-one-to-clear and its description has
        // no read-modify-write caveat, so SBI/CBI on another bit write a
        // zero to it and a pending ACI stays (DS40002307A 5.4, p. 26,
        // register summary note 2, p. 165, and 13.2.2, p. 86; 2586Q 5.4,
        // p. 20, register summary note 3, p. 201, and 16.2.2, p. 120).
        if(data_addr == cpu.tiny().acsr && i.src != 0x10) x &= uint8_t(~0x10);
        cpu.st_ior<merged>(i.dst, set ? x | i.src : x & ~i.src);
        return;
    }
    switch(i.dst + 32)
    {
    case reg::addr::PINB:
    case reg::addr::PINC:
    case reg::addr::PIND:
    case reg::addr::PINE:
    case reg::addr::PINF:
    case reg::addr::TIFR0:
    case reg::addr::TIFR1:
    case reg::addr::TIFR2:
    case reg::addr::TIFR3:
    case reg::addr::TIFR4:
    case reg::addr::PCIFR:
    case reg::addr::EIFR:
        cpu.st_ior<merged>(i.dst, set ? i.src : 0);
        break;
    default:
        uint8_t x = cpu.ld_ior<merged>(i.dst);
        cpu.st_ior<merged>(i.dst, set ? x | i.src : x & ~i.src);
        break;
    }
}

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_sbi(atmega32u4_t& cpu, avr_instr_t i)
{
    write_io_bit<merged>(cpu, i, true);
    cpu.pc += 1;
    return 2;
}
uint32_t instr_sbi(atmega32u4_t& cpu, avr_instr_t i) { return instr_sbi<false>(cpu, i); }
uint32_t instr_merged_sbi(atmega32u4_t& cpu, avr_instr_t i) { return instr_sbi<true>(cpu, i); }

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_cbi(atmega32u4_t& cpu, avr_instr_t i)
{
    write_io_bit<merged>(cpu, i, false);
    cpu.pc += 1;
    return 2;
}
uint32_t instr_cbi(atmega32u4_t& cpu, avr_instr_t i) { return instr_cbi<false>(cpu, i); }
uint32_t instr_merged_cbi(atmega32u4_t& cpu, avr_instr_t i) { return instr_cbi<true>(cpu, i); }

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_sbis(atmega32u4_t& cpu, avr_instr_t i)
{
    if(cpu.ld_ior<merged>(i.dst) & i.src)
    {
        if(next_instr_is_two_words(cpu))
        {
            cpu.pc += 3;
            return 3;
        }
        cpu.pc += 2;
        return 2;
    }
    cpu.pc += 1;
    return 1;
}
uint32_t instr_sbis(atmega32u4_t& cpu, avr_instr_t i) { return instr_sbis<false>(cpu, i); }
uint32_t instr_merged_sbis(atmega32u4_t& cpu, avr_instr_t i) { return instr_sbis<true>(cpu, i); }

template<bool merged>
ARDENS_FORCEINLINE static uint32_t instr_sbic(atmega32u4_t& cpu, avr_instr_t i)
{
    if(!(cpu.ld_ior<merged>(i.dst) & i.src))
    {
        if(next_instr_is_two_words(cpu))
        {
            cpu.pc += 3;
            return 3;
        }
        cpu.pc += 2;
        return 2;
    }
    cpu.pc += 1;
    return 1;
}
uint32_t instr_sbic(atmega32u4_t& cpu, avr_instr_t i) { return instr_sbic<false>(cpu, i); }
uint32_t instr_merged_sbic(atmega32u4_t& cpu, avr_instr_t i) { return instr_sbic<true>(cpu, i); }

uint32_t instr_sbrs(atmega32u4_t& cpu, avr_instr_t i)
{
    if(cpu.gpr(i.dst) & i.src)
    {
        if(next_instr_is_two_words(cpu))
        {
            cpu.pc += 3;
            return 3;
        }
        cpu.pc += 2;
        return 2;
    }
    cpu.pc += 1;
    return 1;
}

uint32_t instr_sbrc(atmega32u4_t& cpu, avr_instr_t i)
{
    if(!(cpu.gpr(i.dst) & i.src))
    {
        if(next_instr_is_two_words(cpu))
        {
            cpu.pc += 3;
            return 3;
        }
        cpu.pc += 2;
        return 2;
    }
    cpu.pc += 1;
    return 1;
}

uint32_t instr_bld(atmega32u4_t& cpu, avr_instr_t i)
{
    if(cpu.data[reg::addr::SREG] & reg::bit::SREG::T)
        cpu.gpr(i.dst) |= i.src;
    else
        cpu.gpr(i.dst) &= ~i.src;
    cpu.pc += 1;
    return 1;
}

uint32_t instr_bst(atmega32u4_t& cpu, avr_instr_t i)
{
    set_flag(cpu, reg::bit::SREG::T, cpu.gpr(i.dst) & i.src);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_com(atmega32u4_t& cpu, avr_instr_t i)
{
    uint8_t src = cpu.gpr(i.dst);
    uint8_t res = ~src;
    cpu.gpr(i.dst) = res;
    set_flag(cpu, reg::bit::SREG::V, 0);
    set_flag(cpu, reg::bit::SREG::C, 1);
    set_flags_nzs(cpu, res);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_neg(atmega32u4_t& cpu, avr_instr_t i)
{
    uint8_t src = cpu.gpr(i.dst);
    uint8_t res = uint8_t(-src);
    cpu.gpr(i.dst) = res;

    set_flag(cpu, reg::bit::SREG::H, (res | src) & 0x8);
    set_flag(cpu, reg::bit::SREG::V, res == 0x80);
    set_flag(cpu, reg::bit::SREG::C, res != 0x00);
    set_flags_nzs(cpu, res);
    
    cpu.pc += 1;
    return 1;
}

uint32_t instr_swap(atmega32u4_t& cpu, avr_instr_t i)
{
    uint8_t dst = cpu.gpr(i.dst);
    dst = (dst >> 4) | (dst << 4);
    cpu.gpr(i.dst) = dst;
    cpu.pc += 1;
    return 1;
}

uint32_t instr_inc(atmega32u4_t& cpu, avr_instr_t i)
{
    uint8_t dst = cpu.gpr(i.dst);
    uint8_t res = dst + 1;
    cpu.gpr(i.dst) = res;
    set_flag(cpu, reg::bit::SREG::V, res == 0x80);
    set_flags_nzs(cpu, res);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_dec(atmega32u4_t& cpu, avr_instr_t i)
{
    uint8_t dst = cpu.gpr(i.dst);
    uint8_t res = dst - 1;
    cpu.gpr(i.dst) = res;
    set_flag(cpu, reg::bit::SREG::V, dst == 0x80);
    set_flags_nzs(cpu, res);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_asr(atmega32u4_t& cpu, avr_instr_t i)
{
    uint8_t dst = cpu.gpr(i.dst);
    uint8_t res = (dst >> 1) | (dst & 0x80);
    cpu.gpr(i.dst) = res;
    set_flag(cpu, reg::bit::SREG::C, dst & 0x1);
    set_flag(cpu, reg::bit::SREG::V, (dst >> 7) ^ (dst & 1));
    set_flags_nzs(cpu, res);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_lsr(atmega32u4_t& cpu, avr_instr_t i)
{
    uint8_t dst = cpu.gpr(i.dst);
    uint8_t res = (dst >> 1);
    cpu.gpr(i.dst) = res;
    set_flag(cpu, reg::bit::SREG::C, dst & 0x1);
    set_flag(cpu, reg::bit::SREG::V, dst & 0x1);
    set_flag(cpu, reg::bit::SREG::S, dst & 0x1);
    set_flag(cpu, reg::bit::SREG::N, 0);
    set_flag(cpu, reg::bit::SREG::Z, res == 0);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_ror(atmega32u4_t& cpu, avr_instr_t i)
{
    uint8_t dst = cpu.gpr(i.dst);
    uint8_t res = dst >> 1;
    if(cpu.data[reg::addr::SREG] & reg::bit::SREG::C)
        res |= 0x80;
    cpu.gpr(i.dst) = res;
    set_flag(cpu, reg::bit::SREG::C, dst & 0x1);
    set_flag(cpu, reg::bit::SREG::V, (res >> 7) ^ (dst & 0x1));
    set_flags_nzs(cpu, res);
    cpu.pc += 1;
    return 1;
}

uint32_t instr_sleep(atmega32u4_t& cpu, avr_instr_t i)
{
    if(cpu.is_tiny())
    {
        // SE in MCUCR; SM[1:0] = 11 is reserved (2586Q Table 7-2, p. 38)
        // and, as the reserved modes of the ATmega profiles, does not sleep.
        const tiny_regs_t& t = cpu.tiny();
        const uint8_t mode = (cpu.data[t.mcucr] >> 3) & 3;
        if((cpu.data[t.mcucr] & 0x20) && mode != 3)
        {
            cpu.active = false;
            cpu.sleep328p = true;
            cpu.sleep328p_mode = mode;
            cpu.sleep328p_start_cycle = cpu.cycle_count;
            if(mode == 2 && cpu.tiny_adc_busy)
            {
                cpu.tiny_adc_busy = false;
                cpu.tiny_adc_sampled = false;
                cpu.data[t.adcsra] &= ~0x40;
                cpu.peripheral_queue.reschedule(UINT64_MAX, PQ_ADC);
            }
            else if(mode <= 1 && (cpu.data[t.adcsra] & 0x80) && !cpu.tiny_adc_busy)
            {
                // Idle and ADC Noise Reduction start a conversion of an
                // enabled ADC on entry (8126 and 2586Q 7.1.1-7.1.2, p. 34-35).
                cpu.data[t.adcsra] |= 0x40;
                cpu.start_tiny_adc();
                if(!cpu.tiny_adc_busy) cpu.data[t.adcsra] &= ~0x40;
            }
        }
    }
    else if(cpu.data[reg::addr::SMCR] & 0x1)
    {
        cpu.enter_sleep328p();
    }
    cpu.pc += 1;
    return 1;
}

uint32_t instr_mul(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t src = cpu.gpr(i.src);
    uint16_t dst = cpu.gpr(i.dst);
    uint16_t res = src * dst;
    cpu.gpr(0) = uint8_t(res >> 0);
    cpu.gpr(1) = uint8_t(res >> 8);
    set_flag(cpu, reg::bit::SREG::Z, res == 0);
    set_flag(cpu, reg::bit::SREG::C, res & 0x8000);
    cpu.pc += 1;
    return 2;
}

uint32_t instr_muls(atmega32u4_t& cpu, avr_instr_t i)
{
    int16_t src = (int8_t)cpu.gpr(i.src);
    int16_t dst = (int8_t)cpu.gpr(i.dst);
    int16_t res = src * dst;
    cpu.gpr(0) = uint8_t((uint16_t)res >> 0);
    cpu.gpr(1) = uint8_t((uint16_t)res >> 8);
    set_flag(cpu, reg::bit::SREG::Z, res == 0);
    set_flag(cpu, reg::bit::SREG::C, res & 0x8000);
    cpu.pc += 1;
    return 2;
}

uint32_t instr_mulsu(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t src = cpu.gpr(i.src);
    int16_t dst = (int8_t)cpu.gpr(i.dst);
    int16_t res = src * dst;
    cpu.gpr(0) = uint8_t((uint16_t)res >> 0);
    cpu.gpr(1) = uint8_t((uint16_t)res >> 8);
    set_flag(cpu, reg::bit::SREG::Z, res == 0);
    set_flag(cpu, reg::bit::SREG::C, res & 0x8000);
    cpu.pc += 1;
    return 2;
}

uint32_t instr_fmul(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t src = cpu.gpr(i.src);
    uint16_t dst = cpu.gpr(i.dst);
    uint16_t res = src * dst;
    cpu.gpr(0) = uint8_t((uint16_t)res << 1);
    cpu.gpr(1) = uint8_t((uint16_t)res >> 7);
    set_flag(cpu, reg::bit::SREG::Z, res == 0);
    set_flag(cpu, reg::bit::SREG::C, res & 0x8000);
    cpu.pc += 1;
    return 2;
}

uint32_t instr_fmuls(atmega32u4_t& cpu, avr_instr_t i)
{
    int16_t src = (int8_t)cpu.gpr(i.src);
    int16_t dst = (int8_t)cpu.gpr(i.dst);
    int16_t res = src * dst;
    cpu.gpr(0) = uint8_t((uint16_t)res << 1);
    cpu.gpr(1) = uint8_t((uint16_t)res >> 7);
    set_flag(cpu, reg::bit::SREG::Z, res == 0);
    set_flag(cpu, reg::bit::SREG::C, res & 0x8000);
    cpu.pc += 1;
    return 2;
}

uint32_t instr_fmulsu(atmega32u4_t& cpu, avr_instr_t i)
{
    uint16_t src = cpu.gpr(i.src);
    int16_t dst = (int8_t)cpu.gpr(i.dst);
    int16_t res = src * dst;
    cpu.gpr(0) = uint8_t((uint16_t)res << 1);
    cpu.gpr(1) = uint8_t((uint16_t)res >> 7);
    set_flag(cpu, reg::bit::SREG::Z, res == 0);
    set_flag(cpu, reg::bit::SREG::C, res & 0x8000);
    cpu.pc += 1;
    return 2;
}

uint32_t instr_merged_ldi2(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.gpr(i.dst) = i.src;
    cpu.gpr(i.m0) = i.m1;
    cpu.pc += 2;
    return 2;
}

uint32_t instr_merged_dec_brne(atmega32u4_t& cpu, avr_instr_t i)
{
    uint8_t dst = cpu.gpr(i.dst);
    uint8_t res = dst - 1;
    cpu.gpr(i.dst) = res;
    unsigned sreg = cpu.data[reg::addr::SREG] & ~(reg::bit::SREG::V | reg::bit::SREG::N | reg::bit::SREG::Z | reg::bit::SREG::S);
    if(dst == 0x80) sreg |= reg::bit::SREG::V;
    sreg = flags_nzs(sreg, res);
    cpu.data[reg::addr::SREG] = sreg;

    if(res != 0)
    {
        cpu.pc += (int16_t)i.word + 2;
        return 3;
    }

    cpu.pc += 2;
    return 2;
}

uint32_t instr_merged_add_adc(atmega32u4_t& cpu, avr_instr_t i)
{
    unsigned dst = cpu.gpr(i.dst) + cpu.gpr(i.dst + 1) * 256;
    unsigned src = cpu.gpr(i.src) + cpu.gpr(i.src + 1) * 256;
    unsigned res = (dst + src) & 0xffff;
    cpu.gpr(i.dst + 0) = (uint8_t)(res >> 0);
    cpu.gpr(i.dst + 1) = (uint8_t)(res >> 8);

    unsigned dst_xor_src = dst ^ src;
    unsigned hc = (dst | src) ^ (res & dst_xor_src);
    unsigned v = ~dst_xor_src & (dst ^ res);
    unsigned sreg = cpu.data[reg::addr::SREG] & ~reg::bit::SREG::HSVNZC;
    sreg |= (hc & 0x0800) >> 6;  // H flag
    sreg |= hc >> 15;            // C flag
    sreg |= (v & 0x8000) >> 12;  // V flag
    sreg = flags_nzs(sreg, uint8_t(res >> 8));
    cpu.data[reg::addr::SREG] = (uint8_t)sreg;

    cpu.pc += 2;
    return 2;
}

uint32_t instr_merged_sub_sbc(atmega32u4_t& cpu, avr_instr_t i)
{
    unsigned dst = cpu.gpr(i.dst) + cpu.gpr(i.dst + 1) * 256;
    unsigned src = cpu.gpr(i.src) + cpu.gpr(i.src + 1) * 256;
    unsigned res = (dst - src) & 0xffff;
    cpu.gpr(i.dst + 0) = (uint8_t)(res >> 0);
    cpu.gpr(i.dst + 1) = (uint8_t)(res >> 8);

    unsigned sreg = cpu.data[reg::addr::SREG] & ~reg::bit::SREG::HSVNZC;
    unsigned hc = (~dst & src) | (src & res) | (res & ~dst);
    unsigned v = (dst & ~src & ~res) | (~dst & src & res);
    sreg |= (hc & 0x0800) >> 6;  // H flag
    sreg |= hc >> 15;            // C flag
    sreg |= (v & 0x8000) >> 12;  // V flag
    sreg = flags_nzs16(sreg, res);
    cpu.data[reg::addr::SREG] = (uint8_t)sreg;

    cpu.pc += 2;
    return 2;
}

uint32_t instr_merged_cp_cpc(atmega32u4_t& cpu, avr_instr_t i)
{
    unsigned dst = cpu.gpr(i.dst) + cpu.gpr(i.dst + 1) * 256;
    unsigned src = cpu.gpr(i.src) + cpu.gpr(i.src + 1) * 256;
    unsigned res = (dst - src) & 0xffff;

    unsigned sreg = cpu.data[reg::addr::SREG] & ~reg::bit::SREG::HSVNZC;
    unsigned hc = (~dst & src) | (src & res) | (res & ~dst);
    unsigned v = (dst & ~src & ~res) | (~dst & src & res);
    sreg |= (hc & 0x0800) >> 6;  // H flag
    sreg |= hc >> 15;            // C flag
    sreg |= (v & 0x8000) >> 12;  // V flag
    sreg = flags_nzs16(sreg, res);
    cpu.data[reg::addr::SREG] = (uint8_t)sreg;

    cpu.pc += 2;
    return 2;
}

uint32_t instr_merged_subi_sbci(atmega32u4_t& cpu, avr_instr_t i)
{
    unsigned dst = cpu.gpr(i.dst) + cpu.gpr(i.src) * 256;
    unsigned src = i.word;
    unsigned res = (dst - src) & 0xffff;
    cpu.gpr(i.dst) = (uint8_t)(res >> 0);
    cpu.gpr(i.src) = (uint8_t)(res >> 8);

    unsigned sreg = cpu.data[reg::addr::SREG] & ~reg::bit::SREG::HSVNZC;
    unsigned hc = (~dst & src) | (src & res) | (res & ~dst);
    unsigned v = (dst & ~src & ~res) | (~dst & src & res);
    sreg |= (hc & 0x0800) >> 6;  // H flag
    sreg |= hc >> 15;            // C flag
    sreg |= (v & 0x8000) >> 12;  // V flag
    sreg = flags_nzs16(sreg, res);
    cpu.data[reg::addr::SREG] = (uint8_t)sreg;

    cpu.pc += 2;
    return 2;
}

uint32_t instr_merged_delay(atmega32u4_t& cpu, avr_instr_t i)
{
    cpu.pc += i.src;
    return i.word;
}

}

