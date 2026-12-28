# Ardens (Jumperly fork)

- Upstream: https://github.com/tiberiusbrown/Ardens
- Fork: https://github.com/jumperly/Ardens
- License: MIT (LICENSE.txt, Peter Brown); Bitsery retains its MIT notice.
- Upstream base: 0af7b20e99fc98352c3f2eab8d76a50cbf6613d2.
- Jumperly pins this repository at emulator/ardens in its monorepo.

## Branch policy

| Branch | Purpose |
| --- | --- |
| master | Mirror of upstream/master. No Jumperly commits; sync by fast-forward only. |
| patch/host-abi | Fork-only standalone AVR host ABI and integration changes. |
| patch/<topic> | Individual future changes for upstream review, based on upstream/master where possible. |
| jumperly | Default development/integration branch; merge upstream/master and reviewed patch branches here, then update the monorepo gitlink. |

Do not force-push shared branches. Merge upstream updates into jumperly and
resolve changes before moving the monorepo pin. Keep upstream contributions
separate from Jumperly-specific code.

## Imported patches

The initial host-ABI patch transfers the production-tested Leonardo implementation
from the monorepo's former vendored copy without redesigning the CPU:

- Deferred peripheral transactions, GPIO input/output, instruction counting,
  interrupt sources, UART1 and scheduler boundaries.
- ADC start/interrupt semantics; SPI and TWI transaction timing.
- SBI/CBI single-bit handling, unknown-instruction halt, PWM compare buffering.
- EEPROM programming through reset and watchdog reset callbacks.
- Simplified native USB CDC for Arduino firmware.
- Standalone C ABI in jumperly/avr.cpp; jumperly/absim_i2c_link.cpp contains
  the I2C link implementation extracted from upstream src/absim_arduboy.cpp
  (lines 227-657 at the base revision).
- ARDENS_JUMPERLY selects the standalone build: no Arduboy flashcart and
  Arduino endpoint 3 CDC. Native builds retain their original flashcart
  definitions and endpoint scan.

The upstream application, GUI, bootloaders and unrelated dependencies are not
compiled into the standalone WASM. The upstream desktop builds are not the
release target of the fork-specific workflow. The original source history and
license notices are retained.

## Build and test

Run from the fork root using the pinned Emscripten Docker image:

    docker run --rm -v "$PWD:/src" -w /src "$(cat jumperly/emsdk-image.txt)" sh jumperly/build-wasm.sh
    node --test jumperly/smoke.test.mjs

No recursive dependency checkout is needed for this target: Bitsery is tracked
in the upstream tree. The monorepo runs the full ABI and real Arduino firmware
regression suite, including USB CDC, USART1, ADC/PWM, SPI/TWI, EEPROM and
mixed AVR/ESP simulations. The fork smoke test checks the actual WASM directly
without needing private fixtures.

The ATmega328P patch depends on the integrated host ABI. The shared AVR5
interpreter selects a device profile using avr_new_device(0 = ATmega32U4,
1 = ATmega328P); avr_new() remains compatible. ATmega328P has 2 KiB SRAM,
32 KiB flash, 1 KiB EEPROM, PORTB/C/D, USART0, INT0/1 and PCINT0/1/2,
Timer0/1/2, ADC0-7, and SPI/TWI master and slave support. The standalone model starts
at 16 MHz, without bootloader or USB controller on 328P. The expanded profile
implements protected CLKPR/WDTCSR writes, independent watchdog/EEPROM timing,
sleep/wake clock gating, compare output latches, external T0/T1, ICP1/ACIC,
comparator and DIDR, ADC sample/complete events with auto-trigger and
data-register locking, and USART frame/FIFO semantics including ninth-bit
transfer. The host supplies ADC reference and analog input values from its
circuit model. PWM is represented as frequency and duty at the host boundary.
SPI exposes byte-level slave transfers with SS, DDR and SPIF/WCOL behavior.
TWI exposes a detached host transaction for clock stretching; AVR instructions,
timers and watchdog continue while an addressed firmware slave services TWINT.
Asynchronous Timer2 has no external TOSC source on these board manifests.
Full bit-waveform bus timing, arbitrary alternate-function mux modes,
physical USB/ISP, and exact power/fuse behavior remain outside the model.
ATmega2560 (ID 2), ATtiny13A (ID 3) and ATtiny85 (ID 4) are separate profiles.

After every reset (power-on, RESET, watchdog) a chip stays in reset for its
start-up time: the delay counter and the oscillator start its fuses select, 65 ms
and 16K + 14 clocks with the crystal of the three boards, 64 ms and 14 clocks on
the RC oscillator of the ATtiny chips. Time passes, no instruction runs, no
peripheral has a clock, and the byte of EEPROM a reset found under way is
completed. avr_startup_delay(1) before avr_load() turns it on; it is off in a new
core, where the program starts with the first cycle. avr_in_startup() tells
whether the chip still waits.

avr_reset() takes the flags the reset leaves in MCUSR: 1 a power-on, which loses
the SRAM, 2 the RESET pin, 4 a brown-out, which keeps the SRAM. avr_set_fuse_high()
selects BOOTRST and BOOTSZ of an ATmega before avr_load(): the host of the
Leonardo programs 0xD8 and loads the Caterina bootloader into the last 4 KiB of the
flash with the sketch, so every reset starts there, as on the board. Without that
call a program starts at address 0. The brown-out detector itself is the host's:
it holds the chip while the supply is too low.

On a supply too low for its clock an ATtiny reads its memories wrong, as the real
chip does. The host knows the supply: avr_late_lines(chip, clkps, rising, kept)
gives, for one setting of CLKPS, how many losses there are on the average for one
line and one read, of a line that has to rise to 1 and of one that was up in the
word before. A lost line reads 0. This goes for both words of an instruction and
for what LD, LDD, LDS, POP, RET and RETI bring from the SRAM; LPM, I/O, registers,
arithmetic and addresses hold much longer and are left alone. The losses come at
random, from a generator that belongs to the chip: avr_seed() sets it, a reset does
not, so one run is like another. From the first lost line to the next reset
(avr_derailed()) a word that is no instruction, erased flash among it, runs as a
NOP, and the program counter goes round at the end of the flash. In a program that
has been read right such a word stops the core, as before. avr_lines_lost() counts
the lines. With all rates 0 the core runs its plain step, cycle for cycle as
without all this; atmega32u4_t::decode_words() was split from decode() for it. The
ATmega chips refuse the call. The volts, their sources and the reasons are in
packages/parts/src/boards/support/docs/avr-low-supply-facts.md of the monorepo.

The expanded Jumperly ATmega32U4 profile shares the scheduled ADC,
USART FIFO/ninth-bit and reset/watchdog paths where the silicon permits.
Its distinct MUX5/AREF/2.56 V/differential ADC, comparator, DIDR, USART1,
Timer0/1/3/4 OC and capture mapping, external T0/T1 clocks, PLL timer domain,
protected CLKPR and sleep/wake sources remain device-specific. SPI supports
the internal PB0/SS slave path at silicon ABI level; stock Leonardo exposes
only SCK/MOSI/MISO on ICSP, so its board adapter registers no fictional SS.
TWI slave transactions share the deferred firmware-peer protocol. Physical
USB, analog noise, exact alternate-function combinations, full Timer4
dead-time/fault behavior and bit-level bus waveforms remain outside the
verified model.

The ATtiny85 profile (avr_new_device(4), Microchip 2586Q) is an AVR25 device
with 8 KiB flash, 512 B SRAM and 512 B EEPROM. It models port B with the PINB
synchronizer, INT0 and PCINT, Timer0 with external T0, Timer1 on the CPU clock
or the 64/32 MHz PLL with PWM, inverted outputs and dead time, the USI in
three-wire and two-wire mode (strobe, Timer0 compare or external clock, start
detector, SCL hold), the ADC with differential pairs and the temperature
channel, the analog comparator, the 128 kHz watchdog and the Idle, ADC Noise
Reduction and Power-down sleep modes. avr_set_fuse_low() selects the low fuse
before loading (0x62: 1 MHz RC/8, 0xE2: 8 MHz RC, 0xF1: 16 MHz PLL). PB5 stays
RESET with its pull-up; SPM has no effect, as with the factory SELFPRGEN fuse.
Fuse programming other than that low fuse, BOD (BODS and BODSE are only
stored), debugWIRE, external clocks, the oscillator start on a wake-up and PLL
lock times are outside the model. The I2C and SPI paths to transaction-level parts are host-side pin
bridges in the monorepo, not part of the core.
