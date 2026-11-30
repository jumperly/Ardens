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

Only ATmega32U4 is supported by this ABI today. ATmega328P, ATmega2560 and
ATtiny85 require separate device implementations and regression tests.
