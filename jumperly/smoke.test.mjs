import assert from 'node:assert/strict';
import { readFileSync } from 'node:fs';
import { test } from 'node:test';

const wasm = readFileSync(process.env.AVR_WASM || new URL('../build-jumperly/avr.wasm', import.meta.url));

test('standalone ABI executes ATmega32U4 instructions and resets', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new();
  const flash = new Uint8Array(32768).fill(255);
  flash.set([0x3f, 0x9a, 0x47, 0x9a, 0x47, 0x98, 0xfd, 0xcf]);
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length - 1), 0);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    assert.equal(e.avr_data_read(a, 0x54) & 0x01, 0x01); // PORF.
    assert.equal(e.avr_gpio_state(a, 13), 0);
    for (const state of [1, 2, 1]) {
      assert.equal(e.avr_run(a, 160), 2);
      assert.equal(e.avr_gpio_state(a, 13), state);
    }
    assert.equal(e.avr_cycles(a), 6);
    assert.equal(e.avr_instructions(a), 3);
    e.avr_reset(a, 0);
    assert.equal(e.avr_data_read(a, 0x54) & 0x02, 0x02); // EXTRF.
    assert.equal(e.avr_cycles(a), 6);
    assert.equal(e.avr_gpio_state(a, 13), 0);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('standalone ABI selects ATmega328P without changing Leonardo default', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  assert.equal(e.avr_new_device(999), 0);
  const a = e.avr_new_device(1);
  const flash = new Uint8Array(32768).fill(255);
  // SBI DDRB,5; SBI PORTB,5; CBI PORTB,5; RJMP -3.
  flash.set([0x25, 0x9a, 0x2d, 0x9a, 0x2d, 0x98, 0xfd, 0xcf]);
  const p = e.malloc(flash.length);
  try {
    assert.ok(a);
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    for (const state of [1, 2, 1]) {
      assert.equal(e.avr_run(a, 160), 2);
      assert.equal(e.avr_gpio_state(a, 13), state);
    }
    assert.equal(e.avr_gpio_state(a, 20), 0);
    assert.equal(e.avr_cycles(a), 6);
    e.avr_reset(a, 0);
    assert.equal(e.avr_gpio_state(a, 13), 0);
  } finally { e.free(p); e.avr_delete(a); }
});

test('standalone ABI runs the ATtiny13A AVR25 profile with its factory clock', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // SBI DDRB,0; SBI PORTB,0; CBI PORTB,0; RJMP -1.
  flash.set([0xb8, 0x9a, 0xc0, 0x9a, 0xc0, 0x98, 0xff, 0xcf]);
  const p = e.malloc(flash.length);
  try {
    assert.ok(a);
    assert.equal(e.avr_program_size(a), 1024);
    assert.equal(e.avr_data_size(a), 0xa0);
    assert.equal(e.avr_eeprom_size(a), 64);
    // Factory 0x6A with EESAVE programmed (MicroCore "EEPROM retained": see avr.cpp).
    assert.equal(e.avr_fuse_low(a), 0x2a);
    assert.equal(e.avr_fuse_high(a), 0xff);
    assert.deepEqual([0, 1, 2].map(i => e.avr_signature_byte(a, i)), [0x1e, 0x90, 0x07]);
    assert.equal(e.avr_clock_divider(a), 8);
    assert.equal(e.avr_clock_hz(a), 1200000);
    assert.equal(e.avr_data_read(a, 0x5d), 0x9f);
    assert.equal(e.avr_data_read(a, 0x5e), 0);
    for (const address of [0x00, 0x1f, 0x23, 0x5d, 0x5f, 0x60, 0x9f])
      assert.equal(e.avr_data_address_valid(a, address), 1);
    for (const address of [0x20, 0x22, 0x3f, 0x5c, 0x5e, 0xa0])
      assert.equal(e.avr_data_address_valid(a, address), 0);
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length - 1), 0);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    assert.equal(e.avr_gpio_state(a, 0), 0);
    assert.equal(e.avr_gpio_state(a, 5), 3); // PB5 is RESET with the factory fuse.
    for (const state of [1, 2, 1]) {
      assert.equal(e.avr_run(a, 16), 16); // two CPU clocks at 9.6 MHz / CKDIV8.
      assert.equal(e.avr_gpio_state(a, 0), state);
    }
    assert.equal(e.avr_cycles(a), 48);
    assert.equal(e.avr_instructions(a), 3);
    e.avr_reset(a, 0);
    assert.equal(e.avr_gpio_state(a, 0), 0);
    assert.equal(e.avr_run(a, 16), 16);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    e.avr_gpio_input(a, 5, 0); // Assert RESET while RSTDISBL is unprogrammed.
    assert.equal(e.avr_gpio_state(a, 0), 0);
    assert.equal(e.avr_data_read(a, 0x54) & 0x02, 0x02);
    const reset_cycles = e.avr_cycles(a);
    const reset_instructions = e.avr_instructions(a);
    assert.equal(e.avr_run(a, 16), 0);
    assert.equal(e.avr_cycles(a), reset_cycles);
    assert.equal(e.avr_instructions(a), reset_instructions);
    e.avr_gpio_input(a, 5, 1);
    assert.equal(e.avr_run(a, 16), 16);
    assert.equal(e.avr_gpio_state(a, 0), 1);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A MCUCR.PUD disables PORTB input pull-ups', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // PORTB0 = 1, IN r19 at once, NOP, IN r17; MCUCR.PUD = 1, NOP, IN r18. DS40002307A 10.2.4,
  // Figure 10-4: PINB shows a software assigned level only after a NOP.
  const words = [0xe001,0xbb08,0xb336,0x0000,0xb316,0xe400,0xbf05,0x0000,0xb326,0xcfff];
  words.forEach((word, index) => {
    flash[index * 2] = word & 0xff;
    flash[index * 2 + 1] = word >> 8;
  });
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 3);
    e.avr_run(a, 1000);
    e.avr_run(a, 1000);
    assert.equal(e.avr_data_read(a, 19) & 1, 0);
    assert.equal(e.avr_data_read(a, 17) & 1, 1);
    assert.equal(e.avr_data_read(a, 18) & 1, 0);
    assert.equal(e.avr_gpio_state(a, 0), 0);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A reset fuse reserves PB5 and masks its DDRB/PORTB bits', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  const words = [0xe200,0xbb07,0xbb08,0xcfff];
  words.forEach((word, index) => {
    flash[index * 2] = word & 0xff;
    flash[index * 2 + 1] = word >> 8;
  });
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_run(a, 1000);
    assert.equal(e.avr_data_read(a, 0x37) & 0x20, 0);
    assert.equal(e.avr_data_read(a, 0x38) & 0x20, 0);
    assert.equal(e.avr_data_read(a, 0x36) & 0x20, 0x20);
    assert.equal(e.avr_gpio_state(a, 5), 3);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A rejects AVR5-only arithmetic, absolute and extended control opcodes', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const flash = new Uint8Array(1024).fill(255);
  const p = e.malloc(flash.length);
  try {
    const unsupported = [
      [0x01,0x9c], // MUL
      [0x0c,0x94,0x00,0x00], // JMP
      [0x0e,0x94,0x00,0x00], // CALL
      [0xd8,0x95], // ELPM
      [0x19,0x94], // EIJMP
      [0x19,0x95], // EICALL
    ];
    for (const opcode of unsupported) {
      const a = e.avr_new_device(3);
      assert.ok(a);
      flash.fill(255);
      flash.set(opcode);
      new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
      assert.equal(e.avr_load(a, p, flash.length), 1);
      assert.equal(e.avr_run(a, 8), 8);
      assert.equal(e.avr_halted(a), 1);
      e.avr_delete(a);
    }
  } finally {
    e.free(p);
  }
});

test('ATtiny13A executes a relative jump into the upper half of its 9-bit PC space', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  flash.set([0xff,0xc0]); // RJMP +255 -> word address 0x100.
  flash.set([0xb8,0x9a], 0x100 * 2); // SBI DDRB,0 at word address 0x100.
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    assert.equal(e.avr_instructions(a), 2);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A accepts SPM as a disabled factory-fuse instruction', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  flash.set([0xe8,0x95,0xff,0xcf]); // SPM; RJMP -1.
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    assert.equal(e.avr_run(a, 24), 24);
    assert.equal(e.avr_halted(a), 0);
    assert.equal(e.avr_instructions(a), 1);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A reads its fuse bytes through RFLB and SELFPRGEN', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // Read FLB at Z=0 into r17, FHB at Z=3 into r18, and lock bits at Z=1 into r19.
  const words = [0xe0e0,0xe0f0,0xe009,0xbf07,0x9114,
    0xe0e3,0xe009,0xbf07,0x9124,0xe0e1,0xe009,0xbf07,0x9134,0xcfff];
  words.forEach((word, index) => {
    flash[index * 2] = word & 0xff;
    flash[index * 2 + 1] = word >> 8;
  });
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_run(a, 200);
    // The low fuse with EESAVE programmed, as MicroCore writes it (avr.cpp).
    assert.equal(e.avr_data_read(a, 17), 0x2a);
    assert.equal(e.avr_data_read(a, 18), 0xff);
    assert.equal(e.avr_data_read(a, 19), 0xff);
    assert.equal(e.avr_data_read(a, 0x57), 0);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A vectors Timer0 overflow through the 8-bit stack', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // Reset: RJMP word 0x100. TIMER0_OVF vector 3: SBI PORTB,0; RETI.
  // Main at word 0x100: enable PB0, start Timer0, enable overflow IRQ, SEI, loop.
  flash.set([0xff,0xc0,0xff,0xff,0xff,0xff,0xc0,0x9a,0x18,0x95]);
  const words = [0x9ab8,0xe001,0xbf03,0xe002,0xbf09,0x9478,0xcfff];
  words.forEach((word, index) => {
    flash[(0x100 + index) * 2] = word & 0xff;
    flash[(0x100 + index) * 2 + 1] = word >> 8;
  });
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_run(a, 10000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    e.avr_run(a, 10000);
    assert.equal(e.avr_gpio_state(a, 0), 2);
    assert.equal(e.avr_data_read(a, 0x5d), 0x9d);
    assert.equal(e.avr_data_address_valid(a, 0x5e), 0);
    assert.equal(e.avr_data_read(a, 0x9e), 0x01);
    assert.equal(e.avr_data_read(a, 0x9f), 0x06);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A detects a falling edge on INT0 and enters vector 1', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // Reset: RJMP main. INT0 vector 1: SBI PORTB,0; RETI.
  // Main at word 10: enable PB0, select falling-edge INT0, enable INT0, SEI.
  const words = [0xc009,0x9ac0,0x9518,0xffff,0xffff,0xffff,0xffff,0xffff,
    0xffff,0xffff,0x9ab8,0xe002,0xbf05,0xe400,0xbf0a,0xbf0b,0x9478,0xcfff];
  words.forEach((word, index) => {
    flash[index * 2] = word & 0xff;
    flash[index * 2 + 1] = word >> 8;
  });
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_gpio_input(a, 1, 1);
    e.avr_run(a, 10000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    e.avr_run(a, 10000); // Finish interrupt setup and enable global interrupts.
    assert.equal(e.avr_data_read(a, 0x5b), 0x40);
    assert.equal(e.avr_data_read(a, 0x5a), 0);
    assert.equal(e.avr_data_read(a, 0x5f) & 0x80, 0x80);
    e.avr_gpio_input(a, 1, 0);
    assert.equal(e.avr_data_read(a, 0x5a) & 0x40, 0x40);
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 2);
    assert.equal(e.avr_data_read(a, 0x5d), 0x9d);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A detects a masked pin change and enters PCINT vector 2', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // Reset: RJMP main. PCINT vector 2: SBI PORTB,0; RETI.
  // Main at word 10: enable PB0, mask PB2, enable PCIE, SEI.
  const words = [0xc009,0xffff,0x9ac0,0x9518,0xffff,0xffff,0xffff,0xffff,
    0xffff,0xffff,0x9ab8,0xe004,0xbb05,0xe200,0xbf0b,0x9478,0xcfff];
  words.forEach((word, index) => {
    flash[index * 2] = word & 0xff;
    flash[index * 2 + 1] = word >> 8;
  });
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_gpio_input(a, 2, 1);
    e.avr_run(a, 10000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    e.avr_run(a, 10000);
    assert.equal(e.avr_data_read(a, 0x35), 0x04);
    assert.equal(e.avr_data_read(a, 0x5b), 0x20);
    e.avr_gpio_input(a, 2, 0);
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 2);
    assert.equal(e.avr_data_read(a, 0x5d), 0x9d);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

// ATtiny13A I/O space addresses (DS40002307A register summary).
const T13 = { ADCSRB: 0x03, ADCL: 0x04, ADCH: 0x05, ADCSRA: 0x06, ADMUX: 0x07, ACSR: 0x08, DIDR0: 0x14,
  PRR: 0x25, MCUCR: 0x35, GIFR: 0x3a, GIMSK: 0x3b, TCCR0A: 0x2f, PINB: 0x16, DDRB: 0x17, PORTB: 0x18, PCMSK: 0x15,
  WDTCR: 0x21, CLKPR: 0x26, TCNT0: 0x32, TCCR0B: 0x33, MCUSR: 0x34, OCR0A: 0x36, TIFR0: 0x38 };
const ldi = (d, k) => 0xe000 | ((k & 0xf0) << 4) | ((d - 16) << 4) | (k & 0x0f);
const out = (io, r) => 0xb800 | ((io & 0x30) << 5) | (r << 4) | (io & 0x0f);
const inp = (d, io) => 0xb000 | ((io & 0x30) << 5) | (d << 4) | (io & 0x0f);
// SBI, CBI, SBIS and SBIC address only I/O 0-31; a larger address would encode another instruction.
const lowIo = (name, io) => {
  if (!Number.isInteger(io) || io < 0 || io > 31)
    throw new RangeError(`${name}: I/O address ${io} is outside 0-31 (SBI, CBI, SBIS and SBIC reach 0x00-0x1F)`);
  return io;
};
const sbi = (io, b) => 0x9a00 | (lowIo('sbi', io) << 3) | b;
const cbi = (io, b) => 0x9800 | (lowIo('cbi', io) << 3) | b;
const NOP = 0x0000;
const LOOP = 0xcfff;

async function withTiny(words, body) {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  words.forEach((word, index) => {
    flash[index * 2] = word & 0xff;
    flash[index * 2 + 1] = word >> 8;
  });
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    await body(e, a);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
}

// Runs until the program sits in its final loop; every pin change stops avr_run.
const settle = (e, a) => {
  for (let i = 0; i < 20; i++) e.avr_run(a, 2000);
};

test('ATtiny13A SBI and CBI change only the addressed bit of any I/O register', async () => {
  // DS40002307A 5.4: "unlike most other AVRs, the CBI and SBI instructions will only operate
  // on the specified bit". PORTB, DDRB, PCMSK and ADCSRB share addresses with ATmega flag
  // registers, whose bit instructions behave differently.
  await withTiny([
    ldi(16, 0x1d), out(T13.PORTB, 16), cbi(T13.PORTB, 0), sbi(T13.PORTB, 1),
    ldi(16, 0x0c), out(T13.DDRB, 16), sbi(T13.DDRB, 0),
    ldi(16, 0x18), out(T13.PCMSK, 16), sbi(T13.PCMSK, 0),
    ldi(16, 0x43), out(T13.ADCSRB, 16), cbi(T13.ADCSRB, 6),
    LOOP,
  ], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_data_read(a, 0x38), 0x1e);
    assert.equal(e.avr_data_read(a, 0x37), 0x0d);
    assert.equal(e.avr_data_read(a, 0x35), 0x19);
    assert.equal(e.avr_data_read(a, 0x23), 0x03);
  });
});

test('ATtiny13A DIDR0 keeps ADC0D and ADC2D', async () => {
  // DS40002307A 13.2.3 (p. 87) and 14.12.5 (p. 101): bits 5:0 - ADC0D, ADC2D, ADC3D, ADC1D, AIN1D,
  // AIN0D - are R/W, bits 7:6 are reserved and read zero. avr-libc iotn13a.h agrees: ADC2D is bit 4,
  // ADC0D bit 5.
  await withTiny([ldi(16, 0xff), out(T13.DIDR0, 16), inp(17, T13.DIDR0), LOOP], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_data_read(a, 17), 0x3f);
  });
});

test('ATtiny13A SBI and CBI on ACSR change only the addressed bit', async () => {
  // DS40002307A 5.4 (p. 26) and register summary note 2 (p. 165): CBI and SBI operate on the specified
  // bit only; the ACI description has no read-modify-write caveat (13.2.2, p. 86). ACSR is I/O 0x08.
  // The comparator inputs are unknown here, so ACO is not written; the pending-ACI cases run for both
  // chips further down.
  const ACSR = 0x08;
  await withTiny([ldi(16, 0x82), out(ACSR, 16), sbi(ACSR, 3), cbi(ACSR, 1), sbi(ACSR, 0), cbi(ACSR, 7),
    inp(17, ACSR), LOOP], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_data_read(a, 17) & ~0x20, 0x09); // without ACO (bit 5)
  });
});

// ATtiny85 I/O space addresses, 2586Q register summary (section 23, p. 200). The data space
// address is the I/O address + 0x20.
const T85 = {
  ADCSRB: 0x03, ADCL: 0x04, ADCH: 0x05, ADCSRA: 0x06, ADMUX: 0x07, ACSR: 0x08,
  USICR: 0x0d, USISR: 0x0e, USIDR: 0x0f, USIBR: 0x10, GPIOR0: 0x11, GPIOR1: 0x12, GPIOR2: 0x13,
  DIDR0: 0x14, PCMSK: 0x15, PINB: 0x16, DDRB: 0x17, PORTB: 0x18,
  EECR: 0x1c, EEDR: 0x1d, EEARL: 0x1e, EEARH: 0x1f, PRR: 0x20, WDTCR: 0x21, DWDR: 0x22,
  DTPS1: 0x23, DT1B: 0x24, DT1A: 0x25, CLKPR: 0x26, PLLCSR: 0x27, OCR0B: 0x28, OCR0A: 0x29,
  TCCR0A: 0x2a, OCR1B: 0x2b, GTCCR: 0x2c, OCR1C: 0x2d, OCR1A: 0x2e, TCNT1: 0x2f, TCCR1: 0x30,
  OSCCAL: 0x31, TCNT0: 0x32, TCCR0B: 0x33, MCUSR: 0x34, MCUCR: 0x35, SPMCSR: 0x37, TIFR: 0x38,
  TIMSK: 0x39, GIFR: 0x3a, GIMSK: 0x3b, SPL: 0x3d, SPH: 0x3e, SREG: 0x3f,
};
// Reserved I/O addresses of the same summary.
const T85_RESERVED = [0x00, 0x01, 0x02, 0x09, 0x0a, 0x0b, 0x0c, 0x19, 0x1a, 0x1b, 0x36, 0x3c];
const rjmp = (k) => 0xc000 | (k & 0x0fff);
const rcall = (k) => 0xd000 | (k & 0x0fff);
const sbis = (io, b) => 0x9b00 | (lowIo('sbis', io) << 3) | b;
const inc = (d) => 0x9403 | (d << 4);
const lpm = (d) => 0x9004 | (d << 4); // LPM Rd, Z
const SEI = 0x9478;
const RET = 0x9508;
const RETI = 0x9518;
const SPM = 0x95e8;
// Program words by word address: place([address, [words]], ...); gaps hold 0xffff, which
// is not an instruction, so a jump into a gap halts the core.
const place = (...segments) => {
  const words = [];
  for (const [address, code] of segments) code.forEach((word, i) => { words[address + i] = word; });
  return Array.from(words, (word) => word ?? 0xffff);
};

// A tiny conversion asks the host for its code (bus kind 3, arguments MUX | BIN << 4 | IPR << 5
// and REFS2 << 2 | REFS1 << 1 | REFS0), as the board adapter does. The body's avr_run answers each
// request with `adc(arg0, arg1)`, records it with the CPU clock it was made at, and runs on with the
// rest of its budget; `requests` is the body's third argument. `fuseLow`, when given, is set by
// avr_set_fuse_low before the program is loaded.
const withTinyHost = (device, flashBytes) => async (words, body, adc = () => 0, fuseLow = undefined) => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(device);
  assert.ok(a, `avr_new_device(${device})`);
  if (fuseLow !== undefined)
    assert.equal(e.avr_set_fuse_low(a, fuseLow), 1, `low fuse 0x${fuseLow.toString(16)}`);
  assert.ok(words.length * 2 <= flashBytes, `program of ${words.length} words`);
  const flash = new Uint8Array(flashBytes).fill(255);
  words.forEach((word, index) => {
    flash[index * 2] = word & 0xff;
    flash[index * 2 + 1] = word >> 8;
  });
  const requests = [];
  const run = (handle, budget) => {
    let used = 0;
    for (;;) {
      used += e.avr_run(handle, budget - used);
      if (e.avr_bus_kind(handle) !== 3) return used;
      const mux = e.avr_bus_arg0(handle), refs = e.avr_bus_arg1(handle);
      requests.push({ mux, refs, clock: e.avr_cycles(handle) / e.avr_clock_divider(handle) });
      e.avr_bus_complete(handle, adc(mux, refs));
      if (used >= budget) return used;
    }
  };
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    await body({ ...e, avr_run: run }, a, requests);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
};
const withTiny85 = withTinyHost(4, 8192);
const withTiny13Adc = withTinyHost(3, 1024);

test('ATtiny85 profile: sizes, signature, factory clock', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  assert.equal(e.avr_new_device(5), 0);
  const a = e.avr_new_device(4);
  assert.ok(a, 'avr_new_device(4)');
  const flash = new Uint8Array(8192).fill(255);
  // SBI DDRB,0; SBI PORTB,0; CBI PORTB,0; RJMP -1.
  flash.set([0xb8, 0x9a, 0xc0, 0x9a, 0xc0, 0x98, 0xff, 0xcf]);
  const p = e.malloc(flash.length);
  try {
    // 2586Q 5.1-5.3 (p. 15-16): 8 KB of flash, SRAM up to 0x025F, 512 bytes of EEPROM.
    assert.equal(e.avr_program_size(a), 8192);
    assert.equal(e.avr_data_size(a), 0x260);
    assert.equal(e.avr_eeprom_size(a), 512);
    // Table 20-7 (p. 150): signature 1E 93 0B. Tables 20-4 and 20-5 (p. 148-149): factory high
    // fuse 0xDF and low fuse 0x62; the high fuse has EESAVE (bit 3) programmed as ATTinyCore's
    // "EEPROM retained" writes it (avr.cpp): 0xD7.
    assert.deepEqual([0, 1, 2].map((i) => e.avr_signature_byte(a, i)), [0x1e, 0x93, 0x0b]);
    assert.equal(e.avr_fuse_low(a), 0x62);
    assert.equal(e.avr_fuse_high(a), 0xd7);
    // CKDIV8 is programmed, so CLKPS = 0011 after reset (6.5.2, p. 32): the 8 MHz RC oscillator
    // (Table 6-1, p. 25) divided by 8.
    assert.equal(e.avr_clock_divider(a), 8);
    assert.equal(e.avr_clock_hz(a), 1000000);
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length - 1), 0);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    // avr_run counts cycles of the 8 MHz source: SBI and CBI take two CPU clocks (24, p. 202),
    // 16 source cycles at the divider 8.
    for (const state of [1, 2, 1]) {
      assert.equal(e.avr_run(a, 16), 16);
      assert.equal(e.avr_gpio_state(a, 0), state);
    }
    assert.equal(e.avr_cycles(a), 48);
    assert.equal(e.avr_instructions(a), 3);
  } finally {
    e.free(p);
    if (a) e.avr_delete(a);
  }
});

test('ATtiny85 stack uses SPH', async () => {
  // 2586Q 4.6 (p. 11) and the register summary (p. 200): SP9:0 in SPH:SPL, RAMEND 0x025F after
  // reset. RCALL at word 0x0800, beyond a 9-bit PC, stores the return address 0x0801 in the two
  // bytes below RAMEND (SP drops by two, 4.6) and RET restores SP. The high byte sits at the lower
  // address, as in the ATtiny13A interrupt test above.
  const words = place(
    [0x000, [rjmp(0x7ff)]],
    [0x800, [rcall(2), sbi(T85.DDRB, 0), LOOP, inp(17, T85.SPL), inp(18, T85.SPH), RET]],
  );
  await withTiny85(words, (e, a) => {
    assert.equal(e.avr_data_read(a, T85.SPL + 0x20), 0x5f);
    assert.equal(e.avr_data_read(a, T85.SPH + 0x20), 0x02);
    settle(e, a);
    assert.equal(e.avr_gpio_state(a, 0), 1); // RET came back to word 0x0801.
    assert.equal(e.avr_data_read(a, 17), 0x5d);
    assert.equal(e.avr_data_read(a, 18), 0x02);
    assert.equal(e.avr_data_read(a, 0x25e), 0x08);
    assert.equal(e.avr_data_read(a, 0x25f), 0x01);
    assert.equal(e.avr_data_read(a, T85.SPL + 0x20), 0x5f);
    assert.equal(e.avr_data_read(a, T85.SPH + 0x20), 0x02);
  });
});

test('ATtiny85 rejects JMP, CALL, MUL and the other instructions AVR25 lacks', async () => {
  // 2586Q 24 (p. 202-203): the summary has no JMP, CALL or multiply instructions. ELPM, EIJMP and
  // EICALL exist only on devices with more than 128 KB of flash.
  const unsupported = [
    [0x9c01], // MUL r0,r1
    [0x0201], // MULS r16,r17
    [0x0301], // MULSU r16,r17
    [0x0309], // FMUL r16,r17
    [0x0381], // FMULS r16,r17
    [0x0389], // FMULSU r16,r17
    [0x940c, 0x0000], // JMP 0
    [0x940e, 0x0000], // CALL 0
    [0x95d8], // ELPM
    [0x9419], // EIJMP
    [0x9519], // EICALL
  ];
  for (const words of unsupported) {
    await withTiny85(words, (e, a) => {
      assert.equal(e.avr_run(a, 8), 8);
      assert.equal(e.avr_halted(a), 1, `0x${words[0].toString(16)}`);
    });
  }
});

test('ATtiny85 I/O map: register summary addresses, reserved ones read zero and ignore writes', async () => {
  // 2586Q 23 (p. 200): 52 registers; I/O 0x00-0x02, 0x09-0x0C, 0x19-0x1B, 0x36 and 0x3C are
  // reserved. Bits marked "-" read zero; the masks below come from each register description.
  const stores = [
    [T85.GPIOR0, 0xa5, 0xa5], // general purpose registers (p. 200)
    [T85.GPIOR1, 0x5a, 0x5a],
    [T85.GPIOR2, 0xff, 0xff],
    [T85.PRR, 0xff, 0x0f], // 7.5.2 (p. 38): bits 7:4 reserved
    // BODS and BODSE are stored as written, a modelling choice: 7.5.1 (p. 37) sets BODS by a timed
    // sequence and clears it three cycles later, which the model does not do.
    [T85.MCUCR, 0x84, 0x84],
    [T85.OSCCAL, 0xa5, 0xa5], // 6.5.1 (p. 31): CAL7:0
    [T85.TIMSK, 0xff, 0x7e], // 11.9.7 (p. 81), 12.3.7 (p. 92): bits 7 and 0 reserved
    [T85.GTCCR, 0x7e, 0x70], // 12.3.2 (p. 90-91): FOC1B, FOC1A and PSR1 read zero
    [T85.DIDR0, 0xff, 0x3f], // 16.2.3 (p. 121): bits 7:6 reserved
    [T85.ADMUX, 0xff, 0xff], // 17.13.1 (p. 134): all bits
    [T85.PCMSK, 0xff, 0x3f], // 9.3.4 (p. 52): bits 7:6 reserved
    [T85.GIMSK, 0xff, 0x60], // 9.3.2 (p. 51): bits 7, 4:0 reserved
    [T85.OCR1A, 0x3c, 0x3c], // 12.3.4 (p. 91): all bits
    [T85.SPH, 0xff, 0x03], // p. 200: SPH holds SP9:8, bits 7:2 reserved
  ];
  await withTiny85([
    ...T85_RESERVED.map((_, i) => ldi(16 + i, 0x55)),
    ldi(31, 0xff),
    ...T85_RESERVED.map((io) => out(io, 31)),
    ...T85_RESERVED.map((io, i) => inp(16 + i, io)),
    ...stores.flatMap(([io, value], i) => [ldi(31, value), out(io, 31), inp(1 + i, io)]),
    LOOP,
  ], (e, a) => {
    for (const [name, io] of Object.entries(T85))
      assert.equal(e.avr_data_address_valid(a, io + 0x20), 1, name);
    assert.equal(Object.keys(T85).length, 52);
    for (const io of T85_RESERVED)
      assert.equal(e.avr_data_address_valid(a, io + 0x20), 0, `I/O 0x${io.toString(16)}`);
    for (const address of [0x00, 0x1f, 0x60, 0x25f])
      assert.equal(e.avr_data_address_valid(a, address), 1);
    assert.equal(e.avr_data_address_valid(a, 0x260), 0);
    settle(e, a);
    T85_RESERVED.forEach((io, i) => {
      assert.equal(e.avr_data_read(a, 16 + i), 0, `IN from I/O 0x${io.toString(16)}`);
      assert.equal(e.avr_data_read(a, io + 0x20), 0, `I/O 0x${io.toString(16)}`);
    });
    stores.forEach(([io, value, expected], i) =>
      assert.equal(e.avr_data_read(a, 1 + i), expected, `I/O 0x${io.toString(16)} <- 0x${value.toString(16)}`));
  });
});

test('ATtiny85 CLKPR: the timed sequence selects the prescaler', async () => {
  // 2586Q 6.5.2 (p. 32-33): CLKPCE with the other bits zero, then CLKPS within four cycles.
  // CLKPS = 0000 divides the 8 MHz RC oscillator by 1 (Table 6-15).
  await withTiny85([
    ldi(16, 0x80), ldi(17, 0), out(T85.CLKPR, 16), out(T85.CLKPR, 17), inp(18, T85.CLKPR),
    sbi(T85.DDRB, 0), sbi(T85.PORTB, 0), LOOP,
  ], (e, a) => {
    assert.equal(e.avr_clock_divider(a), 8);
    e.avr_run(a, 1000); // Stops when PB0 becomes an output.
    assert.equal(e.avr_gpio_state(a, 0), 1);
    assert.equal(e.avr_clock_divider(a), 1);
    assert.equal(e.avr_clock_hz(a), 8000000);
    assert.equal(e.avr_data_read(a, 18), 0);
    // SBI: two CPU clocks (24, p. 202), now two source cycles.
    assert.equal(e.avr_run(a, 1000), 2);
    assert.equal(e.avr_gpio_state(a, 0), 2);
  });
  // A write without CLKPCE, and one after the four-cycle window, leave the factory divider.
  await withTiny85([
    ldi(17, 0), out(T85.CLKPR, 17), ldi(16, 0x80), out(T85.CLKPR, 16),
    NOP, NOP, NOP, NOP, NOP, NOP, out(T85.CLKPR, 17), sbi(T85.DDRB, 0), LOOP,
  ], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    assert.equal(e.avr_clock_divider(a), 8);
    assert.equal(e.avr_clock_hz(a), 1000000);
  });
});

for (const [chip, withChip, io] of [['ATtiny13A', withTiny, T13], ['ATtiny85', withTiny85, T85]]) {
  test(`${chip} CLKPR: rewriting CLKPCE neither extends nor clears the window`, async () => {
    // 2586Q 6.5.2 (p. 32), DS40002307A 6.4.2 (p. 33): CLKPCE clears four cycles after it is written,
    // and rewriting it within that time neither extends the time-out nor clears the bit. LDI, OUT,
    // IN and NOP take one cycle (2586Q 24, p. 202-203): CLKPCE is written at cycle 0 and again at 2,
    // CLKPR is read at 3, and CLKPS = 0 comes at 6, outside the first window but inside the four
    // cycles after the rewrite. The factory divider 8 stays.
    await withChip([
      ldi(16, 0x80), ldi(17, 0), out(io.CLKPR, 16), NOP, out(io.CLKPR, 16), inp(18, io.CLKPR), NOP, NOP,
      out(io.CLKPR, 17), inp(19, io.CLKPR), sbi(io.DDRB, 0), LOOP,
    ], (e, a) => {
      settle(e, a);
      assert.equal(e.avr_gpio_state(a, 0), 1);
      assert.equal(e.avr_data_read(a, 18), 0x83);
      assert.equal(e.avr_data_read(a, 19), 0x03);
      assert.equal(e.avr_clock_divider(a), 8);
    });
  });
}

test('ATtiny85 port B: DDRB, PORTB, PUD, the PINB synchronizer and PINB toggling', async () => {
  // 2586Q 10.2.1-10.2.4 (p. 54-55), Table 10-1: PORTB0 = 1 with DDB0 = 0 is a pull-up; PUD (MCUCR
  // bit 6, 7.5.1, p. 37) disables it. PINB is one clock behind a software assigned level: the IN
  // right after the OUT reads the old value, after a NOP the new one (Figure 10-4). Writing one
  // to PINB1 toggles PORTB1 (10.2.2).
  await withTiny85([
    ldi(16, 0x01), out(T85.PORTB, 16), inp(19, T85.PINB), NOP, inp(17, T85.PINB),
    ldi(16, 0x40), out(T85.MCUCR, 16), NOP, inp(18, T85.PINB),
    ldi(16, 0x02), out(T85.DDRB, 16), out(T85.PINB, 16), inp(20, T85.PORTB),
    sbi(T85.PINB, 1), inp(21, T85.PORTB), LOOP,
  ], (e, a) => {
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 3);
    settle(e, a);
    assert.equal(e.avr_data_read(a, 19) & 1, 0);
    assert.equal(e.avr_data_read(a, 17) & 1, 1);
    assert.equal(e.avr_data_read(a, 18) & 1, 0);
    assert.equal(e.avr_gpio_state(a, 0), 0);
    assert.equal(e.avr_data_read(a, 20), 0x03);
    assert.equal(e.avr_data_read(a, 21), 0x01);
    assert.equal(e.avr_gpio_state(a, 1), 1);
  });
  // DDRB and PORTB bits 7:6 are reserved (10.4.2, 10.4.3, p. 64). An external level reaches PINB
  // through the synchronizer after the next clock edge (Figure 10-3, p. 55).
  await withTiny85([
    ldi(16, 0xc0), out(T85.DDRB, 16), out(T85.PORTB, 16), inp(17, T85.DDRB), inp(18, T85.PORTB),
    LOOP,
  ], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_data_read(a, 17), 0);
    assert.equal(e.avr_data_read(a, 18), 0);
    e.avr_gpio_input(a, 3, 1);
    assert.equal(e.avr_data_read(a, T85.PINB + 0x20) & 0x08, 0);
    e.avr_run(a, 16);
    assert.equal(e.avr_data_read(a, T85.PINB + 0x20) & 0x08, 0x08);
  });
});

test('ATtiny85 PB5 is RESET: pull-up, external reset with EXTRF, DDRB5 and PORTB5 do not reach the pin', async () => {
  // 2586Q 10.3.1 (p. 60): with RSTDISBL unprogrammed (Table 20-4, p. 148) the RESET pull-up is on
  // and the output driver and the digital input are off, so PINB5 reads zero. DDB5 and PORTB5
  // stay R/W register bits (10.4.2, 10.4.3, p. 64). A low level resets the chip and sets EXTRF
  // (8.2.2, p. 40; 8.5.1, p. 44).
  await withTiny85([
    ldi(16, 0x20), out(T85.DDRB, 16), out(T85.PORTB, 16), ldi(16, 0), out(T85.PORTB, 16),
    inp(17, T85.DDRB), inp(18, T85.PINB), sbi(T85.DDRB, 0), LOOP,
  ], (e, a) => {
    assert.equal(e.avr_gpio_state(a, 5), 3);
    settle(e, a);
    assert.equal(e.avr_gpio_state(a, 5), 3);
    assert.equal(e.avr_gpio_state(a, 0), 1); // The program ran on: no reset of its own.
    assert.equal(e.avr_data_read(a, T85.MCUSR + 0x20), 0x01); // PORF only.
    assert.equal(e.avr_data_read(a, 17), 0x20);
    assert.equal(e.avr_data_read(a, 18) & 0x20, 0);
    e.avr_gpio_input(a, 5, 0);
    assert.equal(e.avr_data_read(a, T85.MCUSR + 0x20) & 0x02, 0x02);
    assert.equal(e.avr_gpio_state(a, 0), 0);
    const cycles = e.avr_cycles(a);
    assert.equal(e.avr_run(a, 1000), 0);
    assert.equal(e.avr_cycles(a), cycles);
    e.avr_gpio_input(a, 5, 1);
    settle(e, a);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    assert.equal(e.avr_gpio_state(a, 5), 3);
  });
});

// Reset: RJMP 15. INT0 vector 0x0001: RJMP 21. Main at 15 selects ISC01:00, enables INT0, SEI.
// The handler at 21 counts in r20.
const int0Program = (isc) => place(
  [0, [rjmp(14), rjmp(19)]],
  [15, [ldi(16, isc), out(T85.MCUCR, 16), ldi(16, 0x40), out(T85.GIMSK, 16), SEI, LOOP]],
  [21, [inc(20), RETI]],
);

test('ATtiny85 INT0 on PB2: low level, any change, falling and rising edge', async () => {
  // 2586Q Table 9-1 (p. 48): INT0 vector 0x0001. 9.2 (p. 49), Table 9-2 (p. 51): ISC01:00 = 00
  // low level, 01 any change, 10 falling, 11 rising edge. INT0 is PB2 (Table 10-3, p. 60); the
  // ATtiny13A had it on PB1. INTF0 is always cleared in the low-level mode (9.3.3, p. 52).
  const count = (e, a) => e.avr_data_read(a, 20);
  const drive = (e, a, gpio, level) => { e.avr_gpio_input(a, gpio, level); settle(e, a); };
  await withTiny85(int0Program(2), (e, a) => {
    drive(e, a, 2, 1);
    assert.equal(count(e, a), 0);
    drive(e, a, 1, 1);
    drive(e, a, 1, 0);
    assert.equal(count(e, a), 0); // PB1 is not INT0 on this chip.
    drive(e, a, 2, 0);
    assert.equal(count(e, a), 1);
    drive(e, a, 2, 1);
    assert.equal(count(e, a), 1);
    drive(e, a, 2, 0);
    assert.equal(count(e, a), 2);
    assert.equal(e.avr_halted(a), 0);
  });
  await withTiny85(int0Program(3), (e, a) => {
    drive(e, a, 2, 0);
    drive(e, a, 2, 1);
    assert.equal(count(e, a), 1);
    drive(e, a, 2, 0);
    assert.equal(count(e, a), 1);
    drive(e, a, 2, 1);
    assert.equal(count(e, a), 2);
  });
  await withTiny85(int0Program(1), (e, a) => {
    drive(e, a, 2, 0);
    drive(e, a, 2, 1);
    assert.equal(count(e, a), 1);
    drive(e, a, 2, 0);
    assert.equal(count(e, a), 2);
    drive(e, a, 2, 1);
    assert.equal(count(e, a), 3);
  });
  await withTiny85(int0Program(0), (e, a) => {
    drive(e, a, 2, 1);
    assert.equal(count(e, a), 0);
    // A held low level requests the interrupt again after every RETI: about 13 CPU clocks per
    // round (4 to enter, RJMP 2, INC 1, RETI 4, one main instruction), 100 clocks here.
    e.avr_gpio_input(a, 2, 0);
    e.avr_run(a, 800);
    assert.ok(count(e, a) >= 2, `count ${count(e, a)}`);
    assert.equal(e.avr_data_read(a, T85.GIFR + 0x20) & 0x40, 0);
    drive(e, a, 2, 1);
    const held = count(e, a);
    settle(e, a);
    assert.equal(count(e, a), held);
    assert.equal(e.avr_halted(a), 0);
  });
});

// Reset: RJMP 15. PCINT0 vector 0x0002: RJMP 21. Main at 15 sets PCMSK, PCIE and optionally SEI.
// The handler at 21 counts in r21.
const pcintProgram = (mask, sei) => place(
  [0, [rjmp(14)]],
  [2, [rjmp(18)]],
  [15, [ldi(16, mask), out(T85.PCMSK, 16), ldi(16, 0x20), out(T85.GIMSK, 16), ...(sei ? [SEI] : []), LOOP]],
  [21, [inc(21), RETI]],
);

test('ATtiny85 PCINT: PCMSK selects PB0-PB4, PCIF, vector 0x0002', async () => {
  // 2586Q 9.2 (p. 49), 9.3.2-9.3.4 (p. 51-52), Table 9-1 (p. 48): any change on a pin enabled in
  // PCMSK sets PCIF and, with PCIE and I, enters PCINT0 at 0x0002, which clears PCIF.
  const count = (e, a) => e.avr_data_read(a, 21);
  await withTiny85(pcintProgram(0x1f, true), (e, a) => {
    settle(e, a);
    let expected = 0;
    for (let gpio = 0; gpio <= 4; gpio++) {
      for (const level of [1, 0]) {
        e.avr_gpio_input(a, gpio, level);
        settle(e, a);
        assert.equal(count(e, a), ++expected, `PB${gpio} -> ${level}`);
      }
    }
    assert.equal(e.avr_data_read(a, T85.GIFR + 0x20) & 0x20, 0);
    assert.equal(e.avr_halted(a), 0);
  });
  await withTiny85(pcintProgram(0x10, false), (e, a) => {
    settle(e, a);
    e.avr_gpio_input(a, 3, 1);
    settle(e, a);
    assert.equal(e.avr_data_read(a, T85.GIFR + 0x20) & 0x20, 0); // PB3 is masked.
    e.avr_gpio_input(a, 4, 1);
    settle(e, a);
    assert.equal(e.avr_data_read(a, T85.GIFR + 0x20) & 0x20, 0x20);
    assert.equal(count(e, a), 0); // I is clear.
  });
});

test('ATtiny85 vector table: TIMER0_OVF at 0x0005', async () => {
  // 2586Q Table 9-1 (p. 48). Timer0 in normal mode on clkI/O (CS0 = 001, Table 11-6, p. 80) sets
  // TOV0, TIFR bit 1 (11.9.8, p. 81), after 256 CPU clocks; TOIE0 is TIMSK bit 1 (11.9.7, p. 81).
  // Entering the vector clears TOV0 and stacks the return address, word 21 of the loop.
  const words = place(
    [0, [rjmp(14)]],
    [5, [sbi(T85.PORTB, 0), RETI]],
    [15, [sbi(T85.DDRB, 0), ldi(16, 0x01), out(T85.TCCR0B, 16), ldi(16, 0x02), out(T85.TIMSK, 16), SEI,
      LOOP]],
  );
  await withTiny85(words, (e, a) => {
    e.avr_run(a, 10000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    e.avr_run(a, 10000);
    assert.equal(e.avr_gpio_state(a, 0), 2);
    assert.equal(e.avr_data_read(a, T85.TIFR + 0x20) & 0x02, 0);
    assert.equal(e.avr_data_read(a, T85.SPL + 0x20), 0x5d);
    assert.equal(e.avr_data_read(a, T85.SPH + 0x20), 0x02);
    assert.equal(e.avr_data_read(a, 0x25e), 0x00);
    assert.equal(e.avr_data_read(a, 0x25f), 21);
    assert.equal(e.avr_halted(a), 0);
  });
});

test('ATtiny85 vector table: WDT at 0x000C', async () => {
  // 2586Q Table 9-1 (p. 48). WDIE with WDE = 0 is the interrupt mode (Table 8-2, p. 45); WDP = 0000
  // times out after 2K cycles of the 128 kHz oscillator, 16 ms (Table 8-3, p. 46), 128000 cycles of
  // the 8 MHz source. The vector clears WDIF (8.5.2, p. 45); no reset, so WDRF stays clear.
  const words = place(
    [0, [rjmp(14)]],
    [12, [sbi(T85.PORTB, 0), RETI]],
    [15, [sbi(T85.DDRB, 0), ldi(16, 0x40), out(T85.WDTCR, 16), SEI, LOOP]],
  );
  await withTiny85(words, (e, a) => {
    e.avr_run(a, 10000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    e.avr_run(a, 110000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    e.avr_run(a, 40000);
    assert.equal(e.avr_gpio_state(a, 0), 2);
    assert.equal(e.avr_data_read(a, T85.WDTCR + 0x20) & 0x80, 0);
    assert.equal(e.avr_data_read(a, T85.MCUSR + 0x20) & 0x08, 0);
    assert.equal(e.avr_halted(a), 0);
  });
});

test('ATtiny85 serves pending interrupts lowest vector first', async () => {
  // 2586Q 4.8 (p. 12): the lower the vector address, the higher the priority. ADIF and OCF0A are
  // both pending when SEI takes effect; ADC (0x0008) must run before TIMER0_COMPA (0x000A).
  // ADEN | ADSC | ADIE with prescaler 2 (17.13.2, p. 136); OCIE0A is TIMSK bit 4 (11.9.7, p. 81);
  // OCR0A = TCNT0 = 0 match on the first timer clock. Each handler records its vector and the
  // other source's register, to show that request was still pending, and stops.
  const words = place(
    [0, [rjmp(14)]],
    [8, [rjmp(30 - 8 - 1)]],
    [10, [rjmp(34 - 10 - 1)]],
    [15, [ldi(16, 0x10), out(T85.TIMSK, 16), ldi(16, 0xc8), out(T85.ADCSRA, 16), ldi(16, 0x01),
      out(T85.TCCR0B, 16), sbis(T85.ADCSRA, 4), rjmp(-2), SEI, LOOP]],
    [30, [ldi(18, 8), inp(19, T85.TIFR), LOOP]],
    [34, [ldi(18, 10), inp(19, T85.ADCSRA), LOOP]],
  );
  await withTiny85(words, (e, a) => {
    e.avr_analog_input(a, 0, 0);
    settle(e, a);
    assert.equal(e.avr_data_read(a, 18), 8);
    assert.equal(e.avr_data_read(a, 19) & 0x10, 0x10); // OCF0A still pending.
    assert.equal(e.avr_halted(a), 0);
  });
});

test('ATtiny13A keeps its own vector order for pending interrupts', async () => {
  // DS40002307A vector table: TIM0_COMPA is 0x0006 and ADC 0x0009, so the same setup as above
  // enters Timer0 compare A first. OCIE0A is TIMSK0 bit 2 on this chip.
  const words = place(
    [0, [rjmp(14)]],
    [6, [rjmp(34 - 6 - 1)]],
    [9, [rjmp(30 - 9 - 1)]],
    [15, [ldi(16, 0x04), out(0x39, 16), ldi(16, 0xc8), out(0x06, 16), ldi(16, 0x01),
      out(T13.TCCR0B, 16), sbis(0x06, 4), rjmp(-2), SEI, LOOP]],
    [30, [ldi(18, 9), inp(19, 0x38), LOOP]],
    [34, [ldi(18, 6), inp(19, 0x06), LOOP]],
  );
  await withTiny13Adc(words, (e, a) => {
    settle(e, a);
    assert.equal(e.avr_data_read(a, 18), 6);
    assert.equal(e.avr_data_read(a, 19) & 0x10, 0x10); // ADIF still pending.
    assert.equal(e.avr_halted(a), 0);
  });
});

test('ATtiny85 reads fuse and lock bytes through RFLB', async () => {
  // 2586Q 19.6.1-19.6.2 (p. 143-144): RFLB | SPMEN, then LPM within three cycles with Z = 0 (low
  // fuse), 1 (lock bits), 2 (extended fuse), 3 (high fuse); both bits clear after the LPM.
  // Factory values: Tables 20-3 to 20-5 (p. 148-149), the high fuse with EESAVE programmed (0xD7,
  // avr.cpp); unprogrammed lock bits read one (19.6). SPMCSR bits 7:6 are reserved (19.9.1, p. 145). Without RFLB, LPM reads the flash.
  const read = (z, d) => [ldi(30, z), ldi(16, 0x09), out(T85.SPMCSR, 16), lpm(d)];
  await withTiny85([
    ldi(31, 0),
    ...read(0, 17), ...read(1, 19), ...read(2, 20), ...read(3, 18),
    inp(21, T85.SPMCSR),
    ldi(30, 3), ldi(16, 0xc9), out(T85.SPMCSR, 16), inp(23, T85.SPMCSR), lpm(24),
    ldi(30, 0), lpm(22),
    LOOP,
  ], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_data_read(a, 17), 0x62);
    assert.equal(e.avr_data_read(a, 18), 0xd7);
    assert.equal(e.avr_data_read(a, 19) & 0x03, 0x03);
    assert.equal(e.avr_data_read(a, 20), 0xff);
    assert.equal(e.avr_data_read(a, 21), 0);
    assert.equal(e.avr_data_read(a, 23), 0x09);
    assert.equal(e.avr_data_read(a, 24), 0xd7);
    assert.equal(e.avr_data_read(a, 22), 0xf0); // Low byte of LDI r31,0 (0xe0f0) at flash 0.
    assert.equal(e.avr_data_read(a, T85.SPMCSR + 0x20), 0);
  });
});

test('ATtiny85 reads the device signature imprint table through RSIG', async () => {
  // 2586Q 19.6.3 (p. 144): Z holds the table index, RSIG | SPMEN goes to SPMCSR, then LPM within three
  // clock cycles (RSIG, 19.9.1, p. 145). Table 20-6 (p. 149): index 0, 2 and 4 are the signature bytes
  // 0x1E 0x93 0x0B (Table 20-7, p. 150), index 1 the 8 MHz calibration byte that reset loads into
  // OSCCAL (20.3.2, p. 150; 0x67 in the model, facts 12.1). The bits clear after the LPM as with RFLB
  // (19.6.1, p. 143), and LPM reads the flash again. Index 3 (the 6.4 MHz calibration byte) has no
  // value in the model and reads the flash byte, a limit (facts 12.1): 0xE0, the high byte of word 1.
  const read = (z, d) => [ldi(30, z), ldi(16, 0x21), out(T85.SPMCSR, 16), lpm(d)];
  await withTiny85([
    ldi(31, 0),
    ...read(0, 17), ...read(1, 18), ...read(4, 20),
    ldi(30, 2), ldi(16, 0x21), out(T85.SPMCSR, 16), inp(24, T85.SPMCSR), lpm(19),
    inp(21, T85.SPMCSR), inp(22, T85.OSCCAL), ...read(3, 25),
    ldi(30, 0), lpm(23),
    LOOP,
  ], (e, a) => {
    settle(e, a);
    assert.deepEqual([17, 18, 19, 20].map((r) => e.avr_data_read(a, r)), [0x1e, 0x67, 0x93, 0x0b]);
    assert.equal(e.avr_data_read(a, 24), 0x21);
    assert.equal(e.avr_data_read(a, 21), 0);
    assert.equal(e.avr_data_read(a, 22), 0x67);
    assert.equal(e.avr_data_read(a, 25), 0xe0);
    assert.equal(e.avr_data_read(a, 23), 0xf0); // Low byte of LDI r31,0 (0xe0f0) at flash 0.
    assert.equal(e.avr_data_read(a, T85.SPMCSR + 0x20), 0);
  });
});

test('ATtiny85 SPM has no effect with the factory SELFPRGEN fuse', async () => {
  // 2586Q 19 (p. 141): SPM is disabled until SELFPRGEN, extended fuse bit 0 (Table 20-3, p. 148),
  // is programmed; the factory extended fuse leaves it unprogrammed.
  await withTiny85([SPM, sbi(T85.DDRB, 0), LOOP], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_halted(a), 0);
    assert.equal(e.avr_gpio_state(a, 0), 1);
  });
});

// Timer0, EEPROM and the watchdog of both tiny chips at the factory clock, CLKPS = 0011 (divider 8):
// 9.6 MHz / 8 = 1.2 MHz on the ATtiny13A (DS40002307A 6.4.2), 8 MHz / 8 = 1 MHz on the ATtiny85 (2586Q
// 6.5.2, p. 32). The ATtiny13A names its flag and mask registers TIFR0 and TIMSK0 (OCF0A bit 2, OCF0B
// bit 3, TOV0 bit 1); the ATtiny85 shares TIFR and TIMSK with Timer1, with OCF0A at bit 4, OCF0B at bit 3
// and TOV0 at bit 1 (11.9.8, p. 81-82).
const sbic = (io, b) => 0x9900 | (lowIo('sbic', io) << 3) | b;
const SLEEP = 0x9588;
const TINY13A = {
  name: 'ATtiny13A', withChip: withTiny, withAdc: withTiny13Adc, eeprom: 64, oscillator: 9600000,
  adcVect: 9, acVect: 5, int0Gpio: 1, refs25: false, adcsrbBits: 0x47,
  adcSelect: { admux: 0x43, adcsrb: 0x00, mux: 3, refs: 1 },
  io: { ...T13, OCR0B: 0x29, TIFR: 0x38, TIMSK: 0x39, EECR: 0x1c, EEDR: 0x1d, EEARL: 0x1e },
  ocf0a: 0x04, ocf0b: 0x08, tov0: 0x02,
};
const TINY85 = {
  name: 'ATtiny85', withChip: withTiny85, withAdc: withTiny85, eeprom: 512, oscillator: 8000000,
  adcVect: 8, acVect: 7, int0Gpio: 2, refs25: true, adcsrbBits: 0xe7,
  adcSelect: { admux: 0xd7, adcsrb: 0xa0, mux: 55, refs: 7 },
  io: T85, ocf0a: 0x10, ocf0b: 0x08, tov0: 0x02,
};

for (const chip of [TINY13A, TINY85]) {
  const { name, withChip, io } = chip;
  const cpuHz = chip.oscillator / 8;

  test(`${name} Timer0 drives OC0A and reports PWM timing`, async () => {
    // Fast PWM, non-inverting OC0A, clkI/O without prescaling: f = fclk / 256 (DS40002307A 11.7.3,
    // 2586Q 11.7.3, p. 74). OCR0A is double buffered in PWM modes; the 0x7f written after the start
    // takes over at BOTTOM (DS40002307A Figure 11-6, 2586Q Figure 11-8, p. 73).
    await withChip([
      ldi(16, 0x83), out(io.TCCR0A, 16), ldi(16, 1), out(io.TCCR0B, 16),
      ldi(16, 0x7f), out(io.OCR0A, 16), sbi(io.DDRB, 0), LOOP,
    ], (e, a) => {
      e.avr_run(a, 10000); // Stop when DDRB changes PB0 to an output.
      assert.equal(e.avr_gpio_state(a, 0), 1);
      assert.ok(Math.abs(e.avr_pwm_freq(a, 0) - cpuHz / 256) < 0.01);
      assert.ok(Math.abs(e.avr_pwm_duty(a, 0) - 1 / 256) < 0.001);
      e.avr_run(a, 10000); // Run through the first Timer0 overflow.
      assert.equal(e.avr_data_read(a, io.TIFR + 0x20) & chip.tov0, chip.tov0);
      assert.ok(Math.abs(e.avr_pwm_duty(a, 0) - 0.5) < 0.001);
      assert.equal(e.avr_gpio_state(a, 0), 2);
    });
  });

  test(`${name} phase-correct Timer0 PWM changes OC0A on both count directions`, async () => {
    // Phase correct PWM, non-inverting OC0A, TOP = 0xff: f = fclk / 510 (2586Q 11.7.4, p. 75). The
    // buffered OCR0A takes over at TOP (DS40002307A Figure 11-7, 2586Q Figure 11-9, p. 75).
    await withChip([
      ldi(16, 0x81), out(io.TCCR0A, 16), ldi(16, 1), out(io.TCCR0B, 16),
      ldi(16, 0x7f), out(io.OCR0A, 16), sbi(io.DDRB, 0), LOOP,
    ], (e, a) => {
      e.avr_run(a, 10000);
      assert.equal(e.avr_gpio_state(a, 0), 1);
      assert.ok(Math.abs(e.avr_pwm_freq(a, 0) - cpuHz / 510) < 0.01);
      assert.equal(e.avr_pwm_duty(a, 0), 0);
      e.avr_run(a, 10000);
      assert.ok(Math.abs(e.avr_pwm_duty(a, 0) - (127 / 255)) < 0.001);
      assert.equal(e.avr_gpio_state(a, 0), 1);
      e.avr_run(a, 10000); // The down-counting match at 0x7f sets OC0A.
      assert.equal(e.avr_gpio_state(a, 0), 2);
      assert.equal(e.avr_data_read(a, io.TIFR + 0x20) & chip.ocf0a, chip.ocf0a);
    });
  });

  test(`${name} Timer0 drives OC0B in fast and phase-correct PWM`, async () => {
    // OC0B is PB1 on both chips (Table 10-3 of DS40002307A and of 2586Q, p. 60). COM0B = 10 is
    // non-inverting (2586Q Tables 11-3 and 11-4, p. 78); CS0 = 010 is clkI/O/8 (Table 11-6, p. 80).
    // Fast PWM: f = fclk / (8 x 256), duty (OCR0B + 1) / 256; phase correct: f = fclk / (8 x 510),
    // duty OCR0B / 255 (11.7.3-11.7.4, p. 74-75). OCR0B = 0x3f takes over at BOTTOM or at TOP.
    await withChip([
      ldi(16, 0x23), out(io.TCCR0A, 16), ldi(16, 2), out(io.TCCR0B, 16),
      ldi(16, 0x3f), out(io.OCR0B, 16), sbi(io.DDRB, 1), LOOP,
    ], (e, a) => {
      e.avr_run(a, 40000);
      assert.equal(e.avr_gpio_state(a, 1), 1);
      assert.ok(Math.abs(e.avr_pwm_freq(a, 1) - cpuHz / (8 * 256)) < 0.01);
      assert.ok(Math.abs(e.avr_pwm_duty(a, 1) - 1 / 256) < 0.001);
      e.avr_run(a, 40000); // TOP to BOTTOM sets OC0B and loads OCR0B.
      assert.equal(e.avr_gpio_state(a, 1), 2);
      assert.ok(Math.abs(e.avr_pwm_duty(a, 1) - 64 / 256) < 0.001);
      assert.equal(e.avr_data_read(a, io.TIFR + 0x20) & chip.ocf0b, chip.ocf0b);
      assert.equal(e.avr_pwm_freq(a, 0), 0); // OC0A is disconnected.
    });
    await withChip([
      ldi(16, 0x21), out(io.TCCR0A, 16), ldi(16, 2), out(io.TCCR0B, 16),
      ldi(16, 0x3f), out(io.OCR0B, 16), sbi(io.DDRB, 1), LOOP,
    ], (e, a) => {
      e.avr_run(a, 40000);
      assert.equal(e.avr_gpio_state(a, 1), 1);
      assert.ok(Math.abs(e.avr_pwm_freq(a, 1) - cpuHz / (8 * 510)) < 0.01);
      assert.equal(e.avr_pwm_duty(a, 1), 0);
      e.avr_run(a, 40000);
      assert.ok(Math.abs(e.avr_pwm_duty(a, 1) - 63 / 255) < 0.001);
      assert.equal(e.avr_gpio_state(a, 1), 1);
      e.avr_run(a, 40000); // The down-counting match at 0x3f sets OC0B.
      assert.equal(e.avr_gpio_state(a, 1), 2);
      assert.equal(e.avr_data_read(a, io.TIFR + 0x20) & chip.ocf0b, chip.ocf0b);
    });
  });

  test(`${name} Timer0 CTC toggles OC0A at the compare frequency`, async () => {
    // CTC, toggle OC0A, TOP = 9, clkI/O: f = fclk / (2 x (1 + 9)) (2586Q 11.7.2, p. 72).
    await withChip([
      ldi(16, 0x42), out(io.TCCR0A, 16), ldi(16, 1), out(io.TCCR0B, 16),
      ldi(16, 9), out(io.OCR0A, 16), sbi(io.DDRB, 0), LOOP,
    ], (e, a) => {
      e.avr_run(a, 1000);
      assert.equal(e.avr_gpio_state(a, 0), 1);
      assert.ok(Math.abs(e.avr_pwm_freq(a, 0) - cpuHz / 20) < 0.01);
      assert.equal(e.avr_pwm_duty(a, 0), 0.5);
      e.avr_run(a, 1000);
      assert.equal(e.avr_gpio_state(a, 0), 2);
    });
  });

  test(`${name} EEPROM honors the master-enable sequence and ${chip.eeprom}-byte address`, async () => {
    // EEARL = 2, EEDR = 0x5a, EEMPE, EEPE; wait for EEPE to clear; then EERE (2586Q 5.3.2 and 5.5.4,
    // p. 17 and 21-22).
    await withChip([
      ldi(16, 2), out(io.EEARL, 16), ldi(16, 0x5a), out(io.EEDR, 16), ldi(16, 4), out(io.EECR, 16),
      ldi(16, 2), out(io.EECR, 16), sbic(io.EECR, 1), rjmp(-2),
      ldi(16, 0), out(io.EEDR, 16), ldi(16, 1), out(io.EECR, 16), LOOP,
    ], (e, a) => {
      e.avr_run(a, 40000);
      assert.equal(e.avr_data_read(a, io.EEDR + 0x20), 0x5a);
      assert.equal(e.avr_data_read(a, io.EECR + 0x20) & 0x06, 0);
    });
  });

  test(`${name} EEPROM programming time by EEPM: 3.4 ms atomic, 1.8 ms erase-only and write-only`, async () => {
    // DS40002307A Table 5-1 (p. 27) and 2586Q Table 5-1 (p. 21): EEPM = 00 is 3.4 ms, 01 (erase only)
    // and 10 (write only) are 1.8 ms. The CPU runs at oscillator / 8 (cpuHz), so a time t is
    // t * cpuHz clocks: 1.8 ms is 2160 clocks at 1.2 MHz and 1800 at 1 MHz, 3.4 ms is 4080 and 3400.
    // From the end of the SBI DDRB,0 marker: LDI, OUT EEMPE (EEPM in the same write), LDI, OUT EEPE
    // (4 clocks), then the write, at most one SBIC and RJMP round, the SBIC skip and SBI DDRB,1
    // (11 clocks as in the ATtiny85 3.4 ms test).
    for (const [eepm, milliseconds] of [[0, 3.4], [1, 1.8], [2, 1.8]]) {
      const mode = eepm << 4;
      await withChip([
        ldi(16, 0x5a), out(io.EEDR, 16), sbi(io.DDRB, 0),
        ldi(16, mode | 4), out(io.EECR, 16), ldi(16, mode | 2), out(io.EECR, 16),
        sbic(io.EECR, 1), rjmp(-2), sbi(io.DDRB, 1), LOOP,
      ], (e, a) => {
        e.avr_run(a, 1000);
        assert.equal(e.avr_gpio_state(a, 0), 1);
        const start = e.avr_cycles(a);
        e.avr_run(a, 100000);
        assert.equal(e.avr_gpio_state(a, 1), 1);
        const clocks = (e.avr_cycles(a) - start) / 8;
        const expected = Math.round(milliseconds * 1e-3 * cpuHz);
        assert.ok(clocks >= expected && clocks <= expected + 11,
          `EEPM ${eepm}: ${clocks} clocks, expected ${expected}`);
      });
    }
  });

  test(`${name} EEPROM ignores EEPM writes while EEPE is set`, async () => {
    // DS40002307A 5.5.3 (p. 27) and 2586Q 5.5.4 (p. 21): "While EEPE is set, any write to EEPMn will
    // be ignored". An atomic write (EEPM = 00) is started, then EECR is written with EEPM = 01; the
    // readback keeps EEPM = 00 and EEPE.
    await withChip([
      ldi(16, 0x5a), out(io.EEDR, 16), ldi(16, 4), out(io.EECR, 16), ldi(16, 2), out(io.EECR, 16),
      ldi(16, 0x10), out(io.EECR, 16), inp(17, io.EECR), LOOP,
    ], (e, a) => {
      settle(e, a);
      assert.equal(e.avr_data_read(a, 17) & 0x32, 0x02);
    });
  });

  test(`${name} Timer0 sets OCF0A at the timer clock after TCNT0 equals OCR0A`, async () => {
    // DS40002307A 11.5 and Figure 11-10, 2586Q 11.5 (p. 69) and Figure 11-12 (p. 76): the match sets
    // the flag at the next timer clock. Timer0 on clkI/O counts once per cycle; the program reads TCNT0
    // and TIFR in turn, so TIFR is read at TCNT0 = OCR0A for 8 and at OCR0A + 1 for 9.
    const reads = [];
    for (let r = 1; r <= 20; r += 2) reads.push(inp(r, io.TCNT0), inp(r + 1, io.TIFR));
    for (const ocr of [8, 9]) {
      await withChip([ldi(16, ocr), out(io.OCR0A, 16), ldi(16, 1), out(io.TCCR0B, 16), ...reads, LOOP],
        (e, a) => {
          settle(e, a);
          const value = (r) => e.avr_data_read(a, r);
          let seen = false;
          for (let r = 1; r <= 20; r += 2) {
            // TIFR is read one cycle after TCNT0, while the counter holds TCNT0 + 1.
            const counter = value(r) + 1;
            if (counter === ocr || counter === ocr + 1) seen = true;
            assert.equal((value(r + 1) & chip.ocf0a) !== 0, counter > ocr, `TCNT0 ${counter}`);
          }
          assert.ok(seen);
        });
    }
  });

  test(`${name} TCNT0 write blocks the compare match of the next timer clock`, async () => {
    // DS40002307A 11.5.2, 2586Q 11.5.2 (p. 70), also with the timer stopped. OCR0A = TCNT0 = 0x10,
    // then start: no flag. Then OCR0A = TCNT0 + 4 without a TCNT0 write: the flag comes.
    await withChip([
      ldi(16, 0x10), out(io.OCR0A, 16), out(io.TCNT0, 16), ldi(16, 1), out(io.TCCR0B, 16),
      NOP, NOP, NOP, inp(17, io.TIFR),
      inp(19, io.TCNT0), 0x5f3c /* SUBI r19,-4 */, out(io.OCR0A, 19),
      NOP, NOP, NOP, NOP, NOP, inp(20, io.TIFR),
      LOOP,
    ], (e, a) => {
      settle(e, a);
      assert.equal(e.avr_data_read(a, 17) & chip.ocf0a, 0);
      assert.equal(e.avr_data_read(a, 20) & chip.ocf0a, chip.ocf0a);
    });
    // Without the TCNT0 write the reset values OCR0A = TCNT0 = 0 match on the first clock.
    await withChip([ldi(16, 1), out(io.TCCR0B, 16), NOP, NOP, inp(17, io.TIFR), LOOP], (e, a) => {
      settle(e, a);
      assert.equal(e.avr_data_read(a, 17) & chip.ocf0a, chip.ocf0a);
    });
  });

  test(`${name} FOC0A forces OC0A in normal mode without the flag`, async () => {
    // DS40002307A 11.9.2, 2586Q 11.9.3 (p. 79): the strobe changes OC0A per COM0A, sets no flag and
    // reads as zero; in a PWM mode it does nothing.
    await withChip([
      ldi(16, 0x40), out(io.TCCR0A, 16), sbi(io.DDRB, 0),
      ldi(16, 0x80), out(io.TCCR0B, 16), inp(17, io.TCCR0B), inp(18, io.TIFR),
      LOOP,
    ], (e, a) => {
      settle(e, a);
      assert.equal(e.avr_gpio_state(a, 0), 2);
      assert.equal(e.avr_data_read(a, 17), 0);
      assert.equal(e.avr_data_read(a, 18) & chip.ocf0a, 0);
    });
    await withChip([
      ldi(16, 0x43), out(io.TCCR0A, 16), sbi(io.DDRB, 0),
      ldi(16, 0x80), out(io.TCCR0B, 16), LOOP,
    ], (e, a) => {
      settle(e, a);
      assert.equal(e.avr_gpio_state(a, 0), 1);
    });
  });

  test(`${name} fast PWM gives a narrow spike at OCR0A = 0 and a steady level at MAX`, async () => {
    // DS40002307A and 2586Q 11.7.3 (p. 74): OCR0A at BOTTOM gives a spike of one timer clock every
    // MAX + 1 clocks; at MAX the output stays high (non-inverting). Timer0 at clkI/O/8: one timer clock
    // is 8 CPU cycles, 64 source cycles at the factory divider 8.
    await withChip([
      ldi(16, 0x83), out(io.TCCR0A, 16), ldi(16, 2), out(io.TCCR0B, 16), sbi(io.DDRB, 0),
      LOOP,
    ], (e, a) => {
      for (let i = 0; i < 4 && e.avr_gpio_state(a, 0) !== 2; i++) e.avr_run(a, 20000);
      assert.equal(e.avr_gpio_state(a, 0), 2);
      const high = e.avr_run(a, 20000);
      assert.equal(e.avr_gpio_state(a, 0), 1);
      assert.ok(Math.abs(high - 64) <= 16, `high ${high}`);
      const low = e.avr_run(a, 20000);
      assert.equal(e.avr_gpio_state(a, 0), 2);
      assert.ok(Math.abs(low - 255 * 64) <= 16, `low ${low}`);
    });
    await withChip([
      ldi(16, 0xff), out(io.OCR0A, 16), ldi(16, 0x83), out(io.TCCR0A, 16),
      ldi(16, 2), out(io.TCCR0B, 16), sbi(io.DDRB, 0), LOOP,
    ], (e, a) => {
      for (let i = 0; i < 4 && e.avr_gpio_state(a, 0) !== 2; i++) e.avr_run(a, 20000);
      assert.equal(e.avr_gpio_state(a, 0), 2);
      assert.equal(e.avr_run(a, 100000), 100000);
      assert.equal(e.avr_gpio_state(a, 0), 2);
    });
  });

  test(`${name} watchdog resets after 2K cycles of the 128 kHz oscillator`, async () => {
    // DS40002307A Table 8-2, 2586Q Table 8-3 (p. 46): WDP = 0 gives 2K cycles of the 128 kHz watchdog
    // oscillator, 16 ms: 153600 cycles of the 9.6 MHz source, 128000 of the 8 MHz one. WDE alone may
    // be set by any write (2586Q 8.4.1.1, p. 43); the reset sets WDRF (8.5.1, p. 44).
    const period = 2048 * chip.oscillator / 128000;
    await withChip([ldi(16, 0x08), out(io.WDTCR, 16), LOOP], (e, a) => {
      e.avr_run(a, period - 3600);
      assert.equal(e.avr_data_read(a, io.MCUSR + 0x20) & 0x08, 0);
      e.avr_run(a, 8000);
      assert.equal(e.avr_data_read(a, io.MCUSR + 0x20) & 0x08, 0x08);
    });
  });
}

// T0 is PB2 on both chips (DS40002307A 12.3; 2586Q Table 10-3).
for (const chip of [TINY13A, TINY85]) {
  const { name, io, withChip } = chip;

  test(`${name} Timer0 counts T0 on PB2`, async () => {
    // 2586Q 11.3.3 (p. 67): T0 is PB2 (Table 10-3, p. 60). CS0 = 110 counts falling and 111 rising
    // edges (Table 11-6, p. 80). The pin is sampled every system clock; the synchronizer and the edge
    // detector delay the counter update by 2.5 to 3.5 system clocks after the edge. IN takes one
    // clock (24, p. 202), so the reads after the edge are one clock apart: the first two see the old
    // count, the fifth and later the new one.
    const reads = (first, count) => Array.from({ length: count }, (_, i) => inp(first + i, io.TCNT0));
    const program = (cs) => [
      ldi(16, cs), out(io.TCCR0B, 16),
      sbi(io.DDRB, 0), ...reads(1, 8),
      sbi(io.DDRB, 1), ...reads(9, 6),
      sbi(io.DDRB, 3), ...reads(17, 8),
      LOOP,
    ];
    const segment = (e, a, first, count, before) => {
      const v = Array.from({ length: count }, (_, i) => e.avr_data_read(a, first + i));
      assert.deepEqual(v.slice(0, 2), [before, before], `r${first}: ${v}`);
      assert.deepEqual(v.slice(4), Array(count - 4).fill(before + 1), `r${first}: ${v}`);
      for (let i = 1; i < count; i++) assert.ok(v[i] >= v[i - 1], `r${first}: ${v}`);
    };
    for (const [cs, idle] of [[7, 0], [6, 1]]) {
      await withChip(program(cs), (e, a) => {
        e.avr_gpio_input(a, 2, idle);
        e.avr_run(a, 1000); // Stops at SBI DDRB,0.
        assert.equal(e.avr_gpio_state(a, 0), 1);
        e.avr_gpio_input(a, 2, 1 - idle); // The selected edge.
        e.avr_run(a, 1000); // Stops at SBI DDRB,1.
        assert.equal(e.avr_gpio_state(a, 1), 1);
        e.avr_gpio_input(a, 2, idle); // The other edge does not count.
        e.avr_run(a, 1000); // Stops at SBI DDRB,3.
        assert.equal(e.avr_gpio_state(a, 3), 1);
        e.avr_gpio_input(a, 2, 1 - idle);
        settle(e, a);
        segment(e, a, 1, 8, 0);
        assert.deepEqual(Array.from({ length: 6 }, (_, i) => e.avr_data_read(a, 9 + i)), Array(6).fill(1));
        segment(e, a, 17, 8, 1);
        assert.equal(e.avr_pwm_freq(a, 0), 0);
      });
    }
    // Table 11-6 (p. 80): T0 clocks the counter even when PB2 is an output, so software can count.
    // Two rising and one falling edge on the pin.
    for (const [cs, count] of [[7, 2], [6, 1]]) {
      await withChip([
        sbi(io.DDRB, 2), ldi(16, cs), out(io.TCCR0B, 16),
        sbi(io.PORTB, 2), NOP, NOP, NOP, NOP, cbi(io.PORTB, 2), NOP, NOP, NOP, NOP,
        sbi(io.PORTB, 2), NOP, NOP, NOP, NOP, inp(17, io.TCNT0), LOOP,
      ], (e, a) => {
        settle(e, a);
        assert.equal(e.avr_data_read(a, 17), count, `CS0 = ${cs}`);
      });
    }
  });
}

test('ATtiny85 EEPROM high address', async () => {
  // 2586Q 5.5.1 (p. 20): EEAR8 is EEARH bit 0, bits 7:1 are reserved and read zero; 512 bytes, 0x000
  // to 0x1ff (5.3, p. 16). Writes as in the 5.3.5 example (p. 18): SBI EEMPE, then SBI EEPE; EERE reads
  // the addressed byte (5.5.4, p. 22). 0x1ff and 0x0ff differ only in EEAR8.
  const address = (value) => [ldi(16, value >> 8), out(T85.EEARH, 16), ldi(16, value & 0xff), out(T85.EEARL, 16)];
  const write = (at, value) => [
    ...address(at), ldi(16, value), out(T85.EEDR, 16), sbi(T85.EECR, 2), sbi(T85.EECR, 1),
    sbic(T85.EECR, 1), rjmp(-2),
  ];
  const read = (at, d) => [...address(at), sbi(T85.EECR, 0), inp(d, T85.EEDR)];
  await withTiny85([
    ldi(16, 0xff), out(T85.EEARH, 16), inp(17, T85.EEARH),
    ...write(0x1ff, 0xa5), ...write(0x0ff, 0x3c),
    ...read(0x1ff, 18), ...read(0x0ff, 19), inp(20, T85.EEARH),
    LOOP,
  ], (e, a) => {
    for (let i = 0; i < 8; i++) e.avr_run(a, 100000);
    assert.equal(e.avr_data_read(a, 17), 0x01);
    assert.equal(e.avr_data_read(a, 18), 0xa5);
    assert.equal(e.avr_data_read(a, 19), 0x3c);
    assert.equal(e.avr_data_read(a, 20), 0x00);
  });
});

test('ATtiny85 EEPROM write takes 3.4 ms and EE_RDY is vector 0x0006', async () => {
  // Table 5-1 (p. 21): erase and write take 3.4 ms, 3400 clocks of the 1 MHz CPU. From the end of the
  // SBI DDRB,0 marker: SBI EEMPE and SBI EEPE (2 clocks each, 24, p. 202), then the write, then at
  // most one SBIC and RJMP round, the SBIC skip and SBI DDRB,1 (11 clocks).
  await withTiny85([
    ldi(16, 0x5a), out(T85.EEDR, 16), sbi(T85.DDRB, 0), sbi(T85.EECR, 2), sbi(T85.EECR, 1),
    sbic(T85.EECR, 1), rjmp(-2), sbi(T85.DDRB, 1), LOOP,
  ], (e, a) => {
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    const start = e.avr_cycles(a);
    e.avr_run(a, 100000);
    assert.equal(e.avr_gpio_state(a, 1), 1);
    const clocks = (e.avr_cycles(a) - start) / 8;
    assert.ok(clocks >= 3400 && clocks <= 3400 + 11, `clocks ${clocks}`);
  });
  // Table 9-1 (p. 48): EE_RDY at 0x0006. EERIE requests the interrupt while EEPE is clear (5.5.4,
  // p. 21); the handler sets PB0 and clears EERIE. From the marker: the two SBI (4 clocks), the
  // write, at most one clock to finish the RJMP, the interrupt response (4 clocks, 4.8.1, p. 13) and
  // the handler SBI (2 clocks).
  const words = place(
    [0, [rjmp(14)]],
    [6, [sbi(T85.PORTB, 0), cbi(T85.EECR, 3), RETI]],
    [15, [ldi(16, 0x5a), out(T85.EEDR, 16), sbi(T85.DDRB, 0), sbi(T85.EECR, 2), sbi(T85.EECR, 1),
      sbi(T85.EECR, 3), SEI, LOOP]],
  );
  await withTiny85(words, (e, a) => {
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    const start = e.avr_cycles(a);
    e.avr_run(a, 100000);
    assert.equal(e.avr_gpio_state(a, 0), 2);
    const clocks = (e.avr_cycles(a) - start) / 8;
    assert.ok(clocks >= 3400 && clocks <= 3400 + 4 + 3 + 1 + 4 + 2, `clocks ${clocks}`);
    settle(e, a); // The handler goes on to clear EERIE.
    assert.equal(e.avr_gpio_state(a, 0), 2);
    assert.equal(e.avr_data_read(a, T85.EECR + 0x20) & 0x0a, 0);
    assert.equal(e.avr_halted(a), 0);
  });
});

// Reset: RJMP 15. WDT vector 0x000C (Table 9-1, p. 48): toggle PB0, RETI. Main at 15: optional
// CLKPR sequence, PB0 output, the WDTCR writes, SEI, loop.
const wdtProgram = (clkpr, wdtcr) => place(
  [0, [rjmp(14)]],
  [12, [sbi(T85.PINB, 0), RETI]],
  [15, [
    ...(clkpr === undefined ? [] : [ldi(16, 0x80), ldi(17, clkpr), out(T85.CLKPR, 16), out(T85.CLKPR, 17)]),
    sbi(T85.DDRB, 0), ...wdtcr.flatMap((value) => [ldi(18, value), out(T85.WDTCR, 18)]), SEI, LOOP,
  ]],
);
// Source cycles between consecutive PB0 toggles.
const togglePeriods = (e, a, count) => {
  for (let i = 0; i < 100 && e.avr_gpio_state(a, 0) === 0; i++) e.avr_run(a, 1000);
  const times = [];
  let state = e.avr_gpio_state(a, 0);
  for (let i = 0; i < 200 && times.length <= count; i++) {
    e.avr_run(a, 1 << 26);
    if (e.avr_gpio_state(a, 0) !== state) {
      state = e.avr_gpio_state(a, 0);
      times.push(e.avr_cycles(a));
    }
  }
  return times.slice(1).map((t, i) => t - times[i]);
};

test('ATtiny85 watchdog is independent of CLKPR', async () => {
  // 2586Q 8.4 (p. 42): the watchdog counts its own 128 kHz oscillator. WDP = 0 is 2K cycles, 16 ms
  // (Table 8-3, p. 46): 128000 cycles of the 8 MHz source whatever CLKPR divides it by (CLKPS 0000
  // and 1000 are dividers 1 and 256, Table 6-15, p. 33). The time-outs come on the watchdog's time;
  // the toggle follows at the next instruction boundary, within one CPU clock.
  for (const [clkpr, divider] of [[undefined, 8], [0, 1], [8, 256]]) {
    await withTiny85(wdtProgram(clkpr, [0x40]), (e, a) => {
      const periods = togglePeriods(e, a, 2);
      assert.equal(e.avr_clock_divider(a), divider);
      assert.equal(periods.length, 2);
      for (const period of periods)
        assert.ok(Math.abs(period - 128000) <= divider, `CLKPS ${clkpr}: ${periods}`);
    });
  }
  // The timed sequence (8.4.1.1, p. 43), WDCE | WDE, then WDIE | WDP3 within four clocks, selects WDP =
  // 1000: 512K cycles (Table 8-3, p. 46), 32768000 source cycles.
  await withTiny85(wdtProgram(8, [0x18, 0x60]), (e, a) => {
    const periods = togglePeriods(e, a, 1);
    assert.equal(e.avr_data_read(a, T85.WDTCR + 0x20), 0x60);
    assert.equal(periods.length, 1);
    assert.ok(Math.abs(periods[0] - 32768000) <= 256, `${periods}`);
  });
});

test('ATtiny85 watchdog time-out changes by any write; clearing WDE needs WDCE', async () => {
  // WDTON unprogrammed (the factory high fuse, Table 20-4, p. 148) is safety level 1: "How to Change
  // Time-out: No limitations" (Table 8-1, p. 43), and 8.4.1.1 (p. 43) asks for the timed sequence only
  // to disable the watchdog. The WDCE description (8.5.2, p. 46) also asks for it to change WDP; the
  // model follows Table 8-1 (facts 3.3 and 12.1). WDIE | WDP2 | WDP1 in one write, and the same after
  // WDCE | WDE, select WDP = 0110: 128K cycles, 1.0 s (Table 8-3, p. 46), 8192000 source cycles.
  for (const wdtcr of [[0x46], [0x18, 0x46]]) {
    await withTiny85(wdtProgram(8, wdtcr), (e, a) => {
      const periods = togglePeriods(e, a, 1);
      assert.equal(e.avr_data_read(a, T85.WDTCR + 0x20), 0x46, `${wdtcr}`);
      assert.equal(periods.length, 1, `${wdtcr}`);
      assert.ok(Math.abs(periods[0] - 8192000) <= 256, `${wdtcr}: ${periods}`);
    });
  }
  // WDE is set by any write and cleared only by the timed sequence (8.4.1.1, p. 43; WDE, 8.5.2,
  // p. 46). WDE, then WDIE | WDP2 | WDP1: WDP changes, WDE stays; with WDCE | WDE between them WDE clears.
  for (const [wdtcr, value] of [[[0x08, 0x46], 0x4e], [[0x08, 0x18, 0x46], 0x46]]) {
    await withTiny85(wdtProgram(8, wdtcr), (e, a) => {
      settle(e, a);
      assert.equal(e.avr_data_read(a, T85.WDTCR + 0x20), value, `${wdtcr}`);
    });
  }
});

test('ATtiny13A watchdog changes WDP only by the timed sequence', async () => {
  // DS40002307A 8.4 (p. 45): "The sequence for clearing WDE and changing time-out configuration":
  // WDCE | WDE, then WDE and WDP within four clock cycles; WDCE "must be set" to change the prescaler
  // bits (8.5.2). WDTIE | WDP2 | WDP1 in one write keeps WDP = 0; after WDCE | WDE it takes.
  for (const [writes, value] of [[[0x46], 0x40], [[0x18, 0x46], 0x46]]) {
    await withTiny([...writes.flatMap((v) => [ldi(16, v), out(T13.WDTCR, 16)]), LOOP], (e, a) => {
      settle(e, a);
      assert.equal(e.avr_data_read(a, T13.WDTCR + 0x20), value, `${writes}`);
    });
  }
});

test('ATtiny85 watchdog safety reset with interrupts globally disabled', async () => {
  // 2586Q 8.5.2 (p. 45-46): with WDE set, WDIE is cleared by hardware at the time-out, so the next
  // time-out resets whether or not the interrupt was served. Here SREG I stays clear: the first
  // time-out sets WDIF and does not reset; the second
  // resets the chip and sets WDRF (8.5.1, p. 44-45).
  const words = place(
    [0, [rjmp(14)]],
    [15, [sbi(T85.DDRB, 0), ldi(16, 0x48), out(T85.WDTCR, 16), LOOP]],
  );
  await withTiny85(words, (e, a) => {
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    e.avr_run(a, 150000); // Past the first time-out at 128000 source clocks, before the second.
    assert.equal(e.avr_gpio_state(a, 0), 1); // No reset.
    assert.equal(e.avr_data_read(a, T85.WDTCR + 0x20) & 0x88, 0x88); // WDIF and WDE.
    assert.equal(e.avr_data_read(a, T85.MCUSR + 0x20) & 0x08, 0);
    e.avr_run(a, 150000); // Past the second time-out.
    assert.equal(e.avr_gpio_state(a, 0), 0); // Reset: DDRB cleared.
    assert.equal(e.avr_data_read(a, T85.MCUSR + 0x20), 0x09);
  });
});

test('ATtiny85 watchdog: interrupt, then reset, and WDRF in MCUSR', async () => {
  // 2586Q 8.5.2 (p. 45): with WDE and WDIE the time-out gives the interrupt and WDIE ends up clear, so
  // the next time-out resets the chip. The reset sets WDRF (8.5.1, p. 44-45), and WDRF holds WDE set
  // (p. 46). PORF stays from the power-on reset.
  const words = place(
    [0, [rjmp(14)]],
    [12, [sbi(T85.PORTB, 0), RETI]],
    [15, [sbi(T85.DDRB, 0), ldi(16, 0x48), out(T85.WDTCR, 16), SEI, LOOP]],
  );
  await withTiny85(words, (e, a) => {
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    e.avr_run(a, 1 << 20);
    assert.equal(e.avr_gpio_state(a, 0), 2); // The interrupt.
    const interrupt = e.avr_cycles(a);
    assert.equal(e.avr_data_read(a, T85.WDTCR + 0x20), 0x08);
    assert.equal(e.avr_data_read(a, T85.MCUSR + 0x20), 0x01);
    e.avr_run(a, 1 << 20);
    assert.equal(e.avr_gpio_state(a, 0), 0); // The reset.
    // The handler set PB0 a few clocks after its time-out (4.8.1, p. 13).
    const gap = e.avr_cycles(a) - interrupt;
    assert.ok(gap <= 128000 && gap >= 128000 - 8 * 8, `gap ${gap}`);
    assert.equal(e.avr_data_read(a, T85.MCUSR + 0x20), 0x09);
    assert.equal(e.avr_data_read(a, T85.WDTCR + 0x20) & 0x08, 0x08);
  });
});

// Reset: RJMP 15. INT0, PCINT0, TIMER0_OVF, EE_RDY, ADC and WDT (Table 9-1, p. 48) jump to the handler
// at 40, which counts in r20 and clears EERIE. Main at 15: the source setup, MCUCR, SEI, SLEEP, then
// SBI DDRB,0 marks the wake-up.
const sleepProgram = (setup, mcucr) => place(
  [0, [rjmp(14)]],
  ...[1, 2, 5, 6, 8, 12].map((vector) => [vector, [rjmp(40 - vector - 1)]]),
  [15, [...setup, ldi(16, mcucr), out(T85.MCUCR, 16), SEI, SLEEP, sbi(T85.DDRB, 0), LOOP]],
  [40, [inc(20), cbi(T85.EECR, 3), RETI]],
);

test('ATtiny85 sleep', async () => {
  // 2586Q Table 7-1 (p. 34) and 7.1.1-7.1.3 (p. 34-35); MCUCR SE is bit 5, SM1:0 bits 4:3 (7.5.1,
  // Table 7-2, p. 37-38). Idle wakes on every source; ADC Noise Reduction stops clkI/O and wakes on the
  // INT0 level, a pin change, EEPROM ready, the ADC and the watchdog; Power-down only on the INT0 level,
  // a pin change and the watchdog. INT0 edges need clkI/O (9.2, p. 49). Idle and ADC Noise Reduction
  // start a conversion of the enabled ADC (7.1.1-7.1.2, p. 34-35). ISC01:00 select INT0 (Table 9-2,
  // p. 51).
  const sources = [
    { name: 'Timer0 overflow', setup: [ldi(16, 0x02), out(T85.TIMSK, 16), ldi(16, 0x01), out(T85.TCCR0B, 16)],
      wakes: [true, false, false] },
    { name: 'INT0 falling edge', isc: 2, setup: [ldi(16, 0x40), out(T85.GIMSK, 16)],
      before: (e, a) => e.avr_gpio_input(a, 2, 1), event: (e, a) => e.avr_gpio_input(a, 2, 0),
      wakes: [true, false, false] },
    { name: 'INT0 low level', isc: 0, setup: [ldi(16, 0x40), out(T85.GIMSK, 16)],
      before: (e, a) => e.avr_gpio_input(a, 2, 1), event: (e, a) => e.avr_gpio_input(a, 2, 0),
      wakes: [true, true, true] },
    { name: 'pin change on PB4', setup: [ldi(16, 0x10), out(T85.PCMSK, 16), ldi(16, 0x20), out(T85.GIMSK, 16)],
      before: (e, a) => e.avr_gpio_input(a, 4, 0), event: (e, a) => e.avr_gpio_input(a, 4, 1),
      wakes: [true, true, true] },
    { name: 'watchdog', setup: [ldi(16, 0x40), out(T85.WDTCR, 16)], wakes: [true, true, true] },
    { name: 'ADC conversion', setup: [ldi(16, 0x88), out(T85.ADCSRA, 16)],
      before: (e, a) => e.avr_analog_input(a, 0, 0), wakes: [true, true, false] },
    { name: 'EEPROM ready', setup: [sbi(T85.EECR, 2), sbi(T85.EECR, 1), sbi(T85.EECR, 3)],
      wakes: [true, true, false] },
    { name: 'nothing', setup: [], wakes: [false, false, false] },
  ];
  const modes = ['Idle', 'ADC Noise Reduction', 'Power-down'];
  for (const source of sources) {
    for (let sm = 0; sm < 3; sm++) {
      await withTiny85(sleepProgram(source.setup, 0x20 | (sm << 3) | (source.isc ?? 0)), (e, a) => {
        source.before?.(e, a);
        e.avr_run(a, 400); // 50 clocks: the setup and SLEEP.
        assert.equal(e.avr_gpio_state(a, 0), 0, `${source.name}, ${modes[sm]}: asleep`);
        source.event?.(e, a);
        e.avr_run(a, 1 << 18);
        const woke = e.avr_gpio_state(a, 0) === 1;
        assert.equal(woke, source.wakes[sm], `${source.name}, ${modes[sm]}`);
        assert.equal(e.avr_data_read(a, 20) > 0, woke, `${source.name}, ${modes[sm]}: handler`);
        assert.equal(e.avr_halted(a), 0);
      });
    }
  }
  // SM = 11 is reserved (Table 7-2, p. 38): SLEEP does not stop the CPU.
  await withTiny85(sleepProgram([], 0x38), (e, a) => {
    e.avr_run(a, 400);
    assert.equal(e.avr_gpio_state(a, 0), 1);
  });
  // The conversion SLEEP starts in Idle sets ADIF without ADIE; Power-down starts none. The watchdog
  // wakes both.
  for (const [sm, adif] of [[0, 0x10], [2, 0]]) {
    await withTiny85(sleepProgram([ldi(16, 0x80), out(T85.ADCSRA, 16), ldi(16, 0x40), out(T85.WDTCR, 16)],
      0x20 | (sm << 3)), (e, a) => {
      e.avr_analog_input(a, 0, 0);
      e.avr_run(a, 1 << 18);
      assert.equal(e.avr_gpio_state(a, 0), 1);
      assert.equal(e.avr_data_read(a, T85.ADCSRA + 0x20) & 0x50, adif, modes[sm]);
    });
  }
});

// ATtiny85 Timer1, its PLL clock and the dead time generator (2586Q 12, 14).
// TCCR1 (12.3.1, p. 89): CTC1 bit 7, PWM1A bit 6, COM1A1:0 bits 5:4, CS13:10 bits 3:0. GTCCR (12.3.2,
// p. 90-91): TSM bit 7, PWM1B bit 6, COM1B1:0 bits 5:4, FOC1B bit 3, FOC1A bit 2, PSR1 bit 1. PLLCSR
// (12.3.9, p. 94): LSM bit 7, PCKE bit 2, PLLE bit 1, PLOCK bit 0. TIFR and TIMSK (12.3.7-12.3.8,
// p. 92-93): OCF1A and OCIE1A bit 6, OCF1B and OCIE1B bit 5, TOV1 and TOIE1 bit 2. The factory fuses
// run the CPU at 1 MHz, the 8 MHz RC oscillator divided by 8 (Table 6-15, p. 33).
const T1 = {
  CTC1: 0x80, PWM1A: 0x40, COM1A1: 0x20, COM1A0: 0x10, TSM: 0x80, PWM1B: 0x40, COM1B1: 0x20,
  COM1B0: 0x10, FOC1B: 0x08, FOC1A: 0x04, PSR1: 0x02, LSM: 0x80, PCKE: 0x04, PLLE: 0x02,
  OCF1A: 0x40, OCF1B: 0x20, TOV1: 0x04,
};
const setIo = (io, value) => [ldi(16, value), out(io, 16)];
const stXInc = (r) => 0x920d | (r << 4); // ST X+, Rr
const sbiw24 = 0x9701; // SBIW r25:r24, 1
const brne = (k) => 0xf401 | ((k & 0x7f) << 3);
const sbrs = (r, b) => 0xfe00 | (r << 4) | b; // SBRS Rr, b
// TIFR (I/O 0x38) is out of SBIS reach (I/O 0x00-0x1F): IN, SBRS, RJMP back to the IN.
const waitTov1 = [inp(17, T85.TIFR), sbrs(17, 2), rjmp(-3)];
const near = (actual, expected, what) =>
  assert.ok(Math.abs(actual - expected) < 1e-9, `${what}: ${actual}, expected ${expected}`);
// Runs `clocks` CPU clocks (avr_run stops at every pin and PWM change).
const runClocks = (e, a, clocks) => {
  const target = e.avr_cycles(a) + clocks * e.avr_clock_divider(a);
  while (e.avr_cycles(a) < target && !e.avr_halted(a))
    e.avr_run(a, Math.min(1 << 20, target - e.avr_cycles(a)));
};

test('ATtiny85 Timer1: OCR1C resets to 0xFF; CTC1 clears TCNT1 after OCR1C, normal mode runs past it', async () => {
  // OCR1C initial value 0xFF (12.3.6, p. 92). With CTC1 TCNT1 is reset to 0x00 after a compare match
  // with OCR1C (12.3.1, p. 89); without CTC1 it counts on to 0xFF. CS1 = 0001 counts CK (Table 12-5,
  // p. 89), so twelve INs one clock apart read consecutive counts.
  const reads = Array.from({ length: 12 }, (_, i) => inp(1 + i, T85.TCNT1));
  for (const [tccr1, clears] of [[T1.CTC1 | 1, true], [1, false]]) {
    await withTiny85([inp(20, T85.OCR1C), ...setIo(T85.OCR1C, 9), ...setIo(T85.TCCR1, tccr1), ...reads, LOOP],
      (e, a) => {
        settle(e, a);
        assert.equal(e.avr_data_read(a, 20), 0xff);
        const values = reads.map((_, i) => e.avr_data_read(a, 1 + i));
        for (let i = 1; i < values.length; i++)
          assert.equal(values[i], clears && values[i - 1] === 9 ? 0 : (values[i - 1] + 1) & 0xff, `${values}`);
        assert.equal(values.includes(0), clears, `${values}`);
        assert.equal(values.some((v) => v > 9), !clears, `${values}`);
      });
  }
});

test('ATtiny85 Timer1 flags OCF1A, OCF1B, TOV1 and vectors 0x0003, 0x0004, 0x0009 by priority', async () => {
  // TCNT1 = 0xFE, OCR1A = 1, OCR1B = 2, normal mode on CK: the counter passes 0xFF -> 0x00 (TOV1,
  // 12.3.8, p. 93), 0x01 (OCF1A) and 0x02 (OCF1B) while I is clear. Then the timer stops and SEI: the
  // vectors run lowest address first (4.8, p. 12): TIMER1_COMPA 0x0003, TIMER1_OVF 0x0004,
  // TIMER1_COMPB 0x0009 (Table 9-1, p. 48). Each handler stores its vector number at X; entering a
  // vector clears its flag (12.3.8, p. 93).
  const words = place(
    [0, [rjmp(14)]],
    [3, [rjmp(40 - 3 - 1)]],
    [4, [rjmp(44 - 4 - 1)]],
    [9, [rjmp(48 - 9 - 1)]],
    [15, [ldi(26, 0x60), ldi(27, 0), ...setIo(T85.OCR1A, 1), ...setIo(T85.OCR1B, 2), ...setIo(T85.TCNT1, 0xfe),
      ...setIo(T85.TIMSK, 0x64), ...setIo(T85.TCCR1, 1), NOP, NOP, NOP, NOP, NOP, NOP, ...setIo(T85.TCCR1, 0),
      inp(21, T85.TIFR), SEI, LOOP]],
    [40, [ldi(17, 3), stXInc(17), RETI]],
    [44, [ldi(17, 4), stXInc(17), RETI]],
    [48, [ldi(17, 9), stXInc(17), RETI]],
  );
  await withTiny85(words, (e, a) => {
    settle(e, a);
    assert.equal(e.avr_data_read(a, 21), T1.OCF1A | T1.OCF1B | T1.TOV1);
    assert.deepEqual([0x60, 0x61, 0x62, 0x63].map((p) => e.avr_data_read(a, p)), [3, 4, 9, 0]);
    assert.equal(e.avr_data_read(a, T85.TIFR + 0x20), 0);
    assert.equal(e.avr_halted(a), 0);
  });
});

test('ATtiny85 Timer1 TOV1: overflow in normal mode, the OCR1C match in PWM mode', async () => {
  // In normal mode TOV1 is the overflow, so CTC1 with OCR1C = 9 never sets it; in PWM mode (PWM1A or
  // PWM1B) the compare match with OCR1C does (12.3.8, p. 93). 30 CK clocks, OCR1C = 9.
  for (const [tccr1, gtccr, tov] of [[T1.CTC1 | 1, 0, 0], [T1.PWM1A | 1, 0, T1.TOV1], [1, T1.PWM1B, T1.TOV1]]) {
    await withTiny85([...setIo(T85.OCR1C, 9), ...setIo(T85.GTCCR, gtccr), ...setIo(T85.TCCR1, tccr1),
      ...Array(30).fill(NOP), inp(20, T85.TIFR), LOOP], (e, a) => {
      settle(e, a);
      assert.equal(e.avr_data_read(a, 20) & T1.TOV1, tov,
        `TCCR1 0x${tccr1.toString(16)}, GTCCR 0x${gtccr.toString(16)}`);
    });
  }
});

test('ATtiny85 Timer1 prescaler: CS1 = 0001...1111 count CK...CK/16384', async () => {
  // Table 12-5 (p. 89-90): CS1 = n selects CK / 2^(n - 1). PSR1 resets the prescaler first (12.3.2,
  // p. 91). TCCR1 is written in the fourth clock; after about 20 periods of the selected clock TCNT1
  // reads 20, give or take one count for the clock in which the write takes effect.
  for (let cs = 1; cs <= 15; cs++) {
    const n = 2 ** (cs - 1);
    await withTiny85([...setIo(T85.GTCCR, T1.PSR1), ...setIo(T85.TCCR1, cs), LOOP], (e, a) => {
      const start = e.avr_cycles(a);
      runClocks(e, a, 3 + 20 * n);
      const clocks = (e.avr_cycles(a) - start) / 8 - 3;
      const tcnt = e.avr_data_read(a, T85.TCNT1 + 0x20);
      assert.ok(Math.abs(tcnt - clocks / n) <= 1, `CS1 ${cs}: TCNT1 ${tcnt} after ${clocks} clocks`);
    });
  }
});

test('ATtiny85 Timer1 PWM1A: f = CK / (OCR1C + 1), duty OCR1A / (OCR1C + 1)', async () => {
  // fPWM = fTCK1 / (OCR1C + 1) (12.2.2, p. 87). COM1A = 10 clears OC1A on the compare match and sets it
  // at TCNT1 = 0x00 (Table 12-1, p. 86); the output changes when the counter value matches OCR1A
  // (p. 86, 91), so it is high OCR1A of every OCR1C + 1 counts. COM1A = 11 is the inverse. OCR1A is
  // latched when TCNT1 reaches OCR1C (p. 86): the duty shows after the first period. CS1 = 0010 is
  // CK/2 (Table 12-5): f = 1 MHz / (2 x 100) = 5 kHz. The inverted output on PB0 is not connected.
  for (const [com, duty] of [[T1.COM1A1, 0.25], [T1.COM1A1 | T1.COM1A0, 0.75]]) {
    await withTiny85([...setIo(T85.OCR1C, 99), ...setIo(T85.OCR1A, 25), ...setIo(T85.TCCR1, T1.PWM1A | com | 2),
      ...setIo(T85.DDRB, 0x03), LOOP], (e, a) => {
      runClocks(e, a, 600);
      near(e.avr_pwm_freq(a, 1), 5000, `COM1A ${com >> 4}: PB1 frequency`);
      near(e.avr_pwm_duty(a, 1), duty, `COM1A ${com >> 4}: PB1 duty`);
      assert.equal(e.avr_pwm_freq(a, 0), 0);
    });
  }
  // Table 12-2 (p. 87): with COM1A = 10, OCR1A = 0x00 holds OC1A low and OCR1A = OCR1C holds it high.
  for (const [ocr, state] of [[0, 1], [99, 2]]) {
    await withTiny85([...setIo(T85.OCR1C, 99), ...setIo(T85.OCR1A, ocr),
      ...setIo(T85.TCCR1, T1.PWM1A | T1.COM1A1 | 2), ...setIo(T85.DDRB, 0x02), LOOP], (e, a) => {
      runClocks(e, a, 600);
      assert.equal(e.avr_pwm_freq(a, 1), 0, `OCR1A ${ocr}`);
      assert.equal(e.avr_gpio_state(a, 1), state, `OCR1A ${ocr}`);
    });
  }
});

test('ATtiny85 Timer1 COM1x = 01 adds the inverted outputs on PB0 and PB3', async () => {
  // Table 12-1 (p. 86): COM1x = 01 drives OC1x and its inverse. OC1A is PB1 and the inverted OC1A PB0;
  // OC1B is PB4 and the inverted OC1B PB3 (12.2.2, p. 86; Tables 10-4 and 10-5, p. 63). Each pin needs
  // its DDRB bit (12.3.1, p. 89). CS1 = 0010, OCR1C = 99: 5 kHz; OCR1x = 25 gives 25 % and 75 %.
  await withTiny85([...setIo(T85.OCR1C, 99), ...setIo(T85.OCR1A, 25),
    ...setIo(T85.TCCR1, T1.PWM1A | T1.COM1A0 | 2), ...setIo(T85.DDRB, 0x03), LOOP], (e, a) => {
    runClocks(e, a, 600);
    near(e.avr_pwm_freq(a, 1), 5000, 'PB1 frequency');
    near(e.avr_pwm_duty(a, 1), 0.25, 'PB1 duty');
    near(e.avr_pwm_freq(a, 0), 5000, 'PB0 frequency');
    near(e.avr_pwm_duty(a, 0), 0.75, 'PB0 duty');
  });
  await withTiny85([...setIo(T85.OCR1C, 99), ...setIo(T85.OCR1B, 25), ...setIo(T85.GTCCR, T1.PWM1B | T1.COM1B0),
    ...setIo(T85.TCCR1, 2), ...setIo(T85.DDRB, 0x18), LOOP], (e, a) => {
    runClocks(e, a, 600);
    near(e.avr_pwm_freq(a, 4), 5000, 'PB4 frequency');
    near(e.avr_pwm_duty(a, 4), 0.25, 'PB4 duty');
    near(e.avr_pwm_freq(a, 3), 5000, 'PB3 frequency');
    near(e.avr_pwm_duty(a, 3), 0.75, 'PB3 duty');
  });
  // Without DDB0 the inverted OC1A does not reach PB0.
  await withTiny85([...setIo(T85.OCR1C, 99), ...setIo(T85.OCR1A, 25),
    ...setIo(T85.TCCR1, T1.PWM1A | T1.COM1A0 | 2), ...setIo(T85.DDRB, 0x02), LOOP], (e, a) => {
    runClocks(e, a, 600);
    assert.equal(e.avr_pwm_freq(a, 0), 0);
    assert.equal(e.avr_gpio_state(a, 0), 0);
  });
});

test('ATtiny85 Timer1 normal mode: COM1A = 01 toggles OC1A, the inverted OC1A is not connected', async () => {
  // Table 12-4 (p. 89): COM1A = 01 toggles OC1A on each compare match in normal mode; "OC1A [inverted]
  // is not connected in normal mode" (p. 89, checked on the page image). CTC1, OCR1C = 9, OCR1A = 4 on
  // CK: one match every 10 counts, so OC1A toggles at 1 MHz / (2 x 10) = 50 kHz.
  await withTiny85([...setIo(T85.OCR1C, 9), ...setIo(T85.OCR1A, 4), ...setIo(T85.TCCR1, T1.CTC1 | T1.COM1A0 | 1),
    ...setIo(T85.DDRB, 0x03), LOOP], (e, a) => {
    runClocks(e, a, 100);
    near(e.avr_pwm_freq(a, 1), 50000, 'PB1 frequency');
    near(e.avr_pwm_duty(a, 1), 0.5, 'PB1 duty');
    assert.equal(e.avr_pwm_freq(a, 0), 0);
    assert.equal(e.avr_gpio_state(a, 0), 1); // PB0 stays a port output, PORTB0 = 0.
  });
});

test('ATtiny85 FOC1A and FOC1B force the compare action in normal mode only, without flags', async () => {
  // FOC1x changes OC1x by COM1x "as if a compare match had occurred, but no interrupt is generated",
  // reads zero, and is not in use when PWM1x is set (12.3.2, p. 90-91). COM1x = 11 sets the output
  // (Tables 12-4 and 12-6, p. 89-90). The timer is stopped (CS1 = 0000).
  const setup = [...setIo(T85.DDRB, 0x12), ...setIo(T85.GTCCR, T1.COM1B1 | T1.COM1B0)];
  await withTiny85([...setup, ...setIo(T85.TCCR1, T1.COM1A1 | T1.COM1A0),
    ...setIo(T85.GTCCR, T1.COM1B1 | T1.COM1B0 | T1.FOC1A), inp(20, T85.GTCCR), inp(21, T85.TIFR), LOOP], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_gpio_state(a, 1), 2);
    assert.equal(e.avr_gpio_state(a, 4), 1);
    assert.equal(e.avr_data_read(a, 20), T1.COM1B1 | T1.COM1B0);
    assert.equal(e.avr_data_read(a, 21), 0);
  });
  await withTiny85([...setup, ...setIo(T85.TCCR1, T1.COM1A1 | T1.COM1A0),
    ...setIo(T85.GTCCR, T1.COM1B1 | T1.COM1B0 | T1.FOC1B), LOOP], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_gpio_state(a, 1), 1);
    assert.equal(e.avr_gpio_state(a, 4), 2);
  });
  await withTiny85([...setup, ...setIo(T85.TCCR1, T1.PWM1A | T1.COM1A1 | T1.COM1A0),
    ...setIo(T85.GTCCR, T1.COM1B1 | T1.COM1B0 | T1.FOC1A), LOOP], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_gpio_state(a, 1), 1);
  });
});

test('ATtiny85 Timer1 PSR1 resets the prescaler and leaves TCNT1; TSM does not hold it', async () => {
  // PSR1 resets the Timer1 prescaler, TCNT1 is unaffected and the bit reads zero (12.3.2, p. 91).
  // CS1 = 1111 is CK/16384 (Table 12-5): the first count comes 16384 clocks after a prescaler reset.
  // The program resets it, starts the timer, waits about 12000 clocks and resets it again, which moves
  // the count from about 16400 to about 28400. TSM keeps only PSR0 asserted (11.9.1, p. 77): PSR1
  // still reads zero with TSM set.
  await withTiny85([...setIo(T85.TCNT1, 0x40), ...setIo(T85.GTCCR, T1.PSR1), ...setIo(T85.TCCR1, 0x0f),
    ldi(24, 3000 & 0xff), ldi(25, 3000 >> 8), sbiw24, brne(-2),
    ...setIo(T85.GTCCR, T1.TSM | T1.PSR1), inp(20, T85.GTCCR), ...setIo(T85.GTCCR, 0), LOOP], (e, a) => {
    runClocks(e, a, 20000);
    assert.equal(e.avr_data_read(a, 20), T1.TSM);
    assert.equal(e.avr_data_read(a, T85.TCNT1 + 0x20), 0x40);
    runClocks(e, a, 9000);
    assert.equal(e.avr_data_read(a, T85.TCNT1 + 0x20), 0x41);
  });
});

test('ATtiny85 PLLCSR: PLOCK with PLLE, PCKE with or after PLLE, LSM; DTPS1, DT1A and DT1B', async () => {
  // PCKE "can be set only if PLLE bit is set" and "only, if the PLL has been enabled earlier"; bits
  // 6:3 read zero (12.3.9, p. 94). The model also takes PCKE from the write that sets PLLE (the
  // one-line PCKE | PLLE of published sketches; facts 12.1), and refuses it while PLLE is zero both
  // in the register and in the written value. PLOCK comes with PLLE (spec decision 10). DTPS1 keeps
  // bits 1:0 (14.1.1, p. 106); DT1A and DT1B are 8-bit R/W (14.1.2-14.1.3, p. 107).
  const writes = [0xff, 0x00, T1.PCKE, T1.PCKE | T1.PLLE, 0x00, T1.PLLE, T1.PCKE | T1.PLLE,
    T1.LSM | T1.PCKE | T1.PLLE];
  await withTiny85([...writes.flatMap((value, i) => [...setIo(T85.PLLCSR, value), inp(1 + i, T85.PLLCSR)]),
    ...setIo(T85.DTPS1, 0xff), inp(10, T85.DTPS1), ...setIo(T85.DT1A, 0xa5), inp(11, T85.DT1A),
    ...setIo(T85.DT1B, 0x5a), inp(12, T85.DT1B), LOOP], (e, a) => {
    settle(e, a);
    assert.deepEqual(writes.map((_, i) => e.avr_data_read(a, 1 + i)),
      [0x87, 0x00, 0x00, 0x07, 0x00, 0x03, 0x07, 0x87]);
    assert.deepEqual([10, 11, 12].map((r) => e.avr_data_read(a, r)), [0x03, 0xa5, 0x5a]);
  });
});

test('ATtiny85 Timer1 counts the 64 MHz PCK with PCKE and 32 MHz with LSM, whatever CLKPR', async () => {
  // PCKE makes PCK, 64 MHz or 32 MHz with LSM, the Timer1 clock (12.1, p. 83; 12.3.9, p. 94). CS1 =
  // 0001 counts it undivided; two TCNT1 reads two CPU clocks apart differ by 2 us x PCK at the 1 MHz
  // CPU clock, 0.25 us x PCK with CLKPR dividing by 1 (8 MHz, Table 6-15, p. 33). fPWM = PCK /
  // (OCR1C + 1) = 250 kHz at OCR1C = 255 (Table 12-3, p. 88), half that with LSM, whatever CLKPR.
  // The last case writes PCKE | PLLE in one write, without PLLE first (facts 12.1).
  for (const [lsm, clkpr, delta, freq, single] of [[0, undefined, 128, 250000],
    [T1.LSM, undefined, 64, 125000], [0, 0, 16, 250000], [T1.LSM, 0, 8, 125000],
    [0, undefined, 128, 250000, true]]) {
    await withTiny85([
      ...(clkpr === undefined ? [] : [ldi(16, 0x80), ldi(17, clkpr), out(T85.CLKPR, 16), out(T85.CLKPR, 17)]),
      ...(single ? [] : setIo(T85.PLLCSR, lsm | T1.PLLE)), ...setIo(T85.PLLCSR, lsm | T1.PCKE | T1.PLLE),
      ...setIo(T85.OCR1A, 128), ...setIo(T85.TCCR1, 1), inp(1, T85.TCNT1), NOP, inp(2, T85.TCNT1),
      ...setIo(T85.TCCR1, T1.PWM1A | T1.COM1A1 | 1), ...setIo(T85.DDRB, 0x02), LOOP], (e, a) => {
      runClocks(e, a, 2000);
      const what = `LSM ${lsm >> 7}, CLKPR ${clkpr ?? 3}${single ? ', one write' : ''}`;
      assert.equal((e.avr_data_read(a, 2) - e.avr_data_read(a, 1)) & 0xff, delta, what);
      near(e.avr_pwm_freq(a, 1), freq, `${what}: frequency`);
      near(e.avr_pwm_duty(a, 1), 0.5, `${what}: duty`);
    });
  }
});

// The clock choice (spec decision 17): the low fuse ATTinyCore 1.5.2's "Burn Bootloader" writes for its
// clock menu (boards.txt:345-352, 377-380): 0x62 for 1 MHz (the factory value, Table 20-5, p. 149),
// 0xE2 for 8 MHz, 0xF1 for 16 MHz from the PLL. Fuse bits by Table 20-5: CKDIV8 bit 7, CKOUT 6,
// SUT1:0 5:4, CKSEL3:0 3:0, a programmed bit is zero.
test('ATtiny85 avr_set_fuse_low takes 0x62, 0xE2 and 0xF1 on the ATtiny85 before avr_load only', async () => {
  // Fuses are not programmed while the firmware runs: the export sets the low fuse of a chip whose
  // program is not loaded yet, and refuses other values, other chips and a loaded chip.
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  for (const device of [0, 1, 2, 3]) {
    const other = e.avr_new_device(device);
    const before = e.avr_fuse_low(other);
    assert.equal(e.avr_set_fuse_low(other, 0xe2), 0, `device ${device}`);
    assert.equal(e.avr_fuse_low(other), before, `device ${device}`);
    e.avr_delete(other);
  }
  const a = e.avr_new_device(4);
  const flash = new Uint8Array(8192).fill(255);
  flash.set([0xb8, 0x9a, 0xff, 0xcf]); // SBI DDRB,0; RJMP -1.
  const p = e.malloc(flash.length);
  try {
    for (const value of [0x00, 0x61, 0x72, 0xe1, 0xe3, 0xf0, 0xf2, 0xff, 0x162, 0x1e2])
      assert.equal(e.avr_set_fuse_low(a, value), 0, `0x${value.toString(16)}`);
    assert.equal(e.avr_fuse_low(a), 0x62);
    // Each accepted value takes effect at once, as the power-on that follows programming.
    for (const [value, hz] of [[0xf1, 16000000], [0xe2, 8000000], [0x62, 1000000]]) {
      assert.equal(e.avr_set_fuse_low(a, value), 1, `0x${value.toString(16)}`);
      assert.equal(e.avr_fuse_low(a), value);
      assert.equal(e.avr_clock_hz(a), hz, `0x${value.toString(16)}`);
    }
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    assert.equal(e.avr_set_fuse_low(a, 0xe2), 0);
    assert.equal(e.avr_fuse_low(a), 0x62);
    assert.equal(e.avr_clock_hz(a), 1000000);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny85 low fuse 0xE2: the 8 MHz RC oscillator, CKDIV8 unprogrammed, divider 1', async () => {
  // 0xE2 = 1110 0010: CKDIV8 = 1 (unprogrammed), CKOUT = 1, SUT = 10, CKSEL = 0010, the calibrated
  // internal RC oscillator, 8.0 MHz (Table 6-6, p. 27). Without CKDIV8 CLKPS resets to 0000, divider 1
  // (6.5.2, p. 32): 8 MHz. RFLB reads the low fuse at Z = 0 (19.6.1-19.6.2, p. 143-144); the PLL is
  // off (PLLCSR 0, 6.1.5, p. 24). SBI takes two CPU clocks (24, p. 202), two source cycles now.
  await withTiny85([
    ldi(31, 0), ldi(30, 0), ldi(16, 0x09), out(T85.SPMCSR, 16), lpm(17),
    inp(18, T85.CLKPR), inp(19, T85.PLLCSR), sbi(T85.DDRB, 0), sbi(T85.PORTB, 0), LOOP,
  ], (e, a) => {
    assert.equal(e.avr_fuse_low(a), 0xe2);
    assert.equal(e.avr_clock_divider(a), 1);
    assert.equal(e.avr_clock_hz(a), 8000000);
    e.avr_run(a, 1000); // Stops when PB0 becomes an output.
    assert.equal(e.avr_gpio_state(a, 0), 1);
    assert.equal(e.avr_run(a, 1000), 2);
    assert.equal(e.avr_gpio_state(a, 0), 2);
    assert.deepEqual([17, 18, 19].map((r) => e.avr_data_read(a, r)), [0xe2, 0, 0]);
  }, undefined, 0xe2);
});

test('ATtiny85 low fuse 0xF1: the CPU runs from the PLL at 16 MHz; PLLE reads one, LSM cannot be set, Timer1 still counts PCK', async () => {
  // 0xF1 = 1111 0001: CKDIV8 = 1, CKOUT = 1, SUT = 11, CKSEL = 0001, the high frequency PLL clock: the
  // 64 MHz PLL divided by four, 16 MHz (6.2.2, Table 6-4, p. 26); CLKPS resets to 0000 (6.5.2). With
  // the PLL as the system clock PLLE "is always 1" and LSM "can not be set" (12.3.9, p. 94; 6.1.5,
  // p. 24); PCKE sets without a PLLE write, the PLL having been enabled earlier, and PLOCK comes with
  // PLLE (spec decision 10). PCK stays 64 MHz (6.1.5): CS1 = 0001 on PCK counts 64 / 16 = 4 per CPU clock, so
  // two TCNT1 reads two clocks apart differ by 8, and fPWM = PCK / (OCR1C + 1) = 250 kHz at OCR1C =
  // 255 (12.2.2, p. 87; Table 12-3, p. 88).
  await withTiny85([
    inp(1, T85.PLLCSR), ...setIo(T85.PLLCSR, 0), inp(2, T85.PLLCSR),
    ...setIo(T85.PLLCSR, T1.PCKE), inp(3, T85.PLLCSR),
    ...setIo(T85.PLLCSR, T1.LSM | T1.PCKE | T1.PLLE), inp(4, T85.PLLCSR), inp(5, T85.CLKPR),
    ...setIo(T85.OCR1A, 128), ...setIo(T85.TCCR1, 1), inp(6, T85.TCNT1), NOP, inp(7, T85.TCNT1),
    ...setIo(T85.TCCR1, T1.PWM1A | T1.COM1A1 | 1), ...setIo(T85.DDRB, 0x02), LOOP,
  ], (e, a) => {
    assert.equal(e.avr_fuse_low(a), 0xf1);
    assert.equal(e.avr_clock_divider(a), 1);
    assert.equal(e.avr_clock_hz(a), 16000000);
    runClocks(e, a, 2000);
    assert.deepEqual([1, 2, 3, 4, 5].map((r) => e.avr_data_read(a, r)), [0x03, 0x03, 0x07, 0x07, 0]);
    assert.equal((e.avr_data_read(a, 7) - e.avr_data_read(a, 6)) & 0xff, 8);
    near(e.avr_pwm_freq(a, 1), 250000, 'PCK: frequency');
    near(e.avr_pwm_duty(a, 1), 0.5, 'PCK: duty');
  }, undefined, 0xf1);
  // Without PCKE Timer1 counts CK, the 16 MHz system clock: one count a clock, and fPWM = 16 MHz / 256
  // = 62.5 kHz (12.2.2, p. 87). avr_run counts cycles of the 16 MHz source: SBI is two of them.
  await withTiny85([
    ...setIo(T85.OCR1A, 128), ...setIo(T85.TCCR1, 1), inp(6, T85.TCNT1), NOP, inp(7, T85.TCNT1),
    ...setIo(T85.TCCR1, T1.PWM1A | T1.COM1A1 | 1), ...setIo(T85.DDRB, 0x02), sbi(T85.DDRB, 0), LOOP,
  ], (e, a) => {
    runClocks(e, a, 100);
    assert.equal((e.avr_data_read(a, 7) - e.avr_data_read(a, 6)) & 0xff, 2);
    near(e.avr_pwm_freq(a, 1), 62500, 'CK: frequency');
    near(e.avr_pwm_duty(a, 1), 0.5, 'CK: duty');
  }, undefined, 0xf1);
  await withTiny85([sbi(T85.DDRB, 0), sbi(T85.PORTB, 0), LOOP], (e, a) => {
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    assert.equal(e.avr_run(a, 1000), 2);
    assert.equal(e.avr_gpio_state(a, 0), 2);
  }, undefined, 0xf1);
});

test('ATtiny85 low fuse 0xF1: OSCCAL reads back but does not move the 16 MHz clock or PCK in the model', async () => {
  // On the chip the PLL locks to the RC oscillator, so OSCCAL shifts the system clock and PCK alike
  // (6.1.5, p. 24); the model keeps 16 MHz and 64 MHz exact whatever OSCCAL (facts 12.1, spec decision 26).
  // CAL7:0 read back as written (6.5.1, p. 31). CS1 = 0001 on PCK: 4 counts a CPU clock, 8 between
  // two reads two clocks apart, at OSCCAL 0xFF and 0x00 alike.
  await withTiny85([
    ...setIo(T85.PLLCSR, T1.PCKE), ...setIo(T85.TCCR1, 1),
    ...setIo(T85.OSCCAL, 0xff), inp(1, T85.OSCCAL), inp(6, T85.TCNT1), NOP, inp(7, T85.TCNT1),
    ...setIo(T85.OSCCAL, 0x00), inp(2, T85.OSCCAL), inp(8, T85.TCNT1), NOP, inp(9, T85.TCNT1), LOOP,
  ], (e, a) => {
    runClocks(e, a, 200);
    assert.equal(e.avr_clock_hz(a), 16000000);
    assert.deepEqual([1, 2].map((r) => e.avr_data_read(a, r)), [0xff, 0x00]);
    assert.equal((e.avr_data_read(a, 7) - e.avr_data_read(a, 6)) & 0xff, 8);
    assert.equal((e.avr_data_read(a, 9) - e.avr_data_read(a, 8)) & 0xff, 8);
  }, undefined, 0xf1);
});

test('ATtiny85 low fuse 0xF1: the watchdog keeps its 128 kHz time at the 16 MHz PLL clock', async () => {
  // 2586Q 8.4 (p. 42): the watchdog counts its own 128 kHz oscillator; WDP = 0 is 2K cycles, 16 ms
  // (Table 8-3, p. 46): 256000 cycles of the 16 MHz source, within one CPU clock.
  await withTiny85(wdtProgram(undefined, [0x40]), (e, a) => {
    const periods = togglePeriods(e, a, 2);
    assert.equal(periods.length, 2);
    for (const period of periods) assert.ok(Math.abs(period - 256000) <= 1, `${periods}`);
  }, undefined, 0xf1);
});

test('ATtiny85 Timer1 on PCK keeps the PCK rate when CLKPR changes while it runs', async () => {
  // PCK is 64 MHz whatever CLKPR divides the system clock by (6.1.5, p. 24; 12.3.9, p. 94); CS1 = 0011
  // counts PCK / 4 (Table 12-5, p. 89), PSR1 resets the prescaler first (12.3.2, p. 91). Reads two CPU
  // clocks apart before the change (IN, NOP, IN) differ by 2 x PCK per clock / 4, after it (four NOPs
  // later, out of the switching time) by the same at the new clock. Across the change (IN r2 ... IN r3)
  // four clocks run at the old rate - IN, LDI, LDI and the OUT that sets CLKPCE - and the clock of the
  // OUT that writes CLKPS lasts between the new and the old period. That range is derived from 6.3.1
  // (p. 30), not datasheet text: it only gives the switching time T1 + T2 to T1 + 2 x T2 for two
  // edges. The model counts that clock at the new rate (facts 12.1, the "two clock domains" row); its error
  // at such a switch can exceed one instruction.
  const cases = [
    // Factory 0x62: 8 MHz RC / 8 = 1 MHz, 64 PCK a clock; CLKPS = 0000: 8 MHz, 8 PCK a clock.
    { fuse: 0x62, clkps: 0, hz: 8000000, before: 64, after: 8 },
    // 0xF1: 16 MHz PLL clock / 1, 4 PCK a clock; CLKPS = 0011: 2 MHz, 32 PCK a clock.
    { fuse: 0xf1, clkps: 3, hz: 2000000, before: 4, after: 32 },
  ];
  for (const { fuse, clkps, hz, before, after } of cases) {
    await withTiny85([
      ...setIo(T85.PLLCSR, T1.PLLE), ...setIo(T85.PLLCSR, T1.PCKE | T1.PLLE),
      ...setIo(T85.GTCCR, T1.PSR1), ...setIo(T85.TCCR1, 3),
      inp(1, T85.TCNT1), NOP, inp(2, T85.TCNT1),
      ldi(16, 0x80), ldi(17, clkps), out(T85.CLKPR, 16), out(T85.CLKPR, 17),
      inp(3, T85.TCNT1), NOP, NOP, NOP, NOP, inp(4, T85.TCNT1), NOP, inp(5, T85.TCNT1), LOOP,
    ], (e, a) => {
      settle(e, a);
      const what = `fuse 0x${fuse.toString(16)}`;
      assert.equal(e.avr_clock_hz(a), hz, what);
      const [r1, r2, r3, r4, r5] = [1, 2, 3, 4, 5].map((r) => e.avr_data_read(a, r));
      assert.equal((r2 - r1) & 0xff, (2 * before) / 4, `${what}: before`);
      assert.equal((r5 - r4) & 0xff, (2 * after) / 4, `${what}: after`);
      const across = (r3 - r2) & 0xff;
      const low = (4 * before + Math.min(before, after)) / 4;
      const high = (4 * before + Math.max(before, after)) / 4;
      assert.ok(across >= low && across <= high, `${what}: across ${across}, datasheet ${low}...${high}`);
      assert.equal(across, (4 * before + after) / 4, `${what}: across (the model's reading)`);
    }, undefined, fuse);
  }
});

test('ATtiny85 dead time shortens each arm by DT1xH or DT1xL prescaled Timer1 clocks', async () => {
  // Figures 14-2 and 14-3 (p. 105-106): the dead time counter delays the rising edge of OC1x by DT1xH
  // and that of the inverted OC1x by DT1xL clocks of the dead time prescaler, which divides the
  // Timer1 clock (PCK or CK) by 1, 2, 4 or 8 (DTPS1, Table 14-1, p. 106). DT1A and DT1B: bits 7:4 for
  // OC1x, bits 3:0 for the inverted OC1x (14.1.2-14.1.3, p. 107). The duty of each arm is its high
  // time over the period (spec decision 9). OCR1C = 99, OCR1x = 50 (COM1x = 01, Table 12-1).
  const cases = [
    // CS1 = 0001 (CK), DTPS1 = 01 (2x), DT1A = 0x52: 50 - 10 and 50 - 4 of 100 clocks.
    { cs: 1, dtps: 1, dt: 0x52, b: false, f: 10000, duty: [0.40, 0.46] },
    // CS1 = 0010 (CK/2): a period is 200 CK, the dead time still counts CK: 100 - 10, 100 - 4.
    { cs: 2, dtps: 1, dt: 0x52, b: false, f: 5000, duty: [0.45, 0.48] },
    // Channel B, DTPS1 = 11 (8x), DT1B = 0x31: 50 - 24 and 50 - 8.
    { cs: 1, dtps: 3, dt: 0x31, b: true, f: 10000, duty: [0.26, 0.42] },
    // DT1AH = 15 x 8 = 120 clocks exceed the 50-clock pulse: OC1A never rises.
    { cs: 1, dtps: 3, dt: 0xf0, b: false, f: 10000, duty: [0, 0.5] },
  ];
  for (const { cs, dtps, dt, b, f, duty } of cases) {
    const setup = b
      ? [...setIo(T85.OCR1B, 50), ...setIo(T85.DT1B, dt), ...setIo(T85.GTCCR, T1.PWM1B | T1.COM1B0),
        ...setIo(T85.TCCR1, cs), ...setIo(T85.DDRB, 0x18)]
      : [...setIo(T85.OCR1A, 50), ...setIo(T85.DT1A, dt), ...setIo(T85.TCCR1, T1.PWM1A | T1.COM1A0 | cs),
        ...setIo(T85.DDRB, 0x03)];
    await withTiny85([...setIo(T85.OCR1C, 99), ...setIo(T85.DTPS1, dtps), ...setup, LOOP], (e, a) => {
      runClocks(e, a, 600);
      const [pin, inverted] = b ? [4, 3] : [1, 0];
      const what = `CS1 ${cs}, DTPS1 ${dtps}, DT 0x${dt.toString(16)}`;
      near(e.avr_pwm_freq(a, pin), f, `${what}: OC1x frequency`);
      near(e.avr_pwm_duty(a, pin), duty[0], `${what}: OC1x duty`);
      near(e.avr_pwm_freq(a, inverted), f, `${what}: inverted frequency`);
      near(e.avr_pwm_duty(a, inverted), duty[1], `${what}: inverted duty`);
    });
  }
});

test('ATtiny85 PRTIM1 stops Timer1, which then continues from where it stopped', async () => {
  // PRTIM1, PRR bit 3, shuts Timer1 down; "When the Timer/Counter1 is enabled, operation will continue
  // like before the shutdown" (7.5.2, p. 38). On CK two reads ten clocks apart under PRTIM1 agree; after
  // PRTIM1 is cleared the next read, two clocks later, is one or two counts on.
  await withTiny85([...setIo(T85.TCCR1, 1), ...setIo(T85.PRR, 0x08), inp(1, T85.TCNT1), ...Array(9).fill(NOP),
    inp(2, T85.TCNT1), ...setIo(T85.PRR, 0), inp(3, T85.TCNT1), LOOP], (e, a) => {
    settle(e, a);
    const [r1, r2, r3] = [1, 2, 3].map((r) => e.avr_data_read(a, r));
    assert.equal(r2, r1); // the freeze check is the datasheet-derived part (7.5.2)
    // The lower bound of 1 is the model counting the writing instruction's own cycle; silicon may read
    // 0 here because of the 1-2 clock synchronisation.
    assert.ok(r3 - r2 >= 1 && r3 - r2 <= 2, `${r1} ${r2} ${r3}`);
  });
});

test('ATtiny85 Timer1: a TCNT1 write equal to OCR1A gives no compare match', async () => {
  // "A software write that sets TCNT1 and OCR1A to the same value does not generate a compare match"
  // (12.3.4, p. 91). OCR1A = 5, TCNT1 = 5, then 20 clocks on CK in normal mode: the counter leaves 5
  // and does not come back to it before it wraps.
  await withTiny85([...setIo(T85.OCR1A, 5), ...setIo(T85.TCCR1, 1), ...setIo(T85.TCNT1, 5),
    ...Array(20).fill(NOP), inp(20, T85.TIFR), LOOP], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_data_read(a, 20) & T1.OCF1A, 0);
  });
});

test('ATtiny85 Timer1 PWM buffers OCR1A until TCNT1 reaches OCR1C', async () => {
  // In PWM mode a written OCR1A reads back at once and is latched when the counter reaches OCR1C
  // (12.2.2, p. 86-87); TOV1 marks that compare match in PWM mode (12.3.8, p. 93). The program waits
  // for the second TOV1, writes OCR1A = 75 and reads it back. CS1 = 0100 (CK/8) and OCR1C = 99 make an
  // 800-clock period: the new duty shows about 800 clocks after the write.
  await withTiny85([...setIo(T85.OCR1C, 99), ...setIo(T85.OCR1A, 25),
    ...setIo(T85.TCCR1, T1.PWM1A | T1.COM1A1 | 4), ...setIo(T85.DDRB, 0x02), ...waitTov1,
    ...setIo(T85.TIFR, T1.TOV1), ...waitTov1, ...setIo(T85.OCR1A, 75), inp(20, T85.OCR1A), LOOP],
  (e, a) => {
    runClocks(e, a, 2000);
    assert.equal(e.avr_data_read(a, 20), 75);
    near(e.avr_pwm_duty(a, 1), 0.25, 'before the latch');
    runClocks(e, a, 600);
    near(e.avr_pwm_duty(a, 1), 0.75, 'after the latch');
  });
});

test('ATtiny85 Timer1 runs in Idle and stops in ADC Noise Reduction and Power-down', async () => {
  // clkI/O and clkPCK run in Idle only (Table 7-1, p. 34). TIMER1_OVF (0x0004) on CK every 256 clocks
  // wakes Idle; in the other modes the timer stands and nothing wakes the chip. MCUCR: SE bit 5, SM1:0
  // bits 4:3 (Table 7-2, p. 38).
  for (const [sm, wakes] of [[0, true], [1, false], [2, false]]) {
    const words = place(
      [0, [rjmp(14)]],
      [4, [rjmp(40 - 4 - 1)]],
      [15, [...setIo(T85.TIMSK, T1.TOV1), ...setIo(T85.TCCR1, 1), ...setIo(T85.MCUCR, 0x20 | (sm << 3)), SEI,
        SLEEP, sbi(T85.DDRB, 0), LOOP]],
      [40, [inc(20), RETI]],
    );
    await withTiny85(words, (e, a) => {
      runClocks(e, a, 2000);
      assert.equal(e.avr_gpio_state(a, 0) === 1, wakes, `SM ${sm}`);
      assert.equal(e.avr_data_read(a, 20) > 0, wakes, `SM ${sm}`);
    });
  }
});

// ATtiny85 ADC and analog comparator (2586Q 16, 17). ADMUX (17.13.1, p. 134): REFS1 bit 7, REFS0
// bit 6, ADLAR bit 5, REFS2 bit 4, MUX3:0. ADCSRA (17.13.2, p. 136): ADEN bit 7, ADSC 6, ADATE 5, ADIF
// 4, ADIE 3, ADPS2:0 (Table 17-5: 010 divides by 4). ADCSRB (17.13.4, p. 137-138): BIN bit 7, ACME
// 6, IPR 5, ADTS2:0. ACSR (16.2.2, p. 120): ACD bit 7, ACBG 6, ACO 5, ACI 4, ACIE 3, ACIS1:0. The
// factory fuses run the CPU at 1 MHz. The board ABI numbers the analog inputs 0-3 ADC0-ADC3 (PB5,
// PB2, PB4, PB3), 4 AIN0 (PB0) and 5 AIN1 (PB1), in millivolts.
const AD = { ADEN: 0x80, ADSC: 0x40, ADATE: 0x20, ADIF: 0x10, ADIE: 0x08, DIV4: 0x02 };
const AC = { ACD: 0x80, ACBG: 0x40, ACO: 0x20, ACI: 0x10, ACIE: 0x08 };
const ioRead = (e, a, r) => e.avr_data_read(a, r + 0x20);
const cpuClock = (e, a) => e.avr_cycles(a) / e.avr_clock_divider(a);
// Runs `steps` instructions one at a time (a budget of one oscillator cycle is one step) and records
// the CPU clock and the listed I/O registers before the first and after each step. Row k holds the
// state at the clock instruction k starts at, when every instruction before it takes one clock.
const trace = (e, a, steps, regs) => {
  const row = () => ({ clock: cpuClock(e, a), ...Object.fromEntries(regs.map((r) => [r, ioRead(e, a, r)])) });
  const rows = [row()];
  for (let i = 0; i < steps; i++) {
    e.avr_run(a, 1);
    rows.push(row());
  }
  return rows;
};
// Clocks at which `bit` of register `reg` changes in a trace, with its new level.
const changes = (rows, reg, bit) => rows.flatMap((row, i) =>
  i > 0 && ((rows[i - 1][reg] ^ row[reg]) & bit) ? [{ clock: row.clock, high: (row[reg] & bit) !== 0 }] : []);
// The ADC prescaler counts from ADEN (17.5, p. 125); a single conversion starts at the next rising
// edge of the ADC clock after the ADSC write (p. 125). The edges here are CPU clock / 4.
const nextEdge = (origin, write) => origin + 4 * (Math.floor((write - origin) / 4) + 1);
// Reads ADCL, then ADCH, as the data register access order requires (17.13.3, p. 137).
const adcResult = (e, a) => {
  const low = ioRead(e, a, T85.ADCL);
  return low | (ioRead(e, a, T85.ADCH) << 8);
};
const waitAdsc = [sbic(T85.ADCSRA, 6), rjmp(-2)];

// The ATtiny13A has the same converter and comparator with a narrower selection (DS40002307A 13,
// 14): ADMUX is REFS0 (bit 6: 0 VCC, 1 the internal 1.1 V), ADLAR and MUX1:0 (14.12.1); ADCSRB is
// ACME and ADTS2:0 (14.12.4); the conversion timing is Table 14-1, the prescaler counts from ADEN
// (14.4), an auto trigger resets it (14.5), a result that completes between an ADCL and an ADCH
// read is lost (14.3); ACSR is 13.2.2, the ACME multiplexer Table 13-1, PRADC stops the comparator
// too (7.4.2). ADC is vector 9 and ANA_COMP vector 5 (9.1); INT0 is PB1. The datasheet has no
// 25-clock rule for a REFS0 change. The tests below run on both chips; the page numbers in their
// comments are those of 2586Q.
for (const chip of [TINY13A, TINY85]) {
  const { name, io, withAdc } = chip;

  test(`${name} ADC: the first conversion takes 25 ADC clocks, the next 13; ADSC, ADIF and the host request`, async () => {
    // Table 17-1 (p. 127): the first conversion after ADEN samples at 13.5 ADC clocks and ends at 25, a
    // normal one samples at 1.5 and ends at 13. At the end ADIF is set and ADSC cleared (p. 126); writing
    // one clears ADIF (p. 136). REFS2:0 = 111 and MUX = 0111 with BIN and IPR ask the host with
    // MUX | BIN << 4 | IPR << 5 = 55 and REFS2:0 = 7; the code 0x2a5 is right adjusted (17.13.3).
    const words = [
      ...setIo(io.ADMUX, chip.adcSelect.admux), ...setIo(io.ADCSRB, chip.adcSelect.adcsrb),
      ...setIo(io.ADCSRA, AD.ADEN | AD.DIV4), // OUT is instruction 5: ADEN
      ...setIo(io.ADCSRA, AD.ADEN | AD.ADSC | AD.DIV4), // instruction 7: first ADSC
      ...Array(110).fill(NOP),
      ...setIo(io.ADCSRA, AD.ADEN | AD.ADSC | AD.ADIF | AD.DIV4), // instruction 119: second ADSC
      ...Array(60).fill(NOP), LOOP,
    ];
    await withAdc(words, (e, a, requests) => {
      const rows = trace(e, a, 180, [io.ADCSRA]);
      rows.slice(0, 120).forEach((row, k) => assert.equal(row.clock - rows[0].clock, k));
      const [aden, s1, s2] = [rows[5].clock, rows[7].clock, rows[119].clock];
      const [start1, start2] = [nextEdge(aden, s1), nextEdge(aden, s2)];
      assert.deepEqual(changes(rows, io.ADCSRA, AD.ADSC), [
        { clock: s1 + 1, high: true }, { clock: start1 + 25 * 4, high: false },
        { clock: s2 + 1, high: true }, { clock: start2 + 13 * 4, high: false },
      ]);
      assert.deepEqual(changes(rows, io.ADCSRA, AD.ADIF), [
        { clock: start1 + 25 * 4, high: true }, { clock: s2 + 1, high: false },
        { clock: start2 + 13 * 4, high: true },
      ]);
      assert.deepEqual(requests, [
        { mux: chip.adcSelect.mux, refs: chip.adcSelect.refs, clock: start1 + 13.5 * 4 },
        { mux: chip.adcSelect.mux, refs: chip.adcSelect.refs, clock: start2 + 1.5 * 4 },
      ]);
      assert.equal(adcResult(e, a), 0x2a5);
    }, () => 0x2a5);
  });

  test(`${name} ADC: ADLAR acts at once, an ADCL read holds the data registers until ADCH`, async () => {
    // ADLAR changes the data registers at once, during a conversion or not (17.13.1, p. 134). After an
    // ADCL read the registers are not updated until ADCH is read; a conversion that ends meanwhile is
    // lost, and ADIF is still set (17.3, p. 124). Three conversions return 0x2b5, 0x123 and 0x3c7.
    const start = setIo(io.ADCSRA, AD.ADEN | AD.ADSC | AD.ADIF | AD.DIV4);
    const words = [
      ...start, ...waitAdsc, inp(2, io.ADCL), inp(3, io.ADCH),
      ...setIo(io.ADMUX, 0x20), inp(4, io.ADCL), inp(5, io.ADCH), ...setIo(io.ADMUX, 0),
      inp(6, io.ADCL), ...start, ...waitAdsc, inp(7, io.ADCSRA), inp(8, io.ADCH),
      inp(9, io.ADCL), inp(10, io.ADCH),
      ...start, ...waitAdsc, inp(11, io.ADCL), ...setIo(io.ADMUX, 0x20), inp(12, io.ADCH),
      inp(13, io.ADCL), inp(14, io.ADCH), LOOP,
    ];
    const codes = [0x2b5, 0x123, 0x3c7];
    await withAdc(words, (e, a, requests) => {
      settle(e, a);
      const r = (n) => e.avr_data_read(a, n);
      assert.equal(requests.length, 3);
      assert.deepEqual([r(2), r(3)], [0xb5, 0x02]);
      assert.deepEqual([r(4), r(5)], [0x40, 0xad]); // 0x2b5 left adjusted
      assert.equal(r(6), 0xb5);
      assert.equal(r(7) & AD.ADIF, AD.ADIF);
      assert.deepEqual([r(8), r(9), r(10)], [0x02, 0xb5, 0x02]); // 0x123 is lost
      assert.equal(r(11), 0xc7);
      assert.deepEqual([r(12), r(13), r(14)], [0xf1, 0xc0, 0xf1]); // 0x3c7 left adjusted while held
    }, () => codes.shift());
  });

  test(`${name} ADC free running: conversions follow each other at once, ADSC stays one`, async () => {
    // ADATE with ADTS = 000 (Table 17-6, p. 138): the first conversion is started by ADSC, the next one
    // starts immediately after each conversion completes, while ADSC remains high (p. 124, 127). ADEN
    // and ADSC in one write: the first conversion (25 clocks, sample at 13.5) starts at the first ADC
    // clock edge; the next ones sample 1.5 clocks after the previous end and take 13 (Table 17-1).
    const words = [...setIo(io.ADCSRA, AD.ADEN | AD.ADSC | AD.ADATE | AD.DIV4), ...Array(400).fill(NOP), LOOP];
    await withAdc(words, (e, a, requests) => {
      const rows = trace(e, a, 360, [io.ADCSRA]);
      const write = rows[1].clock;
      const start = nextEdge(write, write);
      const end1 = start + 25 * 4;
      assert.deepEqual(requests.slice(0, 5).map((q) => q.clock),
        [start + 13.5 * 4, ...[0, 1, 2, 3].map((n) => end1 + n * 13 * 4 + 1.5 * 4)]);
      rows.slice(2).forEach((row) => assert.equal(row[io.ADCSRA] & AD.ADSC, AD.ADSC, `clock ${row.clock}`));
      assert.deepEqual(changes(rows, io.ADCSRA, AD.ADIF), [{ clock: end1, high: true }]);
    });
  });

  test(`${name} ADC auto trigger: the Timer0 overflow edge starts a conversion; a flag left set starts no more`, async () => {
    // A rising edge of the selected flag resets the prescaler and starts a conversion; the sample is two
    // ADC clocks after the edge plus three CPU clocks of synchronization (17.5, p. 126), and it ends at
    // 13.5 ADC clocks (Table 17-1). A flag still set when the conversion completes starts no new one
    // (17.4, p. 124). A first single conversion takes the 25-clock start-up; ADTS = 100 selects TOV0
    // (Table 17-6). TOV0 is TIFR bit 1, Timer0 runs on clk/1 (TCCR0B = 1).
    const words = [
      ...setIo(io.ADCSRA, AD.ADEN | AD.ADSC | AD.DIV4), ...Array(110).fill(NOP),
      ...setIo(io.ADCSRB, 4), ...setIo(io.ADCSRA, AD.ADEN | AD.ADATE | AD.ADIF | AD.DIV4),
      ...setIo(io.TCCR0B, 1), ...Array(300).fill(NOP), rjmp(-301),
    ];
    await withAdc(words, (e, a, requests) => {
      const rows = trace(e, a, 1400, [io.ADCSRA, io.TIFR]);
      const [tov] = changes(rows, io.TIFR, 0x02);
      assert.ok(tov && tov.high);
      const edge = tov.clock;
      assert.equal(requests.length, 2);
      assert.equal(requests[1].clock, edge + 3 + 2 * 4);
      assert.deepEqual(changes(rows, io.ADCSRA, AD.ADSC).slice(2),
        [{ clock: edge, high: true }, { clock: edge + 3 + 13.5 * 4, high: false }]);
      assert.deepEqual(changes(rows, io.ADCSRA, AD.ADIF).slice(2), [{ clock: edge + 3 + 13.5 * 4, high: true }]);
      // Three more overflows, TOV0 never cleared.
      assert.ok(rows.at(-1).clock - edge > 3 * 256);
    });
  });

  test(`${name} ADC auto trigger from each source of Table 17-6`, async () => {
    // ADTS 001 analog comparator (ACI), 010 INT0 (INTF0), 011 Timer0 compare A (OCF0A), 100 Timer0
    // overflow (TOV0), 101 Timer0 compare B (OCF0B), 110 pin change (PCIF) (Table 17-6, p. 138). A
    // conversion is triggered by the rising edge of the selected interrupt flag; an edge while the flag
    // stays set does not exist, so a second event starts nothing (17.4, p. 124). INT0 any change: ISC01:00
    // = 01 (Table 9-2, p. 51), INT0 and PCIE enabled in GIMSK with I = 0 (9.3.2, p. 51). PCMSK bit 4
    // selects PB4 (9.3.4, p. 52). ACIS = 00 sets ACI on every output change (Table 16-2).
    const pin = (gpio, level) => (e, a) => e.avr_gpio_input(a, gpio, level);
    const ain0 = (mv) => (e, a) => e.avr_analog_input(a, 4, mv);
    const sources = [
      { adts: 1, name: 'analog comparator', setup: [],
        before: (e, a) => { e.avr_analog_input(a, 5, 1000); ain0(2000)(e, a); }, event: ain0(500), again: ain0(2000) },
      { adts: 2, name: 'INT0', setup: [...setIo(io.MCUCR, 0x01), ...setIo(io.GIMSK, 0x40)],
        before: pin(chip.int0Gpio, 0), event: pin(chip.int0Gpio, 1), again: pin(chip.int0Gpio, 0) },
      { adts: 3, name: 'Timer0 compare A', setup: [...setIo(io.OCR0A, 100), ...setIo(io.TCCR0B, 1)] },
      { adts: 4, name: 'Timer0 overflow', setup: setIo(io.TCCR0B, 1) },
      { adts: 5, name: 'Timer0 compare B', setup: [...setIo(io.OCR0B, 100), ...setIo(io.TCCR0B, 1)] },
      { adts: 6, name: 'pin change', setup: [...setIo(io.PCMSK, 0x10), ...setIo(io.GIMSK, 0x20)],
        before: pin(4, 0), event: pin(4, 1), again: pin(4, 0) },
    ];
    for (const source of sources) {
      const words = [...setIo(io.ADCSRB, source.adts), ...setIo(io.ADCSRA, AD.ADEN | AD.ADATE | AD.DIV4),
        ...source.setup, LOOP];
      await withAdc(words, (e, a, requests) => {
        source.before?.(e, a);
        runClocks(e, a, 50);
        assert.equal(requests.length, 0, `${source.name}: before the event`);
        source.event?.(e, a);
        runClocks(e, a, 600);
        assert.equal(requests.length, 1, `${source.name}: the event`);
        assert.equal(ioRead(e, a, io.ADCSRA) & (AD.ADSC | AD.ADIF), AD.ADIF, source.name);
        source.again?.(e, a);
        runClocks(e, a, 1200);
        assert.equal(requests.length, 1, `${source.name}: the flag stayed set`);
      });
    }
  });

  test(`${name} ADC auto trigger: switching to a set source is an edge, switching to free running is not`, async () => {
    // "switching from a trigger source that is cleared to a trigger source that is set, will generate a
    // positive edge on the trigger signal"; "Switching to Free Running mode (ADTS[2:0]=0) will not cause
    // a trigger event, even if the ADC Interrupt Flag is set" (17.13.4, p. 138). ACI stays clear (no
    // comparator input); the program waits for TOV0 (TIFR bit 1), selects it, waits for ADIF and selects
    // free running.
    const words = [
      ...setIo(io.ADCSRB, 1), ...setIo(io.ADCSRA, AD.ADEN | AD.ADATE | AD.DIV4), ...setIo(io.TCCR0B, 1),
      inp(17, io.TIFR), sbrs(17, 1), rjmp(-3),
      ...setIo(io.ADCSRB, 4), sbis(io.ADCSRA, 4), rjmp(-2), ...setIo(io.ADCSRB, 0),
      ...Array(300).fill(NOP), LOOP,
    ];
    await withAdc(words, (e, a, requests) => {
      runClocks(e, a, 1000);
      assert.equal(requests.length, 1);
      assert.equal(ioRead(e, a, io.ADCSRB), 0);
      assert.equal(ioRead(e, a, io.ADCSRA) & (AD.ADSC | AD.ADIF), AD.ADIF);
    });
  });

  test(`${name} ADC: MUX and REFS written during a conversion act from the next one; a REFS change makes it 25 clocks on the ATtiny85`, async () => {
    // "If a different data channel is selected while a conversion is in progress, the ADC will finish
    // the current conversion before performing the channel change" (17.4, p. 124); REFS changed during
    // a conversion act after it, and "Whenever these bits are changed, the next conversion will take 25
    // ADC clock cycles" (17.13.1, p. 134). The selection follows ADMUX until the conversion starts at the
    // ADC clock edge after ADSC, so the program changes MUX two ADC clocks after the ADSC write, as
    // 17.6 (p. 128) advises.
    const start = setIo(io.ADCSRA, AD.ADEN | AD.ADSC | AD.ADIF | AD.DIV4);
    const words = [
      ...setIo(io.ADMUX, 0x01), ...start, ...Array(8).fill(NOP), ...setIo(io.ADMUX, 0x02), ...Array(102).fill(NOP),
      ...start, ...Array(60).fill(NOP), ...setIo(io.ADMUX, 0x42), ...start, ...Array(110).fill(NOP),
      ...start, ...Array(60).fill(NOP), LOOP,
    ];
    await withAdc(words, (e, a, requests) => {
      const rows = trace(e, a, 470, [io.ADCSRA]);
      const adsc = changes(rows, io.ADCSRA, AD.ADSC);
      assert.equal(adsc.length, 8);
      const aden = adsc[0].clock - 1; // ADEN and the first ADSC in one write
      const lengths = [0, 2, 4, 6].map((i) => adsc[i + 1].clock - nextEdge(aden, adsc[i].clock - 1));
      assert.deepEqual(lengths, [25 * 4, 13 * 4, (chip.refs25 ? 25 : 13) * 4, 13 * 4]);
      assert.deepEqual(requests.map((q) => [q.mux, q.refs]), [[1, 0], [2, 0], [2, 1], [2, 1]]);
    });
  });

  test(`${name} ADC Noise Reduction starts a conversion whose interrupt wakes the CPU`, async () => {
    // Entering ADC Noise Reduction with the ADC enabled starts a conversion (7.1.2, p. 35; 17.7, p. 128);
    // ADC conversion complete wakes the chip (Table 7-1, p. 34) through vector 0x0008 (Table 9-1, p. 48),
    // whose entry clears ADIF (17.13.2, p. 136). MCUCR: SE bit 5, SM = 01 (Table 7-2, p. 38).
    const words = place(
      [0, [rjmp(14)]],
      [chip.adcVect, [rjmp(40 - chip.adcVect - 1)]],
      [15, [...setIo(io.ADCSRA, AD.ADEN | AD.ADIE | AD.DIV4), ...setIo(io.MCUCR, 0x28), SEI, SLEEP,
        sbi(io.DDRB, 0), LOOP]],
      [40, [inp(20, io.ADCL), inp(21, io.ADCH), inc(22), inp(23, io.ADCSRA), RETI]],
    );
    await withAdc(words, (e, a, requests) => {
      runClocks(e, a, 400);
      assert.deepEqual(requests.map((q) => [q.mux, q.refs]), [[0, 0]]);
      assert.equal(e.avr_gpio_state(a, 0), 1);
      const r = (n) => e.avr_data_read(a, n);
      assert.deepEqual([r(20), r(21), r(22), r(23) & AD.ADIF], [0x55, 0x01, 1, 0]);
    }, () => 0x155);
  });

  test(`${name} PRADC: the ADC and the comparator stop`, async () => {
    // PRADC shuts the ADC down; "the analogue comparator can not be used when this bit is high"
    // (7.5.2, p. 38). An ADSC write converts nothing; comparator input changes set no ACI.
    const words = [...setIo(io.PRR, 0x01), ...setIo(io.ADCSRA, AD.ADEN | AD.ADSC | AD.DIV4), LOOP];
    await withAdc(words, (e, a, requests) => {
      runClocks(e, a, 50);
      e.avr_analog_input(a, 5, 1000);
      for (const mv of [2000, 500, 2000, 500]) {
        e.avr_analog_input(a, 4, mv);
        runClocks(e, a, 100);
      }
      assert.equal(requests.length, 0);
      assert.equal(ioRead(e, a, io.ADCSRA) & AD.ADIF, 0);
      assert.equal(ioRead(e, a, io.ACSR) & AC.ACI, 0);
    });
  });

  test(`${name} ADCSRB reserved bits and ACSR bit 2 read zero`, async () => {
    // ADCSRB bits 4:3 are reserved and always read zero (17.13.4, p. 138); so is ACSR bit 2 (16.2.2,
    // p. 120). The comparator inputs are unknown, so ACO is not written.
    await withAdc([...setIo(io.ADCSRB, 0xff), inp(1, io.ADCSRB), ...setIo(io.ACSR, 0x47),
      inp(2, io.ACSR), LOOP], (e, a) => {
      settle(e, a);
      assert.equal(e.avr_data_read(a, 1), chip.adcsrbBits);
      assert.equal(e.avr_data_read(a, 2) & ~AC.ACO, 0x43);
    });
  });

  // Sets the comparator inputs in millivolts, runs a few clocks and returns ACO.
  const acoOf = (e, a, inputs) => {
    for (const [channel, mv] of Object.entries(inputs)) e.avr_analog_input(a, Number(channel), mv);
    runClocks(e, a, 8);
    return ioRead(e, a, io.ACSR) & AC.ACO;
  };

  test(`${name} comparator: ACO compares AIN0, or the bandgap with ACBG, with AIN1`, async () => {
    // ACO is set when AIN0 is higher than AIN1 (16, p. 119); ACBG puts the bandgap on the positive input
    // (16.2.2, p. 120), VBG 1.1 V typical (Table 21-4, p. 165). After reset ACO follows the inputs and
    // ACI is zero (initial value, p. 120).
    await withAdc([LOOP], (e, a) => {
      assert.equal(acoOf(e, a, { 4: 2000, 5: 1000 }), AC.ACO);
      assert.equal(ioRead(e, a, io.ACSR) & AC.ACI, 0);
      assert.equal(acoOf(e, a, { 4: 999 }), 0);
      assert.equal(acoOf(e, a, { 4: 1001 }), AC.ACO);
      assert.equal(acoOf(e, a, { 4: 1000 }), 0); // equal is not higher
    });
    await withAdc([...setIo(io.ACSR, AC.ACBG), LOOP], (e, a) => {
      runClocks(e, a, 10);
      assert.equal(acoOf(e, a, { 4: 0, 5: 1099 }), AC.ACO);
      assert.equal(acoOf(e, a, { 4: 5000, 5: 1101 }), 0);
      assert.equal(acoOf(e, a, { 4: 5000, 5: 1100 }), 0);
    });
  });

  test(`${name} comparator: ACME with the ADC off takes the negative input from MUX1:0`, async () => {
    // ACME = 1 and ADEN = 0: MUX[1:0] select ADC0-ADC3 as the negative input; ACME = 0 or ADEN = 1 leave
    // AIN1 (16.1, Table 16-1, p. 119). AIN0 2000 mV; AIN1 0 mV would give ACO = 1.
    for (const mux of [0, 1, 2, 3]) {
      await withAdc([...setIo(io.ADCSRB, 0x40), ...setIo(io.ADMUX, mux), LOOP], (e, a) => {
        runClocks(e, a, 10);
        const others = (mv) => Object.fromEntries([0, 1, 2, 3].filter((c) => c !== mux).map((c) => [c, mv]));
        assert.equal(acoOf(e, a, { 4: 2000, 5: 0, ...others(0), [mux]: 3000 }), 0, `MUX ${mux}`);
        assert.equal(acoOf(e, a, { ...others(3000), [mux]: 1000 }), AC.ACO, `MUX ${mux}`);
      });
    }
    await withAdc([...setIo(io.ADCSRB, 0x40), ...setIo(io.ADMUX, 3), ...setIo(io.ADCSRA, AD.ADEN), LOOP],
      (e, a) => {
        runClocks(e, a, 10);
        assert.equal(acoOf(e, a, { 3: 3000, 4: 2000, 5: 1000 }), AC.ACO);
      });
  });

  test(`${name} comparator interrupt: ACIS toggle, falling and rising edges; the vector clears ACI`, async () => {
    // ACIS1:0 = 00 any output change, 10 falling, 11 rising (Table 16-2, p. 121); ANA_COMP is vector
    // 0x0007 (Table 9-1, p. 48), whose entry clears ACI (16.2.2, p. 120). Five rises and five falls.
    for (const [acis, count] of [[0, 10], [2, 5], [3, 5]]) {
      const words = place(
        [0, [rjmp(14)]],
        [chip.acVect, [rjmp(40 - chip.acVect - 1)]],
        [15, [...setIo(io.ACSR, AC.ACIE | acis), SEI, LOOP]],
        [40, [inc(20), RETI]],
      );
      await withAdc(words, (e, a) => {
        e.avr_analog_input(a, 5, 1000);
        e.avr_analog_input(a, 4, 500);
        runClocks(e, a, 50);
        for (let i = 0; i < 5; i++) {
          for (const mv of [2000, 500]) {
            e.avr_analog_input(a, 4, mv);
            runClocks(e, a, 50);
          }
        }
        assert.equal(e.avr_data_read(a, 20), count, `ACIS ${acis}`);
        assert.equal(ioRead(e, a, io.ACSR) & AC.ACI, 0);
      });
    }
    // Without ACIE the flag stays until a one is written to it (p. 120).
    await withAdc([sbis(io.ACSR, 4), rjmp(-2), inp(21, io.ACSR), ...setIo(io.ACSR, AC.ACI),
      inp(22, io.ACSR), LOOP], (e, a) => {
      e.avr_analog_input(a, 5, 1000);
      e.avr_analog_input(a, 4, 500);
      runClocks(e, a, 50);
      e.avr_analog_input(a, 4, 2000);
      runClocks(e, a, 50);
      assert.equal(e.avr_data_read(a, 21) & AC.ACI, AC.ACI);
      assert.equal(e.avr_data_read(a, 22) & AC.ACI, 0);
    });
  });

  test(`${name} comparator: ACD switches it off; it wakes the CPU from Idle only`, async () => {
    // ACD = 1 switches the comparator off (16.2.2, p. 120): input changes set no ACI.
    await withAdc([...setIo(io.ACSR, AC.ACD), LOOP], (e, a) => {
      runClocks(e, a, 10);
      e.avr_analog_input(a, 5, 1000);
      for (const mv of [2000, 500, 2000, 500]) {
        e.avr_analog_input(a, 4, mv);
        runClocks(e, a, 50);
      }
      assert.equal(ioRead(e, a, io.ACSR) & AC.ACI, 0);
    });
    // The comparator is one of the "other I/O" sources that wake Idle only (Table 7-1, p. 34).
    for (const [sm, wakes] of [[0, true], [1, false], [2, false]]) {
      const words = place(
        [0, [rjmp(14)]],
        [chip.acVect, [rjmp(40 - chip.acVect - 1)]],
        [15, [...setIo(io.ACSR, AC.ACIE), ...setIo(io.MCUCR, 0x20 | (sm << 3)), SEI, SLEEP, sbi(io.DDRB, 0), LOOP]],
        [40, [inc(20), RETI]],
      );
      await withAdc(words, (e, a) => {
        e.avr_analog_input(a, 5, 1000);
        e.avr_analog_input(a, 4, 500);
        runClocks(e, a, 50);
        assert.equal(e.avr_gpio_state(a, 0), 0, `SM ${sm}: asleep`);
        e.avr_analog_input(a, 4, 2000);
        runClocks(e, a, 200);
        assert.equal(e.avr_gpio_state(a, 0) === 1, wakes, `SM ${sm}`);
        assert.equal(e.avr_data_read(a, 20) > 0, wakes, `SM ${sm}`);
      });
    }
  });

  // SBI and CBI on ACSR (I/O 0x08). "the CBI and SBI instructions will only operate on the specified
  // bit, and can therefore be used on registers containing such Status Flags" (5.4, p. 20; register
  // summary note 3, p. 201); the ACI description has no read-modify-write caveat (16.2.2, p. 120),
  // unlike ADIF (17.13.2, p. 136). AIN1 1000 mV; AIN0 going from 500 to 2000 mV is a rising output
  // edge, which sets ACI with ACIS = 00 (any change) and 11 (rising) (Table 16-2, p. 121).
  const raiseAco = (e, a) => {
    e.avr_analog_input(a, 5, 1000);
    e.avr_analog_input(a, 4, 500);
    runClocks(e, a, 50);
    e.avr_analog_input(a, 4, 2000);
  };

  test(`${name} SBI ACSR,ACIE with a pending ACI: the interrupt follows SEI`, async () => {
    // ACI is set while ACIE = 0; the program waits for it, sets ACIE with SBI and enables interrupts.
    // ACI must survive the SBI, so vector 0x0007 runs once and its entry clears ACI.
    const words = place(
      [0, [rjmp(14)]],
      [chip.acVect, [rjmp(40 - chip.acVect - 1)]],
      [15, [sbis(io.ACSR, 4), rjmp(-2), sbi(io.ACSR, 3), SEI, NOP, NOP, LOOP]],
      [40, [inc(20), RETI]],
    );
    await withAdc(words, (e, a) => {
      raiseAco(e, a);
      runClocks(e, a, 100);
      assert.equal(e.avr_data_read(a, 20), 1);
      assert.equal(ioRead(e, a, io.ACSR) & (AC.ACI | AC.ACIE), AC.ACIE);
    });
  });

  test(`${name} CBI on another ACSR bit leaves a pending ACI set`, async () => {
    // ACIS = 11 (rising); after ACI is set CBI ACSR,0 selects 10 (falling) with ACIE = 0, as 16.2.2
    // (p. 121) asks for an ACIS change. ACI stays set, ACIS1 stays one.
    const words = [...setIo(io.ACSR, 0x03), sbis(io.ACSR, 4), rjmp(-2), cbi(io.ACSR, 0),
      inp(21, io.ACSR), LOOP];
    await withAdc(words, (e, a) => {
      raiseAco(e, a);
      settle(e, a);
      assert.equal(e.avr_data_read(a, 21) & ~AC.ACO, AC.ACI | 0x02);
    });
  });

  test(`${name} SBI ACSR,ACI clears ACI; CBI ACSR,ACI writes a zero to it, which has no effect`, async () => {
    // ACI "is cleared by writing a logic one to the flag" (16.2.2, p. 120).
    const words = [sbis(io.ACSR, 4), rjmp(-2), cbi(io.ACSR, 4), inp(22, io.ACSR), sbi(io.ACSR, 4),
      inp(23, io.ACSR), LOOP];
    await withAdc(words, (e, a) => {
      raiseAco(e, a);
      settle(e, a);
      assert.equal(e.avr_data_read(a, 22) & ~AC.ACO, AC.ACI);
      assert.equal(e.avr_data_read(a, 23) & ~AC.ACO, 0);
    });
  });
}

test('ATtiny13A ADC asks the host for every conversion, also with a known input voltage', async () => {
  // The code depends on the reference, and VCC (REFS0 = 0, DS40002307A 14.12.1) is the supply of the
  // board, which only the host knows: 550 mV is 512 against the internal 1.1 V, 341 at 3.3 V and 113
  // at 5 V (ADC = VIN x 1024 / VREF, 14.11). The core computes no code of its own.
  const words = [...setIo(T13.ADMUX, 0x40), ...setIo(T13.ADCSRA, AD.ADEN | AD.ADSC | AD.DIV4), LOOP];
  await withTiny13Adc(words, (e, a, requests) => {
    e.avr_analog_input(a, 0, 550);
    settle(e, a);
    assert.deepEqual(requests.map((q) => [q.mux, q.refs]), [[0, 1]]);
    assert.equal(adcResult(e, a), 341);
  }, () => 341);
});

for (const chip of [TINY13A, TINY85]) {
  test(`${chip.name} avr_reset_count counts the chip's resets, a watchdog reset among them`, async () => {
    // The host learns of a reset it did not ask for from the counter and lets go of what the
    // firmware had open on the pins. WDE with the shortest time-out, 16 ms (WDP = 0000); the
    // program never clears the watchdog, so 20 ms hold one watchdog reset. A reset the host asks
    // for (avr_reset) counts too.
    await chip.withAdc([...setIo(chip.io.WDTCR, 0x08), LOOP], (e, a) => {
      const loaded = e.avr_reset_count(a);
      for (let i = 0; i < 4; i++) e.avr_run(a, chip.oscillator * 0.005);
      assert.equal(e.avr_reset_count(a), loaded + 1);
      e.avr_reset(a, 0);
      assert.equal(e.avr_reset_count(a), loaded + 2);
    });
  });
}

// USI (2586Q 15, p. 108-118; facts section 8 and 12.1). USICR bits (15.5.4, p. 116), USISR bits
// (15.5.3, p. 115); USI_START is vector 0x000D and USI_OVF 0x000E (Table 9-1, p. 48); PRUSI is PRR
// bit 1 (7.5.2, p. 38). Pin states from avr_gpio_state: 0 released, 1 low, 2 high, 3 pull-up.
const USI = {
  SISIE: 0x80, OIE: 0x40, WM1: 0x20, WM0: 0x10, CS1: 0x08, CS0: 0x04, CLK: 0x02, TC: 0x01,
  SIF: 0x80, OIF: 0x40, PF: 0x20, DC: 0x10, PRUSI: 0x02,
};
const ori = (d, k) => 0x6000 | ((k & 0xf0) << 4) | ((d - 16) << 4) | (k & 0x0f);
const mov = (d, r) => 0x2c00 | ((r & 0x10) << 5) | (d << 4) | (r & 0x0f);
// One CPU clock per call: avr_run finishes the instruction it starts.
const step = (e, a) => e.avr_run(a, e.avr_clock_divider(a));
const stepUntil = (e, a, done, what, limit = 4000) => {
  for (let i = 0; i < limit; i++) {
    if (done()) return;
    step(e, a);
  }
  assert.fail(`not reached: ${what}`);
};
const bitsOf = (byte) => Array.from({ length: 8 }, (_, i) => (byte >> (7 - i)) & 1);
// USI_START at 0x000D and USI_OVF at 0x000E jump to handlers at words 200 and 220; main starts at 15.
const usiProgram = (main, start = [RETI], overflow = [RETI], extra = []) => place(
  [0, [rjmp(14)]],
  [13, [rjmp(200 - 13 - 1)]],
  [14, [rjmp(220 - 14 - 1)]],
  [15, main],
  [200, start],
  [220, overflow],
  ...extra,
);

// The chip is an SPI master that toggles USCK (PB2) with USITC. The host puts the bit of `rx` on DI
// (PB0) before each sampling edge (rising in mode 0, falling in mode 1) and records DO (PB1) at the
// sampling edges, where a slave reads it.
const clockoutUSI = (e, a, rx, mode1) => {
  const sampled = [];
  let toggles = 0;
  e.avr_gpio_input(a, 0, (rx >> 7) & 1);
  for (let edge = 1; edge <= 16; edge++) {
    const before = e.avr_gpio_state(a, 2);
    stepUntil(e, a, () => e.avr_gpio_state(a, 2) !== before, `USCK edge ${edge}`);
    toggles++;
    const rising = e.avr_gpio_state(a, 2) === 2;
    if (rising !== mode1) {
      sampled.push(e.avr_gpio_state(a, 1) === 2 ? 1 : 0);
      const next = Math.min(sampled.length, 7);
      e.avr_gpio_input(a, 0, (rx >> (7 - next)) & 1);
    }
  }
  return { sampled, toggles };
};

test('ATtiny85 USI three-wire, SPI.cpp clockoutUSI', async () => {
  // SPI.begin() (ATC SPI.cpp:262-267) with SPISettings() (SPI.h:406-415): USICR = USIWM0 | USICS1 |
  // USICLK, USCK (PB2) and DO (PB1) outputs, DI (PB0) input. clockoutUSI (SPI.cpp:396-403): tmp =
  // USICR | USITC; USISR = USIOIF; USIDR = data; 16 times USICR = tmp (the _delay_loop_1 between the
  // writes only stretches the time); return USIDR. Mode 0 (15.3.1, p. 110): DI is sampled at rising
  // USCK edges and DO changes at falling ones, so DO shows 0xA5 MSB first at the rising edges. USITC
  // toggles PORTB2 (p. 118). USICLK reads as zero (p. 118), so tmp and every USICR = tmp have
  // USICLK = 0: with USICS1 = 1 the counter counts the external USCK edges, both of them (Table 15-2),
  // here the 16 edges the toggles make on the output pin, not the strobes. It overflows after the
  // 16th: USIOIF (p. 116), and USIBR gets USIDR (p. 115). In three-wire mode every USCK edge sets
  // USISIF (p. 115).
  const words = [
    ...setIo(T85.USICR, USI.WM0 | USI.CS1 | USI.CLK), sbi(T85.DDRB, 2), sbi(T85.DDRB, 1), cbi(T85.DDRB, 0),
    inp(17, T85.USICR), ori(17, USI.TC), ...setIo(T85.USISR, USI.OIF), ...setIo(T85.USIDR, 0xa5),
    ...Array(16).fill(out(T85.USICR, 17)),
    inp(20, T85.USISR), inp(21, T85.USIDR), inp(22, T85.USIBR), LOOP,
  ];
  await withTiny85(words, (e, a) => {
    stepUntil(e, a, () => e.avr_gpio_state(a, 1) === 2, 'DO shows bit 7 of 0xA5');
    assert.equal(e.avr_gpio_state(a, 2), 1);
    const { sampled, toggles } = clockoutUSI(e, a, 0x3c, false);
    assert.deepEqual(sampled, bitsOf(0xa5));
    assert.equal(toggles, 16);
    settle(e, a);
    assert.equal(e.avr_gpio_state(a, 2), 1);
    assert.equal(e.avr_data_read(a, 20) & ~USI.DC, USI.SIF | USI.OIF);
    assert.equal(e.avr_data_read(a, 21), 0x3c);
    assert.equal(e.avr_data_read(a, 22), 0x3c);
  });
});

test('ATtiny85 USI three-wire, mode 1 (USICS0)', async () => {
  // SPI_MODE1 adds USICS0 (ATC SPI.h:413-414). Mode 1 uses the opposite edges (15.3.1, p. 110): DI
  // is sampled at falling USCK edges and DO changes at rising ones, so DO shows 0xA5 MSB first at the
  // falling edges. The 16 USCK edges of the USITC toggles overflow the counter, which counts both
  // external edges (USICLK reads as zero, so tmp leaves it 0: Table 15-2, p. 118); USIOIE requests
  // USI_OVF, vector 0x000E, whose handler counts in r23 and clears USIOIF by writing one (the vector
  // does not, p. 116).
  const words = usiProgram([
    ...setIo(T85.USICR, USI.OIE | USI.WM0 | USI.CS1 | USI.CS0 | USI.CLK),
    sbi(T85.DDRB, 2), sbi(T85.DDRB, 1), cbi(T85.DDRB, 0), SEI,
    inp(17, T85.USICR), ori(17, USI.TC), ...setIo(T85.USISR, USI.OIF), ...setIo(T85.USIDR, 0xa5),
    ...Array(16).fill(out(T85.USICR, 17)),
    inp(21, T85.USIDR), inp(22, T85.USIBR), LOOP,
  ], [RETI], [inc(23), ...setIo(T85.USISR, USI.OIF), RETI]);
  await withTiny85(words, (e, a) => {
    stepUntil(e, a, () => e.avr_gpio_state(a, 2) === 1 && ioRead(e, a, T85.USIDR) === 0xa5, 'USIDR loaded');
    const { sampled, toggles } = clockoutUSI(e, a, 0x3c, true);
    assert.deepEqual(sampled, bitsOf(0xa5));
    assert.equal(toggles, 16);
    settle(e, a);
    assert.equal(e.avr_data_read(a, 23), 1);
    assert.equal(e.avr_data_read(a, 21), 0x3c);
    assert.equal(e.avr_data_read(a, 22), 0x3c);
    assert.equal(ioRead(e, a, T85.USISR) & USI.OIF, 0);
  });
});

test('ATtiny85 USI clock from Timer0 compare match', async () => {
  // USICS = 01 clocks USIDR and the counter from Timer0 Compare Match (Table 15-2, p. 118); the
  // channel is not named, so OCR0B = OCR0A (facts 12.1). CTC with OCR0A = 49 and CS0 = 001: a match
  // every 50 clocks (11.7.2). TIM0_COMPA (0x000A) counts matches in r21; USI_OVF (0x000E) copies the
  // count into r22 and counts overflows in r20: the counter overflows after 16 clocks. DI (PB0) is
  // high, so USIDR fills with ones and, with the internal clock's transparent latch (p. 115), DO (PB1)
  // goes high at the eighth clock.
  const words = usiProgram([
    sbi(T85.DDRB, 1), ...setIo(T85.OCR0A, 49), ...setIo(T85.OCR0B, 49), ...setIo(T85.TCCR0A, 0x02),
    ...setIo(T85.TIMSK, 0x10), ...setIo(T85.USICR, USI.OIE | USI.WM0 | USI.CS0), SEI,
    ...setIo(T85.TCCR0B, 0x01), LOOP,
  ], [RETI], [mov(22, 21), inc(20), ...setIo(T85.USISR, USI.OIF), RETI],
  [[10, [rjmp(240 - 10 - 1)]], [240, [inc(21), RETI]]]);
  await withTiny85(words, (e, a) => {
    e.avr_gpio_input(a, 0, 1);
    runClocks(e, a, 50 * 7);
    assert.equal(e.avr_gpio_state(a, 1), 1, 'DO low before the eighth clock');
    stepUntil(e, a, () => e.avr_data_read(a, 20) === 1, 'first USI overflow', 20000);
    assert.equal(e.avr_data_read(a, 22), 16);
    assert.equal(e.avr_gpio_state(a, 1), 2);
    assert.equal(ioRead(e, a, T85.USIDR), 0xff);
    stepUntil(e, a, () => e.avr_data_read(a, 20) === 2, 'second USI overflow', 20000);
    assert.equal(e.avr_data_read(a, 22), 32);
  });
});

test('ATtiny85 USI external clock, slave', async () => {
  // Three-wire slave (15.3.3, p. 111): USICR = USIOIE | USIWM0 | USICS1, USICLK = 0, so the counter
  // counts both USCK edges and USIDR shifts DI in at rising edges (Table 15-2, p. 118); DO (PB1)
  // shows USIDR bit 7 through the latch, open while USCK is low in mode 0 (p. 115). The host clocks
  // 16 edges: the counter steps by one per edge, overflows at the 16th and USI_OVF (0x000E) runs.
  const words = usiProgram([
    sbi(T85.DDRB, 1), ...setIo(T85.USIDR, 0xa5), ...setIo(T85.USICR, USI.OIE | USI.WM0 | USI.CS1), SEI, LOOP,
  ], [RETI], [inc(20), ...setIo(T85.USISR, USI.OIF), RETI]);
  await withTiny85(words, (e, a) => {
    e.avr_gpio_input(a, 2, 0);
    runClocks(e, a, 50);
    assert.equal(e.avr_gpio_state(a, 1), 2);
    const rx = 0x3c;
    const dout = [];
    for (let edge = 1; edge <= 16; edge++) {
      const rising = edge % 2 === 1;
      if (rising) e.avr_gpio_input(a, 0, (rx >> (7 - (edge - 1) / 2)) & 1);
      e.avr_gpio_input(a, 2, rising ? 1 : 0);
      runClocks(e, a, 30);
      if (rising) dout.push(e.avr_gpio_state(a, 1) === 2 ? 1 : 0);
      if (edge < 16) assert.equal(ioRead(e, a, T85.USISR) & 0x0f, edge, `edge ${edge}`);
    }
    assert.deepEqual(dout, bitsOf(0xa5));
    assert.equal(e.avr_data_read(a, 20), 1);
    assert.equal(ioRead(e, a, T85.USISR) & 0x0f, 0);
    assert.equal(ioRead(e, a, T85.USIDR), rx);
    assert.equal(ioRead(e, a, T85.USIBR), rx);
  });
});

// A two-wire bus with pull-ups: a line is high unless the chip pulls it low (state 1) or the other
// side does (`other[gpio]` false). In two-wire mode the chip only pulls low or releases (Table 15-1,
// p. 117; Table 10-5, p. 63: PUOV = 0, PVOV = 0), so state 2 or 3 is an error.
const twoWire = (e, a) => {
  const other = { 0: true, 2: true };
  const level = (gpio) => (other[gpio] && e.avr_gpio_state(a, gpio) !== 1 ? 1 : 0);
  const sync = () => {
    e.avr_gpio_input(a, 0, level(0));
    e.avr_gpio_input(a, 2, level(2));
  };
  const run = (clocks) => {
    for (let i = 0; i < clocks; i++) {
      sync();
      step(e, a);
    }
    sync();
  };
  return { other, level, run };
};

test('ATtiny85 USI two-wire, USI_TWI_Master sequence', async () => {
  // USI_TWI_Master_Initialise (ATC USI_TWI_Master.c:61-73), the START of USI_TWI_Start_Transceiver_
  // With_Data (:152-164), the byte write (:178-180) and USI_TWI_Master_Transfer(tempUSISR_8bit =
  // 0xF0) (:225-243); the DELAY_T2TWI and DELAY_T4TWI loops are left out. USICS1 | USICLK: USIDR
  // shifts at rising SCL edges, the counter counts USITC strobes (Table 15-2). SDA shows USIDR bit 7
  // (the latch, open while SCL is low), so the address byte 0x84 appears MSB first at the rising
  // edges; the own START detector sets USISIF (p. 115); the master reads back what is on the bus.
  const words = [
    sbi(T85.PORTB, 0), sbi(T85.PORTB, 2), sbi(T85.DDRB, 2), sbi(T85.DDRB, 0),
    ...setIo(T85.USIDR, 0xff), ...setIo(T85.USICR, USI.WM1 | USI.CS1 | USI.CLK), ...setIo(T85.USISR, 0xf0),
    sbi(T85.PORTB, 2), sbis(T85.PINB, 2), rjmp(-2),
    cbi(T85.PORTB, 0), cbi(T85.PORTB, 2), sbi(T85.PORTB, 0), inp(19, T85.USISR),
    cbi(T85.PORTB, 2), ...setIo(T85.USIDR, 0x84),
    ...setIo(T85.USISR, 0xf0), ldi(17, USI.WM1 | USI.CS1 | USI.CLK | USI.TC),
    out(T85.USICR, 17), sbis(T85.PINB, 2), rjmp(-2), out(T85.USICR, 17), inp(18, T85.USISR), sbrs(18, 6), rjmp(-7),
    inp(20, T85.USIDR), ...setIo(T85.USIDR, 0xff), sbi(T85.DDRB, 0), inp(21, T85.USISR), LOOP,
  ];
  await withTiny85(words, (e, a) => {
    const bus = twoWire(e, a);
    // "Verify that SCL becomes high" (:153): held low by the other side, the master issues no START.
    bus.other[2] = false;
    bus.run(300);
    assert.equal(ioRead(e, a, T85.USICR) & 0x30, USI.WM1);
    assert.equal(bus.level(0), 1, 'no START while SCL is held low');
    bus.other[2] = true;
    const trace = [];
    let releases = 0;
    let held = null;
    for (let i = 0; i < 3000; i++) {
      const scl = e.avr_gpio_state(a, 2);
      bus.run(1);
      trace.push([e.avr_gpio_state(a, 0), e.avr_gpio_state(a, 2), bus.level(0), bus.level(2)]);
      // "Wait for SCL to go high" (:234-235): the third SCL release of the transfer is held low by
      // the other side; the master waits with SCL released and its counter still.
      if (scl === 1 && e.avr_gpio_state(a, 2) === 0 && ++releases === 3) {
        bus.other[2] = false;
        const count = ioRead(e, a, T85.USISR) & 0x0f;
        for (let n = 0; n < 100; n++) {
          bus.run(1);
          assert.equal(e.avr_gpio_state(a, 2), 0, 'the master waits with SCL released');
        }
        held = [count, ioRead(e, a, T85.USISR) & 0x0f];
        bus.other[2] = true;
      }
    }
    assert.ok(trace.every(([sda, scl]) => sda <= 1 && scl <= 1), 'PB0 and PB2 only low or released');
    const events = [];
    for (let i = 1; i < trace.length; i++) {
      const [, , sda0, scl0] = trace[i - 1];
      const [, , sda1, scl1] = trace[i];
      if (scl0 && scl1 && sda0 && !sda1) events.push('S');
      if (!scl0 && scl1) events.push(sda1);
    }
    assert.deepEqual(events, ['S', ...bitsOf(0x84)]);
    assert.ok(held && held[0] === held[1], `counter during the stretch: ${held}`);
    assert.equal(e.avr_data_read(a, 19) & USI.SIF, USI.SIF);
    assert.equal(e.avr_data_read(a, 20), 0x84);
    assert.equal(e.avr_data_read(a, 21) & USI.OIF, USI.OIF);
    assert.equal(e.avr_gpio_state(a, 0), 0);
  });
});

// USI_TWI_Slave_Initialise (ATC USI_TWI_Slave.c:74-83): SCL and SDA PORT high, SCL output, SDA input,
// USICR = USISIE | USIWM1 | USICS1, USISR = 0xF0.
const slaveInit = () => [
  sbi(T85.PORTB, 2), sbi(T85.PORTB, 0), sbi(T85.DDRB, 2), cbi(T85.DDRB, 0),
  ...setIo(T85.USICR, USI.SISIE | USI.WM1 | USI.CS1), ...setIo(T85.USISR, 0xf0),
];

test('ATtiny85 USI start detector', async () => {
  // Figure 15-6 (p. 114): SDA falling while SCL is high sets USISIF; USISIE requests USI_START,
  // vector 0x000D. The SCL fall after it engages the hold: the slave pulls SCL low (DDB2 = 1, Table
  // 10-5) until a one is written to USISIF (p. 115-117). The handler waits for PB3 high, then sets
  // mode 11 with USIOIE and clears the flags, as the ATC START handler does (USI_TWI_Slave.c:192-199).
  // In mode 11 SCL is also held after the counter overflows, until USIOIF is cleared (Table 15-1); the
  // overflow handler waits for PB4 high and clears USIOIF. Released pins have no pull-up in two-wire
  // mode (Table 15-1; Table 10-5 PUOV = 0) although PORTB0 and PORTB2 are set.
  const words = usiProgram([...slaveInit(), SEI, LOOP],
    [inc(20), sbis(T85.PINB, 3), rjmp(-2), ...setIo(T85.USICR, USI.SISIE | USI.OIE | USI.WM1 | USI.WM0 | USI.CS1),
      ...setIo(T85.USISR, 0xf0), RETI],
    [inc(21), sbis(T85.PINB, 4), rjmp(-2), ...setIo(T85.USISR, 0x70), RETI]);
  await withTiny85(words, (e, a) => {
    e.avr_gpio_input(a, 3, 0);
    e.avr_gpio_input(a, 4, 0);
    const bus = twoWire(e, a);
    bus.run(50);
    assert.equal(e.avr_gpio_state(a, 0), 0);
    assert.equal(e.avr_gpio_state(a, 2), 0);
    bus.other[0] = false; // START
    bus.run(30);
    assert.equal(e.avr_data_read(a, 20), 1, 'USI_START entered');
    assert.equal(ioRead(e, a, T85.USISR) & USI.SIF, USI.SIF);
    assert.equal(e.avr_gpio_state(a, 2), 0, 'no hold before the SCL fall');
    bus.other[2] = false;
    bus.run(20);
    assert.equal(e.avr_gpio_state(a, 2), 1, 'SCL held after START');
    bus.other[2] = true;
    bus.run(50);
    assert.equal(e.avr_gpio_state(a, 2), 1);
    assert.equal(bus.level(2), 0);
    bus.other[2] = false;
    e.avr_gpio_input(a, 3, 1);
    bus.run(30);
    assert.equal(e.avr_gpio_state(a, 2), 0, 'released by writing USISIF');
    assert.equal(ioRead(e, a, T85.USISR) & USI.SIF, 0);
    // Address 0x84: USICNT counts 16 SCL edges; SDA changes while SCL is low.
    for (const bit of bitsOf(0x84)) {
      bus.other[0] = bit === 1;
      bus.run(10);
      bus.other[2] = true;
      bus.run(10);
      bus.other[2] = false;
      bus.run(10);
    }
    assert.equal(e.avr_data_read(a, 21), 1, 'USI_OVF entered');
    assert.equal(ioRead(e, a, T85.USIDR), 0x84);
    assert.equal(e.avr_gpio_state(a, 2), 1, 'SCL held after the overflow');
    bus.other[2] = true;
    bus.run(30);
    assert.equal(bus.level(2), 0);
    e.avr_gpio_input(a, 4, 1);
    bus.run(30);
    assert.equal(e.avr_gpio_state(a, 2), 0, 'released by writing USIOIF');
    assert.equal(bus.level(2), 1);
  });
  // The detector is asynchronous and wakes the chip from Power-down (15.3.5, p. 114; p. 116).
  const sleeper = usiProgram([...slaveInit(), ...setIo(T85.MCUCR, 0x30), SEI, SLEEP, sbi(T85.DDRB, 3), LOOP],
    [inc(20), ...setIo(T85.USISR, USI.SIF), RETI]);
  await withTiny85(sleeper, (e, a) => {
    const bus = twoWire(e, a);
    bus.run(100);
    assert.equal(e.avr_gpio_state(a, 3), 0, 'asleep');
    bus.other[0] = false;
    bus.run(100);
    assert.equal(e.avr_data_read(a, 20), 1);
    assert.equal(e.avr_gpio_state(a, 3), 1, 'woken by START');
  });
});

test('ATtiny85 USI stop flag', async () => {
  // USIPF is set when a stop condition, SDA rising while SCL is high, is detected in two-wire mode; it
  // is no interrupt flag and is cleared by writing one (p. 116). SDA rising while SCL is low is no
  // STOP. DDB2 = 0 keeps the start detector's hold off the pin (Table 10-5: DDOV = ... x DDB2). The
  // program clears USIPF when PB3 goes high.
  const words = [sbi(T85.PORTB, 0), ...setIo(T85.USICR, USI.WM1 | USI.CS1), ...setIo(T85.USISR, 0xf0),
    sbis(T85.PINB, 3), rjmp(-2), ...setIo(T85.USISR, USI.PF), inp(20, T85.USISR), LOOP];
  await withTiny85(words, (e, a) => {
    e.avr_gpio_input(a, 3, 0);
    const bus = twoWire(e, a);
    bus.run(30);
    bus.other[0] = false; // START
    bus.run(10);
    bus.other[2] = false;
    bus.run(10);
    bus.other[0] = true; // SDA rises while SCL is low
    bus.run(10);
    assert.equal(ioRead(e, a, T85.USISR) & USI.PF, 0);
    bus.other[0] = false;
    bus.run(10);
    bus.other[2] = true;
    bus.run(10);
    assert.equal(ioRead(e, a, T85.USISR) & USI.PF, 0);
    bus.other[0] = true; // STOP
    bus.run(10);
    assert.equal(ioRead(e, a, T85.USISR) & USI.PF, USI.PF);
    e.avr_gpio_input(a, 3, 1);
    bus.run(20);
    assert.equal(e.avr_data_read(a, 20) & USI.PF, 0);
  });
});

test('ATtiny85 USI data collision (USIDC)', async () => {
  // USIDC reads one when USIDR bit 7 differs from the SDA pin (p. 116). Two-wire mode, no clock
  // (USICS = 00, the latch is open): USIDR = 0x80 releases SDA; another device pulling SDA low gives
  // USIDC = 1. After PB3 goes high the program writes USIDR = 0x00 and pulls SDA low itself.
  const words = [sbi(T85.PORTB, 0), sbi(T85.DDRB, 0), ...setIo(T85.USICR, USI.WM1), ...setIo(T85.USIDR, 0x80),
    sbis(T85.PINB, 3), rjmp(-2), ...setIo(T85.USIDR, 0x00), LOOP];
  await withTiny85(words, (e, a) => {
    e.avr_gpio_input(a, 3, 0);
    const bus = twoWire(e, a);
    bus.run(30);
    assert.equal(e.avr_gpio_state(a, 0), 0);
    assert.equal(ioRead(e, a, T85.USISR) & USI.DC, 0);
    bus.other[0] = false;
    bus.run(10);
    assert.equal(ioRead(e, a, T85.USISR) & USI.DC, USI.DC);
    bus.other[0] = true;
    bus.run(10);
    assert.equal(ioRead(e, a, T85.USISR) & USI.DC, 0);
    e.avr_gpio_input(a, 3, 1);
    bus.run(20);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    assert.equal(ioRead(e, a, T85.USISR) & USI.DC, 0);
  });
});

test('ATtiny85 PRUSI stops the USI', async () => {
  // PRUSI shuts the USI down by stopping its clock (7.5.2, p. 38). Software strobe (USICS = 00):
  // USICLK shifts USIDR and steps the counter (Table 15-2); under PRUSI two strobes and a USITC change
  // nothing (facts 12.1). A stopped module's registers can not be read (7.3, p. 36), so they are read
  // once PRUSI is cleared, which puts the module in the same state as before the shutdown: the
  // counter still 14, USIDR 0x81, PORTB2 0. Then two strobes take the counter from 14 through 15 to 0
  // (USIOIF) and shift two ones from DI (PB0 high): 0x81 -> 0x03 -> 0x07.
  const words = [
    sbi(T85.DDRB, 2), ...setIo(T85.USICR, USI.WM0), ...setIo(T85.USIDR, 0x81), ...setIo(T85.USISR, 0x0e),
    ...setIo(T85.PRR, USI.PRUSI), ldi(17, USI.WM0 | USI.CLK), out(T85.USICR, 17), out(T85.USICR, 17),
    ...setIo(T85.USICR, USI.WM0 | USI.TC), ...setIo(T85.PRR, 0),
    inp(20, T85.USISR), inp(21, T85.USIDR), inp(22, T85.PORTB),
    out(T85.USICR, 17), out(T85.USICR, 17), inp(23, T85.USISR), inp(24, T85.USIDR), LOOP,
  ];
  await withTiny85(words, (e, a) => {
    e.avr_gpio_input(a, 0, 1);
    settle(e, a);
    assert.equal(e.avr_data_read(a, 20) & (USI.OIF | 0x0f), 0x0e);
    assert.equal(e.avr_data_read(a, 21), 0x81);
    assert.equal(e.avr_data_read(a, 22) & 0x04, 0);
    assert.equal(e.avr_data_read(a, 23) & (USI.OIF | 0x0f), USI.OIF);
    assert.equal(e.avr_data_read(a, 24), 0x07);
  });
});

test('ATtiny85 SBI and CBI on USICR and USISR write only the addressed bit', async () => {
  // Register summary note 3 (p. 201): CBI and SBI operate on the specified bit only. USICR = USIWM0 |
  // USICS1 | USICLK: USICLK, which reads zero, selects USITC as the counter clock (p. 118), so SBI
  // USICR,0 (USITC, as ATC clockoutUSI4 does, SPI.cpp:376) steps the counter from 15 to 0: USIOIF.
  // USCK (PB2) is an input held low, so the toggled PORTB2 makes no edge. The host then raises PB2:
  // a USCK edge sets USISIF (three-wire mode, p. 115). SBI USISR,6 clears USIOIF and leaves USISIF;
  // CBI USISR,7 writes nothing; SBI USISR,0 sets counter bit 0; SBI USISR,7 clears USISIF.
  const words = [
    ...setIo(T85.USICR, USI.WM0 | USI.CS1 | USI.CLK), ...setIo(T85.USISR, 0x0f), sbi(T85.USICR, 0),
    inp(19, T85.USISR), sbis(T85.PINB, 2), rjmp(-2),
    sbi(T85.USISR, 6), inp(20, T85.USISR), cbi(T85.USISR, 7), inp(21, T85.USISR),
    sbi(T85.USISR, 0), inp(22, T85.USISR), sbi(T85.USISR, 7), inp(23, T85.USISR), LOOP,
  ];
  await withTiny85(words, (e, a) => {
    e.avr_gpio_input(a, 2, 0);
    runClocks(e, a, 30);
    e.avr_gpio_input(a, 2, 1);
    settle(e, a);
    const masked = (r) => e.avr_data_read(a, r) & ~USI.DC;
    assert.equal(masked(19), USI.OIF);
    assert.equal(masked(20), USI.SIF);
    assert.equal(masked(21), USI.SIF);
    assert.equal(masked(22), USI.SIF | 1);
    assert.equal(masked(23), 1);
  });
});

// avr_startup_delay: "after all reset sources have gone inactive, a delay counter is invoked,
// stretching the internal reset" (DS40002061B 11.1), and the clock source needs its own start-up time
// on top. Cycles of the undivided clock for the fuses the boards ship with.
const STARTUP_CHIPS = [
  // Low fuse 0xFF: the crystal, CKSEL0 = 1, SUT = 11. 16K CK, 14CK + 65 ms (7766J Table 6-4,
  // DS40002061B Table 9-4, 2549Q Table 10-4).
  { name: 'ATmega32U4', device: 0, flash: 32768, gpio: 13, ddr: 0x07, bit: 7, mhz: 16, wdt: 0x60,
    powerOn: 14 + 16384 + 65 * 16000 },
  { name: 'ATmega328P', device: 1, flash: 32768, gpio: 13, ddr: 0x04, bit: 5, mhz: 16, wdt: 0x60,
    powerOn: 14 + 16384 + 65 * 16000 },
  { name: 'ATmega2560', device: 2, flash: 262144, gpio: 11, ddr: 0x04, bit: 5, mhz: 16, wdt: 0x60,
    powerOn: 14 + 16384 + 65 * 16000 },
  // Low fuse 0x2A: the 9.6 MHz RC oscillator, SUT = 10. 14CK + 64 ms (DS40002307A Table 6-5).
  { name: 'ATtiny13A', device: 3, flash: 1024, gpio: 0, ddr: 0x17, bit: 0, mhz: 9.6, wdt: 0x41,
    powerOn: 14 + 64 * 9600 },
  // Low fuses 0x62 and 0xE2: the 8 MHz RC oscillator, SUT = 10. 14CK + 64 ms (2586Q Table 6-7).
  { name: 'ATtiny85 at 1 MHz', device: 4, flash: 8192, gpio: 0, ddr: 0x17, bit: 0, mhz: 8, wdt: 0x41,
    fuse: 0x62, powerOn: 14 + 64 * 8000 },
  { name: 'ATtiny85 at 8 MHz', device: 4, flash: 8192, gpio: 0, ddr: 0x17, bit: 0, mhz: 8, wdt: 0x41,
    fuse: 0xe2, powerOn: 14 + 64 * 8000 },
  // Low fuse 0xF1: the PLL, SUT = 11. 14CK + 16K CK + 64 ms, and 4 ms more from a power-on reset
  // (2586Q Table 6-5).
  { name: 'ATtiny85 at 16 MHz', device: 4, flash: 8192, gpio: 0, ddr: 0x17, bit: 0, mhz: 16, wdt: 0x41,
    fuse: 0xf1, powerOn: 14 + 16384 + 68 * 16000, warm: 14 + 16384 + 64 * 16000 },
];

/** Runs `check` on a chip that waits its start-up time and then executes `words`. */
async function withStartup(chip, words, check) {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(chip.device);
  if (chip.fuse !== undefined) e.avr_set_fuse_low(a, chip.fuse);
  const flash = new Uint8Array(chip.flash).fill(255);
  words.forEach((word, index) => {
    flash[index * 2] = word & 0xff;
    flash[index * 2 + 1] = word >> 8;
  });
  const p = e.malloc(flash.length);
  try {
    e.avr_startup_delay(a, 1);
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    check(e, a);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
}

/** Runs up to `cycles` of the undivided clock, over the returns of avr_run at pin changes. */
function runUpTo(e, a, cycles) {
  while (e.avr_cycles(a) < cycles) assert.ok(e.avr_run(a, cycles - e.avr_cycles(a)) > 0);
}

for (const chip of STARTUP_CHIPS) {
  const ddrOn = 0x9a00 | (chip.ddr << 3) | chip.bit; // SBI DDRx,bit: the pin is driven low.
  test(`${chip.name}: the program starts after the start-up time of a power-on and of an external reset`, async () => {
    await withStartup(chip, [ddrOn, 0xcfff], (e, a) => {
      assert.equal(e.avr_in_startup(a), 1);
      assert.equal(e.avr_run(a, 1000), 1000);
      runUpTo(e, a, chip.powerOn - 1);
      assert.equal(e.avr_in_startup(a), 1);
      assert.equal(e.avr_instructions(a), 0);
      assert.equal(e.avr_gpio_state(a, chip.gpio), 0);
      runUpTo(e, a, chip.powerOn + 16);
      assert.equal(e.avr_in_startup(a), 0);
      assert.equal(e.avr_gpio_state(a, chip.gpio), 1);

      const at = e.avr_cycles(a);
      const done = e.avr_instructions(a);
      e.avr_reset(a, 0);
      assert.equal(e.avr_in_startup(a), 1);
      assert.equal(e.avr_gpio_state(a, chip.gpio), 0);
      runUpTo(e, a, at + (chip.warm ?? chip.powerOn) - 1);
      assert.equal(e.avr_instructions(a), done);
      assert.equal(e.avr_gpio_state(a, chip.gpio), 0);
      runUpTo(e, a, at + (chip.warm ?? chip.powerOn) + 16);
      assert.equal(e.avr_in_startup(a), 0);
      assert.equal(e.avr_gpio_state(a, chip.gpio), 1);
    });
  });

  test(`${chip.name}: a watchdog reset waits the start-up time as well`, async () => {
    // LDI r16, WDCE | WDE; STS or OUT; LDI r16, WDE (2K watchdog cycles, 16 ms); again; SBI DDRx.
    const store = chip.wdt === 0x60 ? [0x9300, 0x0060] : [0xbd01];
    const words = [0xe108, ...store, 0xe008, ...store, ddrOn, 0xcfff];
    await withStartup(chip, words, (e, a) => {
      runUpTo(e, a, chip.powerOn + 200);
      assert.equal(e.avr_gpio_state(a, chip.gpio), 1);
      while (e.avr_gpio_state(a, chip.gpio) === 1) assert.ok(e.avr_run(a, 64) > 0);
      const at = e.avr_cycles(a);
      const waited = at - chip.powerOn;
      assert.ok(Math.abs(waited - 16 * 1000 * chip.mhz) < 300, `the watchdog came after ${waited} cycles`);
      const done = e.avr_instructions(a);
      runUpTo(e, a, at + (chip.warm ?? chip.powerOn) - 64);
      assert.equal(e.avr_instructions(a), done);
      assert.equal(e.avr_gpio_state(a, chip.gpio), 0);
      runUpTo(e, a, at + (chip.warm ?? chip.powerOn) + 200);
      assert.equal(e.avr_gpio_state(a, chip.gpio), 1);
    });
  });
}

for (const chip of STARTUP_CHIPS) {
  test(`${chip.name}: an EEPROM write a reset finds under way is over when the program starts again`, async () => {
    // "If a reset occurs while a write operation is in progress, the write operation will be completed
    // provided that the power supply voltage is sufficient" (DS40002061B 8.4.2): 3.4 ms at most.
    const [EECR, EEDR, EEARL] = chip.wdt === 0x60 ? [0x1f, 0x20, 0x21] : [0x1c, 0x1d, 0x1e];
    const words = [
      inp(18, EECR), ...setIo(EEARL, 5), ...setIo(EECR, 1), inp(19, EEDR), // r18: EEPE, r19: cell 5
      0x3337, 0xf031, // CPI r19, 0x37; BREQ over the write
      ...setIo(EEDR, 0x37), ...setIo(EECR, 4), ...setIo(EECR, 2), // EEMPE, then EEPE
      0x9a00 | (chip.ddr << 3) | chip.bit, 0xcfff,
    ];
    await withStartup(chip, words, (e, a) => {
      runUpTo(e, a, chip.powerOn + 400);
      assert.equal(e.avr_gpio_state(a, chip.gpio), 1);
      assert.equal(e.avr_data_read(a, 19), 0xff);
      e.avr_reset(a, 0);
      runUpTo(e, a, e.avr_cycles(a) + chip.powerOn + 400);
      assert.equal(e.avr_gpio_state(a, chip.gpio), 1);
      assert.equal(e.avr_data_read(a, 18) & 2, 0);
      assert.equal(e.avr_data_read(a, 19), 0x37);
    });
  });
}

test('ATtiny85: the start-up time runs from the release of RESET', async () => {
  const chip = STARTUP_CHIPS.find((c) => c.name === 'ATtiny85 at 8 MHz');
  await withStartup(chip, [0x9ab8, 0xcfff], (e, a) => {
    runUpTo(e, a, chip.powerOn + 16);
    e.avr_gpio_input(a, 5, 0);
    assert.equal(e.avr_run(a, 1000), 0); // Held in reset: no clock, the host's time runs on.
    e.avr_gpio_input(a, 5, 1);
    const at = e.avr_cycles(a);
    runUpTo(e, a, at + chip.powerOn - 1);
    assert.equal(e.avr_gpio_state(a, 0), 0);
    runUpTo(e, a, at + chip.powerOn + 16);
    assert.equal(e.avr_gpio_state(a, 0), 1);
  });
});

// avr_late_lines: a supply too low for the clock. The words of the flash and the bytes of the SRAM come
// on lines that have to be up by the end of the period; the ones that are late read 0. First those that
// were 0 in the word before (`rising`), at a still lower supply the others too (`kept`). The host gives
// both as the mean number of losses for one line and one read, by the CLKPS setting. Sources:
// packages/parts/src/boards/support/docs/avr-low-supply-facts.md of the Jumperly monorepo.
const ALWAYS = 1e9;
/** The low fuse of the ATtiny85 for 8 MHz: CLKPS is 0, one cycle of the source is one of the CPU. */
const RC_8_MHZ = 0xe2;
const lds = (d, address) => [0x9000 | (d << 4), address];
const sts = (address, r) => [0x9200 | (r << 4), address];
const setTo = (d, value) => [ldi(16, value), 0x2c00 | ((d & 0x10) << 4) | 0x0200 | ((d & 0x0f) << 4)]; // MOV d, r16
const ones = (word) => word.toString(2).replaceAll('0', '').length;
const [LD_X, POP, MARK] = [0x900c, 0x900f, sbi(T85.DDRB, 0)];

/**
 * Runs `clean` with no losses, which ends with `MARK`, and then the first instructions of `late` with the
 * rates given, `steps` of them.
 */
async function withLate(clean, late, { rising = ALWAYS, kept = 0, steps = 1 }, check) {
  await withTiny85([...clean, MARK, ...late], (e, a) => {
    e.avr_run(a, 1000); // Up to the change of the pin.
    assert.equal(e.avr_gpio_state(a, 0), 1);
    assert.equal(e.avr_late_lines(a, 0, rising, kept), 1);
    for (let i = 0; i < steps; i++) e.avr_run(a, 1);
    check(e, a);
  }, undefined, RC_8_MHZ);
}
const reg = (e, a, d) => e.avr_data_read(a, d);

test('late lines: a word loses the ones that were 0 in the word before', async () => {
  // Balasch et al., FDTC 2011, figure 10: after BREQ PC+2 that is not taken, SER R26 comes at 45 ns as
  // LDI R16, 0x09, which is 0xEFAF AND 0xF009.
  const [BREQ, SER_R26] = [0xf009, 0xefaf];
  const clean = [ldi(16, 0x55), ldi(26, 0x11)];
  await withTiny85([...clean, MARK, BREQ, SER_R26, sbi(T85.DDRB, 1), LOOP], (e, a) => {
    e.avr_run(a, 1000);
    e.avr_run(a, 1); // BREQ
    e.avr_late_lines(a, 0, ALWAYS, 0);
    e.avr_run(a, 1);
    assert.equal(reg(e, a, 16), 0x09);
    assert.equal(reg(e, a, 26), 0x11);
    assert.equal(e.avr_lines_lost(a), ones(SER_R26 & ~BREQ));
    assert.equal(e.avr_derailed(a), 1);
    // The supply is back: the next words are right again.
    e.avr_late_lines(a, 0, 0, 0);
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 1), 1);
    assert.equal(e.avr_derailed(a), 1);
  }, undefined, RC_8_MHZ);
});

test('late lines: with the lines that were up lost as well a word is 0, a NOP', async () => {
  const clean = [ldi(16, 0x55), ldi(26, 0x11)];
  await withLate(clean, [0xefaf, 0xefaf, 0xefaf, LOOP], { kept: ALWAYS, steps: 3 }, (e, a) => {
    assert.equal(reg(e, a, 16), 0x55);
    assert.equal(reg(e, a, 26), 0x11);
    assert.equal(e.avr_lines_lost(a), 3 * ones(0xefaf));
  });
});

test('late lines: the second word of an instruction goes by the first, a lost first word sets it free', async () => {
  // 0x9760, SBIW r28, 16, has every one of STS (0x9300) and of the address 0x0160: the opcode comes whole,
  // of the address only 0x0100, which the opcode has too.
  await withLate([ldi(16, 0xa5)], [0x9760, ...sts(0x0160, 16), LOOP], { rising: 0 }, (e, a) => {
    e.avr_late_lines(a, 0, ALWAYS, 0);
    e.avr_run(a, 1);
    assert.equal(e.avr_data_read(a, 0x0160), 0);
    assert.equal(e.avr_data_read(a, 0x0100), 0xa5);
  });
  // After a NOP nothing is left of the opcode, and its address runs as an instruction: 0x1100 is CPSE
  // r16, r0, all its ones being in 0x9300. The two are equal, so LDI r17 is passed over.
  await withLate(
    [ldi(16, 7), 0x2e00, ldi(17, 1)], [NOP, ...sts(0x1100, 16), ldi(17, 2), LOOP],
    { rising: 0 }, (e, a) => {
      e.avr_late_lines(a, 0, ALWAYS, 0);
      e.avr_run(a, 1);
      e.avr_late_lines(a, 0, 0, 0);
      e.avr_run(a, 1000);
      assert.equal(reg(e, a, 0), 7);
      assert.equal(reg(e, a, 17), 1);
    });
});

test('late lines: what SRAM gives loses its ones, registers and I/O do not', async () => {
  const store = [ldi(16, 0xa5), ...sts(0x0110, 16), ldi(27, 1), ldi(26, 0x10), ldi(29, 1), ldi(28, 0x0f)];
  const cases = [
    // The same instruction twice, the first with no losses: the second comes whole.
    ['LD', store, 0, [LD_X | (17 << 4), LD_X | (17 << 4)]],
    ['LDD', store, 0, [0x8009 | (17 << 4), 0x8009 | (17 << 4)]], // Y + 1
    // 0x9710 is SBIW r26, 0 and has every one of LDS r17; the address 0x0110 has none the opcode lacks.
    ['LDS', store, 0, [0x9710, ...lds(17, 0x0110)]],
    ['POP', [...store, ...sts(0x0111, 16), ldi(16, 1), out(T85.SPH, 16), ldi(16, 0x0f), out(T85.SPL, 16)],
      0, [POP | (17 << 4), POP | (17 << 4)]],
    ['LD of a register', [ldi(18, 0xa5), ldi(27, 0), ldi(26, 18)], 0xa5, [LD_X | (17 << 4), LD_X | (17 << 4)]],
    ['LD of an I/O register', [ldi(16, 0xa5), out(T85.GPIOR0, 16), ldi(27, 0), ldi(26, T85.GPIOR0 + 0x20)],
      0xa5, [LD_X | (17 << 4), LD_X | (17 << 4)]],
  ];
  for (const [name, clean, expected, late] of cases)
    await withLate(clean, [...late, LOOP], { rising: 0 }, (e, a) => {
      if (name !== 'LDS') assert.equal(reg(e, a, 17), 0xa5, `${name}, right`);
      e.avr_late_lines(a, 0, ALWAYS, 0);
      e.avr_run(a, 1);
      assert.equal(reg(e, a, 17), expected, name);
      assert.equal(e.avr_derailed(a), expected === 0 ? 1 : 0, name);
    });
});

test('late lines: a return address loses its ones on the way from the stack', async () => {
  // DEC r16 (0x950A) has every one of RET (0x9508). MARK is the word 2, the RCALL to the word 0x10 the
  // word 3, so the address on the stack is 4; without its one the chip goes back to 0.
  const words = place([0, [ldi(16, 9), ldi(17, 0), MARK, rcall(12), LOOP]], [0x10, [0x950a, RET]]);
  await withTiny85(words, (e, a) => {
    e.avr_run(a, 1000);
    e.avr_run(a, 1); // RCALL
    e.avr_run(a, 1); // DEC
    assert.equal(reg(e, a, 16), 8);
    e.avr_late_lines(a, 0, ALWAYS, 0);
    e.avr_run(a, 1); // RET
    assert.equal(e.avr_lines_lost(a), 1);
    e.avr_late_lines(a, 0, 0, 0);
    e.avr_run(a, 1);
    assert.equal(reg(e, a, 16), 9); // LDI r16, 9 at 0 again
  }, undefined, RC_8_MHZ);
});

test('late lines: a jump goes by the word after it, which was fetched and thrown away', async () => {
  // "While one instruction is being executed, the next instruction is pre-fetched" (2586Q 4.2). RJMP .-2
  // alone never sees another word of its own; the word behind it decides whether its lines go down.
  await withTiny85([ldi(17, 1), LOOP, 0xffff], (e, a) => {
    e.avr_run(a, 100);
    e.avr_late_lines(a, 0, ALWAYS, 0);
    e.avr_run(a, 100_000);
    assert.equal(e.avr_lines_lost(a), 0);
  }, undefined, RC_8_MHZ);
  await withTiny85([ldi(17, 1), LOOP, NOP, ldi(17, 2), ldi(17, 2), LOOP], (e, a) => {
    e.avr_run(a, 100);
    assert.equal(reg(e, a, 17), 1);
    e.avr_late_lines(a, 0, ALWAYS, 0);
    e.avr_run(a, 2); // The jump comes as a NOP.
    assert.equal(e.avr_lines_lost(a), ones(LOOP));
    e.avr_late_lines(a, 0, 0, 0);
    e.avr_run(a, 100);
    assert.equal(reg(e, a, 17), 2);
  }, undefined, RC_8_MHZ);
});

test('late lines: a derailed chip runs what is no instruction as a NOP, on through the empty flash', async () => {
  // Without a lost line such a word stops the core, as before, also where one might be lost and is not.
  const toggle = [sbi(T85.DDRB, 0), sbi(T85.PINB, 0)];
  for (const rising of [0, 1e-30])
    await withTiny85(toggle, (e, a) => {
      e.avr_late_lines(a, 0, rising, 0);
      for (let i = 0; i < 4; i++) e.avr_run(a, 100_000);
      assert.equal(e.avr_halted(a), 1);
      assert.equal(e.avr_derailed(a), 0);
    }, undefined, RC_8_MHZ);
  await withTiny85([...toggle, 0xefaf], (e, a) => {
    e.avr_run(a, 100);
    e.avr_run(a, 100);
    assert.equal(e.avr_gpio_state(a, 0), 2);
    e.avr_late_lines(a, 0, ALWAYS, 0);
    e.avr_run(a, 1);
    e.avr_late_lines(a, 0, 0, 0);
    assert.equal(e.avr_derailed(a), 1);
    // 4096 words of flash: two SBI of 2 clocks, SER and 4093 words of nothing, then the pin again.
    const turns = [];
    for (let i = 0; i < 4; i++) {
      e.avr_run(a, 100_000);
      turns.push(e.avr_cycles(a));
    }
    assert.deepEqual(turns.slice(1).map((t, i) => t - turns[i]), Array(3).fill(4096 + 2));
    assert.equal(e.avr_halted(a), 0);
  }, undefined, RC_8_MHZ);
});

test('late lines: every reset puts the program right, the supply coming back does not', async () => {
  const words = [sbi(T85.DDRB, 0), ldi(16, 0x08), out(T85.WDTCR, 16), LOOP, NOP];
  const derail = (e, a) => {
    e.avr_run(a, 100);
    e.avr_late_lines(a, 0, ALWAYS, 0);
    e.avr_run(a, 100);
    e.avr_late_lines(a, 0, 0, 0);
    e.avr_run(a, 100);
    assert.equal(e.avr_derailed(a), 1);
  };
  const cures = {
    'a power-on': (e, a) => e.avr_reset(a, 1),
    RESET: (e, a) => {
      e.avr_gpio_input(a, 5, 0);
      e.avr_gpio_input(a, 5, 1);
    },
    // WDE without WDIE, 16 ms (2586Q Table 8-3), 128000 cycles of the 8 MHz.
    'the watchdog': (e, a) => {
      for (let left = 200_000; left > 0 && e.avr_derailed(a); ) left -= e.avr_run(a, left);
      assert.equal(e.avr_data_read(a, T85.MCUSR + 0x20) & 0x08, 0x08);
    },
  };
  for (const [name, cure] of Object.entries(cures))
    await withTiny85(words, (e, a) => {
      e.avr_run(a, 100);
      e.avr_run(a, 100);
      derail(e, a);
      cure(e, a);
      assert.equal(e.avr_derailed(a), 0, name);
      assert.ok(e.avr_lines_lost(a) > 0);
    }, undefined, RC_8_MHZ);
});

test('late lines: a chip that sleeps reads nothing', async () => {
  // Power-down (2586Q Table 7-2) with a pin change on PB1 to wake it.
  const words = [
    ldi(16, 0x02), out(T85.PCMSK, 16), ldi(16, 0x20), out(T85.GIMSK, 16),
    ldi(16, 0x30), out(T85.MCUCR, 16), SLEEP, ldi(17, 3), LOOP,
  ];
  await withTiny85(words, (e, a) => {
    e.avr_gpio_input(a, 1, 1);
    e.avr_run(a, 1000);
    e.avr_late_lines(a, 0, ALWAYS, ALWAYS);
    e.avr_run(a, 100_000);
    assert.equal(e.avr_lines_lost(a), 0);
    e.avr_gpio_input(a, 1, 0);
    e.avr_run(a, 1000);
    assert.ok(e.avr_lines_lost(a) > 0);
    assert.equal(reg(e, a, 17), 0);
  }, undefined, RC_8_MHZ);
});

test('late lines: the rates are those of the CLKPS setting of the moment', async () => {
  // The factory clock, CLKPS = 3; the program takes the divider off (2586Q 6.5.2).
  const words = [
    NOP, NOP, ldi(17, 1), sbi(T85.DDRB, 0),
    ldi(16, 0x80), out(T85.CLKPR, 16), ldi(16, 0), out(T85.CLKPR, 16), ldi(17, 2), ldi(17, 2), LOOP,
  ];
  await withTiny85(words, (e, a) => {
    e.avr_late_lines(a, 0, ALWAYS, ALWAYS);
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    for (let i = 0; i < 4; i++) e.avr_run(a, 1);
    assert.equal(e.avr_clock_divider(a), 1);
    assert.equal(e.avr_lines_lost(a), 0);
    e.avr_run(a, 100);
    assert.ok(e.avr_lines_lost(a) > 0);
    assert.equal(reg(e, a, 17), 1);
  });
});

/**
 * For each seed the cycles until the first line is lost by a jump on itself with a NOP behind it, which
 * reads 14 lines that have to rise in 2 cycles. `undefined`: a reset and no seed.
 */
const firstLosses = async (seeds, rising) => {
  const waits = [];
  await withTiny85([LOOP, NOP], (e, a) => {
    e.avr_late_lines(a, 0, rising, 0);
    for (const seed of seeds) {
      e.avr_reset(a, 1);
      if (seed !== undefined) e.avr_seed(a, seed);
      const from = e.avr_cycles(a);
      // No wait is longer than 36.8 times the mean, which is 2 cycles for 14 lines.
      const longest = (36.8 * 2) / (14 * rising) + 4;
      while (!e.avr_derailed(a) && e.avr_cycles(a) - from < longest) e.avr_run(a, 2);
      assert.equal(e.avr_derailed(a), 1, `seed ${seed}`);
      waits.push(e.avr_cycles(a) - from);
    }
  }, undefined, RC_8_MHZ);
  return waits;
};

test('late lines: the same seed gives the same run, another one another', async () => {
  const seeds = [1, 2, 3, 0, 0xffffffff];
  const waits = await firstLosses([...seeds, ...seeds], 1e-4);
  assert.deepEqual(waits.slice(0, 5), waits.slice(5));
  assert.equal(new Set(waits).size, 5);
});

test('late lines: a reset leaves the chances where they are, a new chip begins like every other', async () => {
  const waits = await firstLosses(Array(5).fill(undefined), 1e-4);
  assert.equal(new Set(waits).size, 5);
  assert.deepEqual(await firstLosses(Array(5).fill(undefined), 1e-4), waits);
});

test('late lines: the losses go on at the same rate after the first', async () => {
  // NOP and MOV r31, r31 in turn all over the flash: 13 lines to rise in 2 cycles. With some of its ones
  // gone MOV is still an instruction of registers alone, or none.
  const MOV = 0x2fff;
  assert.equal(ones(MOV), 13);
  await withTiny85(Array.from({ length: 4096 }, (_, i) => (i % 2 ? MOV : NOP)), (e, a) => {
    e.avr_late_lines(a, 0, ALWAYS, 0);
    e.avr_run(a, 2);
    assert.equal(e.avr_derailed(a), 1); // So that it goes round at the end of the flash.
    e.avr_late_lines(a, 0, 1e-4, 0);
    const [from, lost] = [e.avr_cycles(a), e.avr_lines_lost(a)];
    while (e.avr_cycles(a) - from < 1e6) assert.ok(e.avr_run(a, 100_000) > 0);
    // 650 expected, known to 1 / sqrt(650), 4 %.
    const count = e.avr_lines_lost(a) - lost;
    assert.ok(count > 550 && count < 750, `${count} lines`);
  }, undefined, RC_8_MHZ);
});

test('late lines: a rate is the mean number of losses for one line and one read', async () => {
  const count = 2000;
  for (const rate of [1e-2, 1e-4]) {
    const waits = await firstLosses(Array.from({ length: count }, (_, i) => i + 1), rate);
    const mean = waits.reduce((sum, wait) => sum + wait, 0) / count;
    const expected = 2 / (14 * rate);
    // The mean of 2000 waits is known to 1 / sqrt(2000), 2.2 %.
    assert.ok(Math.abs(mean / expected - 1) < 0.1, `${mean} cycles, not ${expected}`);
  }
});

test('late lines: the ATmega chips do not know of them', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  for (const device of [0, 1, 2]) {
    const a = e.avr_new_device(device);
    assert.equal(e.avr_late_lines(a, 0, ALWAYS, ALWAYS), 0);
    assert.equal(e.avr_derailed(a), 0);
    e.avr_delete(a);
  }
  const tiny = e.avr_new_device(3);
  assert.equal(e.avr_late_lines(tiny, 8, 0, 0), 1);
  assert.equal(e.avr_late_lines(tiny, 9, 0, 0), 0); // CLKPS above 8 is reserved.
  e.avr_delete(tiny);
});
