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
    assert.equal(e.avr_fuse_low(a), 0x6a);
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

test('ATtiny13A reads factory fuse bytes through RFLB and SELFPRGEN', async () => {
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
    assert.equal(e.avr_data_read(a, 17), 0x6a);
    assert.equal(e.avr_data_read(a, 18), 0xff);
    assert.equal(e.avr_data_read(a, 19), 0xff);
    assert.equal(e.avr_data_read(a, 0x57), 0);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A Timer0 drives OC0A and reports PWM timing', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // LDI r16,0x83; OUT TCCR0A,r16; LDI r16,1; OUT TCCR0B,r16;
  // LDI r16,0x7f; OUT OCR0A,r16; SBI DDRB,0; RJMP -1.
  flash.set([0x03,0xe8,0x0f,0xbd,0x01,0xe0,0x03,0xbf,
    0x0f,0xe7,0x06,0xbf,0xb8,0x9a,0xff,0xcf]);
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_run(a, 10000); // Stop when DDRB changes PB0 to an output.
    assert.equal(e.avr_gpio_state(a, 0), 1);
    assert.ok(Math.abs(e.avr_pwm_freq(a, 0) - 4687.5) < 0.01);
    // DS40002307A 11.5: OCR0A is double buffered in PWM modes; the 0x7f
    // written after the start takes over at BOTTOM (Figure 11-6).
    assert.ok(Math.abs(e.avr_pwm_duty(a, 0) - 1 / 256) < 0.001);
    e.avr_run(a, 10000); // Run through the first Timer0 overflow.
    assert.equal(e.avr_data_read(a, 0x58) & 0x02, 0x02);
    assert.ok(Math.abs(e.avr_pwm_duty(a, 0) - 0.5) < 0.001);
    assert.equal(e.avr_gpio_state(a, 0), 2);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A ADC completes with the selected reference and prescaler', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // LDI r16,0x40; OUT ADMUX,r16; LDI r16,0xc7; OUT ADCSRA,r16; RJMP -1.
  flash.set([0x00,0xe4,0x07,0xb9,0x07,0xec,0x06,0xb9,0xff,0xcf]);
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_analog_input(a, 0, 550);
    e.avr_run(a, 40000);
    const low = e.avr_data_read(a, 0x24);
    const high = e.avr_data_read(a, 0x25);
    assert.equal((high << 8) | low, 512);
    assert.equal(e.avr_data_read(a, 0x26) & 0x50, 0x10); // ADIF set, ADSC clear.
    assert.equal(e.avr_bus_kind(a), 0);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A ADC preserves left-adjusted results across an ADCL read lock', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // Select the 1.1 V reference and left adjustment, start ADC, read ADCL
  // before completion, poll ADIF, then read ADCH to release the result lock.
  const words = [0xe600,0xb907,0xec07,0xb906,0xb114,0x9b34,0xcffe,0xb125,0xcfff];
  words.forEach((word, index) => {
    flash[index * 2] = word & 0xff;
    flash[index * 2 + 1] = word >> 8;
  });
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_analog_input(a, 0, 550);
    e.avr_run(a, 40000);
    assert.equal(e.avr_data_read(a, 0x24), 0x80);
    assert.equal(e.avr_data_read(a, 0x25), 0x80);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A EEPROM honors the master-enable sequence and 64-byte address', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // EEARL=2, EEDR=0x5a, EEMPE, EEPE; wait for EEPE to clear; then EERE.
  const words = [0xe002,0xbb0e,0xe50a,0xbb0d,0xe004,0xbb0c,0xe002,0xbb0c,
    0x99e1,0xcffe,0xe000,0xbb0d,0xe001,0xbb0c,0xcfff];
  words.forEach((word, index) => {
    flash[index * 2] = word & 0xff;
    flash[index * 2 + 1] = word >> 8;
  });
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_run(a, 40000);
    assert.equal(e.avr_data_read(a, 0x3d), 0x5a);
    assert.equal(e.avr_data_read(a, 0x3c) & 0x06, 0);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A phase-correct Timer0 PWM changes OC0A on both count directions', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // Phase-correct PWM, non-inverting OC0A, TOP=0xff, OCR0A=0x7f.
  flash.set([0x01,0xe8,0x0f,0xbd,0x01,0xe0,0x03,0xbf,
    0x0f,0xe7,0x06,0xbf,0xb8,0x9a,0xff,0xcf]);
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_run(a, 10000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    assert.ok(Math.abs(e.avr_pwm_freq(a, 0) - (1200000 / 510)) < 0.01);
    // DS40002307A 11.5: the buffered OCR0A takes over at TOP (Figure 11-7).
    assert.equal(e.avr_pwm_duty(a, 0), 0);
    e.avr_run(a, 10000);
    assert.ok(Math.abs(e.avr_pwm_duty(a, 0) - (127 / 255)) < 0.001);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    e.avr_run(a, 10000); // The down-counting match at 0x7f sets OC0A.
    assert.equal(e.avr_gpio_state(a, 0), 2);
    assert.equal(e.avr_data_read(a, 0x58) & 0x04, 0x04);
  } finally {
    e.free(p);
    e.avr_delete(a);
  }
});

test('ATtiny13A Timer0 CTC toggles OC0A at the compare frequency', async () => {
  const { instance } = await WebAssembly.instantiate(wasm, {
    env: { emscripten_notify_memory_growth() {} },
    wasi_snapshot_preview1: { random_get: () => 0 },
  });
  const e = instance.exports;
  e._initialize();
  const a = e.avr_new_device(3);
  const flash = new Uint8Array(1024).fill(255);
  // CTC, toggle OC0A, TOP=9, Timer0 clocked directly from clkI/O.
  const words = [0xe402,0xbd0f,0xe001,0xbf03,0xe009,0xbf06,0x9ab8,0xcfff];
  words.forEach((word, index) => {
    flash[index * 2] = word & 0xff;
    flash[index * 2 + 1] = word >> 8;
  });
  const p = e.malloc(flash.length);
  try {
    new Uint8Array(e.memory.buffer, p, flash.length).set(flash);
    assert.equal(e.avr_load(a, p, flash.length), 1);
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 1);
    assert.ok(Math.abs(e.avr_pwm_freq(a, 0) - 60000) < 0.01);
    assert.equal(e.avr_pwm_duty(a, 0), 0.5);
    e.avr_run(a, 1000);
    assert.equal(e.avr_gpio_state(a, 0), 2);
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
const T13 = { ADCSRB: 0x03, TCCR0A: 0x2f, PINB: 0x16, DDRB: 0x17, PORTB: 0x18, PCMSK: 0x15, WDTCR: 0x21,
  TCNT0: 0x32, TCCR0B: 0x33, MCUSR: 0x34, OCR0A: 0x36, TIFR0: 0x38 };
const ldi = (d, k) => 0xe000 | ((k & 0xf0) << 4) | ((d - 16) << 4) | (k & 0x0f);
const out = (io, r) => 0xb800 | ((io & 0x30) << 5) | (r << 4) | (io & 0x0f);
const inp = (d, io) => 0xb000 | ((io & 0x30) << 5) | (d << 4) | (io & 0x0f);
const sbi = (io, b) => 0x9a00 | (io << 3) | b;
const cbi = (io, b) => 0x9800 | (io << 3) | b;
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

test('ATtiny13A Timer0 sets OCF0A at the timer clock after TCNT0 equals OCR0A', async () => {
  // DS40002307A 11.5 and Figure 11-10: the match sets the flag at the next timer clock.
  // Timer0 on clkI/O counts once per cycle; the program reads TCNT0 and TIFR0 in turn, so
  // TIFR0 is read at TCNT0 = OCR0A for 8 and at OCR0A + 1 for 9.
  const reads = [];
  for (let r = 1; r <= 20; r += 2) reads.push(inp(r, T13.TCNT0), inp(r + 1, T13.TIFR0));
  for (const ocr of [8, 9]) {
    await withTiny([ldi(16, ocr), out(T13.OCR0A, 16), ldi(16, 1), out(T13.TCCR0B, 16), ...reads, LOOP],
      (e, a) => {
        settle(e, a);
        const value = (r) => e.avr_data_read(a, r);
        let seen = false;
        for (let r = 1; r <= 20; r += 2) {
          // TIFR0 is read one cycle after TCNT0, while the counter holds TCNT0 + 1.
          const counter = value(r) + 1;
          if (counter === ocr || counter === ocr + 1) seen = true;
          assert.equal((value(r + 1) & 0x04) !== 0, counter > ocr, `TCNT0 ${counter}`);
        }
        assert.ok(seen);
      });
  }
});

test('ATtiny13A TCNT0 write blocks the compare match of the next timer clock', async () => {
  // DS40002307A 11.5.2, also with the timer stopped. OCR0A = TCNT0 = 0x10, then start: no flag.
  // Then OCR0A = TCNT0 + 4 without a TCNT0 write: the flag comes.
  await withTiny([
    ldi(16, 0x10), out(T13.OCR0A, 16), out(T13.TCNT0, 16), ldi(16, 1), out(T13.TCCR0B, 16),
    NOP, NOP, NOP, inp(17, T13.TIFR0),
    inp(19, T13.TCNT0), 0x5f3c /* SUBI r19,-4 */, out(T13.OCR0A, 19),
    NOP, NOP, NOP, NOP, NOP, inp(20, T13.TIFR0),
    LOOP,
  ], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_data_read(a, 17) & 0x04, 0);
    assert.equal(e.avr_data_read(a, 20) & 0x04, 0x04);
  });
  // Without the TCNT0 write the reset values OCR0A = TCNT0 = 0 match on the first clock.
  await withTiny([ldi(16, 1), out(T13.TCCR0B, 16), NOP, NOP, inp(17, T13.TIFR0), LOOP], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_data_read(a, 17) & 0x04, 0x04);
  });
});

test('ATtiny13A FOC0A forces OC0A in normal mode without the flag', async () => {
  // DS40002307A 11.9.2: the strobe changes OC0A per COM0A, sets no flag and reads as zero;
  // in a PWM mode it does nothing.
  await withTiny([
    ldi(16, 0x40), out(T13.TCCR0A, 16), sbi(T13.DDRB, 0),
    ldi(16, 0x80), out(T13.TCCR0B, 16), inp(17, T13.TCCR0B), inp(18, T13.TIFR0),
    LOOP,
  ], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_gpio_state(a, 0), 2);
    assert.equal(e.avr_data_read(a, 17), 0);
    assert.equal(e.avr_data_read(a, 18) & 0x04, 0);
  });
  await withTiny([
    ldi(16, 0x43), out(T13.TCCR0A, 16), sbi(T13.DDRB, 0),
    ldi(16, 0x80), out(T13.TCCR0B, 16), LOOP,
  ], (e, a) => {
    settle(e, a);
    assert.equal(e.avr_gpio_state(a, 0), 1);
  });
});

test('ATtiny13A fast PWM gives a narrow spike at OCR0A = 0 and a steady level at MAX', async () => {
  // DS40002307A 11.7.3: OCR0A at BOTTOM gives a spike of one timer clock every MAX + 1 clocks;
  // at MAX the output stays high (non-inverting). Timer0 at clkI/O/8: one timer clock is
  // 8 CPU cycles, 64 oscillator cycles at the factory 9.6 MHz / 8.
  await withTiny([
    ldi(16, 0x83), out(T13.TCCR0A, 16), ldi(16, 2), out(T13.TCCR0B, 16), sbi(T13.DDRB, 0),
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
  await withTiny([
    ldi(16, 0xff), out(T13.OCR0A, 16), ldi(16, 0x83), out(T13.TCCR0A, 16),
    ldi(16, 2), out(T13.TCCR0B, 16), sbi(T13.DDRB, 0), LOOP,
  ], (e, a) => {
    for (let i = 0; i < 4 && e.avr_gpio_state(a, 0) !== 2; i++) e.avr_run(a, 20000);
    assert.equal(e.avr_gpio_state(a, 0), 2);
    assert.equal(e.avr_run(a, 100000), 100000);
    assert.equal(e.avr_gpio_state(a, 0), 2);
  });
});

test('ATtiny13A watchdog resets after 2K cycles of the 128 kHz oscillator', async () => {
  // DS40002307A Table 8-2: WDP = 0 gives 2K cycles, 16 ms; 153600 cycles of the 9.6 MHz
  // oscillator. WDE alone may be set by any write (8.5.2); the reset sets WDRF (8.5.1).
  await withTiny([ldi(16, 0x08), out(T13.WDTCR, 16), LOOP], (e, a) => {
    e.avr_run(a, 150000);
    assert.equal(e.avr_data_read(a, 0x54) & 0x08, 0);
    e.avr_run(a, 8000);
    assert.equal(e.avr_data_read(a, 0x54) & 0x08, 0x08);
  });
});
