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
    assert.equal(e.avr_gpio_state(a, 13), 0);
    for (const state of [1, 2, 1]) {
      assert.equal(e.avr_run(a, 160), 2);
      assert.equal(e.avr_gpio_state(a, 13), state);
    }
    assert.equal(e.avr_cycles(a), 6);
    assert.equal(e.avr_instructions(a), 3);
    e.avr_reset(a, 0);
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
