# Organ Library Reverse Engineering (ESP32-S3)

## Source

`libML_SynthTools.a` from `ML_SynthTools_Libraries`, extracted with:
```bash
xtensa-esp32s3-elf-ar x libML_SynthTools.a ml_organ.cpp.o
```

## Symbol Map

| Address | C++ Demangled | Signature |
|---------|--------------|-----------|
| 0x080c | `Organ_Setup(float)` | `void Organ_Setup(float sample_rate)` |
| 0x0a04 | `Organ_Process()` | `int16_t Organ_Process(void)` |
| 0x0a18 | `Organ_Process_Buf(int*, u8)` | `void Organ_Process_Buf(int32_t*, uint8_t len)` |
| 0x0a28 | `Organ_Process_Buf(long*, u8)` | `void Organ_Process_Buf(int64_t*, uint8_t len)` |
| 0x0a38 | `Organ_NoteOn(u8,u8,u8)` | `void Organ_NoteOn(uint8_t ch, uint8_t note, uint8_t vel)` |
| 0x0a74 | `Organ_NoteOff(u8,u8)` | `void Organ_NoteOff(uint8_t ch, uint8_t note)` |
| 0x0aa0 | `Organ_PercussionSet(u8)` | `void Organ_PercussionSet(uint8_t setting)` |
| 0x0b1c | `Organ_SetLeslCtrl(u8)` | `void Organ_SetLeslCtrl(uint8_t val)` |
| 0x0b28 | `Organ_SetDrawbar(u8,u8)` | `void Organ_SetDrawbar(uint8_t idx, uint8_t value)` |

Static data:
- `sine`: 8192 bytes (0x2000) in BSS — wavetable at `SINE_BIT = 11`, 2048 floats

## Architecture

### Organ_Process_Buf → Internal Buffer Processor (0x01ec)

Both `Organ_Process_Buf` overloads are thin wrappers that call an internal
static function at 0x01ec.  The wrappers:
- Extract `len` to `uint8_t` (`extui a11, a3, 0, 8`)
- Pass the buffer pointer and length
- Allocate 80 bytes of stack

The internal function 0x01ec contains:
- Tonewheel generation loops (multiple iterators)
- Drawbar mixing with `srli a8, a8, 8` (÷256 normalisation)
- Rotary/leslie processing with multiple `srai` stages
- Final output scaling

### Organ_Process (single-sample)

Allocates 48 bytes on stack, creates a local `int32_t[1]` buffer at offset 12,
calls internal function 0x055c, and returns `int16_t` from offset 14:

```asm
entry   a1, 48
addi    a7, a1, 12        ; buf = &stack[3]
or      a10, a7, a7        ; arg0 = buf
call8   0x55c               ; process one sample into buf
l16si   a2, a1, 14         ; return *(int16_t*)(stack + 14)
retw.n
```

### Organ_NoteOn

- **`ch` (a2) completely unused** — organ ignores MIDI channel
- **`vel` (a3) completely unused** — organ ignores velocity
- Note range: MIDI 36–96 (C2–C7, 5 octaves). Notes outside silently ignored
- Voice allocation: increments counter, sets note-active flag in array

### Organ_SetDrawbar

Simple array store: `drawbars[idx] = value` where `idx` 0–8, `value` 0–127.
No scaling — raw uint8_t. Scaling happens during tonewheel mixing.

## Gain Structure

The organ has **massive internal headroom** designed for worst-case polyphony
(64 notes × 9 drawbars at max). Key attenuation stages:

| Stage | Operation | Factor | Purpose |
|-------|-----------|--------|---------|
| Drawbar mix | `srli a8, a8, 8` | ÷256 | Normalise drawbar 0-127 to 0.0-0.5 |
| Tonewheel sum | `srai a8, a14, 12` | ÷4096 | Polyphony headroom (64+ notes) |
| Leslie stage 1 | `srai a8, a8, 3` | ÷8 | Rotary processing |
| Leslie stage 2 | `srai a9, a8, 2` | ÷4 | Rotary processing |
| Leslie stage 3 | `srai a9, a8, 1` | ÷2 | Rotary processing |
| Post-filter | `srai a8, a8, 14` | ÷16384 | Final level trim |
| Output trim | `srai a8, a8, 2` | ÷4 | Output headroom |

With 3 drawbars at moderate levels and 1 note, the total attenuation leaves
output at roughly 1–5% of full-scale int16 — explaining why the organ is
quiet compared to other engines.

## Output Format Confirmed

- `Audio_OutputMono` on ESP32 converts via `float sigf = samples[i]; sigf /= INT16_MAX`
- Therefore organ outputs **int16-range values stored in int32_t**
- NOT Q31 format — the official library divides by 32767, not 2^31

## Bridge Implications

1. **Conversion factor**: `*(float)mono_buf[n] / 32768.0f` is correct (matching `INT16_MAX`)
2. **Pre-gain**: 6× brings organ to ~parity with other engines; safe margin below tanh threshold
3. **No polyphony gain normalization needed**: organ manages its own headroom internally — applying `1/(0.6N+0.4)` would make chords progressively quieter
4. **No retrigger guard needed**: organ handles retriggers internally (voice allocator)
