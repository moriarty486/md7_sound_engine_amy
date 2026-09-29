# WAV-as-Patch study — AMY "user patches" for polyphonic sample playback

Study of https://github.com/shorepine/amy/blob/main/docs/synth.md#user-patches
against our vendored AMY (`main/amy/`) and the current custom SD sampler
(`main/amy_bridge.cpp`). Goal: load a WAV file **as an AMY patch** so AMY's
voice machinery renders it (realtime, polyphonic, called by note events) — the
way the Juno/DX7 patches work — instead of our hand-rolled 4-voice allocator.

---

## 1. What a "user patch" is (stock AMY, all present in our copy)

- Patch numbers **1024–1055** (`patches.c: _PATCHES_FIRST_USER_PATCH 1024`,
  count = `max_memory_patches`; default 32 — our C board does not override it).
- A user patch is a stored list of AMY commands (deltas), later applied to
  each voice of a synth. Two C-side ways to build one:
  1. **Event append** (`amy.c` ~604): send a normal osc-config `amy_event`
     with `e.patch_number = 1024` set and `e.osc = 0` (voice-relative). Its
     fields are appended to that patch (`queue_for_patch_number` +
     `update_num_oscs_for_patch_number`). No strings needed.
  2. **Wire string** via `patches_store_patch(e, "v0w7p240f440,1Z…")`
     (the `'u'` wire command / `parse_patch_string_to_queue`). Built-in
     patches are strings like `"v1w4a1,,0,1Zv0w20c2L1G4Z…"`.
- Reset: event with `e.patch_number = N; e.reset_osc = RESET_PATCH;`
  (`amy.c:1879` → `patches_reset_patch`).
- Load onto a synth: event `e.synth = S; e.num_voices = N; e.patch_number = 1024;`
  → `patches_load_patch()` allocates N voices, gives each one the patch's
  `oscs_per_voice` **consecutive free oscs**, resets them and applies the
  stored commands with a per-voice base-osc offset.
- **Polyphony comes for free**: note events (`e.synth, e.midi_note, e.velocity`)
  go through `instrument.c` — voice FIFO, note tracking, voice stealing,
  per-voice envelopes. Exactly what the keyboard currently gets for the
  Juno/DX7 patches.
- Kit trick: a note event that carries a `preset` folds it into the voice key
  (`note += 128 * preset`, `patches.c:934`) so ONE synth can play many PCM
  presets; `_SYNTH_FLAGS_MIDI_DRUMS` / `_SYNTH_FLAGS_IGNORE_NOTE_OFFS` are the
  stock drum-kit flags. Our copy supports the same flags.

## 2. PCM engines in our vendored AMY (3 types, `AMY_PCM_TYPE_*`)

| type | source | playback state | simultaneous copies | loop |
|---|---|---|---|---|
| ROM | baked presets 0–10 (tiny) | per osc phase | yes | yes (feedback) |
| FILE | `sd_card_load_wav` → presets **240–255** (our SD banks) | **per PRESET** (`current_frame`, stream window 2048 frames, `play_frac`) | **ONE** — every block re-seeks the file per preset | no |
| MEMORY | `pcm_load(preset, len, rate, ch, midinote, loopstart, loopend)` → caller fills `int16_t*` (PSRAM) | per osc phase | **YES — many** | yes (`feedback>0`, loopstart/end; note-off clears loop → rings out) |

Key facts read from `pcm.c`:

- `render_pcm()` for **MEMORY** presets reads `sample_ram` with the *osc's own*
  `phase` and per-osc end/loop checks → N voices on the same RAM preset each
  render independently. This is the property we need for a polyphonic sampler.
- **FILE** presets keep the read position **in the preset**: every block
  re-seeks to `current_frame` and refills one shared 2048-frame window. Two
  oscs on the same file preset fight over that cursor — this is a structural
  limitation (matches the upstream doc: "you can only play one instance of the
  file per preset … make multiple presets"; looping needs an in-memory sample).
- Pitch with `midi_note`: `logfreq -= logfreq_for_midi_note(preset->midinote)`
  → a note event plays at `2^((note − preset.midinote)/12)` × const-coef rate.
  Native rate at note == midinote; every key is exactly one semitone.
- `ram_caps_sample = MALLOC_CAP_SPIRAM` on our port → RAM samples land in
  PSRAM (S3, octal, typically 8 MB; streamed banks cost only 16 KB stdio +
  8 KB window each).

## 3. Why the current sampler can't do "multi-note rendering"

`amy_bridge.cpp`: 4 fixed oscs (112–115), hand-written allocator with a
100 ms grace workaround, hard `reset_osc` note-off, manual `pcm_seek_file_preset`
per note. All four voices share **file** presets → overlapping notes on the
same bank collide on the single stream cursor, the steal logic is round-robin,
and there are no envelopes. Polyphony beyond "1 sample per bank" is not
structurally possible with streamed presets.

## 4. Design — "SD WAV → RAM PCM preset → user patch → synth voices"

Pipeline (per selected slot, C board):

1. **Load**: SD WAV → parse header (`wave_parse_header`) → decode frames to
   `int16_t` → `pcm_load(preset, frames, rate, ch, midinote=60, loopstart,
   loopend)` (allocates in PSRAM, returns the buffer to fill).
   RAM presets: use a small dedicated range (NOT 240–255, keep those for
   streaming), e.g. 288+ for a cache of loaded slots.
2. **Define patch** 1024 (single-osc PCM patch), via event-append:
   - `osc=0, wave=PCM_MIX (7), preset=<ram preset>`
   - `freq_coefs = {const: 440×tune_mul, note: 1, bend: 0}` where
     `tune_mul = 2^((semi + fine/100)/12)` (slot tune from load_info.json);
     `bend: 0` keeps it immune to the global bend like today's sampler.
   - `amp_coefs = {const: 1, vel: 1, eg0: 1}` default; optionally `eg0`
     breakpoints for attack/release; `feedback = 1` if the slot should loop
     (pad), 0 for one-shots.
3. **Assign**: `synth = 3, num_voices = 8, patch = 1024` (synth 3 is free;
   10 = GM drums, 0/1/2 = piano/Juno/DX7). To switch slots: `pcm_load` into
   the same preset (or next cache entry), redefine patch 1024, reload synth.
4. **Notes**: A's existing note commands → `e.synth = 3; e.midi_note = note;
   e.velocity = v` (on/off). AMY allocates voices, steals the oldest, renders
   each note with its own phase → **true multi-note playback**; releases cut
   or ring out per the loop setting.

Result: realtime AMY rendering, envelope support, voice stealing, ≥8 voices,
zero per-block seek fights, and the sample behaves like any other patch
(filter/pan/bus effects usable later). The old sampler stays for the DJ decks
and anything that needs to stream a long file.

Notes / caveats:

- **RAM budget**: cap per-slot load (e.g. ≤ 1 MB) and evict least-recently
  used; only one slot is armed in Freeplay, so the cache is small there.
- **B&S kit later**: 13 keys → 13 slots. Either 13 one-voice synths or one
  16-voice kit synth using the note+preset fold (`e.preset` on note events,
  `_SYNTH_FLAGS_IGNORE_NOTE_OFFS` for one-shot feel). Verify per-event coef
  routing for per-key slot tune (or send fractional `midi_note`).
- **Voice budget**: `cfg.max_voices = 32` global. 8 sampler voices + Juno(4)
  + DX7(4) + drums(6) fits; bump carefully if the kit wants 16.
- **Osc budget**: 120; PCM patch = 1 osc/voice → cheap.
- **Verification test for step 1**: play a baked PCM preset (e.g. preset 10)
  through a user patch + 4-voice synth to prove the whole chain before
  wiring SD loading.

## 5. Follow-up work (A ↔ C protocol)

- New command pair: `CMD_SLOT_PATCH_ARM(slot)` / ack (mirrors the existing
  `SLOT_BANK_LOAD` ack flow), sent by Freeplay when a user slot is selected
  and when a tune is saved.
- `amy_bridge`: `amy_bridge_slot_patch_arm(slot)` does steps 1–3; note
  routing gains a third mode (`s_patch_sampler_on`) alongside the current
  sampler / melodic synth paths.
- Keep `USB_AUDIO_MIC_ONLY_TEST` and other unrelated flags untouched.
