# MD-7 MIDI implementation (proposed)

Status: proposal for discussion, 2026-12-07. Board C receives MIDI from USB and BLE and
passes each message to Board A as `CMD_MIDI_IN` (`main/midi_in.c`, added in PR #4). This page suggests what Board A does
with those messages, so a DAW, a hardware controller or a web editor can play the MD-7 and
set its sound. Nothing here changes Board B or Board C beyond what #4 already does.

The guiding rule: **a MIDI message does exactly what the matching knob, key or button on the
device does.** Board A applies it through the same code path, so the screen, the LEDs and
Board C stay in step, and nothing new needs storing.

## 1. What Board C does (PR #4)

| Message                                | Board C                                                           |
| -------------------------------------- | ----------------------------------------------------------------- |
| Channel messages (all channels)        | Forwarded to A: `CMD_MIDI_IN` + source (0 USB, 1 BLE, 2 Power In) + 1–3 bytes |
| System common                          | Forwarded to A                                                    |
| Clock `F8`                             | Followed here when the clock setting is External; else dropped (section 5.1) |
| Start, Continue, Stop (`FA` `FB` `FC`) | Forwarded to A when the setting is External; else dropped         |
| Other real-time (`FF`)                 | Forwarded to A                                                    |
| Active Sensing (`FE`)                  | Dropped                                                           |
| Device Inquiry (`F0 7E <id> 06 01 F7`) | Answered by C: Identity Reply with Board C's firmware version     |
| Other SysEx                            | Dropped                                                           |

Running status, SysEx and real-time bytes inside other messages are already resolved: every
`CMD_MIDI_IN` holds one complete, valid message. Note on with velocity 0 arrives as sent;
Board A treats it as note off.

**Power In** is Board A's own USB MIDI port, so one lead can power the MD-7 and connect it. Board A
passes on channel messages and MD-7 SysEx (`CMD_RELAY_TO_C`), and Board C handles them like the
others and sends its own channel messages there too (`CMD_RELAY_TO_A`). Board A answers Device
Inquiry on that port itself, with model `02 00`. Clock, Start, Stop, system common and other SysEx
do not cross.

The Data port's USB role (audio host or USB-MIDI device) is parked while Board A's Settings →
Firmware page is open: `CMD_USB_UPDATE_MODE 1` makes Board C boot with both roles skipped so the
USB-Serial-JTAG console the web updater flashes enumerates, without touching the saved roles;
`CMD_USB_UPDATE_MODE 0` returns to the saved role. Both restart Board C.

## 2. Channel

Board A acts on messages on the MIDI channel set on the MIDI / USB page (the one MIDI out
already uses, `md7midi/ch`) and ignores the other fifteen. An "Omni" choice on that page
would be a cheap later addition.

## 3. Phase 1: Free Play

Applied while Free Play is the active mode, ignored in the other modes for now (§6). Values
are the raw 0–127 Board A already uses, so a CC lands exactly where the disc would put it.

### 3.1 Notes, bend, sustain

| Message                            | Does                                                    | Board A path today                            |
| ---------------------------------- | ------------------------------------------------------- | --------------------------------------------- |
| Note on `9n kk vv`                 | Plays note `kk` with velocity `vv` on the current patch | `CMD_NOTE_ON` (keys always send velocity 100) |
| Note off `8n kk vv`, or `9n kk 00` | Releases it                                             | `CMD_NOTE_OFF`                                |
| Pitch bend `En ll mm`              | Bends, 14-bit, centre 8192: passed through unchanged    | `CMD_PITCH_BEND`, as the BEND role sends      |
| CC64 Sustain                       | ≥ 64 on, < 64 off                                       | `sound_comm_set_sustain()`                    |

MIDI notes are absolute: the device's octave shift (M0) does not move them.

### 3.1.1 Volume, expression and pan

| Message         | Does                                                                              |
| --------------- | --------------------------------------------------------------------------------- |
| CC7 Volume      | Level of the Free Play sound. Squared law (`(v/127)²`), as General MIDI asks      |
| CC11 Expression | The same law, multiplied with CC7, so the two together are `(v7·v11/127²)²`       |
| CC10 Pan        | 0 hard left, 64 centre, 127 hard right                                            |

Board A sends them to Board C as `PARAM_PART_VOLUME`, `PARAM_PART_EXPRESSION` and
`PARAM_PART_PAN`. The engine scales synth bus 0 by the gain and pans the melodic synth
(`main/part_mix.c`, host-tested). This is a **part** level: it comes before the unit's own volume
control, which is the codec's and is not touched, so the two never fight, and the unit does
not send CC7 for its own volume. The only CC7 the unit sends is the disc "MIDI CC7" feature, which
reports the disc angle; nothing receives it as a level, so a host that echoes it back
cannot start a loop either way.

Until a host sends one, the values are neutral (127, 127, 64): the level and pan are what they were
before. They apply only while Free Play is up. Leaving Free Play hands the neutral mix back and
coming back applies the host's last values again. CC121 resets expression to 127 (volume and pan are
left, as RP-015 says). Pan is sent to the synth only once a value other than 64 has been asked for, so
the patches keep their own panning until then.

### 3.2 Patch select: Bank Select + Program Change

The 360 patch slots are split into three banks of 128, which keeps the Juno-106 and DX7 sets
on their own banks:

| CC0 (Bank MSB) | Program 0–127 selects | Contents                                                             |
| -------------- | --------------------- | -------------------------------------------------------------------- |
| 0 (default)    | patch 0–127           | Juno-106                                                             |
| 1              | patch 128–255         | DX7                                                                  |
| 2              | patch 256–359         | 256 dpwe piano, 257 amyboard, 258–359 user WAV slots (program 2–103) |

`patch = bank × 128 + program`. A result above 359 is ignored. CC32 (Bank LSB) is accepted
and ignored. The bank is remembered until the next CC0, as MIDI expects, and starts at 0.
Selecting a patch goes through `freeplay_set_patch()`, so user slots arm the same way the SFX
browser arms them (`CMD_SLOT_PATCH_ARM`). Saving it to `synth/sound_fx`, as the browser does
when it closes (`mode_sfx.c`), keeps the choice over a reboot; a short delay after the last
Program Change would avoid an NVS write for every message while a controller scrolls.

### 3.3 Sound parameters (the 12 AUX3 roles)

Standard MIDI numbers where one exists (GM2 sound controllers), so most controllers and DAW
instruments work without mapping. The rest use CCs MIDI leaves undefined (102–119).

| CC  | Role (AUX3) | Device param          | Value                                                            | Why this number                |
| --- | ----------- | --------------------- | ---------------------------------------------------------------- | ------------------------------ |
| 1   | MOD         | `PARAM_FILTER_MOD`    | 0–127                                                            | Mod wheel                      |
| 74  | FILT        | `PARAM_FILTER_CUTOFF` | 0–127                                                            | GM2 Brightness (cutoff)        |
| 71  | RES         | `PARAM_FILTER_RES`    | 0–127                                                            | GM2 Timbre / resonance         |
| 102 | ENV         | `PARAM_FILTER_ENV`    | 0–127                                                            | undefined                      |
| 103 | KBD         | `PARAM_FILTER_KBD`    | 0–127                                                            | undefined                      |
| 104 | TYPE        | `PARAM_FILTER_TYPE`   | 0–31 LP12, 32–63 LP24, 64–95 BP, 96–127 HP (the zones TYPE uses) | undefined                      |
| 77  | VIB         | `PARAM_VIBRATO`       | 0 off, 1–127 depth                                               | GM2 Vibrato depth              |
| 73  | ATK         | `PARAM_ADSR_ATTACK`   | 0–127                                                            | GM2 Attack time                |
| 75  | DEC         | `PARAM_ADSR_DECAY`    | 0–127                                                            | GM2 Decay time                 |
| 79  | SUS         | `PARAM_ADSR_SUSTAIN`  | 0–127                                                            | GM2 sound controller 10 (free) |
| 72  | REL         | `PARAM_ADSR_RELEASE`  | 0–127                                                            | GM2 Release time               |
| —   | BEND        | pitch bend            | see §3.1                                                         | Pitch bend message             |

Each CC sets the role's value (`s_pval`) and sends it to Board C through the same function
the disc uses, so the display follows. It should not change which role AUX3 has selected, and
it should share the disc's 50 Hz send limit so a fast controller cannot flood the UART.

### 3.4 Channel mode messages

| CC                        | Does                                                                     |
| ------------------------- | ------------------------------------------------------------------------ |
| 120 All Sound Off         | `CMD_ALL_NOTES_OFF`                                                      |
| 121 Reset All Controllers | Bend to centre, sustain off, MOD to 0 (the spring roles' rest positions), expression to 127 |
| 123 All Notes Off         | `CMD_ALL_NOTES_OFF`                                                      |

## 4. Phase 2: reading the state back

An editor has to show the device's real values, which exist only in Board A's RAM. This needs
no SysEx:

- **State dump: CC119 (any value).** In Free Play, Board A answers by sending its current state
  out as the same messages it accepts: CC0 + Program Change for the patch, then the eleven CCs
  of §3.3, one message every 20 ms. Pitch bend is not sent: it springs back to centre.
  Outside Free Play there is no answer.
- **Live echo.** When the patch or a value changes on the device (disc, SFX browser), Board A
  sends the same message out. Values a host has just set are not sent back to it.

Program Change out is `CMD_MIDI_PC` (`0x90`) from Board A to Board C.

**Pitch bend out.** The BEND role of the M1 disc (AUX3 menu) is the unit's only bend control, and it
now also sends a Pitch Bend (`CMD_MIDI_BEND`, `0x94`, 14-bit, centre 8192), at most every 20 ms. The
spring return to centre goes out too, and so does the centre sent when the role is left while bent.
A bend that came in from a host is never sent back. There is **no sustain output**: the unit has no
sustain or hold control, so CC64 is receive-only. Nothing in the firmware needs inventing for it; if a
control for it is ever added, it can use `CMD_MIDI_CC` (CC64, 0 or 127).

Board C also sends a CC after every note on and off as a velocity mirror. It used CC1, which
is MOD, so it now uses CC105.

## 5. Phase 3: when the features exist

| Message                                             | Use                                                                           | Waits for                                                  |
| --------------------------------------------------- | ----------------------------------------------------------------------------- | ---------------------------------------------------------- |
| CC91 Reverb, CC93 Chorus, CC94 Effects 4 (as delay) | `PARAM_FX_MIX` / `PARAM_FX_RATE` / `PARAM_FX_TIME` (the GM2 effect-depth CCs) | Board C implementing `PARAM_FX_*` (they are dropped today) |
| Clock `F8`, Start `FA`, Continue `FB`, Stop `FC`    | Sync Drum Looper and Sequencer to a DAW (built, section 5.1); the Free Play arp is not   | The arp does not exist yet                                 |
| Song Position `F2`                                  | Locate the Sequencer                                                          | A position model in the Sequencer                          |

### 5.1 Clock and transport

The setting is **MIDI Clock** on the Settings page (AUX1 steps through the three), kept across
power cycles. **Internal** is the default and changes nothing: no clock goes out, and clock that
arrives is dropped.

| Setting  | Receives                                           | Sends                                              |
| -------- | -------------------------------------------------- | -------------------------------------------------- |
| Internal | Nothing                                            | Nothing                                            |
| Send     | Nothing                                            | `F8` while a page plays, `FA` and `FC` with it     |
| External | `F8`, `FA`, `FB`, `FC` (below)                     | Nothing, so two units can never feed each other    |

**External.** The sequencer runs on Board C, so Board C follows the clock itself: each `F8` moves
AMY's sequencer on (24 per quarter note; AMY's own tick is 48 per quarter, so it takes two). The
Drum Looper and Sequencer pages are driven by the beat pulses the sequencer already sends Board A,
so they follow with no further change, and the tempo shown is the host's. Neither the clock nor the
UART is on the path of a key press or a note.

- `FA` (Start) makes the next clock step 0 and starts the Sequencer page from its first step, or
  presses play on the Drum Looper. `FB` (Continue) resumes a stopped page where it was. `FC` (Stop)
  stops the page. They do nothing on other pages.
- The first two clocks are needed to lock; the tempo is shown after a quarter of a beat and
  re-estimated over each beat. A change of one BPM must show twice to be shown.
- If no clock arrives for 0.5 s, Board C goes back to its own clock at the last followed tempo (the
  page keeps playing) and the Settings row reads "Ext lost". When the clock returns, it locks again.
- While External, the pages' own tempo, run and stop commands to Board C are ignored (the host
  decides), so holding the disc in the Drum Looper does not pause the beat.
- Hostile input: bytes other than the four are ignored; more than 180 clocks a second on average
  (a 24-clock burst is allowed) are dropped; tempo outside 20–400 BPM is not reported.

**Send.** Board C turns each second tick of its own sequencer into `F8` (24 per quarter note). When a
page starts, Board C sends `FA` on the tick on which the page fires its first step, then `F8`s; when
the page stops, or the setting changes, it sends `FC` and stops the clock. `FA` and `FC` and the `F8`s
go out on the connected transport (USB or Bluetooth, not Power In), on no channel. Continue is not sent.

## 6. Other modes (later)

Ignoring MIDI outside Free Play keeps Phase 1 small and predictable. Natural next steps:

- **Beat & Sampler:** notes 60–72 play the 13 kit keys (C to C-HIGH), as the keys do.
- **Sequencer:** notes record into the selected track, like the keys in REC.
- **Chord mode:** the same as Free Play, once it is reachable again.

## 7. NRPN (reserved)

Every Phase 1 value is 0–127, so CCs are enough and NRPN is not needed yet. If 14-bit or
out-of-range values come along (arp BPM 40–240, user-slot tune −24..+24 semitones ±100
cents, octave −2..+2), the suggestion is NRPN with MSB 1 for Free Play, LSB as the parameter
number, and Data Entry MSB/LSB (CC6/CC38) for the value, rather than more CCs.

## 8. Summary chart

| Function         | Received (proposed)                                  | Transmitted today                          |
| ---------------- | ---------------------------------------------------- | ------------------------------------------ |
| Channel          | MIDI page channel                                    | MIDI page channel                          |
| Note on / off    | Yes (Free Play), velocity used                       | Yes, every note the engine plays           |
| Pitch bend       | Yes, 14-bit                                          | Yes, the BEND disc role, 14-bit            |
| Program Change   | Yes, with CC0 bank 0–2                               | Yes (Phase 2), with CC0 bank               |
| Control Change   | 0, 1, 7, 10, 11, 64, 71–75, 77, 79, 102–104, 119, 120, 121, 123 | 105 (velocity mirror), 7 (disc feature), 123, Phase 2 |
| Aftertouch       | No                                                   | No                                         |
| System real-time | Clock, Start, Continue, Stop with the External setting (5.1) | Clock, Start, Stop with the Send setting |
| SysEx            | Device Inquiry only (Board C)                        | Identity Reply                             |
