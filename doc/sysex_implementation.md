# MD-7 SysEx protocol (proposed)

Status: draft for discussion, 2026-12-14. `HELLO`, `PING`, the card commands (§6) and the tunnel
to Board A are implemented in PRs #11–#13 and passed on a unit. Parameter pages 0, 1 and 4 are built and
passed on a unit (pages 2 and 3 are built, not yet tried on one). The screen mirror (§7) is built and
host-tested, not yet tried on a unit. It builds on
`midi_implementation.md` (MIDI in, the CC map and read-back) and Board C's Device Inquiry reply
(PR #4).

The CC map is for DAWs and controllers. This protocol is for an editor: it reads and sets any
setting, copies files to and from the SD card, and mirrors the screen, all over the USB (or BLE)
MIDI connection the MD-7 already has. No second cable, no serial console.

## 1. Who answers what

**Board C answers every message**, because it owns the USB and BLE endpoints and the SD card. For a
host on the Power In port, Board A passes each message on as it is (`CMD_RELAY_TO_C`,
`CMD_RELAY_TO_A`, `md7_relay.h`).

- **Card commands** (§6) run on Board C itself.
- **Everything else** (parameters, screen) is about Board A's state. Board C passes the request to
  Board A over the UART in one new command pair, and passes Board A's reply back to the host
  unchanged:
  - `CMD_HOST_REQ` (C → A): source (0 USB, 1 BLE, 2 Power In) + the message body (from `<seq>` to the byte
    before `F7`).
  - `CMD_HOST_RSP` (A → C): source + a reply or notice body. Board C adds the header and `F7`.
- Board C learns Board A's version and capability bits by sending it `HELLO` itself. Board A
  answers with its version, and before that with a message only Board C reads (`MD7_HOST_CAPS`).
  Board C sets the parameters capability only if Board A did.
- Board C answers `NAK busy` itself if Board A doesn't reply within 200 ms.
- Board C answers `01`–`02` (session) and `20`–`3F` (card) itself, and forwards `03`–`1F` to
  Board A. A tunnelled request or reply is at most 127 bytes (one UART frame).
- Notices from Board A go only to a host on a cable (USB or Power In), the one that last asked. A notice longer than one frame (screen state and
  tiles, §7) crosses as `CMD_HOST_RSP_PART` pieces: a flags byte (first, last, and a counter that
  goes up by one per piece across all messages) and up to 64 body bytes. Board C joins them into
  one message of up to 504 body bytes; a lost piece drops that notice, never half of one.
- A sync (§6.3) crosses the UART as one more command, `CMD_HOST_SYNC`: Board C sends "active" at
  `SYNC_BEGIN` (Board A shows "Syncing…") and "ended" once the session is over and
  `load_info.json` re-read (Board A reloads its slots and kit); Board A sends "cancelled" when a
  key is pressed during a sync.

Board A's parser never sees the MIDI framing, only bodies, and Board C never needs to know what a
parameter is.

## 2. Framing

```
F0 7D 4D 37 <proto> <seq> <cmd> <payload…> F7
```

| Field     | Value                                                                                                     |
| --------- | --------------------------------------------------------------------------------------------------------- |
| `7D`      | MIDI's non-commercial manufacturer ID, as the Identity Reply uses. Only these bytes change if a real ID is registered |
| `4D 37`   | "M7", the family code from the Identity Reply. Guards against other `7D` devices                         |
| `<proto>` | Protocol version, `01` for this draft. A message with another version is answered `NAK bad-version`      |
| `<seq>`   | `01`–`7F` on requests, copied into the reply. `00` on notices                                             |
| `<cmd>`   | Requests `01`–`2F`; the reply to request `c` is `c + 40`; notices `70`–`7F`                              |

Every request gets exactly one reply. The first payload byte of every reply is a **status**: `00`
for OK, or an error code (§8). After an error, nothing else follows.

A host may resend a request with the same `<seq>` if no reply arrives within 1 s. The device must
treat a repeat of the request it last answered as a repeat, and send the same reply again without
acting twice. This matters for `WRITE_CHUNK`.

- The device remembers one request per connection, so a host resends **before sending anything
  else**, `PING` included. A request sent in between makes the resend a new request.
- `NAK busy` is not remembered: a resend after busy is handled afresh.
- For forwarded requests (§1) Board A applies this rule itself, per source, since only it knows
  whether it acted. Board C doesn't remember their replies. This matters once requests that change
  state (`PARAM_SET`) reach Board A.

The longest message either side sends is set in `HELLO` (512 bytes in this draft, including `F0`
and `F7`). Board C's SysEx buffer (`MIDI_SYSEX_MAX`) is 512 bytes to match (it was 64).

## 3. Value encodings

Every byte between `F0` and `F7` is 7-bit.

| Name      | Bytes        | Meaning                                                                                       |
| --------- | ------------ | --------------------------------------------------------------------------------------------- |
| `u7`      | 1            | 0–127                                                                                         |
| `u14`     | 2            | 0–16383, low 7 bits first                                                                     |
| `s14`     | 2            | −8192–8191, sent as `u14` of value + 8192                                                     |
| `u35`     | 5            | 0–2³⁵−1 (holds any `u32`), low 7 bits first                                                   |
| `str`     | n + 1        | ASCII `20`–`7E`, then `00`. At most 63 characters                                             |
| `pack(n)` | n + ⌈n/7⌉    | n raw bytes in groups of 7. Each group starts with a byte whose bit _i_ is bit 7 of the group's byte _i_, then the group's bytes with bit 7 cleared |
| `blob`    | 2 + `pack`   | `u14` raw length, then `pack` of the bytes                                                    |
| `crc`     | 5            | CRC-32 (the zlib / Ethernet one) of the raw bytes before packing, as `u35`                   |

## 4. Session

| Cmd  | Name    | Request                              | Reply payload (after status)                                                                                       |
| ---- | ------- | ------------------------------------ | ------------------------------------------------------------------------------------------------------------------ |
| `01` | `HELLO` | `u7` host protocol, `u14` host max message length | `u7` protocol, Board C version (3 × `u7`), Board A version (3 × `u7`), Board B version (3 × `u7`, `7F 7F 7F` if unknown), `u14` capabilities, `u14` max message length, `u14` max chunk length |
| `02` | `PING`  | —                                    | —                                                                                                                  |

Capability bits, so a host enables only what this firmware has:

| Bit | Capability                          |
| --- | ----------------------------------- |
| 0   | Card read: `CARD_INFO`, `LIST`, `HASH`, `READ` |
| 1   | Card write: `WRITE_*`, `DELETE`, `RENAME`, `SYNC_*` |
| 2   | Parameters                          |
| 3   | Screen state                        |
| 4   | Screen tiles                        |
| 5   | Parameter pages 2 and 3 (MIDI, volumes) |
| 6   | Edited patches: `patches.txt` on the card ([patches_file.md](patches_file.md)) |
| 7   | An edited patch played from memory: `PATCH_EDIT` (§5.1) |

A host that has sent nothing for 3 s is gone: the device ends its screen subscription and any
sync session (§6.3). Hosts send `PING` every second while either is open. Board C tracks this for
the screen too, since only it hears `PING`: it tells Board A to stop with a `SCREEN_SUBSCRIBE` of
its own (seq `00`, flags `00`, no reply).

## 5. Parameters

Parameters are addressed by page and id, with an `s14` value. Board A applies a `PARAM_SET`
through the same code path as the matching knob, key or menu, so the screen, LEDs, NVS and the
other boards follow, exactly as the CC map does. Out-of-range values are clamped, and the reply
carries the value actually applied.

| Cmd  | Name            | Request                    | Reply payload (after status)                                                         |
| ---- | --------------- | -------------------------- | ------------------------------------------------------------------------------------ |
| `10` | `PARAM_GET`     | `u7` page, `u7` id         | `u7` page, `u7` id, `s14` value                                                       |
| `11` | `PARAM_SET`     | `u7` page, `u7` id, `s14`  | `u7` page, `u7` id, `s14` value applied                                               |
| `12` | `PARAM_DUMP`    | `u7` page, `u7` first id   | `u7` page, `u7` count, count × (`u7` id, `s14` value), `u7` next id (`7F` when done) |
| `70` | `PARAM_CHANGED` | notice                     | `u7` page, `u7` id, `s14` value                                                       |

`PARAM_CHANGED` is sent whenever a value changes on the device (disc, key, menu), but not to the
host whose `PARAM_SET` caused it. Like the CC echo, values that change continuously are sent at
most every 20 ms.

Pages and ids (`md7_protocol.h`; new ids go at the end):

| Page | Contents                                                                                                     |
| ---- | ------------------------------------------------------------------------------------------------------------ |
| 0    | Free Play sound, below                                                                                       |
| 1    | Settings: `0` USB audio (0/1), `1` dual out (0/1), `2` LED brightness (0–100), `3` mic gain (0–100)          |
| 2    | MIDI / USB page, below                                                                                       |
| 3    | Volumes of the mode showing: `0` speaker, `1` headphone, `2` USB (0–100)                                     |
| 4    | Drum Looper, below                                                                                           |
| 5–   | Later: effects and sequencer tracks, once the firmware has them                                              |

Page 0 ids, the AUX3 roles first in the device's order:

| Id     | Parameter                                             | Range                          |
| ------ | ----------------------------------------------------- | ------------------------------ |
| `0`    | Pitch bend. No spring: it stays until set back to 0   | −127–127                       |
| `1`–`5` | Mod, filter cutoff, resonance, filter envelope, key tracking | 0–127                 |
| `6`    | Filter type: LP12, LP24, BP, HP                       | 0–3                            |
| `7`–`11` | Vibrato, attack, decay, sustain, release            | 0–127                          |
| `12`   | Patch; 258 and up are the user sample slots           | 0–359                          |
| `13`   | Octave                                                | −2–2                           |
| `14`   | Arp tempo, BPM                                        | 40–240                         |

- Sound values set outside Free Play are kept and reach the sound engine on the way back in.
  Pitch bend is centred when Free Play is left.
- The octave belongs to the M0 disc, so it can only be set while Free Play is showing (the disc
  turns to it); the patch can't be set while the sound browser is open. In both cases the reply
  carries the unchanged value.
- `PARAM_SET` during a card sync is answered `NAK busy`.
- A dump of any page but 4 fits one reply. Page 4 takes two: 40 values, then 7.
- Notices start once a USB host has sent a `PARAM_*` request.
- Board A remembers only `PARAM_SET` for the repeat rule, and for 5 s: reads change nothing, so
  a resent one is simply answered again.

Page 2 ids (the MIDI / USB page's rows, in order):

| Id  | Parameter                                                          | Range |
| --- | ------------------------------------------------------------------ | ----- |
| `0` | Bluetooth MIDI                                                     | 0–1   |
| `1` | USB MIDI                                                           | 0–1   |
| `2` | MIDI channel                                                       | 1–16  |
| `3` | M0 feel: 101 detents, 9 detents, free, spring, 24 clicks           | 0–4   |
| `4` | M0 feature (sent to a PC): off, scroll, side scroll, pointer, CC 7 | 0–4   |
| `5`, `6` | The same for M1                                               | 0–4   |

- Bluetooth and USB can't both be on: turning one on while the other is on is refused as the
  page refuses it, and the reply carries the unchanged value. Turn the other off first.
- The disc laws reach the discs while the MIDI page is open, as on the device; elsewhere the mode
  showing owns them.
- Page 3 changes the volume of the mode showing, as M1 does in the mode menu. It is left
  unchanged in a mode with no volume (Settings) and while the mode menu is open. Capability bit 5
  says pages 2 and 3 exist; older Board A firmware answers `not-found`.

Page 4 ids (the Drum Looper), in runs of one id per step or voice:

| Id        | Parameter                                       | Range                                        |
| --------- | ----------------------------------------------- | -------------------------------------------- |
| `0`–`15`  | Steps 1–16: bit v set means voice v plays there | 0–127                                        |
| `16`      | Playing                                         | 0–1                                          |
| `17`      | Tempo, BPM                                      | 60–400                                       |
| `18`–`24` | Sound of voices 0–6                             | 0–20 built-in drum, 258–359 user sample slot |
| `25`–`31` | Volume of voices 0–6                            | 0–127                                        |
| `32`–`38` | Pan of voices 0–6                               | 0–127, 64 = centre                           |
| `39`–`45` | Pitch of voices 0–6, semitones                  | −12–12                                       |
| `46`      | Swing, percent                                  | 50–75, 50 = straight                         |

- It can be read in any mode, but set only while the Drum Looper is showing and the mode menu is
  closed: entering the mode loads its saved state over anything set before.
- While the page's sound menu is open, only the steps can be set. The tempo can't be set while M0
  is setting it or a MIDI host's clock leads.
- A sound between the two ranges, or a slot without a file, changes nothing. In every refused case
  the reply carries the unchanged value.
- Swing is the first 16th's share of each pair, so 67 is triplets. At fast tempos the MD-7 plays
  less of it than is set, to leave its disc 50 ms to reach the next step.
- There is no capability bit: older Board A firmware answers `not-found`. Firmware with the page
  but no swing ends the dump at `45`, and answers `not-found` for `46`.

Settings that reboot Board C (USB audio and USB MIDI) are applied 150 ms after the reply is
sent, so the host hears the result before the connection drops. The reply carries the new value,
so there is no `PARAM_CHANGED` for it; the host reconnects and reads the page again.

### 5.1 Playing an edited patch

An editor can have the keys play a patch as it is being changed, without writing to the card.
Board C answers.

| Cmd  | Name         | Request                                                      | Reply payload |
| ---- | ------------ | ------------------------------------------------------------ | ------------- |
| `2C` | `PATCH_EDIT` | `u14` patch (0–255), `u14` total length, `u14` offset, text  | none          |

- The text is a patch as `patches.txt` holds it ([patches_file.md](patches_file.md)), at most 1,024
  characters. It is ASCII, so it travels as it is, up to the end of the message. A longer text goes
  in order, in pieces with the same patch and total; offset 0 starts again.
- Once whole, the text is checked by the rules for `patches.txt` and stands in for the patch with
  its number. If that patch is on the keyboard it is loaded again at once, which ends notes held on
  it. It doesn't choose the patch: send Bank Select and Program Change for that.
- Total 0 with no text ends it, and the card's version or the factory's plays again.
- One patch is held at a time. It goes when another is sent, when a card goes in or out, at
  `SYNC_END` and at power off.
- `bad-format`: not a patch the device accepts, or more text than the total. `out-of-order`: not the
  piece that comes next; start again from offset 0.

## 6. SD card

### 6.1 Commands

| Cmd  | Name          | Request                                                 | Reply payload (after status)                                                                     |
| ---- | ------------- | ------------------------------------------------------- | ------------------------------------------------------------------------------------------------ |
| `20` | `CARD_INFO`   | —                                                       | `u7` mounted, `u35` total KiB, `u35` free KiB, `u35` volume serial, `str` volume label           |
| `21` | `LIST`        | `str` folder (`""` for the root), `u14` first entry     | `u14` total entries, `u7` count, count × (`u7` kind 0 file / 1 folder, `u35` size, `u35` FAT date-time, `str` name) |
| `22` | `HASH`        | `str` path                                              | `pack(32)` SHA-256 of the file                                                                   |
| `23` | `READ`        | `str` path, `u35` offset, `u14` length                  | `u35` offset, `blob`, `crc`                                                                       |
| `24` | `WRITE_BEGIN` | `str` path, `u35` size, `pack(32)` SHA-256              | —                                                                                                |
| `25` | `WRITE_CHUNK` | `u35` offset, `blob`, `crc`                             | `u35` offset                                                                                      |
| `26` | `WRITE_END`   | —                                                       | —                                                                                                |
| `27` | `WRITE_ABORT` | —                                                       | —                                                                                                |
| `28` | `DELETE`      | `str` path                                              | —                                                                                                |
| `29` | `RENAME`      | `str` from, `str` to                                    | —                                                                                                |
| `2A` | `SYNC_BEGIN`  | —                                                       | —                                                                                                |
| `2B` | `SYNC_END`    | —                                                       | —                                                                                                |
| `73` | `CARD_CHANGED`| notice                                                  | `str` path, or `""` for several                                                                  |
| `74` | `SYNC_STATE`  | notice                                                  | `u7` 0 ended, 1 active, 2 cancelled on the device                                                |

- `LIST` returns every entry except `.` and `..`, not only WAVs, and pages with "first entry", so
  folders of any size can be read. The device's own browser keeps its own limit.
- `READ` and `WRITE_CHUNK` carry at most "max chunk length" raw bytes (384 in this draft: the
  largest `WRITE_CHUNK` is then 459 bytes).
- `HASH` uses the ESP32-S3's SHA hardware. The host matches files by content, so it sends only
  files the card doesn't already have.

### 6.2 Writing a file

1. `WRITE_BEGIN` checks the path and free space, then opens `<path>.part`.
2. `WRITE_CHUNK`s follow in order. Each chunk's offset must equal the bytes written so far; a
   chunk whose offset and CRC match the last one written is a retry and is answered again.
3. `WRITE_END` checks the SHA-256 of the whole file against `WRITE_BEGIN`'s, then renames
   `<path>.part` over `<path>`. On a mismatch it deletes the part file and answers
   `NAK hash-mismatch`.

One write is open at a time. Anything that ends the session (`WRITE_ABORT`, `SYNC_END`, the host
going quiet, the user cancelling) deletes the part file. A cancelled write leaves the card as it
was.

### 6.3 Sync sessions

Card-changing commands (`WRITE_*`, `DELETE`, `RENAME`) work only between `SYNC_BEGIN` and
`SYNC_END`. Reading works at any time.

- `SYNC_BEGIN`: Board C stops sample playback and closes open banks, so writing never fights
  streaming. Board A shows "Syncing…", and any key cancels (`SYNC_STATE 2`).
- `SYNC_END`: Board C re-reads `load_info.json` and `patches.txt`, and Board A refreshes slot names and the kit, as
  at boot. One reload per sync, not per file.

A host updates `load_info.json` last, by writing a new file and renaming it over the old one, so a
sync that stops halfway leaves the previous manifest in place.

### 6.4 Rules for paths and sizes (untrusted input)

- Paths are relative, `/`-separated, ASCII, at most 63 characters, with no `..`, `\`, `:` or
  leading `/`. They pass the same check as `rel_path_ok` in `sd_card_bridge.cpp`.
- Writes are allowed only in the root and in `SETS/`; other folders are read-only over SysEx.
- `WRITE_BEGIN` refuses a file that would leave less than 1 MiB free.
- Every length and offset is checked before it is used. A message that doesn't parse exactly is
  answered `NAK bad-format` and changes nothing.

`CARD_CHANGED` is sent when the device itself writes the card (kit edit, trim, mic take), so an
editor showing the card sees it at once.

## 7. Screen mirror

The screen is 428 × 142 pixels in 16-bit colour. A frame is about 119 KB, and every pixel has to
cross the A → C UART (460 800 baud, about 46 KB/s, shared with everything else), so only redrawn
areas are sent, compressed and rate-limited. Nothing is sent unless a USB host has subscribed.

| Cmd  | Name               | Request / payload                                                                                                   |
| ---- | ------------------ | ------------------------------------------------------------------------------------------------------------------- |
| `18` | `SCREEN_SUBSCRIBE` | `u7` flags: bit 0 state, bit 1 tiles, bit 2 objects (tiles of format 3, wins over bit 1; firmware without it answers `bad-format`), `00` stops. Reply: status only. Asking with tiles on sends one whole frame, also when already subscribed |
| `19` | `MODE_SET`         | `u7` mode, numbered as below. Reply: `u7` mode. The MD-7 switches after it replies, as releasing Fn does; `not-found` for a mode its Fn menu doesn't list, `busy` while that menu, a card sync, calibration or diagnostics is running, `unknown-command` on older firmware |
| `71` | `SCREEN_STATE`     | notice: `u7` mode, `u7` page, `u7` highlighted row (`7F` none), `blob` UTF-8 text on screen, one line per `0A`     |
| `72` | `SCREEN_TILE`      | notice: `u14` frame, `u14` x, `u14` y, `u14` width, `u14` height, `u7` format, `blob` pixels, `crc`                 |

- Only a host on a cable (USB or Power In) can subscribe: a BLE host gets `not-supported`. There is
  one stream, and the last to subscribe has it. Bad flags or length get `bad-format`.
- **State** is the mode and page as Board A numbers them (mode: 0 Free Play, 1 Chord, 2 Looper,
  3 Beat & Sampler, 4 Sequencer, 5 Turntable, 6 MIDI, 7 Settings; page: 0 boot, 1 main, 2 effects,
  3 motor assign, 4 settings, 5 sound browser, 6 looper, 7 sequencer, 8 turntable, 9 turntable files,
  10 MIDI, 11 Beat & Sampler, 12 SD browser, 13 trim, 14 mic, 15 diagnostics, 16 firmware, 17 mode
  menu), the highlighted row where the page has one (Settings and the mode menu for now), and the
  text of every visible label in drawing order, one line each, at most 424 bytes. LVGL's icon
  glyphs and control characters are left out. It is sent when any of it changes, at most every
  250 ms, and it is the text an editor gives screen readers, which can't read pixels.
- **Tiles** come from Board A's LVGL flush callback, which copies each redrawn area into a shadow
  frame in PSRAM and marks the 16 × 16 cells it touches. A priority-1 task takes dirty cells (up
  to 8 side by side, split if they don't fit one message), encodes them and sends them. A cell
  redrawn again before it is sent stays one dirty bit, so a busy screen merges its redraws instead
  of queuing them. Subscribing to tiles has LVGL redraw the whole screen once, which fills the
  shadow and sends the whole frame.
- `frame` goes up by one per tile (modulo 16384). A host that sees a number skipped, or a tile
  failing its CRC, asks again (`SCREEN_SUBSCRIBE` with tiles on) and gets a whole frame.
- Formats: `0` is raw RGB565, little-endian, row by row. `1` was this draft's first palette format
  and is not sent. `2` is what the firmware sends: a count _n_ (1–16), _n_ RGB565 colours
  (little-endian), then codes covering the tile row by row (a code may cross rows):

  | Code        | Meaning                                                                     |
  | ----------- | --------------------------------------------------------------------------- |
  | `00`–`BF`   | high nibble _r_, low nibble _i_: _r_ + 1 (1–12) pixels of colour _i_        |
  | `C0`–`CF` L | 13 + L (13–268) pixels of colour (low nibble)                               |
  | `D0`–`DF`   | the next _k_ + 1 (1–16) pixels repeat the row above (_k_ the low nibble)    |
  | `E0`–`EF` L | the next 17 + (_k_ × 256 + L) (17–4112) pixels repeat the row above         |
  | `F0`–`FF` … | _k_ + 2 (2–17) pixels follow, two a byte, first in the high nibble          |

  "The row above" is the tile's own, so the first row can't use it. A tile with more than 16
  colours (anti-aliased text in several colours) keeps 16 of them, chosen so a small patch in a
  colour unlike the rest keeps its colour, and moves the other pixels to the nearest. Some
  anti-aliased edge pixels are then a shade off (in the captures below 0.1–4.4 % of pixels, at
  worst 80 of 255 in one channel); the device's own screen is untouched.

#### Format 3: objects

With bit 2 of `SCREEN_SUBSCRIBE`, Board A sends what LVGL draws rather than its pixels, and the
host draws it. It travels as `SCREEN_TILE` with the whole screen as its area, so `frame`, the CRC
and Board C work as for pixels. Objects sit in numbered slots, parents first, which is also
paint order. Only slots whose record changed are sent. After a subscribe the whole list goes.
Numbers are little-endian, colours RGB565.

| Bytes | Message |
| ----- | ------- |
| 1     | flags: `01` start again (forget every slot), `02` this completes a change, draw it |
| 1     | slots on the screen after this change (0-254) |
| ...   | per changed slot: slot (1), record length (2), record |

| Bytes | Record |
| ----- | ------ |
| 1     | kind (bits 0-2: 0 object, 1 label, 2 line, 3 arc, 4 bar, 5 hidden), bit 3 clips children to the rounded corners, bits 4-5 text align (0-1 left, 2 centre, 3 right) |
| 1     | style bits, saying which of the next fields follow |
| 1     | parent slot, always a lower one; 255 none |
| 8     | `s16` x, y from the parent's corner, `u16` width, height |
| 3     | if bit 0: background colour, opacity |
| 3     | if bit 4: gradient's second colour, direction (1 across, 2 down) |
| 4     | if bit 1: border width, colour, opacity |
| 2     | if bit 2: corner radius |
| 1     | if bit 3: opacity of the object and its children |
| ...   | label: font size, colour, UTF-8 text. Line: width, colour, opacity, rounded, then `s16` x, y per point. Arc: `s16` start, end, track start, track end, rotation, then width, colour, opacity of the value and of the track. Bar: `s16` value, min, max, colour, 1 if it fills from zero |

A hidden record is the kind byte alone. Objects behind an opaque full-screen overlay are left out.
A host drops changes until it has seen flag `01`, and a skipped `frame` means subscribing again.
One change begun before a subscribe can still arrive after it. Pictures (`lv_image`) and things
drawn in draw callbacks (the mic page's level meter) are not sent. `md7_display`
`main/mirror/screen_draw.h` is the source of truth.

### 7.1 Not getting in the way

The A → C UART carries every key, note, parameter and card-sync message, so the mirror is the first
thing to give way:

- **Rate cap**: 15 000 UART bytes a second, frame overhead included (a third of the link), with at
  most 1 KB saved up.
- **Yields**: Board A sends a piece only when its UART is idle (nothing buffered or on the wire) and
  nothing else went to Board C in the last 5 ms. So a key's note waits behind at most one piece:
  69 bytes, 1.5 ms.
- **Pauses** during a card sync and while Board C is away. The shadow keeps up meanwhile and the
  dirty cells wait, so nothing is lost.
- **Never blocks LVGL**: the flush only copies (and only while tiles are on); encoding runs in the
  priority-1 task.
- **Board C** puts a screen piece in its MIDI input queue only while three slots are free, so
  pieces never push out a reply or the host's notes. It sends screen notices only while a host
  is subscribed and has spoken in the last 3 s; otherwise it drops them and asks Board A to stop
  (so a restarted Board C silences a stream nobody asked it for). If a screen notice takes over
  50 ms to leave, it sends no screen notices for a second.

### 7.2 What it costs

Measured on the host (`make -C test/host bench` in `md7_display`) with the firmware's own
encoder, on the 21 screen captures in that repository's `docs/` (all 428 × 142):

| What                                         | UART bytes                    | At the 15 KB/s cap | At the whole link |
| -------------------------------------------- | ----------------------------- | ------------------ | ----------------- |
| Whole redraw (subscribe, page change)        | 7.0–12.8 KB, mean 9.6 KB      | 0.47–0.85 s        | 0.15–0.28 s       |
| A list or layout change (7 pairs)            | 2.2–7.4 KB                    | 0.15–0.49 s        | 0.05–0.16 s       |
| One knob and its value                       | 1.6 KB                        | 0.11 s             | 0.035 s           |
| The patch name in Free Play's header         | 1.2 KB                        | 0.08 s             | 0.026 s           |

A raw frame would be 121.6 KB. Encoding a whole frame takes 0.5 ms on a laptop core; Board A's
log prints the device's own figures every 10 s while streaming.

Simulating the UART with the stream running flat out (redrawing without end) and notes arriving at
random: with no mirror a note never waits; with it, a note waits 0.24 ms on average, 1.45 ms at the
99th percentile and 1.5 ms at most (one piece). Three-note chords wait at most 1.75 ms (the piece
plus the notes ahead of them). The quiet window changes little here, since the idle-line rule
already bounds the wait; it keeps the mirror out of bursts of other traffic.

On the MD-7 itself (`test/hw/screen_probe.swift`, USB MIDI, both boards on this firmware):

- Subscribing on the MIDI page: first tile after 67–77 ms, the whole screen after 0.62–0.67 s.
- Switching mode every 3 s for 30 s: about 950 tiles, 4.5 KB/s of SysEx on average, no skipped
  frame numbers or CRC failures, and the decoded picture matched the screen.
- Round trips through Board A (`PARAM_GET`, host → C → A → C → host) with the same mode switches:
  without the mirror mean 12.0–12.7 ms, 95th percentile 15.2–16.0 ms; with it 12.7–13.2 ms and
  15.4–15.7 ms. The worst case, about 200 ms, comes from the mode switches either way.
- Board A: the flush copy took at most 1.8 ms per 32-line strip; encoding a tile at most 4 ms on a
  still screen (longer in wall time while LVGL builds a page, since the task runs at priority 1).
- A host that goes quiet: the last notice came 2.98 s after it stopped talking, and Board A stopped
  sending.

**The UART is the limit** for whole redraws: a page change takes about half a second to appear in
the editor at the cap. Small changes appear within about 0.1 s. See §11.

## 8. Error codes

| Code | Name               | Meaning                                                  |
| ---- | ------------------ | -------------------------------------------------------- |
| `01` | `unknown-command`  | No such command                                          |
| `02` | `bad-format`       | Wrong length, a value out of range, or a bad string      |
| `03` | `bad-crc`          | A chunk or tile failed its CRC                           |
| `04` | `busy`             | Board A didn't answer in time, or another write is open  |
| `05` | `not-syncing`      | A card-changing command outside a sync session           |
| `06` | `invalid-path`     | The path breaks §6.4                                     |
| `07` | `not-found`        | No such file, folder, page or id                         |
| `08` | `no-space`         | Not enough free space                                    |
| `09` | `io-error`         | The SD card refused a read or write                      |
| `0A` | `hash-mismatch`    | `WRITE_END` found different contents                     |
| `0B` | `not-supported`    | This firmware lacks the capability                       |
| `0C` | `out-of-order`     | A chunk's offset isn't the next one                      |
| `0D` | `cancelled`        | The user cancelled the sync on the device                |
| `0E` | `bad-version`      | Unknown protocol version                                 |
| `0F` | `no-card`          | No SD card is mounted                                    |

## 9. Test vectors

Both the firmware's host tests (`test/host`) and an editor's tests should produce these exact
bytes. They were generated by a script and checked by decoding them again.

| Case                                                                     | Bytes                                                                                                                                                                                         |
| ------------------------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `pack(00 7F 80 FF 01 02 03 84)`                                          | `0C 00 7F 00 7F 01 02 03 01 04`                                                                                                                                                               |
| `crc` of ASCII `123456789` (`CBF43926`)                                  | `26 72 50 5F 0C`                                                                                                                                                                              |
| `s14(-1)`                                                                | `7F 3F`                                                                                                                                                                                       |
| `u35(1 000 000)`                                                         | `40 04 3D 00 00`                                                                                                                                                                              |
| `HELLO` request, seq 1 (host protocol 1, max 512)                        | `F0 7D 4D 37 01 01 01 01 00 04 F7`                                                                                                                                                            |
| `HELLO` reply (C 1.2.0, A 1.1.0, B unknown, caps `07`, max 512, chunk 384) | `F0 7D 4D 37 01 01 41 00 01 01 02 00 01 01 00 7F 7F 7F 07 00 00 04 00 03 F7`                                                                                                              |
| `PING`, seq 2                                                            | `F0 7D 4D 37 01 02 02 F7`                                                                                                                                                                     |
| Reply to seq 3, unknown command `2F`                                     | `F0 7D 4D 37 01 03 6F 01 F7`                                                                                                                                                                  |
| `PARAM_SET` page 0 id 1 = 100, seq 4                                     | `F0 7D 4D 37 01 04 11 00 01 64 40 F7`                                                                                                                                                         |
| Its reply (100 applied)                                                  | `F0 7D 4D 37 01 04 51 00 00 01 64 40 F7`                                                                                                                                                      |
| `PARAM_CHANGED` page 0 id 13 = −1                                        | `F0 7D 4D 37 01 00 70 00 0D 7F 3F F7`                                                                                                                                                         |
| `LIST "SETS"` from entry 0, seq 5                                        | `F0 7D 4D 37 01 05 21 53 45 54 53 00 00 00 F7`                                                                                                                                                |
| Its reply: 1 entry, file `A.JSON`, 300 bytes, date-time 0                | `F0 7D 4D 37 01 05 61 00 01 00 01 00 2C 02 00 00 00 00 00 00 00 00 41 2E 4A 53 4F 4E 00 F7`                                                                                                  |
| `WRITE_BEGIN "KICK.WAV"`, 12 bytes (`RIFF 24 00 00 00 WAVE`), seq 6      | `F0 7D 4D 37 01 06 24 4B 49 43 4B 2E 57 41 56 00 0C 00 00 00 00 50 61 60 7E 27 1F 58 6C 2D 76 4A 44 0B 25 39 4C 12 2C 6C 1C 45 69 34 4B 51 5D 03 12 7F 5D 0C 60 08 48 5F 2C 15 F7`        |
| `WRITE_CHUNK` offset 0, the same 12 bytes, seq 7                         | `F0 7D 4D 37 01 07 25 00 00 00 00 00 0C 00 00 52 49 46 46 24 00 00 00 00 57 41 56 45 71 36 57 42 08 F7`                                                                                      |
| Its reply                                                                | `F0 7D 4D 37 01 07 65 00 00 00 00 00 00 F7`                                                                                                                                                   |
| `SCREEN_TILE` frame 1 at 0,0, 32 × 1, format 1 (draft): 16 black then 16 white | `F0 7D 4D 37 01 00 72 01 00 00 00 00 00 20 00 01 00 01 07 00 78 02 00 00 7F 7F 70 71 7C 3E 23 23 0B F7`                                                                                |
| `SCREEN_TILE` frame 300 at 8,16, 4 × 2, format 2: black and white, codes `21 F1 01 00 D1` (3 white; 3 packed: black, white, black; 2 from the row above), so the rows are white white white black / white black white black | `F0 7D 4D 37 01 00 72 2C 02 08 00 10 00 04 00 02 00 02 0A 00 58 02 00 00 7F 7F 21 71 04 01 00 51 34 4D 02 1F 0A F7` |
| `SCREEN_SUBSCRIBE` state and tiles, seq 6                                | `F0 7D 4D 37 01 06 18 03 F7`                                                                                                                                                                  |
| Its reply                                                                | `F0 7D 4D 37 01 06 58 00 F7`                                                                                                                                                                  |

## 10. Building it, smallest first

1. **Framing and `HELLO`** on Board C, the buffer grown to 512 bytes, and a throughput test of
   `READ`/`WRITE_CHUNK` on a unit. If USB MIDI turns out far slower than ~30 KB/s, bulk file
   transfer may need another USB route, with SysEx kept for control. Measured (#11): 120–160 KB/s
   with 2–4 requests in flight, so SysEx stays.
2. **Card commands** on Board C (§6).
3. **The tunnel** (`CMD_HOST_REQ`/`RSP`) and the sync reload on Board A.
4. **Parameters**, page 0 and 1 first.
5. **Screen state, then tiles.** Built (F6); host-tested, not yet tried on a unit.

Separately, and needing no SysEx: Board C's folder listing over the UART stops at 32 entries
(`SD_LIST_MAX_ENTRIES`), so the device's own WAV browser can't reach files past the 32nd. Paging
that reply would fix it.

## 11. Open questions

- A device-ID byte, for several MD-7s behind one MIDI merge? Over USB each unit has its own port,
  so this draft leaves it out.
- Raise the A ↔ C UART above 460 800 baud for the screen mirror? Proposed, not applied: the UART
  is what limits whole redraws (§7.2). At 921 600 baud, with the same one-third cap, a page change
  would appear in about 0.25 s and a note would wait at most 0.75 ms behind a piece; at 2 000 000
  baud, about 0.12 s and 0.35 ms. It changes both boards at once (`UART_C_BAUD_DEFAULT` on Board A,
  the slave UART on Board C), so a board left on the old speed hears nothing, and the link runs on
  the pins of the old I²C bus, so it needs trying on a unit, with a look at the error counters,
  before it is chosen.
- Should BLE get card commands at all? It is much slower; this draft allows them but an editor
  would use USB.
- Recovery with several `WRITE_CHUNK`s in flight: the repeat rule covers only the last one, so a
  host that loses a reply mid-window restarts from the first unanswered offset. Should the device
  accept a chunk it already has as OK, rather than `out-of-order`?
