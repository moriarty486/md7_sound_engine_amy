# Edited patches: `patches.txt`

A text file in the root of the SD card with the user's own versions of factory patches. Each one
stands in for the factory patch with its number, in Free Play and on the sequencer's tracks. The
number and the name on the screen stay the factory's. The device only reads the file; an editor
writes it.

```
MD7-PATCHES 1
# Lines starting with # are ignored
0 v1w4a1,,0,1Zv0w20c2L1G4Z…
131 v2a0.5,0,0,1,0,0P0.25A0,0.001…
```

- The first line is exactly `MD7-PATCHES 1`. Without it the file is ignored.
- Every other line is a patch number, one space and that patch as AMY wire text, in the form of
  `main/amy/patches.h`. 0–127 are Juno-106 patches and 128–255 DX7 patches; 256 and 257 can't be
  replaced.
- Lines end in LF or CRLF. A text is at most 1,024 characters and the file at most 256 KiB.
- If a number is listed twice, the last valid line is used.

## When it is read

At boot, when a card is inserted, and at `SYNC_END`. If the patch on the keyboard changed, it is
loaded again at once. A sequencer track takes up a change when its patch is next loaded. Taking the
card out brings the factory patches back. A host can tell that the firmware reads the file from
capability bit 6 in `HELLO`.

## What is accepted

AMY trusts its wire text, so `main/patch_text.c` checks each line first. A line that fails is left
out and the factory patch plays. Only the letters the factory patches use are allowed, each with a
range for its values:

| Kind     | Oscillators | Letters                                     |
| -------- | ----------- | ------------------------------------------- |
| Juno-106 | 0–5         | `v a A B c d f F G L m R w`, and `x k` alone |
| DX7      | 0–7         | `v a A b f I L o O P w`                     |

Chains (`c`) only run upwards and only oscillator 1 modulates (`L`), so oscillators can't feed each
other in a loop. `test/host/test_patch_text.c` checks every factory patch against these rules.
