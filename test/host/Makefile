# Host tests for Board C code that has no ESP-IDF dependencies.
# Run from the repository root with: make -C test/host
#
# Built with AddressSanitizer and UndefinedBehaviorSanitizer, so an
# out-of-bounds read or write fails the run rather than passing silently.

CC ?= cc
CFLAGS ?= -std=c11 -D_DEFAULT_SOURCE -O1 -g -Wall -Wextra -Werror \
          -fsanitize=address,undefined -fno-omit-frame-pointer
MAIN := ../../main
BUILD := build

TESTS := $(BUILD)/test_midi_in_parse $(BUILD)/test_md7_sysex $(BUILD)/test_md7_card \
         $(BUILD)/test_md7_tunnel $(BUILD)/test_part_mix
SYSEX := $(MAIN)/md7_sysex.c $(MAIN)/md7_card.c $(MAIN)/patch_live.c $(MAIN)/patch_text.c
SYSEX_H := $(MAIN)/md7_sysex.h $(MAIN)/md7_card.h $(MAIN)/md7_wire.h \
           $(MAIN)/patch_live.h $(MAIN)/patch_text.h
TESTS += $(BUILD)/test_midi_clock $(BUILD)/test_patch_text $(BUILD)/test_patch_live

all: test

test: $(TESTS)
	@for t in $(TESTS); do ./$$t || exit 1; done

$(BUILD)/test_midi_in_parse: test_midi_in_parse.c $(MAIN)/midi_in_parse.c \
		$(MAIN)/midi_in_parse.h | $(BUILD)
	$(CC) $(CFLAGS) -I$(MAIN) -o $@ test_midi_in_parse.c $(MAIN)/midi_in_parse.c

$(BUILD)/test_part_mix: test_part_mix.c $(MAIN)/part_mix.c $(MAIN)/part_mix.h | $(BUILD)
	$(CC) $(CFLAGS) -I$(MAIN) -o $@ test_part_mix.c $(MAIN)/part_mix.c -lm

$(BUILD)/test_md7_sysex: test_md7_sysex.c $(SYSEX) $(SYSEX_H) | $(BUILD)
	$(CC) $(CFLAGS) -I$(MAIN) -o $@ test_md7_sysex.c $(SYSEX)

$(BUILD)/test_md7_card: test_md7_card.c $(SYSEX) $(SYSEX_H) | $(BUILD)
	$(CC) $(CFLAGS) -I$(MAIN) -o $@ test_md7_card.c $(SYSEX)

$(BUILD)/test_md7_tunnel: test_md7_tunnel.c $(MAIN)/md7_tunnel.c $(MAIN)/md7_tunnel.h \
		$(SYSEX) $(SYSEX_H) | $(BUILD)
	$(CC) $(CFLAGS) -I$(MAIN) -o $@ test_md7_tunnel.c $(MAIN)/md7_tunnel.c $(SYSEX)

$(BUILD)/test_patch_text: test_patch_text.c $(MAIN)/patch_text.c $(MAIN)/patch_text.h \
		$(MAIN)/amy/patches.h | $(BUILD)
	$(CC) $(CFLAGS) -I$(MAIN) -o $@ test_patch_text.c $(MAIN)/patch_text.c

$(BUILD)/test_patch_live: test_patch_live.c $(SYSEX) $(SYSEX_H) $(MAIN)/amy/patches.h | $(BUILD)
	$(CC) $(CFLAGS) -I$(MAIN) -o $@ test_patch_live.c $(SYSEX)

$(BUILD)/test_midi_clock: test_midi_clock.c $(MAIN)/midi_clock.c $(MAIN)/midi_clock.h | $(BUILD)
	$(CC) $(CFLAGS) -I$(MAIN) -o $@ test_midi_clock.c $(MAIN)/midi_clock.c

$(BUILD):
	mkdir -p $@

clean:
	rm -rf $(BUILD)

.PHONY: all test clean
