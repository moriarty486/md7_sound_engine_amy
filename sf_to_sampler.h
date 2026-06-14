/*
 * Copyright (c) 2024 Marcel Licence
 *
 * This program is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * This program is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with this program.  If not, see <http://www.gnu.org/licenses/>.
 *
 * Dieses Programm ist Freie Software: Sie können es unter den Bedingungen
 * der GNU General Public License, wie von der Free Software Foundation,
 * Version 3 der Lizenz oder (nach Ihrer Wahl) jeder neueren
 * veröffentlichten Version, weiter verteilen und/oder modifizieren.
 *
 * Dieses Programm wird in der Hoffnung bereitgestellt, dass es nützlich sein wird, jedoch
 * OHNE JEDE GEWÄHR,; sogar ohne die implizite
 * Gewähr der MARKTFÄHIGKEIT oder EIGNUNG FÜR EINEN BESTIMMTEN ZWECK.
 * Siehe die GNU General Public License für weitere Einzelheiten.
 *
 * Sie sollten eine Kopie der GNU General Public License zusammen mit diesem
 * Programm erhalten haben. Wenn nicht, siehe <https://www.gnu.org/licenses/>.
 */

/**
 * @file sf_to_sampler.h
 * @author Marcel Licence
 * @data 09.12.2023
 *
 * @brief   Function implementation to transfer soundfonts to sampler
 */


#ifndef SF_TO_SAMPLER_H_
#define SF_TO_SAMPLER_H_


/*
 * includes
 */
#include "fs/fs_access.h"


/*
 * function declarations
 */
void SF2ToSmpl_LoadCompleteSoundFont(fs_id_t fs_id, const char *filename);

/**
 * Load a complete soundfont, iterating presets in the given order.
 * This allows sorting by MIDI wPreset so program 0 = lowest preset
 * number (e.g. "Piano 1") regardless of phdr file order.
 *
 * @param fs_id      Filesystem ID (FS_ID_SD_MMC)
 * @param filename   Path to .sf2 file
 * @param indices    Sorted array of preset indices to load
 * @param count      Number of presets to load (max 4)
 */
void SF2ToSmpl_LoadCompleteSoundFontSorted(fs_id_t fs_id, const char *filename,
                                            const uint8_t *indices, uint8_t count);

/**
 * Load a single preset from a soundfont.
 * Only one program (program 0) is created — much lighter than
 * loading all presets.  Use preset_idx = file-order phdr index.
 */
void SF2ToSmpl_LoadSinglePreset(fs_id_t fs_id, const char *filename,
                                 uint32_t preset_idx);

void SF2ToSmpl_LoadAllSamplesFromSF(fs_id_t fs_id, const char *filename);
void SF2ToSmpl_LoadCompleteSoundFont(void);
void SF2ToSmpl_LoadAllInstruments(void);
void SF2ToSmpl_LoadAllInstrumentsMulti(void);
void SF2ToSmpl_LoadAllInstrumentsFromSF(fs_id_t fs_id, const char *filename);
void SF2ToSmpl_LoadAllInstrumentsMultiFromSF(fs_id_t fs_id, const char *filename);
void SF2ToSmpl_LoadCompleteSoundFont(fs_id_t fs_id, const char *filename);


#endif /* SF_TO_SAMPLER_H_ */
