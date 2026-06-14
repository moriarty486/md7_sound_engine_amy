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
 * @file sf_to_sampler.cpp
 * @author Marcel Licence
 * @data 09.12.2023
 *
 * @brief   Implementation of function helping to push samples from soundfont into the sampler
 */


#ifdef __CDT_PARSER__
#include <cdt.h>
#endif


/*
 * includes
 */
#include <Arduino.h>

#include "config.h"
#include "sf_to_sampler.h"
#include "fs/fs_access.h"

#include <ml_types.h>
#include <ml_status.h>
#include <ml_soundfont.h>
#include <ml_sampler.h>


//#define SF2_INFO_MESSAGES  /* disabled for speed — uncomment for debug */

/*
 * data types
 */
union wavSampleS16
{
    uint8_t data[8192];   /* 8 KB read buffer (was 256 — 32× faster) */
    Q1_14 samples[4096];
};


/*
 * static function declarations
 */
static void TransferSampleData(uint32_t start, uint32_t end);
static void LoadAllSamples(void);
static void LoadSampleFromInfo(struct instrLoadInfo_s *info);


/*
 * static function definitions
 */
static void TransferSampleData(uint32_t start, uint32_t end)
{
    Sampler_StartTransfer();
    uint32_t data_to_read = (end - start) * 2;
    fileSeekTo((start) * 2 /* + sampleDataFileOffset */);

    /* Heap-allocate — 8 KB on the UART RX task stack (12 KB) would
     * overflow and corrupt the sampler's internal state, causing
     * audible static during playback. */
    wavSampleS16 *sampleData = (wavSampleS16 *)malloc(sizeof(wavSampleS16));
    if (!sampleData) {
        Sampler_EndTransfer();
        return;
    }
    uint32_t bytesRead;

    while (data_to_read > 0)
    {
        if (data_to_read >= sizeof(sampleData->data))
        {
            bytesRead = readBytes(sampleData->data, sizeof(sampleData->data));
        }
        else
        {
            bytesRead = readBytes(sampleData->data, data_to_read);
        }
        if (Sampler_AddSamples(sampleData->samples, bytesRead / 2))
        {
            //Serial.printf("added %d samples, %u left\n", bytesRead, data_to_read);
        }
        else
        {
#ifdef SF2_INFO_MESSAGES
            Serial.printf("Failed to add %" PRIu32 " samples, %" PRIu32 " left\n", bytesRead, data_to_read);
#endif
            break;
        }
        data_to_read -= bytesRead;
    }
    Sampler_EndTransfer();
    free(sampleData);
}

static void LoadAllSamples(void)
{
    struct sf2_soundfont_info_s *offset = ML_SF2_GetSoundFontInfo();

    TransferSampleData(offset->smpl / 2, offset->smpl / 2 + offset->smpl_cnt / 2);

    for (uint32_t i = 0; i < offset->shdr_cnt - 1; i++)
    {
        struct instrLoadInfo_s info;
        if (ML_SF2_LoadSamplesFromInfo(i, &info))
        {
            LoadSampleFromInfo(&info);
            Sampler_InstrumentDone();
        }
    }
}

static void SF2ToSmpl_LoadAllInstrumentsMultiCB(struct instrLoadInfo_s *infoPtr)
{
#ifdef SF2_INFO_MESSAGES
    Serial.printf("Instrument found: %s\n", infoPtr->name);
    Serial.printf("sample modus: %" PRIu8 "\n", infoPtr->sampleModus);
    Serial.printf("startLoop: %" PRIu32 "\n", infoPtr->startLoop);
    Serial.printf("endLoop: %" PRIu32 "\n", infoPtr->endLoop);
    Serial.printf("start: %" PRIu32 "\n", infoPtr->start);
    Serial.printf("end: %" PRIu32 "\n", infoPtr->end);
#endif
    LoadSampleFromInfo(infoPtr);
}

static void LoadSampleFromInfo(struct instrLoadInfo_s *info)
{
    static int load_cnt = 0;
    printf("[SMPL_LOAD] #%d  start=%" PRIu32 " end=%" PRIu32
           " root=%d  keyLo=%d keyHi=%d  velLo=%d velHi=%d  tune=%d\n",
           load_cnt++, info->start, info->end,
           info->rootKey,
           info->keyRange.lowest, info->keyRange.highest,
           info->velRange.lowest, info->velRange.highest,
           info->tune);

    if ((info->start == 0) && (info->end == 0))
    {
        return;
    }

    if (Sampler_NewSample())
    {

        Sampler_NewSampleSetRange(info->start, info->end);

        if ((info->sampleModus == 1) || (info->sampleModus == 3))
        {
            if ((info->startLoop != info->start) || (info->endLoop != info->end))
            {
                info->start += 1;
                printf("loop: %" PRIu32 " - %" PRIu32 "\n", info->startLoop - info->start, info->endLoop - info->start);
                Sampler_NewSampleSetLoop(info->startLoop, info->endLoop);
            }
            Sampler_SetLoopMode(info->sampleModus);
        }

        Sampler_SetExclusiveClass(info->exClass);
        Sampler_SetPitch(info->rootKey, info->sampleRate, info->tune);
#ifdef MULTIPLE_SAMPLE_PER_INSTRUMENT
        Sampler_SetKeyRange(info->keyRange.lowest, info->keyRange.highest);
        Sampler_SetVelRange(info->velRange.lowest, info->velRange.highest);
#endif

        {
            float holdVolEnv_f = info->decayVolEnv;
            holdVolEnv_f /= 1200;
            holdVolEnv_f = pow(2, holdVolEnv_f);

            /* time normalized by sample rate */
            holdVolEnv_f *= ((float)SAMPLE_RATE);

            /* multiplication count to min 16 bit value */
            holdVolEnv_f = pow(1.0f / 32736.0f, 1.0 / holdVolEnv_f);

            //pow(1.0/32736.0, 1/(holdVolEnv_f*SAMPLE_RATE));

            /* normalize */
            holdVolEnv_f *= 2147483648.0f;

            Sampler_SetHold((uint32_t)holdVolEnv_f);
        }

        {
            float releaseVolEnv_f = info->releaseVolEnv;
            releaseVolEnv_f /= 1200;
            releaseVolEnv_f = pow(2, releaseVolEnv_f);

            /* time normalized by sample rate */
            releaseVolEnv_f *= ((float)SAMPLE_RATE);

            /* multiplication count to min 16 bit value */
            releaseVolEnv_f = pow(1.0f / 32736.0f, 1.0 / releaseVolEnv_f);

            //pow(1.0/32736.0, 1/(releaseVolEnv_f*SAMPLE_RATE));

            /* normalize */
            releaseVolEnv_f *= 2147483648.0f;

            Sampler_SetRelease((uint32_t)releaseVolEnv_f);
        }


        Sampler_FinishSample();
    }
    else
    {
        /* Precompiled library hardcap: 239 samples max.
         * Silently skip — only top 1-2 piano keys affected. */
    }
}


/*
 * extern function definitions
 */
void SF2ToSmpl_LoadAllInstrumentsMulti(void)
{
    struct sf2_soundfont_info_s *offset = ML_SF2_GetSoundFontInfo();

    TransferSampleData(offset->smpl / 2, offset->smpl / 2 + offset->smpl_cnt / 2);

    for (uint32_t i = 0; i < offset->inst_cnt - 1; i++)
    {

        if (ML_SF2_GetInstrumentInfoMultiBag(i, SF2ToSmpl_LoadAllInstrumentsMultiCB))
        {
            Sampler_InstrumentDone();
        }
        else
        {
#ifdef SF2_INFO_MESSAGES
            Serial.printf("loadInstr failed!\n");
#endif
        }
    }
}

void SF2ToSmpl_LoadAllInstruments(void)
{
    struct sf2_soundfont_info_s *offset = ML_SF2_GetSoundFontInfo();

    TransferSampleData(offset->smpl / 2, offset->smpl / 2 + offset->smpl_cnt / 2);

    for (uint32_t i = 0; i < offset->inst_cnt - 1; i++)
    {
        struct instrLoadInfo_s info;
        if (ML_SF2_GetInstrumentInfo(i, &info))
        {
            LoadSampleFromInfo(&info);
            Sampler_InstrumentDone();
        }
        else
        {
#ifdef SF2_INFO_MESSAGES
            Serial.printf("loadInstr failed!\n");
#endif
        }
    }
}

void SF2ToSmpl_LoadCompleteSoundFont(void)
{
    struct sf2_soundfont_info_s *offset = ML_SF2_GetSoundFontInfo();

    TransferSampleData(offset->smpl / 2, offset->smpl / 2 + offset->smpl_cnt / 2);

    for (uint32_t i = 0; i < offset->phdr_cnt - 1; i++)
    {
        if (ML_SF2_LoadPresetMultiBag(i, LoadSampleFromInfo))
        {
            Sampler_InstrumentDone();
        }
        else
        {
#ifdef SF2_INFO_MESSAGES
            Serial.printf("loadPresetMultiBag failed!\n");
#endif
        }
    }
}

void SF2ToSmpl_LoadAllInstrumentsFromSF(fs_id_t fs_id, const char *filename)
{
    if (FS_OpenFile(fs_id, filename))
    {
        SF2ToSmpl_LoadAllInstruments();
        FS_CloseFile();

        Status_ValueChangedStr("Instruments from Soundfont", "Loaded", filename);
    }
    else
    {
        Status_ValueChangedStr("Instruments from Soundfont", "Loading failed!", filename);
    }
}

void SF2ToSmpl_LoadAllInstrumentsMultiFromSF(fs_id_t fs_id, const char *filename)
{
    if (FS_OpenFile(fs_id, filename))
    {
        SF2ToSmpl_LoadAllInstrumentsMulti();
        FS_CloseFile();

        Status_ValueChangedStr("Instruments from Soundfont", "Loaded", filename);
    }
    else
    {
        Status_ValueChangedStr("Instruments from Soundfont", "Loading failed!", filename);
    }
}

void SF2ToSmpl_LoadCompleteSoundFont(fs_id_t fs_id, const char *filename)
{
    if (FS_OpenFile(fs_id, filename))
    {
        SF2ToSmpl_LoadCompleteSoundFont();
        FS_CloseFile();

        Status_ValueChangedStr("Complete Soundfont", "Loaded", filename);
    }
    else
    {
        Status_ValueChangedStr("Complete Soundfont", "Loading failed!", filename);
    }
}

void SF2ToSmpl_LoadCompleteSoundFontSorted(fs_id_t fs_id, const char *filename,
                                            const uint8_t *indices, uint8_t count)
{
    if (!FS_OpenFile(fs_id, filename)) {
        Status_ValueChangedStr("Complete Soundfont", "Loading failed!", filename);
        return;
    }

    struct sf2_soundfont_info_s *offset = ML_SF2_GetSoundFontInfo();

    /* Load all sample data first (same as unsorted path) */
    TransferSampleData(offset->smpl / 2, offset->smpl / 2 + offset->smpl_cnt / 2);

    /* Load presets in the caller-specified order */
    for (uint8_t i = 0; i < count; i++) {
        uint32_t preset_idx = indices[i];
        if (preset_idx < offset->phdr_cnt - 1) {
            if (ML_SF2_LoadPresetMultiBag(preset_idx, LoadSampleFromInfo)) {
                Sampler_InstrumentDone();
            }
        }
    }

    FS_CloseFile();
    Status_ValueChangedStr("Complete Soundfont", "Loaded", filename);
}

void SF2ToSmpl_LoadSinglePreset(fs_id_t fs_id, const char *filename,
                                 uint32_t preset_idx)
{
    if (!FS_OpenFile(fs_id, filename)) {
        Status_ValueChangedStr("Single Preset", "Loading failed!", filename);
        return;
    }

    struct sf2_soundfont_info_s *offset = ML_SF2_GetSoundFontInfo();

    printf("[LOAD_SINGLE] file=%s  preset_idx=%" PRIu32
           "  phdr_cnt=%" PRIu32 "  inst_cnt=%" PRIu32
           "  smpl_cnt=%" PRIu32 "\n",
           filename, preset_idx,
           offset->phdr_cnt, offset->inst_cnt,
           offset->smpl_cnt);

    /* ── Print preset bag indices (phdr parse) ── */
    {
        /* The phdr records are at a known offset after the phdr chunk
         * header.  We'll re-parse quickly to get bag indices. */
        fileSeekTo(12);
        uint8_t ck[8];
        uint32_t phdr_pos = 0, phdr_size = 0;
        while (readBytes(ck, 8) == 8) {
            uint32_t ck_sz = (uint32_t)ck[4] | ((uint32_t)ck[5] << 8)
                           | ((uint32_t)ck[6] << 16) | ((uint32_t)ck[7] << 24);
            if (memcmp(ck, "phdr", 4) == 0) { phdr_pos = getStaticPos(); phdr_size = ck_sz; break; }
            if (memcmp(ck, "LIST", 4) == 0) { fileSeekTo(getStaticPos() + 4); continue; }
            fileSeekTo(getStaticPos() + ck_sz);
        }
        if (phdr_size >= 38) {
            uint32_t total = phdr_size / 38;
            uint32_t limit = (total < 12) ? total : 12;
            printf("[PHDR] %" PRIu32 " presets:\n", total - 1);
            for (uint32_t i = 0; i < limit; i++) {
                uint8_t rec[38];
                fileSeekTo(phdr_pos + i * 38);
                if (readBytes(rec, 38) == 38) {
                    char name[21] = {0};
                    memcpy(name, rec, 20);
                    uint16_t wPreset = (uint16_t)rec[0x14] | ((uint16_t)rec[0x15] << 8);
                    uint16_t wBank   = (uint16_t)rec[0x16] | ((uint16_t)rec[0x17] << 8);
                    uint16_t bagNdx  = (uint16_t)rec[0x18] | ((uint16_t)rec[0x19] << 8);
                    const char *term = (wPreset == 0xFFFF && wBank == 0xFFFF)
                                       ? " (EOP)" : "";
                    printf("[PHDR]   #%" PRIu32 " \"%s\"  preset=%d bank=%d"
                           "  bagNdx=%u%s\n",
                           i, name, wPreset, wBank, bagNdx, term);
                }
            }
        }
    }

    if (preset_idx >= offset->phdr_cnt - 1) {
        printf("[LOAD_SINGLE] BAD preset_idx >= phdr_cnt-1 (%" PRIu32 ")\n",
               offset->phdr_cnt - 1);
        FS_CloseFile();
        return;
    }

    /* ── Dump instrument names by scanning the inst chunk ── */
    {
        /* Rewind and scan for 'inst' chunk */
        fileSeekTo(12);  /* skip RIFF header */
        uint8_t ck[8];
        uint32_t inst_size = 0;
        uint32_t inst_pos = 0;
        while (readBytes(ck, 8) == 8) {
            uint32_t ck_sz = (uint32_t)ck[4] | ((uint32_t)ck[5] << 8)
                           | ((uint32_t)ck[6] << 16) | ((uint32_t)ck[7] << 24);
            if (memcmp(ck, "inst", 4) == 0) {
                inst_size = ck_sz;
                inst_pos = getStaticPos();
                break;
            }
            if (memcmp(ck, "LIST", 4) == 0) { fileSeekTo(getStaticPos() + 4); continue; }
            fileSeekTo(getStaticPos() + ck_sz);
        }
        if (inst_size >= 22) {
            uint32_t inst_cnt = inst_size / 22;  /* 22 = 20 name + 2 bagIdx */
            printf("[INSTS] %" PRIu32 " instruments:\n", inst_cnt);
            for (uint32_t i = 0; i < inst_cnt && i < 20; i++) {
                uint8_t rec[22];
                fileSeekTo(inst_pos + i * 22);
                if (readBytes(rec, 22) == 22) {
                    char name[21] = {0};
                    memcpy(name, rec, 20);
                    uint16_t bagIdx = (uint16_t)rec[20] | ((uint16_t)rec[21] << 8);
                    printf("[INSTS]   #%" PRIu32 " \"%s\"  bagIdx=%u\n",
                           i, name, bagIdx);
                }
            }
        }
        /* Seek back to where we were (ML_SF2_GetSoundFontInfo may have
         * left the file pointer wherever — TransferSampleData handles
         * its own seek, but we should be safe since we seek inside it) */
    }

    TransferSampleData(offset->smpl / 2, offset->smpl / 2 + offset->smpl_cnt / 2);

    printf("[LOAD_SINGLE] samples transferred, loading preset %" PRIu32 "...\n",
           preset_idx);
    if (ML_SF2_LoadPresetMultiBag(preset_idx, LoadSampleFromInfo)) {
        Sampler_InstrumentDone();
        printf("[LOAD_SINGLE] preset loaded OK, InstrumentDone called\n");
    } else {
        printf("[LOAD_SINGLE] LoadPresetMultiBag FAILED\n");
    }

    FS_CloseFile();
    Status_ValueChangedStr("Single Preset", "Loaded", filename);
}

void SF2ToSmpl_LoadAllSamplesFromSF(fs_id_t fs_id, const char *filename)
{
    if (FS_OpenFile(fs_id, filename))
    {
        LoadAllSamples();
        FS_CloseFile();

        Status_ValueChangedStr("Samples from Soundfont", "Loaded", filename);
    }
    else
    {
        Status_ValueChangedStr("Samples from Soundfont", "Loading failed!", filename);
    }
}

/**
 *  @brief Handler for soundfont preset indications
 */
void sf2_preset_indication(union preset_hdr_s *preset, uint32_t idx)
{
    printf("[PRESET] #%" PRIu32 " name=\"%s\" preset=%d bank=%d\n",
           idx, preset->presetName, preset->preset, preset->bank);
}

/**
 *  @brief Handler for soundfont sample indications
 */
void sf2_sample_indication(union sf2_sample_hdr_s *sample, uint32_t idx)
{
#ifdef SF2_INFO_MESSAGES
    char sampleName[21] = {0};
    memcpy(sampleName, sample->sampleName, 20);
    Serial.printf("sampleName[%" PRIu32 "]: %s\n", idx, sampleName);
    Serial.printf("  start: %" PRIu32 "\n", sample->start);
    Serial.printf("  end: %" PRIu32 "\n", sample->end);
    Serial.printf("  startLoop: %" PRIu32 "\n", sample->startLoop);
    Serial.printf("  endLoop: %" PRIu32 "\n", sample->endLoop);
    Serial.printf("  sampleRate: %" PRIu32 "\n", sample->sampleRate);
    Serial.printf("  originalPitch: %d\n", sample->originalPitch);
    Serial.printf("  pitchCorrection: %d\n", sample->pitchCorrection);
    Serial.printf("  sampleLink: %d\n", sample->sampleLink);
    Serial.printf("  sampleType: %d\n", sample->sampleType);
#else
    (void)sample;
    (void)idx;
#endif
}

/**
 * @brief Will be called when a soundfont will be parsed and a sample will be identified
 *
 * @param inst
 * @param idx
 */
void sf2_instrument_indication(union SF2Instrument_u *inst, uint32_t idx)
{
    char instName[21] = {0};
    strncpy(instName, inst->name, 20);
    printf("[INST] #%" PRIu32 " name=\"%s\" bagIndex=%u\n",
           idx, instName, inst->bagIndex);
}

/**
 *  @brief Handler for soundfont sample tag indication
 */
void sf2_sdta_smpl_indication(uint32_t len)
{
#ifdef SF2_INFO_MESSAGES
    Serial.printf("Sample in file at %" PRIu32 "\n", getStaticPos());
    Serial.printf("    len %" PRIu32 "\n", len);
#else
    (void)len;
#endif
}

void sf2_preset_bag_indication(union SF2PresetBag_u *pbag)
{
#ifdef SF2_INFO_MESSAGES
    Serial.printf("preset bag:\n");
    Serial.printf("  generatorIndex: %u\n", pbag->generatorIndex);
    Serial.printf("  modulatorIndex: %u\n", pbag->modulatorIndex);
#else
    (void)pbag;
#endif
}

void sf2_preset_modulator_indication(union SF2PresetModulator_u *pmod)
{
#ifdef SF2_INFO_MESSAGES
    Serial.printf("preset modulator:\n");
    Serial.printf("  sourceOperator: %u\n", pmod->sourceOperator);
    Serial.printf("  destinationOperator: %u\n", pmod->destinationOperator);
    Serial.printf("  amount: %d\n", pmod->amount);
    Serial.printf("  amountSourceOperator: %u\n", pmod->amountSourceOperator);
    Serial.printf("  transportOperator: %u\n", pmod->transportOperator);
#else
    (void)pmod;
#endif
}

void sf2_preset_generator_indication(union SF2PresetGenerator_u *pgen, uint32_t idx)
{
#ifdef SF2_INFO_MESSAGES
    Serial.printf("preset generator[%" PRIu32 "]:\n", idx);
    Serial.printf("  generatorIndex: %u\n", pgen->generatorIndex);
    Serial.printf("  amount: %d\n", pgen->amount);
#else
    (void)pgen;
    (void)idx;
#endif
}

void sf2_instrument_bag_indication(union SF2InstrumentBag_u *ibag, uint32_t idx)
{
#ifdef SF2_INFO_MESSAGES
    Serial.printf("instrument bag[%" PRIu32 "]:\n", idx);
    Serial.printf("  generatorIndex: %u\n", ibag->generatorIndex);
    Serial.printf("  modulatorIndex: %u\n", ibag->modulatorIndex);
#else
    (void)ibag;
    (void)idx;
#endif
}

void sf2_instrument_generator_indication(union SF2InstrumentGenerator_u *igen, uint32_t idx)
{
#ifdef SF2_INFO_MESSAGES
    Serial.printf("instrument generator[%" PRIu32 "]:\n", idx);
    Serial.printf("  ioperator: %u\n", igen->ioperator);
    Serial.printf("  amount: %u\n", igen->amount);
#else
    (void)igen;
    (void)idx;
#endif
}

