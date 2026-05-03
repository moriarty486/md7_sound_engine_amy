/*
 * cdt.h - Eclipse CDT Parser support header
 *
 * This file is only included when __CDT_PARSER__ is defined,
 * which happens during Eclipse CDT indexing (not during actual compilation).
 * It provides platform defines so the CDT indexer can parse the code correctly.
 */

#ifndef CDT_H_
#define CDT_H_

/* Target: ESP32-S3 */
#define ESP32
#define ARDUINO_ESP32S3_DEV
#define ESP_PLATFORM
#define BOARD_HAS_PSRAM

/* Arduino framework */
#define ARDUINO 10813

/* ESP-IDF version */
#define ESP_IDF_VERSION_MAJOR 5
#define ESP_IDF_VERSION_MINOR 5
#define ESP_IDF_VERSION_PATCH 3

/* Chip features */
#define CHIP_FEATURE_EMB_FLASH
#define CHIP_FEATURE_WIFI_BGN
#define CHIP_FEATURE_BLE
#define CHIP_FEATURE_BT

/* Common types the CDT parser may need */
#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>

#endif /* CDT_H_ */
