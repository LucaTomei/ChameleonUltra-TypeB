#pragma once

#include <stdint.h>

#include "protocols.h"
#include "fskdemod.h"

// AWID 125 kHz, FSK2a, RF/50. Currently supports the common 26-bit format.
//
// 16-byte payload (emulation buffer and CLI representation):
//  [0]    format length (26)
//  [1]    facility code (8-bit)
//  [2-3]  card number (16-bit, big-endian)
//  [4-15] raw 96-bit AWID stream (12 bytes, MSB-first)

#define AWID_DATA_SIZE 16
#define AWID_MAX_BITS  512
#define AWID_RAW_BITS  96

typedef struct {
    fsk_t *modem;

    uint8_t bits[AWID_MAX_BITS];
    uint16_t bit_len;

    uint8_t data[AWID_DATA_SIZE];
} awid_codec_t;

extern const protocol awid;

// Encodes AWID parameters into the 16-byte payload (currently 26-bit only).
// Returns false on a NULL output or an unsupported format length.
bool awid_encode_params_to_data(uint8_t fmt_len, uint32_t fc, uint32_t cn, uint8_t *out);

// Packs the raw card stream into T5577 blocks (block 0 = config, 1-3 = data).
uint8_t awid_t55xx_writer(uint8_t *buf, uint32_t *blks);
