#pragma once

#include <stdint.h>

#include "protocols.h"
#include "fskdemod.h"

// Paradox 125 kHz, FSK2a RF/50, preamble 00001111 then Manchester-encoded
// data. 8-bit facility code + 16-bit card number + CRC-8/MAXIM checksum.
//
// 16-byte payload (emulation buffer and CLI representation):
//  [0]    facility code (8-bit)
//  [1-2]  card number (16-bit, big-endian)
//  [3]    checksum (CRC, informational)
//  [4-15] raw 96-bit stream (12 bytes, MSB-first)

#define PARADOX_DATA_SIZE 16
#define PARADOX_MAX_BITS  512
#define PARADOX_RAW_BITS  96

typedef struct {
    fsk_t *modem;

    uint8_t bits[PARADOX_MAX_BITS];
    uint16_t bit_len;

    uint8_t data[PARADOX_DATA_SIZE];
} paradox_codec_t;

extern const protocol paradox;

// Builds the 16-byte Paradox payload (fc, cn, crc, 96-bit raw stream).
bool paradox_encode_params_to_data(uint32_t fc, uint32_t cn, uint8_t *out);

// Packs the raw card stream into T5577 blocks (block 0 = config, 1-3 = data).
uint8_t paradox_t55xx_writer(uint8_t *buf, uint32_t *blks);
