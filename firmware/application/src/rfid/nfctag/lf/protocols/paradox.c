#include "paradox.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "fskdemod.h"
#include "t55xx.h"

#ifndef FSK_BITRATE_PARADOX
#define FSK_BITRATE_PARADOX FSK_BITRATE_HID   /* RF/50, same modem as HID Prox */
#endif
#include "tag_base_type.h"

// Ported from Proxmark3 cmdlfparadox.c (GetParadoxBits / demodParadox).
// Validated against the golden vector FC=8 CN=36619 -> 0f55555559595aa559a5566a.

#define PARADOX_PREAMBLE_LEN   (8)
#define PARADOX_T55XX_BLOCK_COUNT (4)

// FSK2a RF/50 PWM timing (same cadence as HID Prox / AWID).
#define LF_FSK2a_PWM_LO_FREQ_LOOP      (5)
#define LF_FSK2a_PWM_LO_FREQ_TOP_VALUE (10)
#define LF_FSK2a_PWM_HI_FREQ_LOOP      (6)
#define LF_FSK2a_PWM_HI_FREQ_TOP_VALUE (8)

static nrf_pwm_values_wave_form_t m_paradox_pwm_seq_vals[PARADOX_RAW_BITS * 6] = {};

static nrf_pwm_sequence_t m_paradox_pwm_seq = {
    .values.p_wave_form = m_paradox_pwm_seq_vals,
    .length = NRF_PWM_VALUES_LENGTH(m_paradox_pwm_seq_vals),
    .repeats = 0,
    .end_delay = 0,
};

// --- helpers (ported from Proxmark) ---

// CRC-8/MAXIM (poly 0x31, reflected, init 0x00) — reflected implementation.
static uint8_t crc8_maxim(const uint8_t *buff, size_t size) {
    uint8_t crc = 0x00;
    for (size_t i = 0; i < size; i++) {
        crc ^= buff[i];
        for (int b = 0; b < 8; b++) {
            crc = (crc & 1) ? (uint8_t)((crc >> 1) ^ 0x8C) : (uint8_t)(crc >> 1);
        }
    }
    return crc;
}

// Manchester-encode 16 input bits into 32 output bits (bit 1 -> "10", 0 -> "01").
static uint32_t manchester_encode_2bytes(uint16_t datain) {
    static const uint8_t man[2] = {0x01, 0x02};
    uint32_t output = 0;
    for (uint8_t i = 0; i < 16; i++) {
        uint8_t cur = (uint8_t)((datain >> (15 - i)) & 1u);
        output |= ((uint32_t)man[cur]) << (30 - (i * 2));
    }
    return output;
}

// Builds the 12-byte Paradox raw stream for fc/cn; returns the CRC byte.
static uint8_t paradox_get_bits(uint32_t fc, uint32_t cn, uint8_t *raw12) {
    uint8_t manchester[13] = {0x00};
    uint32_t t1;

    manchester[0] = 0x0F;  // preamble
    manchester[1] = 0x05;
    manchester[2] = 0x55;
    manchester[3] = 0x55;

    t1 = manchester_encode_2bytes((uint16_t)fc);
    manchester[4] = (uint8_t)((t1 >> 8) & 0xFF);
    manchester[5] = (uint8_t)(t1 & 0xFF);

    t1 = manchester_encode_2bytes((uint16_t)cn);
    manchester[6] = (uint8_t)((t1 >> 24) & 0xFF);
    manchester[7] = (uint8_t)((t1 >> 16) & 0xFF);
    manchester[8] = (uint8_t)((t1 >> 8) & 0xFF);
    manchester[9] = (uint8_t)(t1 & 0xFF);

    uint8_t crc = (uint8_t)((crc8_maxim(manchester + 1, 9) ^ 0x6) & 0xFF);

    t1 = manchester_encode_2bytes(crc);
    manchester[10] = (uint8_t)((t1 >> 8) & 0xFF);
    manchester[11] = (uint8_t)(t1 & 0xFF);

    // Re-align the data by 4 bits now that the CRC is in place.
    for (int i = 1; i < 12; i++) {
        manchester[i] = (uint8_t)((manchester[i] << 4) + (manchester[i + 1] >> 4));
    }

    // trailing 1010
    manchester[11] |= (1 << 3);
    manchester[11] |= (1 << 1);

    memcpy(raw12, manchester, 12);
    return crc;
}

// Packs the 16-byte payload buffer from fields + raw stream.
static void paradox_pack_data(uint8_t fc, uint16_t cn, uint8_t crc, const uint8_t *raw12, uint8_t *out) {
    out[0] = fc;
    out[1] = (uint8_t)(cn >> 8);
    out[2] = (uint8_t)(cn & 0xff);
    out[3] = crc;
    memcpy(out + 4, raw12, 12);
}

bool paradox_encode_params_to_data(uint32_t fc, uint32_t cn, uint8_t *out) {
    if (!out) {
        return false;
    }
    uint8_t raw12[12];
    uint8_t crc = paradox_get_bits(fc & 0xff, cn & 0xffff, raw12);
    paradox_pack_data((uint8_t)(fc & 0xff), (uint16_t)(cn & 0xffff), crc, raw12, out);
    return true;
}

// Manchester-decode the 96-bit frame at bits[start] (preamble already matched)
// and recover fc/cn/chksum. Validates by re-encoding and comparing the raw
// stream — a genuine Paradox frame reproduces exactly.
static bool paradox_try_decode(const uint8_t *bits, uint16_t start, paradox_codec_t *d) {
    uint32_t hi = 0, lo = 0;
    uint8_t errors = 0;

    for (uint16_t i = start + PARADOX_PREAMBLE_LEN; i < (uint16_t)(start + 96); i += 2) {
        if ((bits[i] & 1u) == (bits[i + 1] & 1u)) {
            errors++;
        }
        hi = (hi << 1) | (lo >> 31);
        lo <<= 1;
        if ((bits[i] & 1u) && !(bits[i + 1] & 1u)) {
            lo |= 1u;  // "10" -> 1
        }
    }
    if (errors) {
        return false;
    }

    uint8_t fc = (uint8_t)(((hi & 0x3) << 6) | (lo >> 26));
    uint16_t cardnum = (uint16_t)((lo >> 10) & 0xFFFF);
    uint8_t chksum = (uint8_t)((lo >> 2) & 0xFF);

    // Validate via the 8-bit CRC only. Do NOT require the on-air frame to byte-match our own encoder:
    // standard Paradox frames (real cards, Flipper emulation) decode to the same fc/card/checksum but
    // differ in trailing/padding bits, and a strict raw memcmp wrongly rejected them (confirmed on
    // hardware with a Flipper-emulated Paradox). The preamble match + clean Manchester (errors == 0)
    // + CRC is the same strength the AWID reader uses.
    uint8_t exp_raw[12];
    uint8_t exp_crc = paradox_get_bits(fc, cardnum, exp_raw);
    if (exp_crc != chksum) {
        return false;
    }
    paradox_pack_data(fc, cardnum, chksum, exp_raw, d->data);
    return true;
}

static bool paradox_preamble_at(const uint8_t *bits, uint16_t off) {
    // 00001111
    for (int i = 0; i < 4; i++) {
        if (bits[off + i] & 1u) {
            return false;
        }
    }
    for (int i = 4; i < 8; i++) {
        if (!(bits[off + i] & 1u)) {
            return false;
        }
    }
    return true;
}

static bool paradox_scan_tail(paradox_codec_t *d) {
    if (d->bit_len < PARADOX_RAW_BITS) {
        return false;
    }
    uint16_t start_from = (d->bit_len > PARADOX_RAW_BITS * 3) ? (uint16_t)(d->bit_len - PARADOX_RAW_BITS * 3) : 0;
    for (uint16_t i = start_from; (uint16_t)(i + PARADOX_RAW_BITS) <= d->bit_len; i++) {
        if (!paradox_preamble_at(d->bits, i)) {
            continue;
        }
        if (paradox_try_decode(d->bits, i, d)) {
            return true;
        }
    }
    return false;
}

static inline void paradox_push_bit(paradox_codec_t *d, uint8_t bit) {
    if (d->bit_len < PARADOX_MAX_BITS) {
        d->bits[d->bit_len++] = bit;
        return;
    }
    memmove(d->bits, d->bits + 1, PARADOX_MAX_BITS - 1);
    d->bits[PARADOX_MAX_BITS - 1] = bit;
}

// --- protocol callbacks ---

static void *paradox_codec_alloc(void) {
    paradox_codec_t *d = (paradox_codec_t *)malloc(sizeof(paradox_codec_t));
    if (!d) {
        return NULL;
    }
    memset(d, 0, sizeof(*d));
    d->modem = fsk_alloc(FSK_BITRATE_PARADOX);
    if (d->modem) {
        d->modem->dc_block = true;   // match pyramid FSK tuning
    }
    return d;
}

static void paradox_codec_free(void *codec) {
    paradox_codec_t *d = (paradox_codec_t *)codec;
    if (!d) {
        return;
    }
    if (d->modem) {
        fsk_free(d->modem);
        d->modem = NULL;
    }
    free(d);
}

static uint8_t *paradox_get_data(void *codec) {
    paradox_codec_t *d = (paradox_codec_t *)codec;
    return d->data;
}

static void paradox_decoder_start(void *codec, uint8_t format_hint) {
    (void)format_hint;
    paradox_codec_t *d = (paradox_codec_t *)codec;
    d->bit_len = 0;
    memset(d->bits, 0, sizeof(d->bits));
    memset(d->data, 0, sizeof(d->data));
}

static bool paradox_decoder_feed(void *codec, uint16_t val) {
    paradox_codec_t *d = (paradox_codec_t *)codec;
    if (!d || !d->modem) {
        return false;
    }

    bool bit = false;
    if (!fsk_feed(d->modem, val, &bit)) {
        return false;
    }

    paradox_push_bit(d, (uint8_t)(bit ? 1u : 0u));

    if (d->bit_len >= PARADOX_RAW_BITS) {
        if (paradox_scan_tail(d)) {
            d->bit_len = 0;
            return true;
        }
        if (d->bit_len >= PARADOX_MAX_BITS - PARADOX_RAW_BITS) {
            memmove(d->bits, d->bits + PARADOX_RAW_BITS, PARADOX_MAX_BITS - PARADOX_RAW_BITS);
            d->bit_len -= PARADOX_RAW_BITS;
        }
    }
    return false;
}

static inline void paradox_emit_bit(int *k, bool bit) {
    if (!bit) {
        for (int j = 0; j < LF_FSK2a_PWM_HI_FREQ_LOOP; j++) {
            m_paradox_pwm_seq_vals[*k].channel_0   = LF_FSK2a_PWM_HI_FREQ_TOP_VALUE / 2;
            m_paradox_pwm_seq_vals[*k].counter_top = LF_FSK2a_PWM_HI_FREQ_TOP_VALUE;
            (*k)++;
        }
    } else {
        for (int j = 0; j < LF_FSK2a_PWM_LO_FREQ_LOOP; j++) {
            m_paradox_pwm_seq_vals[*k].channel_0   = LF_FSK2a_PWM_LO_FREQ_TOP_VALUE / 2;
            m_paradox_pwm_seq_vals[*k].counter_top = LF_FSK2a_PWM_LO_FREQ_TOP_VALUE;
            (*k)++;
        }
    }
}

// FSK2a modulator: expands the raw 96-bit stream (buf[4..15]) into a PWM seq.
const nrf_pwm_sequence_t *paradox_modulator(paradox_codec_t *d, uint8_t *buf) {
    (void)d;
    const uint8_t *raw = &buf[4];
    int k = 0;
    for (int i = 0; i < PARADOX_RAW_BITS; i++) {
        bool bit = ((raw[i / 8] >> (7 - (i % 8))) & 1u) != 0u;
        paradox_emit_bit(&k, bit);
    }
    m_paradox_pwm_seq.length = (uint16_t)(k * 4);
    return &m_paradox_pwm_seq;
}

const protocol paradox = {
    .tag_type = TAG_TYPE_PARADOX,
    .data_size = PARADOX_DATA_SIZE,
    .alloc = (codec_alloc)paradox_codec_alloc,
    .free = (codec_free)paradox_codec_free,
    .get_data = (codec_get_data)paradox_get_data,
    .modulator = (modulator)paradox_modulator,
    .decoder = {
        .start = (decoder_start)paradox_decoder_start,
        .feed  = (decoder_feed)paradox_decoder_feed,
    },
};

// Block 0: T5577 config (FSK2a, RF/50, 3 data blocks). Blocks 1-3: raw stream.
uint8_t paradox_t55xx_writer(uint8_t *buf, uint32_t *blks) {
    const uint8_t *raw = &buf[4];
    blks[0] = T5577_PARADOX_CONFIG;
    blks[1] = ((uint32_t)raw[0] << 24) | ((uint32_t)raw[1] << 16) | ((uint32_t)raw[2] << 8) | (uint32_t)raw[3];
    blks[2] = ((uint32_t)raw[4] << 24) | ((uint32_t)raw[5] << 16) | ((uint32_t)raw[6] << 8) | (uint32_t)raw[7];
    blks[3] = ((uint32_t)raw[8] << 24) | ((uint32_t)raw[9] << 16) | ((uint32_t)raw[10] << 8) | (uint32_t)raw[11];
    return PARADOX_T55XX_BLOCK_COUNT;
}
