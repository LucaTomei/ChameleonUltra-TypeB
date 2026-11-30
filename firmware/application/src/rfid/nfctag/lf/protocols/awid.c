#include "awid.h"

#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "fskdemod.h"
#include "t55xx.h"

#ifndef FSK_BITRATE_AWID
#define FSK_BITRATE_AWID FSK_BITRATE_HID   /* RF/50, same modem as HID Prox */
#endif
#include "tag_base_type.h"

// AWID is FSK2a, RF/50 — the same modem HID Prox uses. The on-air frame is
// 96 bits: an 8-bit preamble (0x01) followed by 88 bits that carry a 66-bit
// payload with a group parity bit added after every 3 payload bits (4-bit
// groups, odd parity per group). The 66-bit payload for the 26-bit format is:
//
//   [fmtLen:8][wLead:1][fc:8][cn:16][wTrail:1][pad:32]
//
// wLead/wTrail are the standard 26-bit Wiegand parities (even over the high 12
// data bits, odd over the low 12). Ref: Proxmark3 cmdlfawid.c / lfdemod.c.

#define AWID_FMT_26            (26)
#define AWID_PAYLOAD_BITS      (66)
#define AWID_GROUPS            (22)   // 22 groups x 4 bits = 88 bits after preamble
#define AWID_T55XX_BLOCK_COUNT (4)

// FSK2a RF/50 PWM timing (identical cadence to HID Prox): bit 0 -> fc/8,
// bit 1 -> fc/10. Kept local to allow per-protocol tuning.
#define LF_FSK2a_PWM_LO_FREQ_LOOP      (5)
#define LF_FSK2a_PWM_LO_FREQ_TOP_VALUE (10)
#define LF_FSK2a_PWM_HI_FREQ_LOOP      (6)
#define LF_FSK2a_PWM_HI_FREQ_TOP_VALUE (8)

static nrf_pwm_values_wave_form_t m_awid_pwm_seq_vals[AWID_RAW_BITS * 6] = {};

static nrf_pwm_sequence_t m_awid_pwm_seq = {
    .values.p_wave_form = m_awid_pwm_seq_vals,
    .length = NRF_PWM_VALUES_LENGTH(m_awid_pwm_seq_vals),
    .repeats = 0,
    .end_delay = 0,
};

// --- bit helpers (each array element is one bit, 0 or 1) ---

static inline uint32_t bits_to_uint(const uint8_t *bits, int n) {
    uint32_t v = 0;
    for (int i = 0; i < n; i++) {
        v = (v << 1) | (bits[i] & 1u);
    }
    return v;
}

static inline uint8_t xor_bits(const uint8_t *bits, int from, int to_incl) {
    uint8_t x = 0;
    for (int i = from; i <= to_incl; i++) {
        x ^= (bits[i] & 1u);
    }
    return x;
}

// Builds the 66-bit payload for the 26-bit format into payload[66].
static void awid_build_payload26(uint32_t fc, uint32_t cn, uint8_t *payload) {
    memset(payload, 0, AWID_PAYLOAD_BITS);

    // format length (8 bits, MSB first)
    for (int i = 0; i < 8; i++) {
        payload[i] = (AWID_FMT_26 >> (7 - i)) & 1u;
    }

    // 24 Wiegand data bits: facility code (8) + card number (16)
    uint8_t wieg[24];
    for (int i = 0; i < 8; i++) {
        wieg[i] = (fc >> (7 - i)) & 1u;
    }
    for (int i = 0; i < 16; i++) {
        wieg[8 + i] = (cn >> (15 - i)) & 1u;
    }

    // Wiegand parity: even over the high 12 bits, odd over the low 12.
    uint8_t pe = xor_bits(wieg, 0, 11);        // even-parity bit
    uint8_t po = (uint8_t)(xor_bits(wieg, 12, 23) ^ 1u);  // odd-parity bit

    payload[8] = pe;
    for (int i = 0; i < 24; i++) {
        payload[9 + i] = wieg[i];
    }
    payload[33] = po;
    // payload[34..65] remain 0 (pad)
}

// Expands a 66-bit payload into the 96-bit on-air stream (preamble + group
// parity). out_bits must hold AWID_RAW_BITS entries.
static void awid_payload_to_stream(const uint8_t *payload, uint8_t *out_bits) {
    // preamble 00000001
    for (int i = 0; i < 8; i++) {
        out_bits[i] = 0;
    }
    out_bits[7] = 1;

    int o = 8;
    for (int g = 0; g < AWID_GROUPS; g++) {
        uint8_t x = 0;
        for (int b = 0; b < 3; b++) {
            uint8_t bit = payload[g * 3 + b] & 1u;
            out_bits[o++] = bit;
            x ^= bit;
        }
        // Odd parity per 4-bit group: make the group total number of 1s odd.
        out_bits[o++] = (uint8_t)(x ^ 1u);
    }
}

// Packs the 16-byte payload buffer from decoded fields + 96-bit raw stream.
static void awid_pack_data(uint8_t fmt, uint8_t fc, uint16_t cn, const uint8_t *stream, uint8_t *out) {
    out[0] = fmt;
    out[1] = fc;
    out[2] = (uint8_t)(cn >> 8);
    out[3] = (uint8_t)(cn & 0xff);
    memset(out + 4, 0, 12);
    for (int i = 0; i < AWID_RAW_BITS; i++) {
        if (stream[i]) {
            out[4 + (i / 8)] |= (uint8_t)(1u << (7 - (i % 8)));
        }
    }
}

bool awid_encode_params_to_data(uint8_t fmt_len, uint32_t fc, uint32_t cn, uint8_t *out) {
    if (!out || fmt_len != AWID_FMT_26) {
        return false;
    }
    uint8_t payload[AWID_PAYLOAD_BITS];
    uint8_t stream[AWID_RAW_BITS];
    awid_build_payload26(fc & 0xff, cn & 0xffff, payload);
    awid_payload_to_stream(payload, stream);
    awid_pack_data(AWID_FMT_26, (uint8_t)(fc & 0xff), (uint16_t)(cn & 0xffff), stream, out);
    return true;
}

// Attempts to decode a 96-bit frame starting at bits[start] (preamble already
// matched). On success fills d->data and returns true.
static bool awid_try_decode(const uint8_t *bits, uint16_t start, awid_codec_t *d) {
    uint8_t payload[AWID_PAYLOAD_BITS];
    int p = 0;

    // Remove group parity: 22 groups of 4 bits, each must have odd parity.
    for (int g = 0; g < AWID_GROUPS; g++) {
        const uint8_t *grp = &bits[start + 8 + g * 4];
        uint8_t cnt = (uint8_t)((grp[0] & 1u) + (grp[1] & 1u) + (grp[2] & 1u) + (grp[3] & 1u));
        if ((cnt & 1u) == 0u) {
            return false;  // group parity must be odd
        }
        payload[p++] = grp[0] & 1u;
        payload[p++] = grp[1] & 1u;
        payload[p++] = grp[2] & 1u;
    }

    uint8_t fmt = (uint8_t)bits_to_uint(payload, 8);
    if (fmt != AWID_FMT_26) {
        return false;  // only 26-bit supported for now
    }

    uint8_t fc = (uint8_t)bits_to_uint(&payload[9], 8);
    uint16_t cn = (uint16_t)bits_to_uint(&payload[17], 16);

    // Verify the Wiegand parity bits (even over high 12, odd over low 12).
    uint8_t pe = payload[8];
    uint8_t po = payload[33];
    uint8_t cpe = xor_bits(payload, 9, 20);
    uint8_t cpo = (uint8_t)(xor_bits(payload, 21, 32) ^ 1u);
    if (pe != cpe || po != cpo) {
        return false;
    }

    awid_pack_data(fmt, fc, cn, &bits[start], d->data);
    return true;
}

static bool awid_preamble_at(const uint8_t *bits, uint16_t off) {
    for (int i = 0; i < 7; i++) {
        if (bits[off + i] & 1u) {
            return false;
        }
    }
    return (bits[off + 7] & 1u) == 1u;
}

// Scans the tail of the bit buffer for a valid AWID frame. The dense parity
// (22 group parities + 2 Wiegand parities + fmtLen check) makes false
// positives extremely unlikely, so a single preamble match is sufficient.
static bool awid_scan_tail(awid_codec_t *d) {
    if (d->bit_len < AWID_RAW_BITS) {
        return false;
    }
    uint16_t start_from = (d->bit_len > AWID_RAW_BITS * 3) ? (uint16_t)(d->bit_len - AWID_RAW_BITS * 3) : 0;
    for (uint16_t i = start_from; (uint16_t)(i + AWID_RAW_BITS) <= d->bit_len; i++) {
        if (!awid_preamble_at(d->bits, i)) {
            continue;
        }
        if (awid_try_decode(d->bits, i, d)) {
            return true;
        }
    }
    return false;
}

static inline void awid_push_bit(awid_codec_t *d, uint8_t bit) {
    if (d->bit_len < AWID_MAX_BITS) {
        d->bits[d->bit_len++] = bit;
        return;
    }
    memmove(d->bits, d->bits + 1, AWID_MAX_BITS - 1);
    d->bits[AWID_MAX_BITS - 1] = bit;
}

// --- protocol callbacks ---

static void *awid_codec_alloc(void) {
    awid_codec_t *d = (awid_codec_t *)malloc(sizeof(awid_codec_t));
    if (!d) {
        return NULL;
    }
    memset(d, 0, sizeof(*d));
    d->modem = fsk_alloc(FSK_BITRATE_AWID);
    if (d->modem) {
        d->modem->dc_block = true;   // subtract the DC baseline before Goertzel (as pyramid), steadier RF/50 demod
    }
    return d;
}

static void awid_codec_free(void *codec) {
    awid_codec_t *d = (awid_codec_t *)codec;
    if (!d) {
        return;
    }
    if (d->modem) {
        fsk_free(d->modem);
        d->modem = NULL;
    }
    free(d);
}

static uint8_t *awid_get_data(void *codec) {
    awid_codec_t *d = (awid_codec_t *)codec;
    return d->data;
}

static void awid_decoder_start(void *codec, uint8_t format_hint) {
    (void)format_hint;
    awid_codec_t *d = (awid_codec_t *)codec;
    d->bit_len = 0;
    memset(d->bits, 0, sizeof(d->bits));
    memset(d->data, 0, sizeof(d->data));
}

static bool awid_decoder_feed(void *codec, uint16_t val) {
    awid_codec_t *d = (awid_codec_t *)codec;
    if (!d || !d->modem) {
        return false;
    }

    bool bit = false;
    if (!fsk_feed(d->modem, val, &bit)) {
        return false;
    }

    awid_push_bit(d, (uint8_t)(bit ? 1u : 0u));

    if (d->bit_len >= AWID_RAW_BITS) {
        if (awid_scan_tail(d)) {
            d->bit_len = 0;
            return true;
        }
        // Discard the oldest frame-worth of bits to bound work and drop noise.
        if (d->bit_len >= AWID_MAX_BITS - AWID_RAW_BITS) {
            memmove(d->bits, d->bits + AWID_RAW_BITS, AWID_MAX_BITS - AWID_RAW_BITS);
            d->bit_len -= AWID_RAW_BITS;
        }
    }
    return false;
}

static inline void awid_emit_bit(int *k, bool bit) {
    if (!bit) {
        for (int j = 0; j < LF_FSK2a_PWM_HI_FREQ_LOOP; j++) {
            m_awid_pwm_seq_vals[*k].channel_0   = LF_FSK2a_PWM_HI_FREQ_TOP_VALUE / 2;
            m_awid_pwm_seq_vals[*k].counter_top = LF_FSK2a_PWM_HI_FREQ_TOP_VALUE;
            (*k)++;
        }
    } else {
        for (int j = 0; j < LF_FSK2a_PWM_LO_FREQ_LOOP; j++) {
            m_awid_pwm_seq_vals[*k].channel_0   = LF_FSK2a_PWM_LO_FREQ_TOP_VALUE / 2;
            m_awid_pwm_seq_vals[*k].counter_top = LF_FSK2a_PWM_LO_FREQ_TOP_VALUE;
            (*k)++;
        }
    }
}

// FSK2a modulator: expands the raw 96-bit stream (buf[4..15]) into a PWM seq.
const nrf_pwm_sequence_t *awid_modulator(awid_codec_t *d, uint8_t *buf) {
    (void)d;
    const uint8_t *raw = &buf[4];
    int k = 0;
    for (int i = 0; i < AWID_RAW_BITS; i++) {
        bool bit = ((raw[i / 8] >> (7 - (i % 8))) & 1u) != 0u;
        awid_emit_bit(&k, bit);
    }
    m_awid_pwm_seq.length = (uint16_t)(k * 4);
    return &m_awid_pwm_seq;
}

const protocol awid = {
    .tag_type = TAG_TYPE_AWID,
    .data_size = AWID_DATA_SIZE,
    .alloc = (codec_alloc)awid_codec_alloc,
    .free = (codec_free)awid_codec_free,
    .get_data = (codec_get_data)awid_get_data,
    .modulator = (modulator)awid_modulator,
    .decoder = {
        .start = (decoder_start)awid_decoder_start,
        .feed  = (decoder_feed)awid_decoder_feed,
    },
};

// Block 0: T5577 config (FSK2a, RF/50, 3 data blocks). Blocks 1-3: raw stream.
uint8_t awid_t55xx_writer(uint8_t *buf, uint32_t *blks) {
    const uint8_t *raw = &buf[4];
    blks[0] = T5577_AWID_CONFIG;
    blks[1] = ((uint32_t)raw[0] << 24) | ((uint32_t)raw[1] << 16) | ((uint32_t)raw[2] << 8) | (uint32_t)raw[3];
    blks[2] = ((uint32_t)raw[4] << 24) | ((uint32_t)raw[5] << 16) | ((uint32_t)raw[6] << 8) | (uint32_t)raw[7];
    blks[3] = ((uint32_t)raw[8] << 24) | ((uint32_t)raw[9] << 16) | ((uint32_t)raw[10] << 8) | (uint32_t)raw[11];
    return AWID_T55XX_BLOCK_COUNT;
}
