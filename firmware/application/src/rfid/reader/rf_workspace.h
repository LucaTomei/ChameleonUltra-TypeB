#pragma once
#include <stdint.h>

/* Minimal RF scratch buffer for the ST25TB emulation DMA banks. The ST25TB radio needs
 * STB_DMA_BANK_COUNT(3) * STB_DMA_BANK_BYTES(8192) + guards <= RF_HF_SNIFF_BYTES. 25600 fits
 * that and keeps RAM use modest. (SecLabz's full rf_workspace also backs NFC-V/LF; we only
 * vendor the HF sniff buffer the ST25TB path needs.) */
#define RF_HF_SNIFF_BYTES 25600u

void *rf_hf_sniff_workspace(void);

/* The PCF7931 writer (rfid/reader/lf/lf_pcf7931_data.c) renders the programming frame as a
 * carrier-accurate PWM sequence, one 16-bit word per T0 carrier period. The long run of
 * plain carrier BEFORE the frame (up to ~17000 periods) is streamed as a repeated PWM value
 * rather than stored, so the buffer only holds the frame itself: up to ~10080 words for a
 * password-protected byte write. That fits inside the existing HF sniff region, which this
 * buffer SHARES: PCF7931 is a 125 kHz LF operation while the ST25TB/NFC-V HF reader &
 * emulation run at 13.56 MHz, and the firmware never drives an LF and an HF radio operation
 * at the same time, so the two uses are mutually exclusive in time and overlay the same
 * memory (no extra RAM on this fork). The backing array is sized to the larger of the two. */
#define RF_PCF7931_WORKSPACE_WORDS 12000u

void *rf_pcf7931_workspace(void);
