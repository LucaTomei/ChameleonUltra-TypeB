/* Shared RF scratch buffer: HF sniff (ST25TB/NFC-V) and the PCF7931 write PWM sequence
 * overlay the same memory because LF and HF radio operations never run at once (see
 * rf_workspace.h). Sized to the larger of the two needs. */
#include "rf_workspace.h"

#define RF_PCF7931_WORKSPACE_BYTES (RF_PCF7931_WORKSPACE_WORDS * 2u)
#if RF_PCF7931_WORKSPACE_BYTES > RF_HF_SNIFF_BYTES
#define RF_SHARED_BYTES RF_PCF7931_WORKSPACE_BYTES
#else
#define RF_SHARED_BYTES RF_HF_SNIFF_BYTES
#endif

static uint32_t m_hf_sniff[(RF_SHARED_BYTES + sizeof(uint32_t) - 1u) / sizeof(uint32_t)];

void *rf_hf_sniff_workspace(void) { return m_hf_sniff; }
void *rf_pcf7931_workspace(void) { return m_hf_sniff; }
