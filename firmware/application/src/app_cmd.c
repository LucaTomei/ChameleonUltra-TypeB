#include "fds_util.h"
#include "fds_ids.h"
#include "bsp_time.h"
#include "bsp_delay.h"
#include "usb_main.h"
#include "rfid_main.h"
#include "ble_main.h"
#include "syssleep.h"
#include "hex_utils.h"
#include "data_cmd.h"
#include "app_cmd.h"
#include "app_status.h"
#include "battery_health.h"
#include "tag_persistence.h"
#include "nrf_pwr_mgmt.h"
#include "settings.h"
#include "nfc_st25tb.h"   // ST25TB emulation (vendored, GPL-3.0) — replaces the old st25tb_emu stub
#include "nfc_hf15.h"     // ISO15693 / NFC-V emulation (DA VALIDARE su device)
#include "hf15_reader.h"  // ISO15693 / NFC-V reader (DA VALIDARE su device)
#include "delayed_reset.h"
#include "netdata.h"
#if defined(PROJECT_CHAMELEON_ULTRA)
#include "bsp_wdt.h"
#include "lf_reader_generic.h"
#include "lf_pcf7931_data.h"
#include "lf_em4x05_data.h"
#include "protocols/t55xx.h"
#include "rc522.h"
#include "mf1_crapto1.h"
#include "parity.h"
#endif
#include "nfc_14a.h"
#include <math.h>
/* Forward declarations for functions added to nfc_14a.c/h in this PR.
 * These are declared here to avoid build failure if nfc_14a.h is not yet
 * updated on the build system. */
extern void nfc_tag_14a_set_tx_sniff_cb(void (*cb)(const uint8_t *, uint16_t));
extern void nfc_tag_14a_clear_tx_sniff_cb(void);
extern void nfc_tag_14a_set_sniff_passive(bool passive);
#include "nfc_14a_4.h"

#define NRF_LOG_MODULE_NAME app_cmd
#include "nrf_log.h"
#include "nrf_log_ctrl.h"
#include "nrf_log_default_backends.h"
NRF_LOG_MODULE_REGISTER();


static void change_slot_auto(uint8_t slot_new) {
    uint8_t slot_now = tag_emulation_get_slot();
    device_mode_t mode = get_device_mode();
    tag_emulation_change_slot(slot_new, mode != DEVICE_MODE_READER);
    apply_slot_change(slot_now, slot_new);
}

static data_frame_tx_t *cmd_processor_get_app_version(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    struct {
        uint8_t version_major;
        uint8_t version_minor;
    } PACKED payload;
    payload.version_major = APP_FW_VER_MAJOR;
    payload.version_minor = APP_FW_VER_MINOR;
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(payload), (uint8_t *)&payload);
}


extern void app_get_reset_source(uint32_t *reason, uint32_t *gpregret);
static data_frame_tx_t *cmd_processor_get_reset_source(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint32_t payload[2] = {0, 0};   // [0]=RESETREAS, [1]=GPREGRET (little-endian on the wire)
    app_get_reset_source(&payload[0], &payload[1]);
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(payload), (uint8_t *)payload);
}

static data_frame_tx_t *cmd_processor_get_git_version(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    return data_frame_make(cmd, STATUS_SUCCESS, strlen(GIT_VERSION), (uint8_t *)GIT_VERSION);
}


static data_frame_tx_t *cmd_processor_get_device_model(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t resp_data = hw_get_device_type();
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(resp_data), &resp_data);
}


static data_frame_tx_t *cmd_processor_change_device_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if ((length != 1) || (data[0] > 1)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    if (data[0] == 1) {
#if defined(PROJECT_CHAMELEON_ULTRA)
        reader_mode_enter();
        return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
#else
        return data_frame_make(cmd, STATUS_NOT_IMPLEMENTED, 0, NULL);
#endif
    } else {
#if defined(PROJECT_CHAMELEON_ULTRA)
        tag_mode_enter();
#endif
        return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
    }
}

static data_frame_tx_t *cmd_processor_get_device_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t resp_data = (get_device_mode() == DEVICE_MODE_READER);
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(resp_data), &resp_data);
}

static data_frame_tx_t *cmd_processor_enter_bootloader(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    // restart to boot
#define BOOTLOADER_DFU_GPREGRET_MASK            (0xB0)
#define BOOTLOADER_DFU_START_BIT_MASK           (0x01)
#define BOOTLOADER_DFU_START    (BOOTLOADER_DFU_GPREGRET_MASK |         BOOTLOADER_DFU_START_BIT_MASK)
    APP_ERROR_CHECK(sd_power_gpregret_clr(0, 0xffffffff));
    APP_ERROR_CHECK(sd_power_gpregret_set(0, BOOTLOADER_DFU_START));
    nrf_pwr_mgmt_shutdown(NRF_PWR_MGMT_SHUTDOWN_GOTO_DFU);
    // Never into here...
    while (1) __NOP();
    // For the compiler to be happy...
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_device_chip_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    struct {
        uint32_t chip_HSW;
        uint32_t chip_LSW;
    } PACKED payload;
    payload.chip_LSW = U32HTONL(NRF_FICR->DEVICEID[0]);
    payload.chip_HSW = U32HTONL(NRF_FICR->DEVICEID[1]);
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(payload), (uint8_t *)&payload);
}

static data_frame_tx_t *cmd_processor_get_device_address(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    // The FICR value is a just a random number, with no knowledge
    // of the Bluetooth Specification requirements for random addresses.
    // So we need to set a Bluetooth LE random address as a static address.
    // See: https://github.com/zephyrproject-rtos/zephyr/blob/7b6b1328a0cb96fe313a5e2bfc57047471df236e/subsys/bluetooth/controller/hci/nordic/hci_vendor.c#L29

    struct {
        uint16_t device_address_HSW;
        uint32_t device_address_LSW;
    } PACKED payload;
    payload.device_address_LSW = U32HTONL(NRF_FICR->DEVICEADDR[0]);
    payload.device_address_HSW = U16HTONS(NRF_FICR->DEVICEADDR[1] | 0xC000);
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(payload), (uint8_t *)&payload);
}

static data_frame_tx_t *cmd_processor_save_settings(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    status = settings_save_config();
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_reset_settings(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    settings_init_config();
    status = settings_save_config();
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_device_settings(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t settings[8 + BLE_PAIRING_KEY_LEN] = {};
    settings[0] = SETTINGS_CURRENT_VERSION; // current version
    settings[1] = settings_get_animation_config(); // animation mode
    settings[2] = settings_get_button_press_config('A'); // short A button press mode
    settings[3] = settings_get_button_press_config('B'); // short B button press mode
    settings[4] = settings_get_long_button_press_config('A'); // long A button press mode
    settings[5] = settings_get_long_button_press_config('B'); // long B button press mode
    settings[6] = settings_get_ble_pairing_enable(); // is device require pairing
    memcpy(settings + 7, settings_get_ble_connect_key(), BLE_PAIRING_KEY_LEN);
    settings[7 + BLE_PAIRING_KEY_LEN] = settings_get_sleep_timeout() / 1000U; // wake timeout in seconds
    return data_frame_make(cmd, STATUS_SUCCESS, 8 + BLE_PAIRING_KEY_LEN, settings);
}

static data_frame_tx_t *cmd_processor_set_animation_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if ((length != 1) || (data[0] >= SettingsAnimationModeMAX)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    settings_set_animation_config(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_animation_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t animation_mode = settings_get_animation_config();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &animation_mode);
}

static data_frame_tx_t *cmd_processor_get_battery_info(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    struct {
        uint16_t voltage;
        uint8_t percent;
    } PACKED payload;
    payload.voltage = U16HTONS(batt_lvl_in_milli_volts);
    payload.percent = percentage_batt_lvl;
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(payload), (uint8_t *)&payload);
}

static data_frame_tx_t *cmd_processor_get_battery_info_ex(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    struct {
        uint16_t voltage;
        uint8_t percent;
        uint8_t condition;
    } PACKED payload;
    // The condition field is a compact hint derived from estimated remaining capacity.
    payload.voltage = U16HTONS(batt_lvl_in_milli_volts);
    payload.percent = percentage_batt_lvl;
    payload.condition = battery_health_to_code(
        battery_health_from_measurement(batt_lvl_in_milli_volts, percentage_batt_lvl));
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(payload), (uint8_t *)&payload);
}

static data_frame_tx_t *cmd_processor_get_button_press_config(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if ((length != 1) || (!is_settings_button_type_valid(data[0]))) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t button_press_config = settings_get_button_press_config(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(button_press_config), &button_press_config);
}

static data_frame_tx_t *cmd_processor_set_button_press_config(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if ((length != 2) || (!is_settings_button_type_valid(data[0]))) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    settings_set_button_press_config(data[0], data[1]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_long_button_press_config(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if ((length != 1) || (!is_settings_button_type_valid(data[0]))) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t button_press_config = settings_get_long_button_press_config(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(button_press_config), &button_press_config);
}

static data_frame_tx_t *cmd_processor_set_long_button_press_config(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if ((length != 2) || (!is_settings_button_type_valid(data[0]))) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    settings_set_long_button_press_config(data[0], data[1]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_sleep_timeout(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t seconds = settings_get_sleep_timeout() / 1000U;
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &seconds);
}

static data_frame_tx_t *cmd_processor_set_sleep_timeout(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 || data[0] < SETTINGS_SLEEP_TIMEOUT_MIN_S || data[0] > SETTINGS_SLEEP_TIMEOUT_MAX_S) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    settings_set_sleep_timeout(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_ble_pairing_enable(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t is_enable = settings_get_ble_pairing_enable();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &is_enable);
}

static data_frame_tx_t *cmd_processor_set_ble_pairing_enable(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 && data[0] > 1) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    settings_set_ble_pairing_enable(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_long_press_threshold(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    // Ignore unused parameters
    (void)status;
    (void)length;
    (void)data;

    uint16_t duration = settings_get_long_press_threshold();
    uint8_t resp_data[2];
    // Pack as big-endian (network byte order)
    resp_data[0] = (uint8_t)(duration >> 8);
    resp_data[1] = (uint8_t)(duration & 0xFF);
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(resp_data), resp_data);
}

static data_frame_tx_t *cmd_processor_set_long_press_threshold(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 2) { // Check for 2 bytes
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    // Unpack uint16_t from data (assuming big-endian/network byte order)
    uint16_t duration = ((uint16_t)data[0] << 8) | data[1];
    settings_set_long_press_threshold(duration);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

// ---- Field-triggered slot polling + A+B reboot (16-slot firmware) ----

static data_frame_tx_t *cmd_processor_get_polling_enable(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status; (void)length; (void)data;
    uint8_t resp = settings_get_polling_enable() ? 1 : 0;
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &resp);
}

static data_frame_tx_t *cmd_processor_set_polling_enable(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status;
    if (length != 1) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    settings_set_polling_enable(data[0] != 0);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_polling_interval(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status; (void)length; (void)data;
    uint16_t ms = settings_get_polling_interval();
    uint8_t resp[2] = { (uint8_t)(ms >> 8), (uint8_t)(ms & 0xFF) };   // big-endian
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(resp), resp);
}

static data_frame_tx_t *cmd_processor_set_polling_interval(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status;
    if (length != 2) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    uint16_t ms = ((uint16_t)data[0] << 8) | data[1];
    settings_set_polling_interval(ms);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_ab_reboot_enable(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status; (void)length; (void)data;
    uint8_t resp = settings_get_ab_reboot_enable() ? 1 : 0;
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &resp);
}

static data_frame_tx_t *cmd_processor_set_ab_reboot_enable(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status;
    if (length != 1) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    settings_set_ab_reboot_enable(data[0] != 0);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

#if defined(PROJECT_CHAMELEON_ULTRA)

static data_frame_tx_t *cmd_processor_hf14a_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    picc_14a_tag_t taginfo;
    status = pcd_14a_reader_scan_auto(&taginfo);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    // uidlen[1]|uid[uidlen]|atqa[2]|sak[1]|atslen[1]|ats[atslen]
    // dynamic length, so no struct
    uint8_t payload[1 + sizeof(taginfo.uid) + sizeof(taginfo.atqa) + sizeof(taginfo.sak) + 1 + 254];
    uint16_t offset = 0;
    payload[offset++] = taginfo.uid_len;
    memcpy(&payload[offset], taginfo.uid, taginfo.uid_len);
    offset += taginfo.uid_len;
    memcpy(&payload[offset], taginfo.atqa, sizeof(taginfo.atqa));
    offset += sizeof(taginfo.atqa);
    payload[offset++] = taginfo.sak;
    payload[offset++] = taginfo.ats_len;
    memcpy(&payload[offset], taginfo.ats, taginfo.ats_len);
    offset += taginfo.ats_len;
    return data_frame_make(cmd, STATUS_HF_TAG_OK, offset, payload);
}

static data_frame_tx_t *cmd_processor_mf1_detect_support(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    status = check_std_mifare_nt_support();
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf1_detect_prng(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t type;
    status = check_prng_type((mf1_prng_type_t *)&type);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_HF_TAG_OK, sizeof(type), &type);
}

// We have a reusable payload structure.
typedef struct {
    uint8_t type_known;
    uint8_t block_known;
    uint8_t key_known[6];
    uint8_t type_target;
    uint8_t block_target;
} PACKED nested_common_payload_t;

static data_frame_tx_t *cmd_processor_mf1_static_nested_acquire(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    mf1_static_nested_core_t sncs;
    if (length != sizeof(nested_common_payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    nested_common_payload_t *payload = (nested_common_payload_t *)data;
    status = static_nested_recover_key(bytes_to_num(payload->key_known, 6), payload->block_known, payload->type_known, payload->block_target, payload->type_target, &sncs);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    // mf1_static_nested_core_t is PACKED and comprises only bytes so we can use it directly
    return data_frame_make(cmd, STATUS_HF_TAG_OK, sizeof(sncs), (uint8_t *)(&sncs));
}

static data_frame_tx_t *cmd_processor_mf1_darkside_acquire(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 4) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    struct {
        uint8_t darkside_status;
        // DarksideCore_t is PACKED and comprises only bytes so we can use it directly
        DarksideCore_t dc;
    } PACKED payload;
    status = darkside_recover_key(data[1], data[0], data[2], data[3], &payload.dc, (mf1_darkside_status_t *)&payload.darkside_status);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    if (payload.darkside_status != DARKSIDE_OK) {
        return data_frame_make(cmd, STATUS_HF_TAG_OK, sizeof(payload.darkside_status), &payload.darkside_status);
    }
    return data_frame_make(cmd, STATUS_HF_TAG_OK, sizeof(payload), (uint8_t *)&payload);
}

static data_frame_tx_t *cmd_processor_mf1_detect_nt_dist(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t type_known;
        uint8_t block_known;
        uint8_t key_known[6];
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    struct {
        uint8_t uid[4];
        uint32_t distance;
    } PACKED payload_resp;

    payload_t *payload = (payload_t *)data;
    uint32_t distance;
    status = nested_distance_detect(payload->block_known, payload->type_known, payload->key_known, payload_resp.uid, &distance);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    payload_resp.distance = U32HTONL(distance);
    return data_frame_make(cmd, STATUS_HF_TAG_OK, sizeof(payload_resp), (uint8_t *)&payload_resp);
}

static data_frame_tx_t *cmd_processor_mf1_nested_acquire(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    mf1_nested_core_t ncs[SETS_NR];
    if (length != sizeof(nested_common_payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    nested_common_payload_t *payload = (nested_common_payload_t *)data;
    status = nested_recover_key(bytes_to_num(payload->key_known, 6), payload->block_known, payload->type_known, payload->block_target, payload->type_target, ncs);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    // mf1_nested_core_t is PACKED and comprises only bytes so we can use it directly
    return data_frame_make(cmd, STATUS_HF_TAG_OK, sizeof(ncs), (uint8_t *)(&ncs));
}

static data_frame_tx_t *cmd_processor_mf1_enc_nested_acquire(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t key[6];
        uint8_t sector_count;
        uint8_t starting_sector;
    } PACKED payload_t;

    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *payload = (payload_t *)data;

    uint64_t ui64Key = bytes_to_num(payload->key, 6);
    uint8_t sector_data[40][sizeof(mf1_static_nonce_sector_t)];
    uint8_t sectors_acquired = 0;
    uint32_t cuid = 0;

    status = mf1_static_encrypted_nonces_acquire(ui64Key, payload->sector_count, payload->starting_sector, sector_data, &sectors_acquired, &cuid);

    uint8_t response_data[sizeof(uint32_t) + sectors_acquired * sizeof(mf1_static_nonce_sector_t)];
    num_to_bytes(cuid, 4, response_data);
    memcpy(response_data + sizeof(uint32_t), sector_data, sectors_acquired * sizeof(mf1_static_nonce_sector_t));

    return data_frame_make(cmd, status, sectors_acquired * sizeof(mf1_static_nonce_sector_t) + sizeof(uint32_t), response_data);
}

static data_frame_tx_t *cmd_processor_mf1_auth_one_key_block(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t type;
        uint8_t block;
        uint8_t key[6];
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *payload = (payload_t *)data;
    status = auth_key_use_522_hw(payload->block, payload->type, payload->key);
    pcd_14a_reader_mf1_unauth();
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf1_check_keys_of_sectors(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length < 16 || (length - 10) % 6 != 0) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    // init
    mf1_toolbox_check_keys_of_sectors_in_t in = {
        .mask = *(mf1_toolbox_check_keys_of_sectors_mask_t *) &data[0],
        .keys_len = (length - 10) / 6,
        .keys = (mf1_key_t *) &data[10]
    };
    mf1_toolbox_check_keys_of_sectors_out_t out;
    status = mf1_toolbox_check_keys_of_sectors(&in, &out);

    return data_frame_make(cmd, status, sizeof(out), (uint8_t *)&out);
}

static data_frame_tx_t *cmd_processor_mf1_check_keys_on_block(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length < 9 || data[2] * 6 + 3 != length) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    mf1_toolbox_check_keys_on_block_in_t in = {
        .block = data[0],
        .key_type = data[1],
        .keys_len = data[2],
        .keys = (mf1_key_t *) &data[3]
    };

    mf1_toolbox_check_keys_on_block_out_t out;
    status = mf1_toolbox_check_keys_on_block(&in, &out);

    return data_frame_make(cmd, status, sizeof(out), (uint8_t *)&out);
}

static data_frame_tx_t *cmd_processor_mf1_hardnested_nonces_acquire(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t slow;
        uint8_t type_known;
        uint8_t block_known;
        uint8_t key_known[6];
        uint8_t type_target;
        uint8_t block_target;
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    payload_t *payload = (payload_t *)data;

    // It is enough to collect 110 nonces at a time. The total transmitted data payload is 495 + 1 bytes
    // Then, the total length can be controlled within 4096, so that when encountering a BLE host that supports large packets, one communication can be completed.
    // There is no need to send or receive packets in separate packets, which improves communication speed.
    uint8_t nonces[500] = { 0x00 };
    if (length < 11) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    status = mf1_hardnested_nonces_acquire(
                 payload->slow,
                 payload->block_known,
                 payload->type_known,
                 bytes_to_num(payload->key_known, 6),
                 payload->block_target,
                 payload->type_target,
                 nonces + 1,
                 sizeof(nonces) - 1,         // The upper limit of the buffer size. Here we take out the first byte to mark the number of collections.
                 &nonces[0]                  // The number of random numbers collected above
             );
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    return data_frame_make(cmd, status, nonces[0] * 4.5, (uint8_t *)(nonces + 1));
}

static data_frame_tx_t *cmd_processor_mf1_read_one_block(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t type;
        uint8_t block;
        uint8_t key[6];
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *payload = (payload_t *)data;
    uint8_t block[16] = { 0x00 };
    status = auth_key_use_522_hw(payload->block, payload->type, payload->key);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    status = pcd_14a_reader_mf1_read(payload->block, block);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    return data_frame_make(cmd, status, sizeof(block), block);
}

static data_frame_tx_t *cmd_processor_mf1_write_one_block(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t type;
        uint8_t block;
        uint8_t key[6];
        uint8_t block_data[16];
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *payload = (payload_t *)data;
    status = auth_key_use_522_hw(payload->block, payload->type, payload->key);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    status = pcd_14a_reader_mf1_write(payload->block, payload->block_data);
    return data_frame_make(cmd, status, 0, NULL);
}

#define MF0_ULC_READ_MAX_PAGES 48

static data_frame_tx_t *cmd_processor_mf0_ulc_auth(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t key[16];
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *payload = (payload_t *)data;
    picc_14a_tag_t taginfo;
    status = pcd_14a_reader_scan_auto(&taginfo);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    status = pcd_14a_reader_mf0_ulc_auth(payload->key);
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf0_ulc_read(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t key[16];
        uint8_t page;
        uint8_t count;
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *payload = (payload_t *)data;
    if (payload->count == 0 || payload->count > MF0_ULC_READ_MAX_PAGES) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    picc_14a_tag_t taginfo;
    status = pcd_14a_reader_scan_auto(&taginfo);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    status = pcd_14a_reader_mf0_ulc_auth(payload->key);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }

    uint8_t out[MF0_ULC_READ_MAX_PAGES * 4];
    uint16_t out_len = 0;
    for (uint8_t i = 0; i < payload->count;) {
        uint8_t block[16];
        status = pcd_14a_reader_mf1_read(payload->page + i, block);
        if (status != STATUS_HF_TAG_OK) {
            break;
        }
        uint8_t take = ((payload->count - i) < 4) ? (payload->count - i) : 4;
        memcpy(&out[out_len], block, (size_t)take * 4);
        out_len += (uint16_t)take * 4;
        i += take;
    }
    if (out_len == 0) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_HF_TAG_OK, out_len, out);
}

static data_frame_tx_t *cmd_processor_mf0_ulc_write(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t key[16];
        uint8_t page;
        uint8_t page_data[4];
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *payload = (payload_t *)data;
    picc_14a_tag_t taginfo;
    status = pcd_14a_reader_scan_auto(&taginfo);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    status = pcd_14a_reader_mf0_ulc_auth(payload->key);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    status = pcd_14a_reader_mf0_ult_write_page(payload->page, payload->page_data);
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf0_ulc_set_key(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t old_key[16];
        uint8_t new_key[16];
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *payload = (payload_t *)data;
    picc_14a_tag_t taginfo;
    status = pcd_14a_reader_scan_auto(&taginfo);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    status = pcd_14a_reader_mf0_ulc_auth(payload->old_key);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }

    uint8_t card[16];
    for (int i = 0; i < 8; i++) card[i] = payload->new_key[7 - i];
    for (int i = 0; i < 8; i++) card[8 + i] = payload->new_key[15 - i];

    for (uint8_t i = 0; i < 4; i++) {
        status = pcd_14a_reader_mf0_ult_write_page(0x2C + i, &card[i * 4]);
        if (status != STATUS_HF_TAG_OK) {
            return data_frame_make(cmd, status, 0, NULL);
        }
    }
    return data_frame_make(cmd, STATUS_HF_TAG_OK, 0, NULL);
}

#if defined(PROJECT_CHAMELEON_ULTRA)

static data_frame_tx_t *cmd_processor_hf14a_set_field_on(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    device_mode_t mode = get_device_mode();
    if (mode != DEVICE_MODE_READER) {
        return data_frame_make(cmd, STATUS_DEVICE_MODE_ERROR, 0, NULL);
    }

    // Reset and turn on the antenna
    pcd_14a_reader_reset();
    pcd_14a_reader_antenna_on();

    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_hf14a_set_field_off(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    device_mode_t mode = get_device_mode();
    if (mode != DEVICE_MODE_READER) {
        return data_frame_make(cmd, STATUS_DEVICE_MODE_ERROR, 0, NULL);
    }

    // Turn off the antenna
    pcd_14a_reader_antenna_off();

    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

#endif

static data_frame_tx_t *cmd_processor_hf14a_raw(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    // Response Buffer
    uint8_t resp[DEF_FIFO_LENGTH] = { 0x00 };
    uint16_t resp_length = 0;

    typedef struct {
        struct { // LSB -> MSB
            uint8_t reserved : 2;

            uint8_t check_response_crc : 1;
            uint8_t keep_rf_field : 1;
            uint8_t auto_select : 1;
            uint8_t append_crc : 1;
            uint8_t wait_response : 1;
            uint8_t activate_rf_field : 1;
        } options;

        // U16NTOHS
        uint16_t resp_timeout;
        uint16_t data_bitlength;

        uint8_t data_buffer[0]; // We can have a lot of data or no data. struct just to compute offsets with min options.
    } PACKED payload_t;
    payload_t *payload = (payload_t *)data;
    if (length < sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    NRF_LOG_INFO("activate_rf_field  = %d", payload->options.activate_rf_field);
    NRF_LOG_INFO("wait_response      = %d", payload->options.wait_response);
    NRF_LOG_INFO("append_crc         = %d", payload->options.append_crc);
    NRF_LOG_INFO("auto_select        = %d", payload->options.auto_select);
    NRF_LOG_INFO("keep_rf_field      = %d", payload->options.keep_rf_field);
    NRF_LOG_INFO("check_response_crc = %d", payload->options.check_response_crc);
    NRF_LOG_INFO("reserved           = %d", payload->options.reserved);

    status = pcd_14a_reader_raw_cmd(
                 payload->options.activate_rf_field,
                 payload->options.wait_response,
                 payload->options.append_crc,
                 payload->options.auto_select,
                 payload->options.keep_rf_field,
                 payload->options.check_response_crc,

                 U16NTOHS(payload->resp_timeout),

                 U16NTOHS(payload->data_bitlength),
                 payload->data_buffer,

                 resp,
                 &resp_length,
                 U8ARR_BIT_LEN(resp)
             );

    return data_frame_make(cmd, status, resp_length, resp);
}

static data_frame_tx_t *cmd_processor_hf14a_get_config(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    hf14a_config_t *hc = get_hf14a_config();
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(hf14a_config_t), (uint8_t *)hc);
}

static data_frame_tx_t *cmd_processor_hf14a_set_config(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != sizeof(hf14a_config_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    hf14a_config_t hc;
    memcpy(&hc, data, sizeof(hf14a_config_t));
    set_hf14a_config(&hc);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf1_manipulate_value_block(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t src_type;
        uint8_t src_block;
        uint8_t src_key[6];
        uint8_t operator;
        uint32_t operand;
        uint8_t dst_type;
        uint8_t dst_block;
        uint8_t dst_key[6];
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *payload = (payload_t *)data;

    // scan tag
    picc_14a_tag_t taginfo;
    if (pcd_14a_reader_scan_auto(&taginfo) != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, STATUS_HF_TAG_NO, 0, NULL);
    }

    // auth src
    status = pcd_14a_reader_mf1_auth(&taginfo, payload->src_type, payload->src_block, payload->src_key);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }

    // value block operation
    status = pcd_14a_reader_mf1_manipulate_value_block(payload->operator, payload->src_block, (int32_t) U32NTOHL(payload->operand));
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }

    // auth dst if needed
    if (payload->src_block != payload->dst_block || payload->src_type != payload->dst_type) {
        status = pcd_14a_reader_mf1_auth(&taginfo, payload->dst_type, payload->dst_block, payload->dst_key);
        if (status != STATUS_HF_TAG_OK) {
            return data_frame_make(cmd, status, 0, NULL);
        }
    }

    // transfer value block
    status = pcd_14a_reader_mf1_transfer_value_block(payload->dst_block);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }

    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_em410x_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t card_buffer[2 + LF_EM410X_ELECTRA_TAG_ID_SIZE] = {0x00};
    status = scan_em410x(card_buffer);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }

    tag_specific_type_t tag_type = (card_buffer[0] << 8) | card_buffer[1];
    uint16_t id_size = (tag_type == TAG_TYPE_EM410X_ELECTRA) ? LF_EM410X_ELECTRA_TAG_ID_SIZE : LF_EM410X_TAG_ID_SIZE;

    return data_frame_make(cmd, STATUS_LF_TAG_OK, 2 + id_size, card_buffer);
}

/**
 * Analizza la coda comune a ogni richiesta *_WRITE_TO_T55XX: la new key a old_keys_offset - 4,
 * una o più old key da 4 byte, poi un byte di flag opzionale.
 * Le key sono di 4 byte, quindi un resto di esattamente 1 dopo di esse è il byte di flag.
 * Senza di esso il tag non riceve password: i client che precedono questo byte mandavano
 * sempre una key che l'utente non ha scelto, quindi una key da sola NON è una richiesta di
 * modalità password. Le old key vengono comunque provate, così i tag bloccati da firmware
 * precedente restano riscrivibili. (da RfidResearchGroup #502)
 */
static bool parse_t55xx_write_keys(const uint8_t *data, uint16_t length, uint16_t old_keys_offset, uint8_t *old_key_count, bool *use_passwd) {
    if (length < old_keys_offset + 4) {
        return false;
    }
    uint16_t keys_len = length - old_keys_offset;
    *use_passwd = false;
    if (keys_len % 4 == 1) {
        uint8_t flags = data[length - 1];
        if (flags == T55XX_WRITE_FLAG_SET_PASSWORD) {
            *use_passwd = true;
        } else if (flags != T55XX_WRITE_FLAG_NO_PASSWORD) {
            return false;
        }
        keys_len -= 1;
    }
    if (keys_len % 4 != 0 || keys_len / 4 > UINT8_MAX) {
        return false;
    }
    *old_key_count = keys_len / 4;
    return true;
}

static data_frame_tx_t *cmd_processor_lf_t55xx_write_features(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t features = T55XX_WRITE_FEATURE_PASSWORD_OPT_IN;
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(features), &features);
}

static data_frame_tx_t *cmd_processor_em410x_write_to_t55xx(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t id[5];
        uint8_t new_key[4];
        uint8_t old_keys[4]; // we can have more than one... struct just to compute offsets with min 1 key
    } PACKED payload_t;
    payload_t *payload = (payload_t *)data;
    uint8_t old_key_count;
    bool use_passwd;
    if (!parse_t55xx_write_keys(data, length, offsetof(payload_t, old_keys), &old_key_count, &use_passwd)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    status = write_em410x_to_t55xx(payload->id, payload->new_key, payload->old_keys, old_key_count, use_passwd);
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_em410x_electra_write_to_t55xx(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t id[13];
        uint8_t new_key[4];
        uint8_t old_keys[4]; // we can have more than one... struct just to compute offsets with min 1 key
    } PACKED payload_t;
    payload_t *payload = (payload_t *)data;
    uint8_t old_key_count;
    bool use_passwd;
    if (!parse_t55xx_write_keys(data, length, offsetof(payload_t, old_keys), &old_key_count, &use_passwd)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    status = write_em410x_electra_to_t55xx(payload->id, payload->new_key, payload->old_keys, old_key_count, use_passwd);
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_hidprox_write_to_t55xx(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t id[13];
        uint8_t new_key[4];
        uint8_t old_keys[4]; // we can have more than one... struct just to compute offsets with min 1 key
    } PACKED payload_t;
    payload_t *payload = (payload_t *)data;
    uint8_t old_key_count;
    bool use_passwd;
    if (!parse_t55xx_write_keys(data, length, offsetof(payload_t, old_keys), &old_key_count, &use_passwd)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    uint8_t format = payload->id[0];
    uint32_t fc = bytes_to_num(payload->id + 1, 4);
    uint64_t cn = payload->id[5];
    cn = (cn << 32) | (bytes_to_num(payload->id + 6, 4));
    uint32_t il = payload->id[10];
    uint32_t oem = bytes_to_num(payload->id + 11, 2);
    status = write_hidprox_to_t55xx(format, fc, cn, il, oem, payload->new_key, payload->old_keys, old_key_count, use_passwd);
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_hidprox_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t card_data[16] = {0x00};
    status = scan_hidprox(card_data, data[0]);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_LF_TAG_OK, sizeof(card_data), card_data);
}

static data_frame_tx_t *cmd_processor_ioprox_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t card_data[16] = {0};
    uint8_t hint = (data != NULL) ? data[0] : 0;
    status = scan_ioprox(card_data, hint);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }

    return data_frame_make(cmd, STATUS_LF_TAG_OK, sizeof(card_data), card_data);
}

static data_frame_tx_t *cmd_processor_ioprox_write_to_t55xx(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t card_data[16];  // ioprox_codec_t->data layout: version, facility code, card number, raw8
        uint8_t new_key[4];
        uint8_t old_keys[4];  // we can have more than one... struct just to compute offsets with min 1 key
    } PACKED payload_t;

    payload_t *payload = (payload_t *)data;

    uint8_t old_key_count;
    bool use_passwd;
    if (!parse_t55xx_write_keys(data, length, offsetof(payload_t, old_keys), &old_key_count, &use_passwd)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    // Pass card_data (including raw8 at index 4-11) directly to the T55xx writer.
    status = write_ioprox_to_t55xx(
                 payload->card_data,
                 payload->new_key,
                 payload->old_keys,
                 old_key_count,
                 use_passwd
             );

    return data_frame_make(cmd, status, 0, NULL);
}



/**
 * @brief Decode raw8 data to structured ioProx format
 * @param raw8 Input 8 bytes
 * @param output 16 bytes ioprox_codec_t->data layout: version, facility code, card number, raw8
 * @return STATUS_SUCCESS on success
 */
static data_frame_tx_t *cmd_processor_ioprox_decode_raw(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 8) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);

    uint8_t output[16];
    uint8_t result = decode_ioprox_raw(data, output);

    if (result != STATUS_SUCCESS) {
        return data_frame_make(cmd, STATUS_CMD_ERR, 0, NULL);
    }

    return data_frame_make(cmd, STATUS_SUCCESS, 16, output);
}

/**
 * @brief Encode ioProx parameters to structured ioProx format
 * @param ver Version byte
 * @param fc Facility code byte
 * @param cn Card number (16-bit)
 * @param out 16 bytes ioprox_codec_t->data layout: version, facility code, card number, raw8
 * @return STATUS_SUCCESS on success
 */
static data_frame_tx_t *cmd_processor_ioprox_compose_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 4) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);

    uint8_t output[16];
    memset(output, 0, sizeof(output));
    uint8_t result = encode_ioprox_params(data[0], data[1], (data[2] << 8) | data[3], output);

    if (result != STATUS_SUCCESS) {
        return data_frame_make(cmd, STATUS_CMD_ERR, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_SUCCESS, 16, output);
}

static data_frame_tx_t *cmd_processor_viking_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t card_buffer[4] = {0x00};
    status = scan_viking(card_buffer);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_LF_TAG_OK, sizeof(card_buffer), card_buffer);
}

static data_frame_tx_t *cmd_processor_pac_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t card_id[8] = {0x00};
    status = scan_pac(card_id);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_LF_TAG_OK, sizeof(card_id), card_id);
}

// PCF7930/7931: capture the raw LF envelope (SAADC) and return it for host-side demod.
// Il SAADC campiona l'inviluppo a ~125 ksps (1 campione per ciclo portante, 8 µs) con
// settle antenna di 2 ms: molto meglio della cattura a fronti del comparatore per la
// modulazione debole del PCF. Un blocco PCF (128 bit) dura ~50 ms → servono molti campioni.
// Param opzionali (big-endian): [0..1] timeout_ms, [2..3] max campioni.
#define PCF7931_READ_RAW        0x01    /* debug: [0x01][offset u16 BE][source] -> raw envelope chunk */

#define PCF7931_WRITE_PWD       0x01    /* send the password                     */
#define PCF7931_WRITE_FORCE     0x02    /* allow block 0                         */
#define PCF7931_WRITE_DEBUG     0x04    /* keep an envelope capture of the write */

static data_frame_tx_t *cmd_processor_pcf7931_read(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length > 0) {
        if (length != 4 || data[0] != PCF7931_READ_RAW) {
            return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
        }
        static uint8_t chunk[2048];
        uint16_t offset = ((uint16_t)data[1] << 8) | data[2];
        uint16_t n = pcf7931_capture_raw(chunk, sizeof(chunk), offset, data[3]);
        return data_frame_make(cmd, STATUS_LF_TAG_OK, n, chunk);
    }
    static pcf7931_data_t tag;
    status = scan_pcf7931(&tag);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    struct {
        uint8_t block_valid;
        uint8_t mem[PCF7931_MEM_SIZE];
        uint8_t period;
        uint8_t flags;
        uint8_t copies[PCF7931_BLOCK_COUNT];
    } PACKED payload;
    payload.block_valid = tag.block_valid;
    memcpy(payload.mem, tag.mem, PCF7931_MEM_SIZE);
    payload.period = tag.period;
    payload.flags  = tag.flags;
    memcpy(payload.copies, tag.copies, PCF7931_BLOCK_COUNT);
    return data_frame_make(cmd, STATUS_LF_TAG_OK, sizeof(payload), (uint8_t *)&payload);
}

static data_frame_tx_t *cmd_processor_pcf7931_write(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    // Program one byte in bytewise mode and verify it (read-after-write). Portato da
    // augustozanellato PR #575. Request: block(1) | byte_addr(1) | data(1) | flags(1) |
    // password[7] = 11 bytes. flags: PCF7931_WRITE_PWD invia la password,
    // PCF7931_WRITE_FORCE consente il block 0 (password), PCF7931_WRITE_DEBUG tiene la cattura.
    if (length != 1u + 1u + 1u + 1u + PCF7931_PASSWORD_LEN) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t block     = data[0];
    uint8_t byte_addr = data[1];
    uint8_t value     = data[2];
    uint8_t flags     = data[3];
    const uint8_t *pwd = &data[4];
    if (block == 0 && !(flags & PCF7931_WRITE_FORCE)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);   // block 0 holds the password
    }
    pcf7931_write_result_t res;
    status = pcf7931_write_byte(block, byte_addr, value, pwd,
                                (flags & PCF7931_WRITE_PWD) != 0,
                                (flags & PCF7931_WRITE_DEBUG) != 0, &res);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    struct {
        uint8_t verified;
        uint8_t rb_valid;
        uint8_t rb_block[PCF7931_BLOCK_SIZE];
        uint8_t first_rise_a[2];
        uint8_t first_rise_b[2];
        uint8_t rb_offset[2];
        uint8_t pulse_at[2];
        uint8_t tx_end[2];
        uint8_t raw_start[2];
    } PACKED payload;
    payload.verified = res.verified ? 1u : 0u;
    payload.rb_valid = res.rb_valid ? 1u : 0u;
    memcpy(payload.rb_block, res.rb_block, PCF7931_BLOCK_SIZE);
    #define PCF_PUT_BE16(dst, v) do { (dst)[0] = (uint8_t)((v) >> 8); (dst)[1] = (uint8_t)(v); } while (0)
    PCF_PUT_BE16(payload.first_rise_a, res.first_rise_a);
    PCF_PUT_BE16(payload.first_rise_b, res.first_rise_b);
    PCF_PUT_BE16(payload.rb_offset,    res.rb_offset);
    PCF_PUT_BE16(payload.pulse_at,     res.pulse_at);
    PCF_PUT_BE16(payload.tx_end,       res.tx_end);
    PCF_PUT_BE16(payload.raw_start,    res.raw_start);
    #undef PCF_PUT_BE16
    return data_frame_make(cmd, STATUS_LF_TAG_OK, sizeof(payload), (uint8_t *)&payload);
}

// T5577/T55x7 default-read: the tag streams its 32-bit blocks while powered. Capture
// the raw LF envelope (SAADC, come PCF7931) e lascia la demodulazione Manchester al host.
// Param opzionali (BE): [0..1] timeout_ms, [2..3] max campioni.
#define T55XX_RAW_LEN 4096
#define T55XX_RAW_DECIM 2
#define T55XX_RAW_TIMEOUT_MS 1500
static data_frame_tx_t *cmd_processor_t55xx_raw_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint32_t timeout_ms = T55XX_RAW_TIMEOUT_MS;
    uint16_t maxlen = T55XX_RAW_LEN;
    if (length >= 2) {
        timeout_ms = ((uint32_t)data[0] << 8) | data[1];
    }
    if (length >= 4) {
        uint16_t m = ((uint16_t)data[2] << 8) | data[3];
        if (m > 0 && m <= T55XX_RAW_LEN) {
            maxlen = m;
        }
    }
    uint8_t *outdata = malloc(maxlen);
    if (outdata == NULL) {
        return data_frame_make(cmd, STATUS_MEM_ERR, 0, NULL);
    }
    size_t outlen = 0;
    if (!raw_read_to_buffer_decim(outdata, maxlen, timeout_ms, &outlen, T55XX_RAW_DECIM) || outlen == 0) {   // SAADC envelope
        free(outdata);
        return data_frame_make(cmd, STATUS_LF_TAG_NO_FOUND, 0, NULL);
    }
    data_frame_tx_t *frame = data_frame_make(cmd, STATUS_LF_TAG_OK, outlen, outdata);
    free(outdata);
    if (frame == NULL) {
        return data_frame_make(cmd, STATUS_CREATE_RESPONSE_ERR, 0, NULL);
    }
    return frame;
}

/*
 * T55xx READ BLOCK in PASSWORD mode.
 *
 * Sends the password-read downlink (opcode PAGE0, 32-bit password, no lock bit, block address) and
 * then captures the tag's streamed response as a raw SAADC envelope, exactly like the default-read
 * raw scan. Purely additive: it reuses the existing t55xx_send_cmd downlink primitive and the shared
 * raw-capture helper, and does not touch any existing command path. The host demodulates the samples
 * and decides whether the password was accepted (a password-protected tag returns coherent block
 * data only for the correct password) — this is the device side of a T55xx password dictionary attack.
 *
 * Request payload: [password:4 big-endian][block:1]   — 5 bytes.
 * Response: raw SAADC envelope (same format as DATA_CMD_T55XX_RAW_SCAN), STATUS_LF_TAG_OK, or
 *           STATUS_LF_TAG_NO_FOUND if nothing was captured, STATUS_PAR_ERR on a bad payload.
 */
static data_frame_tx_t *cmd_processor_t55xx_read_block_pwd(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length < 5) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint32_t passwd = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) |
                      ((uint32_t)data[2] << 8)  |  (uint32_t)data[3];
    uint8_t block = data[4];
    if (block > 7) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint16_t maxlen = T55XX_RAW_LEN;
    uint32_t timeout_ms = T55XX_RAW_TIMEOUT_MS;
    uint8_t *outdata = malloc(maxlen);
    if (outdata == NULL) {
        return data_frame_make(cmd, STATUS_MEM_ERR, 0, NULL);
    }
    // Password reading mode downlink: 2-bit opcode + 32-bit password + lock(0) + 3-bit address.
    // (lock_bit = 0, data = NULL so no data field is emitted.)
    t55xx_send_cmd(T5577_OPCODE_PAGE0, &passwd, 0, NULL, block);
    size_t outlen = 0;
    if (!raw_read_to_buffer_decim(outdata, maxlen, timeout_ms, &outlen, T55XX_RAW_DECIM) || outlen == 0) {
        free(outdata);
        return data_frame_make(cmd, STATUS_LF_TAG_NO_FOUND, 0, NULL);
    }
    data_frame_tx_t *frame_pwd = data_frame_make(cmd, STATUS_LF_TAG_OK, outlen, outdata);
    free(outdata);
    if (frame_pwd == NULL) {
        return data_frame_make(cmd, STATUS_CREATE_RESPONSE_ERR, 0, NULL);
    }
    return frame_pwd;
}

// LF generico: cattura l'inviluppo SAADC e lo restituisce per la demod host (Indala, AWID,
// Paradox, FDX-B, ecc.). Param opzionali (big-endian): [0..1] timeout_ms, [2..3] max
// campioni (cap 4096 = frame TX max), [4] decimazione (1 = piena frequenza ~125 ksps).
#define LF_RAW_SCAN_LEN 4096
#define LF_RAW_SCAN_TIMEOUT_MS 1000
static data_frame_tx_t *cmd_processor_lf_raw_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint32_t timeout_ms = LF_RAW_SCAN_TIMEOUT_MS;
    uint16_t maxlen = LF_RAW_SCAN_LEN;
    uint8_t decim = 1;
    if (length >= 2) {
        timeout_ms = ((uint32_t)data[0] << 8) | data[1];
    }
    if (length >= 4) {
        uint16_t m = ((uint16_t)data[2] << 8) | data[3];
        if (m > 0 && m <= LF_RAW_SCAN_LEN) {
            maxlen = m;
        }
    }
    if (length >= 5 && data[4] > 0) {
        decim = data[4];
    }
    uint8_t *outdata = malloc(maxlen);
    if (outdata == NULL) {
        return data_frame_make(cmd, STATUS_MEM_ERR, 0, NULL);
    }
    size_t outlen = 0;
    if (!raw_read_to_buffer_decim(outdata, maxlen, timeout_ms, &outlen, decim) || outlen == 0) {
        free(outdata);
        return data_frame_make(cmd, STATUS_LF_TAG_NO_FOUND, 0, NULL);
    }
    data_frame_tx_t *frame = data_frame_make(cmd, STATUS_LF_TAG_OK, outlen, outdata);
    free(outdata);
    if (frame == NULL) {
        return data_frame_make(cmd, STATUS_CREATE_RESPONSE_ERR, 0, NULL);
    }
    return frame;
}

static data_frame_tx_t *cmd_processor_viking_write_to_t55xx(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t id[4];
        uint8_t new_key[4];
        uint8_t old_keys[4]; // we can have more than one... struct just to compute offsets with min 1 key
    } PACKED payload_t;
    payload_t *payload = (payload_t *)data;
    uint8_t old_key_count;
    bool use_passwd;
    if (!parse_t55xx_write_keys(data, length, offsetof(payload_t, old_keys), &old_key_count, &use_passwd)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    status = write_viking_to_t55xx(payload->id, payload->new_key, payload->old_keys, old_key_count, use_passwd);
    return data_frame_make(cmd, status, 0, NULL);
}


static data_frame_tx_t *cmd_processor_pac_write_to_t55xx(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t id[LF_PAC_TAG_ID_SIZE];
        uint8_t new_key[4];
        uint8_t old_keys[4];
    } PACKED payload_t;
    payload_t *payload = (payload_t *)data;
    uint8_t old_key_count;
    bool use_passwd;
    if (!parse_t55xx_write_keys(data, length, offsetof(payload_t, old_keys), &old_key_count, &use_passwd)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    status = write_pac_to_t55xx(payload->id, payload->new_key, payload->old_keys, old_key_count, use_passwd);
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_jablotron_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t card_buffer[5] = {0x00};
    status = scan_jablotron(card_buffer);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_LF_TAG_OK, sizeof(card_buffer), card_buffer);
}

static data_frame_tx_t *cmd_processor_awid_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t card_data[16] = {0};
    uint8_t hint = (data != NULL) ? data[0] : 0;
    status = scan_awid(card_data, hint);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_LF_TAG_OK, sizeof(card_data), card_data);
}

static data_frame_tx_t *cmd_processor_awid_write_to_t55xx(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t card_data[LF_AWID_TAG_ID_SIZE];  // awid payload: fmtLen, fc, cn, raw stream
        uint8_t new_key[4];
        uint8_t old_keys[4];  // min 1 key; more may follow
    } PACKED payload_t;
    payload_t *payload = (payload_t *)data;
    uint8_t old_key_count;
    bool use_passwd;
    if (!parse_t55xx_write_keys(data, length, offsetof(payload_t, old_keys), &old_key_count, &use_passwd)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    status = write_awid_to_t55xx(payload->card_data, payload->new_key, payload->old_keys, old_key_count, use_passwd);
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_paradox_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t card_data[16] = {0};
    uint8_t hint = (data != NULL) ? data[0] : 0;
    status = scan_paradox(card_data, hint);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_LF_TAG_OK, sizeof(card_data), card_data);
}

static data_frame_tx_t *cmd_processor_paradox_write_to_t55xx(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t card_data[LF_PARADOX_TAG_ID_SIZE];  // paradox payload: fc, cn, crc, raw stream
        uint8_t new_key[4];
        uint8_t old_keys[4];
    } PACKED payload_t;
    payload_t *payload = (payload_t *)data;
    uint8_t old_key_count;
    bool use_passwd;
    if (!parse_t55xx_write_keys(data, length, offsetof(payload_t, old_keys), &old_key_count, &use_passwd)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    status = write_paradox_to_t55xx(payload->card_data, payload->new_key, payload->old_keys, old_key_count, use_passwd);
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_pyramid_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t card_data[16] = {0};  // raw 128-bit Pyramid frame
    status = scan_pyramid(card_data);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_LF_TAG_OK, sizeof(card_data), card_data);
}

static data_frame_tx_t *cmd_processor_jablotron_write_to_t55xx(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t id[5];
        uint8_t new_key[4];
        uint8_t old_keys[4];
    } PACKED payload_t;
    payload_t *payload = (payload_t *)data;
    uint8_t old_key_count;
    bool use_passwd;
    if (!parse_t55xx_write_keys(data, length, offsetof(payload_t, old_keys), &old_key_count, &use_passwd)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    status = write_jablotron_to_t55xx(payload->id, payload->new_key, payload->old_keys, old_key_count, use_passwd);
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_lf_t55xx_write(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t block;    /* block number */
        uint8_t word[4];  /* 32-bit data word, big-endian */
        uint8_t use_pwd;  /* 1 = password write, 0 = open write */
        uint8_t pwd[4];   /* 32-bit password, big-endian (ignored when use_pwd == 0) */
        uint8_t page1;    /* 1 = target page 1, 0 = page 0 */
    } PACKED payload_t;

    if (length < sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *p = (payload_t *)data;

    bool    page1     = (bool)p->page1;
    uint8_t max_block = page1 ? 3u : 7u;

    if (p->block > max_block) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    uint32_t word    = bytes_to_num(p->word, 4);
    uint32_t passwd  = bytes_to_num(p->pwd,  4);
    bool     use_pwd = (bool)p->use_pwd;

    status = lf_t55xx_write_block(p->block, word, passwd, use_pwd, page1);
    return data_frame_make(cmd, status, 0, NULL);
}

#define GENERIC_READ_LEN 800
#define GENERIC_READ_TIMEOUT_MS 500
static data_frame_tx_t *cmd_processor_generic_read(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t *outdata = malloc(GENERIC_READ_LEN);

    if (outdata == NULL) {
        return data_frame_make(cmd, STATUS_MEM_ERR, 0, NULL);
    }

    size_t outlen = 0;
    if (!raw_read_to_buffer(outdata, GENERIC_READ_LEN, GENERIC_READ_TIMEOUT_MS, &outlen)) {
        free(outdata);
        return data_frame_make(cmd, STATUS_CMD_ERR, 0, NULL);
    };
    data_frame_tx_t *frame = data_frame_make(cmd, STATUS_LF_TAG_OK, outlen, outdata);

    free(outdata);

    if (frame == NULL) {
        return data_frame_make(cmd, STATUS_CREATE_RESPONSE_ERR, 0, NULL);
    }

    return frame;
}

#endif


static data_frame_tx_t *cmd_processor_set_active_slot(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 || data[0] >= TAG_MAX_SLOT_NUM) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    change_slot_auto(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_set_slot_tag_type(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t num_slot;
        uint16_t tag_type;
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *payload = (payload_t *)data;
    tag_specific_type_t tag_type = U16NTOHS(payload->tag_type);
    if (payload->num_slot >= TAG_MAX_SLOT_NUM || !is_tag_specific_type_valid(tag_type)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_emulation_change_type(payload->num_slot, tag_type);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_delete_slot_sense_type(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t num_slot;
        uint8_t sense_type;
    } PACKED payload_t;
    payload_t *payload = (payload_t *)data;
    if ((length != sizeof(payload_t)) ||
            (payload->num_slot >= TAG_MAX_SLOT_NUM) ||
            (payload->sense_type != TAG_SENSE_HF && payload->sense_type != TAG_SENSE_LF)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    tag_emulation_delete_data(payload->num_slot, payload->sense_type);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_set_slot_data_default(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t num_slot;
        uint16_t tag_type;
    } PACKED payload_t;
    if (length != sizeof(payload_t)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    payload_t *payload = (payload_t *)data;
    tag_specific_type_t tag_type = U16NTOHS(payload->tag_type);
    if (payload->num_slot >= TAG_MAX_SLOT_NUM || !is_tag_specific_type_valid(tag_type)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    // Every valid type has a factory, so a failure here is the flash write, not a missing type.
    status = tag_emulation_factory_data(payload->num_slot, tag_type) ? STATUS_SUCCESS : STATUS_FLASH_WRITE_FAIL;
    return data_frame_make(cmd, status, 0, NULL);
}

static data_frame_tx_t *cmd_processor_set_slot_enable(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t slot_index;
        uint8_t sense_type;
        uint8_t enabled;
    } PACKED payload_t;

    payload_t *payload = (payload_t *)data;
    if (length != sizeof(payload_t) ||
            payload->slot_index >= TAG_MAX_SLOT_NUM ||
            (payload->sense_type != TAG_SENSE_HF && payload->sense_type != TAG_SENSE_LF) ||
            payload->enabled > 1) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    uint8_t slot_now = payload->slot_index;
    tag_emulation_slot_set_enable(slot_now, payload->sense_type, payload->enabled);
    if ((!payload->enabled) &&
            (!is_slot_enabled(slot_now, payload->sense_type == TAG_SENSE_HF ? TAG_SENSE_LF : TAG_SENSE_HF))) {
        // HF and LF disabled, need to change slot
        uint8_t slot_prev = tag_emulation_slot_find_next(slot_now);
        NRF_LOG_INFO("slot_now = %d, slot_prev = %d", slot_now, slot_prev);
        if (slot_prev == slot_now) {
            set_slot_light_color(RGB_MAGENTA);
        } else {
            change_slot_auto(slot_prev);
        }
    }
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_slot_data_config_save(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_emulation_save();
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_active_slot(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t slot = tag_emulation_get_slot();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &slot);
}

static data_frame_tx_t *cmd_processor_get_slot_info(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    struct {
        uint16_t hf_tag_type;
        uint16_t lf_tag_type;
    } PACKED payload[TAG_MAX_SLOT_NUM];

    tag_slot_specific_type_t tag_types;
    for (uint8_t slot = 0; slot < TAG_MAX_SLOT_NUM; slot++) {
        tag_emulation_get_specific_types_by_slot(slot, &tag_types);
        payload[slot].hf_tag_type = U16HTONS(tag_types.tag_hf);
        payload[slot].lf_tag_type = U16HTONS(tag_types.tag_lf);
    }

    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(payload), (uint8_t *)&payload);
}

static data_frame_tx_t *cmd_processor_wipe_fds(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    bool success = fds_wipe();
    status = success ? STATUS_SUCCESS : STATUS_FLASH_WRITE_FAIL;
    delayed_reset(50);
    return data_frame_make(cmd, status, 0, NULL);
}

static bool get_active_em410x_type(tag_specific_type_t *tag_type_out, uint16_t *id_size_out) {
    tag_slot_specific_type_t tag_types;
    tag_emulation_get_specific_types_by_slot(tag_emulation_get_slot(), &tag_types);
    if (tag_types.tag_lf == TAG_TYPE_EM410X || tag_types.tag_lf == TAG_TYPE_EM410X_ELECTRA) {
        *tag_type_out = tag_types.tag_lf;
        *id_size_out = (tag_types.tag_lf == TAG_TYPE_EM410X_ELECTRA) ? LF_EM410X_ELECTRA_TAG_ID_SIZE : LF_EM410X_TAG_ID_SIZE;
        return true;
    }
    return false;
}

static data_frame_tx_t *cmd_processor_em410x_set_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_specific_type_t tag_type;
    uint16_t id_size;
    if (!get_active_em410x_type(&tag_type, &id_size) || length != id_size) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(tag_type);
    memcpy(buffer->buffer, data, id_size);
    tag_emulation_load_by_buffer(tag_type, false);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_em410x_get_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_specific_type_t tag_type;
    uint16_t id_size;
    if (!get_active_em410x_type(&tag_type, &id_size)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, data);  // no data in slot, don't send garbage
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(tag_type);
    uint8_t resp[2 + LF_EM410X_ELECTRA_TAG_ID_SIZE] = {0x00};
    resp[0] = tag_type >> 8;
    resp[1] = tag_type;
    memcpy(resp + 2, buffer->buffer, id_size);
    return data_frame_make(cmd, STATUS_SUCCESS, 2 + id_size, resp);
}

static data_frame_tx_t *cmd_processor_hidprox_set_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != LF_HIDPROX_TAG_ID_SIZE) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_HID_PROX);
    memcpy(buffer->buffer, data, LF_HIDPROX_TAG_ID_SIZE);
    tag_emulation_load_by_buffer(TAG_TYPE_HID_PROX, false);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_hidprox_get_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_slot_specific_type_t tag_types;
    tag_emulation_get_specific_types_by_slot(tag_emulation_get_slot(), &tag_types);
    if (tag_types.tag_lf != TAG_TYPE_HID_PROX) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, data);  // no data in slot, don't send garbage
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_HID_PROX);
    return data_frame_make(cmd, STATUS_SUCCESS, LF_HIDPROX_TAG_ID_SIZE, buffer->buffer);
}

static data_frame_tx_t *cmd_processor_ioprox_set_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != LF_IOPROX_TAG_ID_SIZE) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_IOPROX);
    memcpy(buffer->buffer, data, LF_IOPROX_TAG_ID_SIZE);
    tag_emulation_load_by_buffer(TAG_TYPE_IOPROX, false);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_awid_set_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != LF_AWID_TAG_ID_SIZE) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_AWID);
    memcpy(buffer->buffer, data, LF_AWID_TAG_ID_SIZE);
    tag_emulation_load_by_buffer(TAG_TYPE_AWID, false);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_awid_get_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_slot_specific_type_t tag_types;
    tag_emulation_get_specific_types_by_slot(tag_emulation_get_slot(), &tag_types);
    if (tag_types.tag_lf != TAG_TYPE_AWID) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, data);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_AWID);
    return data_frame_make(cmd, STATUS_SUCCESS, LF_AWID_TAG_ID_SIZE, buffer->buffer);
}

static data_frame_tx_t *cmd_processor_paradox_set_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != LF_PARADOX_TAG_ID_SIZE) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_PARADOX);
    memcpy(buffer->buffer, data, LF_PARADOX_TAG_ID_SIZE);
    tag_emulation_load_by_buffer(TAG_TYPE_PARADOX, false);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_paradox_get_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_slot_specific_type_t tag_types;
    tag_emulation_get_specific_types_by_slot(tag_emulation_get_slot(), &tag_types);
    if (tag_types.tag_lf != TAG_TYPE_PARADOX) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, data);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_PARADOX);
    return data_frame_make(cmd, STATUS_SUCCESS, LF_PARADOX_TAG_ID_SIZE, buffer->buffer);
}

static data_frame_tx_t *cmd_processor_idteck_set_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != LF_IDTECK_TAG_ID_SIZE) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_IDTECK);
    memcpy(buffer->buffer, data, LF_IDTECK_TAG_ID_SIZE);
    tag_emulation_load_by_buffer(TAG_TYPE_IDTECK, false);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_idteck_get_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_slot_specific_type_t tag_types;
    tag_emulation_get_specific_types_by_slot(tag_emulation_get_slot(), &tag_types);
    if (tag_types.tag_lf != TAG_TYPE_IDTECK) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, data);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_IDTECK);
    return data_frame_make(cmd, STATUS_SUCCESS, LF_IDTECK_TAG_ID_SIZE, buffer->buffer);
}

static data_frame_tx_t *cmd_processor_seos_read_emu_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_SEOS);
    nfc_tag_seos_information_t *info = (nfc_tag_seos_information_t *)buffer->buffer;

    uint8_t output[1+info->diversifier_len + 1+info->oid_len + 1+info->data_tag_len + 1+info->data_len + 2];
    uint16_t offset = 0;

    output[offset++] = info->data_len;
    memcpy(output+offset, info->data, info->data_len);
    offset += info->data_len;

    output[offset++] = info->oid_len;
    memcpy(output+offset, info->oid, info->oid_len);
    offset += info->oid_len;

    output[offset++] = info->data_tag_len;
    memcpy(output+offset, info->data_tag, info->data_tag_len);
    offset += info->data_tag_len;

    output[offset++] = info->diversifier_len;
    memcpy(output+offset, info->diversifier, info->diversifier_len);
    offset += info->diversifier_len;

    output[offset++] = info->hash_alg;
    output[offset++] = info->encr_alg;

    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(output), output);
}

static data_frame_tx_t *cmd_processor_seos_write_emu_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length < 6) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_SEOS);
    nfc_tag_seos_information_t *info = (nfc_tag_seos_information_t *)buffer->buffer;

    uint16_t offset = 0;

    uint8_t len = data[offset++];
    if (len > NFC_TAG_SEOS_DATA_MAX) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    info->data_len = len;
    memcpy(info->data, data+offset, len);
    offset += len;

    len = data[offset++];
    if (len > NFC_TAG_SEOS_OID_MAX) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    info->oid_len = len;
    memcpy(info->oid, data+offset, len);
    offset += len;

    len = data[offset++];
    if (len > NFC_TAG_SEOS_DATA_TAG_MAX) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    info->data_tag_len = len;
    memcpy(info->data_tag, data+offset, len);
    offset += len;

    len = data[offset++];
    if (len > NFC_TAG_SEOS_DIVERSIFIER_MAX) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    info->diversifier_len = len;
    memcpy(info->diversifier, data+offset, len);
    offset += len;

    info->hash_alg = data[offset++];
    info->encr_alg = data[offset++];

    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_seos_write_emu_keys(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 16 * 3) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_SEOS);
    nfc_tag_seos_information_t *info = (nfc_tag_seos_information_t *)buffer->buffer;

    memcpy(info->authkey, data+ 0, 16);
    memcpy(info->privenc, data+16, 16);
    memcpy(info->privmac, data+32, 16);

    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

#if defined(PROJECT_CHAMELEON_ULTRA)
// T55xx clone is only available on Chameleon Ultra; the Lite firmware
// has no LF reader hardware and does not compile the write_*_to_t55xx
// helpers in lf_reader_main.c.
static data_frame_tx_t *cmd_processor_idteck_write_to_t55xx(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    typedef struct {
        uint8_t card_data[LF_IDTECK_TAG_ID_SIZE];
        uint8_t new_key[4];
        uint8_t old_keys[4];
    } PACKED payload_t;

    payload_t *payload = (payload_t *)data;

    uint8_t old_key_count;
    bool use_passwd;
    if (!parse_t55xx_write_keys(data, length, offsetof(payload_t, old_keys), &old_key_count, &use_passwd)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    status = write_idteck_to_t55xx(payload->card_data, payload->new_key, payload->old_keys, old_key_count, use_passwd);
    return data_frame_make(cmd, status, 0, NULL);
}
#endif

static data_frame_tx_t *cmd_processor_ioprox_get_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_slot_specific_type_t tag_types;
    tag_emulation_get_specific_types_by_slot(tag_emulation_get_slot(), &tag_types);
    if (tag_types.tag_lf != TAG_TYPE_IOPROX) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, data);  // no data in slot, don't send garbage
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_IOPROX);
    return data_frame_make(cmd, STATUS_SUCCESS, LF_IOPROX_TAG_ID_SIZE, buffer->buffer);
}

static data_frame_tx_t *cmd_processor_viking_set_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != LF_VIKING_TAG_ID_SIZE) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_VIKING);
    memcpy(buffer->buffer, data, LF_VIKING_TAG_ID_SIZE);
    tag_emulation_load_by_buffer(TAG_TYPE_VIKING, false);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_viking_get_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_slot_specific_type_t tag_types;
    tag_emulation_get_specific_types_by_slot(tag_emulation_get_slot(), &tag_types);
    if (tag_types.tag_lf != TAG_TYPE_VIKING) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, data);  // no data in slot, don't send garbage
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_VIKING);
    return data_frame_make(cmd, STATUS_SUCCESS, LF_VIKING_TAG_ID_SIZE, buffer->buffer);
}

static data_frame_tx_t *cmd_processor_pac_set_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != LF_PAC_TAG_ID_SIZE) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_PAC);
    memcpy(buffer->buffer, data, LF_PAC_TAG_ID_SIZE);
    tag_emulation_load_by_buffer(TAG_TYPE_PAC, false);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_pac_get_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_slot_specific_type_t tag_types;
    tag_emulation_get_specific_types_by_slot(tag_emulation_get_slot(), &tag_types);
    if (tag_types.tag_lf != TAG_TYPE_PAC) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, data);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_PAC);
    return data_frame_make(cmd, STATUS_SUCCESS, LF_PAC_TAG_ID_SIZE, buffer->buffer);
}

static data_frame_tx_t *cmd_processor_jablotron_set_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != LF_JABLOTRON_TAG_ID_SIZE) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_JABLOTRON);
    memcpy(buffer->buffer, data, LF_JABLOTRON_TAG_ID_SIZE);
    tag_emulation_load_by_buffer(TAG_TYPE_JABLOTRON, false);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_jablotron_get_emu_id(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    tag_slot_specific_type_t tag_types;
    tag_emulation_get_specific_types_by_slot(tag_emulation_get_slot(), &tag_types);
    if (tag_types.tag_lf != TAG_TYPE_JABLOTRON) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, data);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_JABLOTRON);
    return data_frame_make(cmd, STATUS_SUCCESS, LF_JABLOTRON_TAG_ID_SIZE, buffer->buffer);
}

static nfc_tag_14a_coll_res_reference_t *get_coll_res_data(bool write) {
    nfc_tag_14a_coll_res_reference_t *info;
    tag_slot_specific_type_t tag_types;

    tag_emulation_get_specific_types_by_slot(tag_emulation_get_slot(), &tag_types);

    switch (tag_types.tag_hf) {
        case TAG_TYPE_MIFARE_1024:
        case TAG_TYPE_MIFARE_2048:
        case TAG_TYPE_MIFARE_4096:
        case TAG_TYPE_MIFARE_Mini:
            info = write ? get_mifare_coll_res() : get_saved_mifare_coll_res();
            break;
        case TAG_TYPE_MF0ICU1:
        case TAG_TYPE_MF0ICU2:
        case TAG_TYPE_MF0UL11:
        case TAG_TYPE_MF0UL21:
        case TAG_TYPE_NTAG_210:
        case TAG_TYPE_NTAG_212:
        case TAG_TYPE_NTAG_213:
        case TAG_TYPE_NTAG_215:
        case TAG_TYPE_NTAG_216:
            info = nfc_tag_mf0_ntag_get_coll_res();
            break;
        case TAG_TYPE_HF14A_4:
            info = nfc_tag_14a_4_get_coll_res();
            break;
        case TAG_TYPE_SEOS:
            info = nfc_tag_seos_get_coll_res();
            break;
        default:
            // no collision resolution data for slot
            info = NULL;
            break;
    }

    return info;
}

static data_frame_tx_t *cmd_processor_hf14a_get_anti_coll_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    nfc_tag_14a_coll_res_reference_t *info = get_coll_res_data(false);

    if (info == NULL) return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);

    // uidlen[1]|uid[uidlen]|atqa[2]|sak[1]|atslen[1]|ats[atslen]
    // dynamic length, so no struct
    uint8_t payload[1 + *info->size + 2 + 1 + 1 + 254];
    uint16_t offset = 0;
    payload[offset++] = *info->size;
    memcpy(&payload[offset], info->uid, *info->size);
    offset += *info->size;
    memcpy(&payload[offset], info->atqa, 2);
    offset += 2;
    payload[offset++] = *info->sak;
    if (info->ats->length > 0) {
        payload[offset++] = info->ats->length;
        memcpy(&payload[offset], info->ats->data, info->ats->length);
        offset += info->ats->length;
    } else {
        payload[offset++] = 0;
    }
    return data_frame_make(cmd, STATUS_SUCCESS, offset, payload);
}

static data_frame_tx_t *cmd_processor_mf1_set_detection_enable(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 || data[0] > 1) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_mf1_detection_log_clear();
    nfc_tag_mf1_set_detection_enable(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf1_get_detection_enable(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t is_enable = nfc_tag_mf1_is_detection_enable();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, (uint8_t *)(&is_enable));
}

static data_frame_tx_t *cmd_processor_mf1_get_detection_count(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint32_t count = nfc_tag_mf1_detection_log_count();
    if (count == 0xFFFFFFFF) {
        count = 0;
    }
    uint32_t payload = U32HTONL(count);
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(uint32_t), (uint8_t *)&payload);
}

static data_frame_tx_t *cmd_processor_mf1_get_detection_log(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint32_t count;
    uint32_t index;
    uint8_t *resp = NULL;
    nfc_tag_mf1_auth_log_t *logs = mf1_get_auth_log(&count);
    if (length != 4 || count == 0xFFFFFFFF) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    index = U32NTOHL(*(uint32_t *)data);
    // NRF_LOG_INFO("index = %d", index);
    if (index >= count) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    resp = (uint8_t *)(logs + index);
    length = MIN(count - index, NETDATA_MAX_DATA_LENGTH / sizeof(nfc_tag_mf1_auth_log_t)) * sizeof(nfc_tag_mf1_auth_log_t);
    return data_frame_make(cmd, STATUS_SUCCESS, length, resp);
}

static data_frame_tx_t *cmd_processor_mf1_write_emu_block_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length == 0 || (((length - 1) % NFC_TAG_MF1_DATA_SIZE) != 0)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t block_index = data[0];
    uint8_t block_count = (length - 1) / NFC_TAG_MF1_DATA_SIZE;
    if (block_index + block_count > NFC_TAG_MF1_BLOCK_MAX) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_MIFARE_4096);
    nfc_tag_mf1_information_t *info = (nfc_tag_mf1_information_t *)buffer->buffer;
    for (int i = 1, j = block_index; i < length; i += NFC_TAG_MF1_DATA_SIZE, j++) {
        uint8_t *p_block = &data[i];
        memcpy(info->memory[j], p_block, NFC_TAG_MF1_DATA_SIZE);
    }
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf1_read_emu_block_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if ((length != 2) || (data[1] < 1) || (data[1] > 32) || (data[0] + data[1] > NFC_TAG_MF1_BLOCK_MAX)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t block_index = data[0];
    uint8_t block_count = data[1];
    tag_data_buffer_t *buffer = get_buffer_by_tag_type(TAG_TYPE_MIFARE_4096);
    nfc_tag_mf1_information_t *info = (nfc_tag_mf1_information_t *)buffer->buffer;
    uint16_t result_length = block_count * NFC_TAG_MF1_DATA_SIZE;
    uint8_t result_buffer[result_length];
    for (int i = 0, j = block_index; i < result_length; i += NFC_TAG_MF1_DATA_SIZE, j++) {
        memcpy(&result_buffer[i], info->memory[j], NFC_TAG_MF1_DATA_SIZE);
    }
    return data_frame_make(cmd, STATUS_SUCCESS, result_length, result_buffer);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_write_emu_page_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t byte;
    uint8_t active_slot = tag_emulation_get_slot();

    tag_slot_specific_type_t active_slot_tag_types;
    tag_emulation_get_specific_types_by_slot(active_slot, &active_slot_tag_types);

    int nr_pages = nfc_tag_mf0_ntag_get_nr_pages_by_tag_type(active_slot_tag_types.tag_hf);
    // This means wrong slot type.
    if (nr_pages <= 0) return data_frame_make(cmd, STATUS_INVALID_SLOT_TYPE, 0, data);

    if (length < 2) {
        byte = nr_pages;
        return data_frame_make(cmd, STATUS_PAR_ERR, 1, &byte);
    }

    int page_index = data[0];
    int pages_count = data[1];
    int byte_length = (int)pages_count * NFC_TAG_MF0_NTAG_DATA_SIZE;

    if (pages_count == 0) return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
    else if (
        (page_index >= ((int)nr_pages))
        || (pages_count > (((int)nr_pages) - page_index))
        || (((int)length - 2) < byte_length)
    ) {
        byte = nr_pages;
        return data_frame_make(cmd, STATUS_PAR_ERR, 1, &byte);
    }

    tag_data_buffer_t *buffer = get_buffer_by_tag_type(active_slot_tag_types.tag_hf);
    nfc_tag_mf0_ntag_information_t *info = (nfc_tag_mf0_ntag_information_t *)buffer->buffer;

    memcpy(&info->memory[page_index][0], &data[2], byte_length);

    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_get_emu_page_count(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t byte;
    uint8_t active_slot = tag_emulation_get_slot();

    tag_slot_specific_type_t active_slot_tag_types;
    tag_emulation_get_specific_types_by_slot(active_slot, &active_slot_tag_types);

    int nr_pages = nfc_tag_mf0_ntag_get_nr_pages_by_tag_type(active_slot_tag_types.tag_hf);
    // This means wrong slot type.
    if (nr_pages <= 0) return data_frame_make(cmd, STATUS_INVALID_SLOT_TYPE, 0, data);

    // Convert the int value to u8 value if it's valid.
    byte = nr_pages;
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &byte);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_read_emu_page_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t byte;
    uint8_t active_slot = tag_emulation_get_slot();

    tag_slot_specific_type_t active_slot_tag_types;
    tag_emulation_get_specific_types_by_slot(active_slot, &active_slot_tag_types);

    int nr_pages = nfc_tag_mf0_ntag_get_nr_pages_by_tag_type(active_slot_tag_types.tag_hf);
    // This means wrong slot type.
    if (nr_pages <= 0) return data_frame_make(cmd, STATUS_INVALID_SLOT_TYPE, 0, data);

    if (length < 2) {
        byte = nr_pages;
        return data_frame_make(cmd, STATUS_PAR_ERR, 1, &byte);
    }

    int page_index = data[0];
    int pages_count = data[1];

    if (pages_count == 0) return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);

    tag_data_buffer_t *buffer = get_buffer_by_tag_type(active_slot_tag_types.tag_hf);
    nfc_tag_mf0_ntag_information_t *info = (nfc_tag_mf0_ntag_information_t *)buffer->buffer;

    return data_frame_make(cmd, STATUS_SUCCESS, pages_count * NFC_TAG_MF0_NTAG_DATA_SIZE, &info->memory[page_index][0]);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_get_version_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t *version_data = nfc_tag_mf0_ntag_get_version_data();
    if (version_data == NULL) return data_frame_make(cmd, STATUS_INVALID_SLOT_TYPE, 0, NULL);

    return data_frame_make(cmd, STATUS_SUCCESS, NFC_TAG_MF0_NTAG_VER_SIZE, version_data);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_set_version_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 8) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);

    uint8_t *version_data = nfc_tag_mf0_ntag_get_version_data();
    if (version_data == NULL) return data_frame_make(cmd, STATUS_INVALID_SLOT_TYPE, 0, NULL);
    memcpy(version_data, data, NFC_TAG_MF0_NTAG_VER_SIZE);

    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_get_signature_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t *signature_data = nfc_tag_mf0_ntag_get_signature_data();
    if (signature_data == NULL) return data_frame_make(cmd, STATUS_INVALID_SLOT_TYPE, 0, NULL);

    return data_frame_make(cmd, STATUS_SUCCESS, NFC_TAG_MF0_NTAG_SIG_SIZE, signature_data);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_set_signature_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != NFC_TAG_MF0_NTAG_SIG_SIZE) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);

    uint8_t *signature_data = nfc_tag_mf0_ntag_get_signature_data();
    if (signature_data == NULL) return data_frame_make(cmd, STATUS_INVALID_SLOT_TYPE, 0, NULL);
    memcpy(signature_data, data, NFC_TAG_MF0_NTAG_SIG_SIZE);

    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_get_counter_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);

    uint8_t index = data[0] & 0x7F;
    uint8_t *counter_data = nfc_tag_mf0_ntag_get_counter_data_by_index(index);
    if (counter_data == NULL) return data_frame_make(cmd, STATUS_INVALID_SLOT_TYPE, 0, NULL);

    bool tearing = (counter_data[MF0_NTAG_AUTHLIM_OFF_IN_CTR] & MF0_NTAG_AUTHLIM_MASK_IN_CTR) != 0;

    uint8_t response[4];
    memcpy(response, counter_data, 3);
    response[3] = tearing ? 0x00 : 0xBD;

    return data_frame_make(cmd, STATUS_SUCCESS, 4, response);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_set_counter_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 4) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);

    uint8_t index = data[0] & 0x7F;
    uint8_t *counter_data = nfc_tag_mf0_ntag_get_counter_data_by_index(index);
    if (counter_data == NULL) return data_frame_make(cmd, STATUS_INVALID_SLOT_TYPE, 0, NULL);

    // clear tearing event flag
    if ((data[0] & 0x80) == 0x80) {
        counter_data[MF0_NTAG_AUTHLIM_OFF_IN_CTR] &= ~MF0_NTAG_TEARING_MASK_IN_AUTHLIM;
    }

    // copy the actual counter value
    memcpy(counter_data, &data[1], 3);

    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_reset_auth_cnt(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    // all tags with counters support auth
    uint8_t *counter_data = nfc_tag_mf0_ntag_get_counter_data_by_index(0);
    if (counter_data == NULL) return data_frame_make(cmd, STATUS_INVALID_SLOT_TYPE, 0, NULL);

    uint8_t old_value = counter_data[MF0_NTAG_AUTHLIM_OFF_IN_CTR] & MF0_NTAG_AUTHLIM_MASK_IN_CTR;
    counter_data[MF0_NTAG_AUTHLIM_OFF_IN_CTR] &= ~MF0_NTAG_AUTHLIM_MASK_IN_CTR;

    return data_frame_make(cmd, STATUS_SUCCESS, 1, &old_value);
}

static data_frame_tx_t *cmd_processor_hf14a_set_anti_coll_data(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    // uidlen[1]|uid[uidlen]|atqa[2]|sak[1]|atslen[1]|ats[atslen]
    // dynamic length, so no struct
    if ((length < 1) || \
            (!is_valid_uid_size(data[0])) || \
            (length < 1 + data[0] + 2 + 1 + 1) || \
            (length < 1 + data[0] + 2 + 1 + 1 + data[1 + data[0] + 2 + 1])) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_14a_coll_res_reference_t *info = get_coll_res_data(true);

    uint16_t offset = 0;
    *(info->size) = (nfc_tag_14a_uid_size)data[offset];
    offset++;
    memcpy(info->uid, &data[offset], *(info->size));
    offset += *(info->size);
    memcpy(info->atqa, &data[offset], 2);
    offset += 2;
    info->sak[0] = data[offset];
    offset ++;
    info->ats->length = data[offset];
    offset ++;
    memcpy(info->ats->data, &data[offset], info->ats->length);
    offset += info->ats->length;
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_set_slot_tag_nick(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length < 3 || length > 34) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t slot = data[0];
    uint8_t sense_type = data[1];
    fds_slot_record_map_t map_info;
    if (slot >= TAG_MAX_SLOT_NUM || (sense_type != TAG_SENSE_HF && sense_type != TAG_SENSE_LF)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    get_fds_map_by_slot_sense_type_for_nick(slot, sense_type, &map_info);

    uint8_t buffer[36];
    buffer[0] = length - 2;
    memcpy(buffer + 1, data + 2, buffer[0]);

    bool ret = fds_write_sync(map_info.id, map_info.key, sizeof(buffer), buffer);
    if (!ret) {
        return data_frame_make(cmd, STATUS_FLASH_WRITE_FAIL, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_slot_tag_nick(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 2) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t slot = data[0];
    uint8_t sense_type = data[1];
    uint8_t buffer[36];
    fds_slot_record_map_t map_info;

    if (slot >= TAG_MAX_SLOT_NUM || (sense_type != TAG_SENSE_HF && sense_type != TAG_SENSE_LF)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    get_fds_map_by_slot_sense_type_for_nick(slot, sense_type, &map_info);
    uint16_t buffer_length = sizeof(buffer);
    bool ret = fds_read_sync(map_info.id, map_info.key, &buffer_length, buffer);
    if (!ret) {
        return data_frame_make(cmd, STATUS_FLASH_READ_FAIL, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_SUCCESS, buffer[0], &buffer[1]);
}

static data_frame_tx_t *cmd_processor_get_all_slot_nicks(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t response_buffer[TAG_MAX_SLOT_NUM * 2 * 37]; // Max possible size: 8 slots * 2 sense types * (1 byte length + 36 bytes nick)
    uint16_t response_length = 0;

    for (uint8_t slot = 0; slot < TAG_MAX_SLOT_NUM; slot++) {
        uint8_t hf_buffer[36];
        fds_slot_record_map_t hf_map_info;
        get_fds_map_by_slot_sense_type_for_nick(slot, TAG_SENSE_HF, &hf_map_info);
        uint16_t hf_buffer_length = sizeof(hf_buffer);
        bool hf_ret = fds_read_sync(hf_map_info.id, hf_map_info.key, &hf_buffer_length, hf_buffer);

        if (hf_ret && hf_buffer_length > 0) {
            response_buffer[response_length++] = hf_buffer[0];
            for (uint8_t i = 1; i <= hf_buffer[0] && i < hf_buffer_length; i++) {
                response_buffer[response_length++] = hf_buffer[i];
            }
        } else {
            response_buffer[response_length++] = 0;
        }

        uint8_t lf_buffer[36];
        fds_slot_record_map_t lf_map_info;
        get_fds_map_by_slot_sense_type_for_nick(slot, TAG_SENSE_LF, &lf_map_info);
        uint16_t lf_buffer_length = sizeof(lf_buffer);
        bool lf_ret = fds_read_sync(lf_map_info.id, lf_map_info.key, &lf_buffer_length, lf_buffer);

        if (lf_ret && lf_buffer_length > 0) {
            response_buffer[response_length++] = lf_buffer[0];
            for (uint8_t i = 1; i <= lf_buffer[0] && i < lf_buffer_length; i++) {
                response_buffer[response_length++] = lf_buffer[i];
            }
        } else {
            response_buffer[response_length++] = 0;
        }
    }

    return data_frame_make(cmd, STATUS_SUCCESS, response_length, response_buffer);
}

static data_frame_tx_t *cmd_processor_delete_slot_tag_nick(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 2) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t slot = data[0];
    uint8_t sense_type = data[1];
    fds_slot_record_map_t map_info;

    if (slot >= TAG_MAX_SLOT_NUM || (sense_type != TAG_SENSE_HF && sense_type != TAG_SENSE_LF)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    get_fds_map_by_slot_sense_type_for_nick(slot, sense_type, &map_info);
    bool ret = fds_delete_sync(map_info.id, map_info.key);
    if (!ret) {
        return data_frame_make(cmd, STATUS_FLASH_WRITE_FAIL, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf1_get_emulator_config(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t mf1_info[5] = {};
    mf1_info[0] = nfc_tag_mf1_is_detection_enable();
    mf1_info[1] = nfc_tag_mf1_is_gen1a_magic_mode();
    mf1_info[2] = nfc_tag_mf1_is_gen2_magic_mode();
    mf1_info[3] = nfc_tag_mf1_is_use_mf1_coll_res();
    mf1_info[4] = nfc_tag_mf1_get_write_mode();
    return data_frame_make(cmd, STATUS_SUCCESS, 5, mf1_info);
}

static data_frame_tx_t *cmd_processor_mf1_get_prng_type(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t type = nfc_tag_mf1_get_prng_type();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &type);
}

static data_frame_tx_t *cmd_processor_mf1_set_prng_type(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 || data[0] > 2) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_mf1_set_prng_type(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &data[0]);  // echo back the set value
}

static data_frame_tx_t *cmd_processor_mf1_get_gen1a_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t mode = nfc_tag_mf1_is_gen1a_magic_mode();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &mode);
}

static data_frame_tx_t *cmd_processor_mf1_set_gen1a_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 && data[0] > 1) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_mf1_set_gen1a_magic_mode(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf1_get_gen2_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t mode = nfc_tag_mf1_is_gen2_magic_mode();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &mode);
}

static data_frame_tx_t *cmd_processor_mf1_set_gen2_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 && data[0] > 1) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_mf1_set_gen2_magic_mode(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf1_get_block_anti_coll_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t mode = nfc_tag_mf1_is_use_mf1_coll_res();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &mode);
}

static data_frame_tx_t *cmd_processor_mf1_set_block_anti_coll_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 && data[0] > 1) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_mf1_set_use_mf1_coll_res(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf1_get_write_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t mode = nfc_tag_mf1_get_write_mode();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &mode);
}

static data_frame_tx_t *cmd_processor_mf1_set_write_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 || data[0] > 3) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_mf1_set_write_mode(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf1_get_field_off_do_reset(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t enable = nfc_tag_mf1_is_field_off_do_reset();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &enable);
}

static data_frame_tx_t *cmd_processor_mf1_set_field_off_do_reset(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 || data[0] >= 2) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_mf1_set_field_off_do_reset(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf1_get_nested_static_nonce(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t enable = nfc_tag_mf1_is_nested_static_nonce();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &enable);
}

static data_frame_tx_t *cmd_processor_mf1_set_nested_static_nonce(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 || data[0] >= 2) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_mf1_set_nested_static_nonce(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_get_enabled_slots(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    struct {
        uint8_t enabled_hf;
        uint8_t enabled_lf;
    } PACKED payload[TAG_MAX_SLOT_NUM];
    for (uint8_t slot = 0; slot < TAG_MAX_SLOT_NUM; slot++) {
        payload[slot].enabled_hf = is_slot_enabled(slot, TAG_SENSE_HF);
        payload[slot].enabled_lf = is_slot_enabled(slot, TAG_SENSE_LF);
    }
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(payload), (uint8_t *)&payload);
}

static data_frame_tx_t *cmd_processor_get_ble_connect_key(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    return data_frame_make(cmd, STATUS_SUCCESS, BLE_PAIRING_KEY_LEN, settings_get_ble_connect_key());
}

static data_frame_tx_t *cmd_processor_set_ble_connect_key(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != BLE_PAIRING_KEY_LEN) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    // Must be 6 ASCII characters, can only be 0-9.
    bool is_valid_key = true;
    for (uint8_t i = 0; i < BLE_PAIRING_KEY_LEN; i++) {
        if (data[i] < '0' || data[i] > '9') {
            is_valid_key = false;
            break;
        }
    }
    if (!is_valid_key) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    // Key is valid, we can update to config
    settings_set_ble_connect_key(data);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_delete_all_ble_bonds(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    advertising_stop();
    delete_bonds_all();
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

#if defined(PROJECT_CHAMELEON_ULTRA)


/**
 * before reader run, reset reader and on antenna,
 * we must to wait some time, to init picc(power).
 */
static data_frame_tx_t *before_reader_run(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    device_mode_t mode = get_device_mode();
    if (mode != DEVICE_MODE_READER) {
        return data_frame_make(cmd, STATUS_DEVICE_MODE_ERROR, 0, NULL);
    }
    return NULL;
}


/**
 * before reader run, reset reader and on antenna,
 * we must to wait some time, to init picc(power).
 */
static data_frame_tx_t *before_hf_reader_run(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    data_frame_tx_t *ret = before_reader_run(cmd, status, length, data);
    if (ret == NULL) {
        pcd_14a_reader_reset();
        pcd_14a_reader_antenna_on();
        bsp_delay_ms(8);
    }
    return ret;
}

/**
 * after reader run, off antenna, to keep battery.
 */
static data_frame_tx_t *after_hf_reader_run(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    pcd_14a_reader_antenna_off();
    return NULL;
}

#endif

// fct will be defined after m_data_cmd_map because we need to know its size
data_frame_tx_t *cmd_processor_get_device_capabilities(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data);

static data_frame_tx_t *cmd_processor_mf0_ntag_get_uid_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    int rc = nfc_tag_mf0_ntag_get_uid_mode();
    if (rc < 0) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    else {
        uint8_t mode = rc;
        return data_frame_make(cmd, STATUS_SUCCESS, 1, &mode);
    }
}

static data_frame_tx_t *cmd_processor_mf0_ntag_set_uid_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 || !nfc_tag_mf0_ntag_set_uid_mode(data[0] != 0)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_get_write_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t mode = nfc_tag_mf0_ntag_get_write_mode();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &mode);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_set_write_mode(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 || data[0] > 4) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_mf0_ntag_set_write_mode(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_set_detection_enable(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 1 || data[0] > 1) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_mf0_ntag_detection_log_clear();
    nfc_tag_mf0_ntag_set_detection_enable(data[0]);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_get_detection_enable(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t is_enable = nfc_tag_mf0_ntag_is_detection_enable();
    return data_frame_make(cmd, STATUS_SUCCESS, 1, (uint8_t *)(&is_enable));
}

static data_frame_tx_t *cmd_processor_mf0_ntag_get_detection_count(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint32_t count = nfc_tag_mf0_ntag_detection_log_count();
    if (count == 0xFFFFFFFF) {
        count = 0;
    }
    uint32_t payload = U32HTONL(count);
    return data_frame_make(cmd, STATUS_SUCCESS, sizeof(uint32_t), (uint8_t *)&payload);
}

static data_frame_tx_t *cmd_processor_mf0_ntag_get_detection_log(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint32_t count;
    uint32_t index;
    uint8_t *resp = NULL;
    nfc_tag_mf0_ntag_auth_log_t *logs = mf0_get_auth_log(&count);
    if (length != 4 || count == 0xFFFFFFFF) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    index = U32NTOHL(*(uint32_t *)data);
    if (index >= count) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    resp = (uint8_t *)(logs + index);
    length = MIN(count - index, NETDATA_MAX_DATA_LENGTH / sizeof(nfc_tag_mf0_ntag_auth_log_t)) * sizeof(nfc_tag_mf0_ntag_auth_log_t);
    return data_frame_make(cmd, STATUS_SUCCESS, length, resp);
}

static data_frame_tx_t *cmd_processor_mf0_get_emulator_config(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t mf0_info[3] = {};
    mf0_info[0] = nfc_tag_mf0_ntag_is_detection_enable();
    mf0_info[1] = nfc_tag_mf0_ntag_get_uid_mode();
    mf0_info[2] = nfc_tag_mf0_ntag_get_write_mode();
    return data_frame_make(cmd, STATUS_SUCCESS, 3, mf0_info);
}

/**
 * (cmd -> processor) function map, the map struct is:
 *       cmd code                               before process               cmd processor                                after process
 */
#if defined(PROJECT_CHAMELEON_ULTRA)
static data_frame_tx_t *cmd_processor_em4x05_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    em4x05_data_t tag = {0};
    status = scan_em4x05(&tag);
    if (status != STATUS_LF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    struct {
        uint32_t config;
        uint32_t uid;
        uint32_t uid_hi;
        uint8_t  is_em4x69;
    } PACKED payload;
    payload.config    = U32HTONL(tag.config);
    payload.uid       = U32HTONL(tag.uid);
    payload.uid_hi    = U32HTONL(tag.uid_hi);
    payload.is_em4x69 = tag.is_em4x69 ? 1 : 0;
    return data_frame_make(cmd, STATUS_LF_TAG_OK, sizeof(payload), (uint8_t *)&payload);
}

// EM4x05/EM4x69: prova una password (login). Payload = 4 byte password (big-endian).
// Ritorna LF_TAG_OK se il chip ACKa (password corretta), LF_TAG_NO_FOUND altrimenti.
static data_frame_tx_t *cmd_processor_em4x05_login(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length != 4) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint32_t pwd = ((uint32_t)data[0] << 24) | ((uint32_t)data[1] << 16) | ((uint32_t)data[2] << 8) | data[3];
    bool ok = em4x05_try_password(pwd, 1000);
    return data_frame_make(cmd, ok ? STATUS_LF_TAG_OK : STATUS_LF_TAG_NO_FOUND, 0, NULL);
}

static data_frame_tx_t *cmd_processor_lf_sniff(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    /* Optional 2-byte big-endian timeout in ms from host (default 2000ms) */
    uint32_t timeout_ms = 2000;
    if (length >= 2) {
        timeout_ms = ((uint32_t)data[0] << 8) | data[1];
        if (timeout_ms == 0 || timeout_ms > 10000) timeout_ms = 2000;
    }

    static uint8_t sniff_buf[LF_SNIFF_MAX_SAMPLES];
    size_t outlen = 0;
    raw_read_to_buffer(sniff_buf, LF_SNIFF_MAX_SAMPLES, timeout_ms, &outlen);

    if (outlen == 0) {
        return data_frame_make(cmd, STATUS_LF_TAG_NO_FOUND, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_LF_TAG_OK, (uint16_t)outlen, sniff_buf);
}

/* ========================================================================
 * HF14A AUTH TRACE — full anticoll + Crypto1 auth flow, every frame returned.
 *
 * Performs a complete reader-side auth sequence against a real MIFARE Classic
 * tag and packs every wire frame (synthesized anticoll + actual auth) into the
 * same trace-buffer format used by `hf 14a sniff`, so the existing host-side
 * decoder can render the full exchange.
 *
 * Buffer format (identical to hf 14a sniff): [bits_be16][data...] per frame.
 * Bit15 of the bit-count header: 0 = reader→card, 1 = card→reader.
 *
 * Request payload: [type:1][block:1][key:6]   — 8 bytes total
 *   type:  PICC_AUTHENT1A (0x60) or PICC_AUTHENT1B (0x61)
 *   block: target block number
 *   key:   6-byte sector key
 *
 * Response payload: packed frame buffer, decoded host-side.
 * Status: STATUS_HF_TAG_OK if the auth completed (NT, NR||AR, AT all captured),
 *         STATUS_HF_TAG_NO if no card was found,
 *         STATUS_MF_ERR_AUTH if AT was wrong or missing (partial trace returned),
 *         STATUS_PAR_ERR on bad payload length.
 * ======================================================================== */
#define HF_AUTH_TRACE_BUF_SIZE 256

static uint8_t  m_auth_trace_buf[HF_AUTH_TRACE_BUF_SIZE];
static uint16_t m_auth_trace_len = 0;

/* Append one frame to the trace buffer, mirroring hf14a_sniff_store(). */
static void auth_trace_store(const uint8_t *data, uint16_t szBits, bool is_tx) {
    uint16_t szBytes = (szBits + 7) / 8;
    if (m_auth_trace_len + 2 + szBytes > HF_AUTH_TRACE_BUF_SIZE) return;
    uint16_t hdr = szBits | (is_tx ? 0x8000u : 0x0000u);
    m_auth_trace_buf[m_auth_trace_len++] = (hdr >> 8) & 0xFF;
    m_auth_trace_buf[m_auth_trace_len++] =  hdr        & 0xFF;
    memcpy(&m_auth_trace_buf[m_auth_trace_len], data, szBytes);
    m_auth_trace_len += szBytes;
}

/* Synthesize the anticoll/SELECT/SAK/RATS/ATS frames from a populated tag
 * struct. The wire frames during scan_auto are perfectly determined by the
 * tag descriptor, so we reconstruct them rather than tap rc522.c.
 *
 * For 4-byte UID (cascade=1): CL1 with full UID.
 * For 7-byte UID (cascade=2): CL1 with CT||UID0..2, CL2 with UID3..6.
 * For 10-byte UID (cascade=3): CL1, CL2, CL3.
 *
 * The "first SAK" for an incomplete UID has bit 2 set (cascade flag); we
 * synthesize it as 0x04 (cascade required, no further info), which matches
 * what every real cascading tag returns. Final SAK is the captured tag->sak.
 */
static void auth_trace_emit_anticoll(const picc_14a_tag_t *tag) {
    /* 1. REQA — 7 bits, reader→card */
    uint8_t reqa = PICC_REQIDL;
    auth_trace_store(&reqa, 7, false);

    /* 2. ATQA — 16 bits, card→reader */
    auth_trace_store(tag->atqa, 16, true);

    /* 3. Anticoll/SELECT cycles — one per cascade level */
    const uint8_t cascade_anticoll[3] = { PICC_ANTICOLL1, PICC_ANTICOLL2, PICC_ANTICOLL3 };
    uint8_t uid_pos = 0;
    for (uint8_t cl = 0; cl < tag->cascade; cl++) {
        bool is_last = (cl == (uint8_t)(tag->cascade - 1));

        /* Anticoll request: <SEL> 0x20 — 16 bits, reader→card */
        uint8_t anticoll[2] = { cascade_anticoll[cl], 0x20 };
        auth_trace_store(anticoll, 16, false);

        /* Anticoll response: CT||UID3 + BCC for non-last, or UID4 + BCC for last
         * with full UID inline. 5 bytes / 40 bits, card→reader. */
        uint8_t resp[5];
        if (is_last) {
            /* Last level — 4 bytes of UID at the end of tag->uid */
            memcpy(resp, &tag->uid[uid_pos], 4);
        } else {
            /* Cascading — CT (0x88) + 3 bytes UID */
            resp[0] = 0x88;
            memcpy(&resp[1], &tag->uid[uid_pos], 3);
            uid_pos += 3;
        }
        resp[4] = resp[0] ^ resp[1] ^ resp[2] ^ resp[3];  /* BCC */
        auth_trace_store(resp, 40, true);

        /* SELECT: <SEL> 0x70 + 5-byte CT/UID/BCC + 2-byte CRC = 9 bytes / 72 bits */
        uint8_t sel[9] = { cascade_anticoll[cl], 0x70 };
        memcpy(&sel[2], resp, 5);
        crc_14a_calculate(sel, 7, &sel[7]);
        auth_trace_store(sel, 72, false);

        /* SAK: 1 byte SAK + 2-byte CRC = 24 bits, card→reader.
         * Intermediate cascades: synthesize SAK=0x04 (cascade bit set, generic).
         * Last cascade: real tag->sak. */
        uint8_t sak_frame[3];
        sak_frame[0] = is_last ? tag->sak : 0x04;
        crc_14a_calculate(sak_frame, 1, &sak_frame[1]);
        auth_trace_store(sak_frame, 24, true);
    }

    /* 4. RATS / ATS — only if scan_auto did RATS and the tag responded */
    if (tag->ats_len > 0) {
        /* RATS request: 0xE0 0x40 + 2-byte CRC = 4 bytes / 32 bits, reader→card.
         * 0x40 = FSDI=4 (FSD=48), CID=0 — same as pcd_14a_reader_ats_request(). */
        uint8_t rats[4] = { PICC_RATS, 0x40 };
        crc_14a_calculate(rats, 2, &rats[2]);
        auth_trace_store(rats, 32, false);

        /* ATS response: ats_len bytes (CRC was stripped by rc522 layer) +
         * recomputed 2-byte CRC, card→reader. */
        if ((uint16_t)tag->ats_len + 2 <= 64) {
            uint8_t ats_frame[64];
            memcpy(ats_frame, tag->ats, tag->ats_len);
            crc_14a_calculate(ats_frame, tag->ats_len, &ats_frame[tag->ats_len]);
            auth_trace_store(ats_frame, (tag->ats_len + 2) * 8, true);
        }
    }
}

/* Software-side MIFARE Classic auth tap. Mirrors mf1_toolbox.c::authex() but
 * stores every TX/RX frame into the trace buffer instead of just returning a
 * status. Fixed reader nonce 12345678 is used (same as authex). */
static uint8_t auth_trace_do_auth(picc_14a_tag_t *tag, uint8_t type, uint8_t blockNo, const uint8_t *key6) {
    struct Crypto1State pcs = { 0, 0 };
    static const uint8_t nr[4] = { 0x12, 0x34, 0x56, 0x78 };  /* fixed reader nonce */
    uint8_t  par[8]            = { 0 };
    uint8_t  mf_nr_ar[8]       = { 0 };
    uint8_t  answer[8]         = { 0 };
    uint8_t  parity_resp[8]    = { 0 };
    uint16_t len               = 0;
    uint8_t  status;

    /* AUTH command frame: [type, blockNo, CRC, CRC] — 32 bits, reader→card */
    uint8_t auth_cmd[4] = { type, blockNo };
    crc_14a_calculate(auth_cmd, 2, &auth_cmd[2]);
    auth_trace_store(auth_cmd, 32, false);

    /* Send AUTH, expect 4-byte NT (plaintext on first auth). We use the same
     * primitive as authex's send_cmd() under the non-encrypted path. */
    pcd_14a_reader_bytes_transfer(PCD_TRANSCEIVE, auth_cmd, 4, answer, &len, U8ARR_BIT_LEN(answer));
    if (len != 32) {
        return STATUS_HF_ERR_STAT;  /* no NT — partial trace already in buffer */
    }

    /* Capture NT — 32 bits, card→reader */
    auth_trace_store(answer, 32, true);
    uint32_t nt = ((uint32_t)answer[0] << 24) | ((uint32_t)answer[1] << 16)
                  | ((uint32_t)answer[2] <<  8) |  (uint32_t)answer[3];

    /* Initialise Crypto1 with key (LSB-first, MIFARE convention) */
    uint64_t ui64Key = 0;
    for (int i = 0; i < 6; i++) ui64Key |= (uint64_t)key6[i] << ((5 - i) * 8);
    crypto1_init(&pcs, ui64Key);

    /* First auth: feed (nt ^ uid) as plaintext into the cipher */
    uint32_t uid32 = get_u32_tag_uid(tag);
    crypto1_word(&pcs, nt ^ uid32, 0);

    /* Encrypt NR + parity */
    for (int pos = 0; pos < 4; pos++) {
        mf_nr_ar[pos] = crypto1_byte(&pcs, nr[pos], 0) ^ nr[pos];
        par[pos]      = filter(pcs.odd) ^ oddparity8(nr[pos]);
    }
    /* Compute AR = prng_successor(nt, 32) and encrypt byte-by-byte */
    uint32_t nt_succ = prng_successor(nt, 32);
    for (int pos = 4; pos < 8; pos++) {
        nt_succ = prng_successor(nt_succ, 8);
        mf_nr_ar[pos] = crypto1_byte(&pcs, 0x00, 0) ^ (nt_succ & 0xFF);
        par[pos]      = filter(pcs.odd) ^ oddparity8(nt_succ & 0xFF);
    }

    /* Capture NR||AR (encrypted) — 64 bits, reader→card. Stored before the
     * actual transfer so we still have the trace if the transfer fails. */
    auth_trace_store(mf_nr_ar, 64, false);

    /* Send NR||AR with manual parity, expect 4-byte AT */
    pcd_14a_reader_bits_transfer(mf_nr_ar, 64, par, answer, parity_resp, &len, U8ARR_BIT_LEN(answer));
    if (len != 32) {
        return STATUS_MF_ERR_AUTH;  /* no AT — auth was rejected, partial trace */
    }

    /* Capture AT — 32 bits, card→reader (still encrypted on the wire) */
    auth_trace_store(answer, 32, true);

    /* Verify AT == prng_successor(nt, 64) ^ ks3 */
    uint32_t at_recv = ((uint32_t)answer[0] << 24) | ((uint32_t)answer[1] << 16)
                       | ((uint32_t)answer[2] <<  8) |  (uint32_t)answer[3];
    uint32_t ntpp    = prng_successor(nt_succ, 32) ^ crypto1_word(&pcs, 0, 0);
    status = (ntpp == at_recv) ? STATUS_HF_TAG_OK : STATUS_MF_ERR_AUTH;

    /* Auth state may be left armed in the RC522 — clear it for safety so
     * subsequent reader operations start clean. */
    pcd_14a_reader_mf1_unauth();
    return status;
}

static data_frame_tx_t *cmd_processor_hf14a_auth_trace(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    /* Payload: [type:1][block:1][key:6][timeout_ms_be16:2] = 10 bytes.
     * Backward-compatible short form [type:1][block:1][key:6] = 8 bytes still
     * accepted; default 5000ms. */
    uint32_t timeout_ms = 5000;
    if (length == 10) {
        timeout_ms = ((uint32_t)data[8] << 8) | data[9];
        if (timeout_ms == 0 || timeout_ms > 30000) timeout_ms = 5000;
    } else if (length != 8) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t type    = data[0];
    uint8_t block   = data[1];
    uint8_t *key    = &data[2];
    if (type != PICC_AUTHENT1A && type != PICC_AUTHENT1B) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    m_auth_trace_len = 0;

    /* Step 1: poll for a tag in the field until present or timeout.
     * scan_auto internally tries twice with REQA; if no card is present
     * each attempt fails fast (~3-5 ms) and we back off briefly between
     * iterations to keep the WDT happy and avoid hammering the RC522.
     * The antenna is already on (before_hf_reader_run hook) and stays on
     * for the whole polling window — same behaviour as a desktop reader. */
    picc_14a_tag_t tag;
    uint8_t scan_status = STATUS_HF_TAG_NO;
    autotimer *p_at = bsp_obtain_timer(0);
    while (NO_TIMEOUT_1MS(p_at, timeout_ms)) {
        scan_status = pcd_14a_reader_scan_auto(&tag);
        if (scan_status == STATUS_HF_TAG_OK) {
            break;
        }
        /* 50 ms back-off between attempts — yields to USB/BLE main loop
         * and keeps the WDT fed (timeout is 5000 ms). */
        for (int i = 0; i < 50; i++) {
            bsp_delay_ms(1);
            bsp_wdt_feed();
        }
    }
    bsp_return_timer(p_at);

    if (scan_status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, STATUS_HF_TAG_NO, 0, NULL);
    }

    /* Step 2: synthesize the wire frames that scan_auto just produced */
    auth_trace_emit_anticoll(&tag);

    /* Step 3: perform the auth, tapping every TX/RX into the same buffer */
    uint8_t auth_status = auth_trace_do_auth(&tag, type, block, key);

    /* Always return the buffer — even on auth failure, the partial trace is
     * useful for diagnosing why (wrong key vs. wrong block vs. no NT etc.). */
    if (m_auth_trace_len == 0) {
        return data_frame_make(cmd, auth_status, 0, NULL);
    }
    return data_frame_make(cmd, auth_status, m_auth_trace_len, m_auth_trace_buf);
}

#define HF_SNIFF_BUF_SIZE   3800   /* leave room for USB framing */
#define HF_SNIFF_MAX_FRAMES  200

static uint8_t  m_sniff_buf[HF_SNIFF_BUF_SIZE];
static uint16_t m_sniff_buf_len = 0;
static bool     m_sniff_active  = false;
static uint16_t m_sniff_cb_count = 0;   /* debug: total callback invocations */

/* Encode one frame into m_sniff_buf.
 * Format: [szBits_be16][data...]
 * Bit 15 of szBits: 0 = reader→card (RX), 1 = card→reader (TX).
 * Real szBits always < 512 so bit15 is always free in genuine frames.
 * Old parsers (bit15=0 for all frames) still work correctly. */
static void hf14a_sniff_store(const uint8_t *data, uint16_t szBits, bool is_tx) {
    uint16_t szBytes = (szBits + 7) / 8;
    if (m_sniff_buf_len + 2 + szBytes > HF_SNIFF_BUF_SIZE) return;
    uint16_t hdr = szBits | (is_tx ? 0x8000u : 0x0000u);
    m_sniff_buf[m_sniff_buf_len++] = (hdr >> 8) & 0xFF;
    m_sniff_buf[m_sniff_buf_len++] =  hdr        & 0xFF;
    memcpy(&m_sniff_buf[m_sniff_buf_len], data, szBytes);
    m_sniff_buf_len += szBytes;
}

static void hf14a_sniff_frame_cb(const uint8_t *data, uint16_t szBits) {
    m_sniff_cb_count++;   /* count even if buffer full or inactive */
    if (!m_sniff_active) return;
    hf14a_sniff_store(data, szBits, false);  /* reader→card */
}

static void hf14a_sniff_tx_frame_cb(const uint8_t *data, uint16_t szBits) {
    if (!m_sniff_active) return;
    hf14a_sniff_store(data, szBits, true);   /* card→reader */
}

static data_frame_tx_t *cmd_processor_hf14a_sniff(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    /* Optional 2-byte big-endian timeout in ms (default 5000ms) */
    uint32_t timeout_ms = 5000;
    if (length >= 2) {
        timeout_ms = ((uint32_t)data[0] << 8) | data[1];
        if (timeout_ms == 0 || timeout_ms > 30000) timeout_ms = 5000;
    }

    /* Reload active slot data before sniffing.
     * The NFCT anti-collision response is built from m_tag_information which
     * points into the shared tag data buffer. After a slot switch the buffer
     * may still contain the previous slot's UID if the FDS async load has not
     * completed. A forced reload here ensures the correct UID is presented
     * during the sniff session.
     * A short settle delay follows to allow the reload to complete before
     * the first field detection can trigger the anti-collision path. */
    tag_emulation_load_data();
    bsp_delay_ms(100);

    /* Install sniff callback into the already-running tag emulation stack.
     * Do NOT call tag_mode_enter() or sense_switch() here — those reinit
     * NFCT and wipe the anti-collision data, breaking the emulation.
     * The device must already be in emulator mode (hw mode --emulator)
     * with a slot active before running this command. */
    m_sniff_buf_len = 0;
    m_sniff_cb_count = 0;
    m_sniff_active  = true;
    /* passive mode intentionally disabled: CU acts as the card so it must
     * respond normally to the reader (ATQA/UID/SAK). TX sniff captures responses. */
    nfc_tag_14a_set_sniff_cb(hf14a_sniff_frame_cb);
    nfc_tag_14a_set_tx_sniff_cb(hf14a_sniff_tx_frame_cb);

    /* Wait for duration, yielding each ms so USB stack stays alive.
     * Feed watchdog every iteration — WDT timeout is 5000ms and the
     * main loop cannot feed it while we are blocking here. */
    autotimer *p_at = bsp_obtain_timer(0);
    while (NO_TIMEOUT_1MS(p_at, timeout_ms)) {
        bsp_delay_ms(1);
        bsp_wdt_feed();
    }
    bsp_return_timer(p_at);

    /* Remove callback and restore normal sense state */
    m_sniff_active = false;
    /* (passive mode was not enabled, nothing to restore) */
    nfc_tag_14a_clear_sniff_cb();
    nfc_tag_14a_clear_tx_sniff_cb();
    tag_emulation_sense_run();  /* restore slot-based sense state */

    if (m_sniff_buf_len == 0) {
        return data_frame_make(cmd, STATUS_HF_TAG_NO, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_SUCCESS, m_sniff_buf_len, m_sniff_buf);
}

/* ========================================================================
 * HF14A-4 ISO14443-4 T=CL emulation commands (6000-range)
 * ======================================================================== */

/**
 * HF14A-4 APDU recv — non-blocking poll.
 * Returns STATUS_SUCCESS + APDU bytes if one is pending, STATUS_HF_TAG_NO otherwise.
 */
static data_frame_tx_t *cmd_processor_hf14a_4_apdu_recv(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    static uint8_t apdu_buf[NFC_14A_4_MAX_APDU];
    uint16_t apdu_len = 0;
    extern bool nfc_tag_14a_4_get_pending_apdu(uint8_t *buf, uint16_t *length);
    if (nfc_tag_14a_4_get_pending_apdu(apdu_buf, &apdu_len)) {
        return data_frame_make(cmd, STATUS_SUCCESS, apdu_len, apdu_buf);
    }
    return data_frame_make(cmd, STATUS_HF_TAG_NO, 0, NULL);
}

/**
 * HF14A-4 APDU send — push a response for the next WTX-waiting I-block.
 * payload: len_be16(2) + resp_bytes
 */
static data_frame_tx_t *cmd_processor_hf14a_4_apdu_send(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    extern void nfc_tag_14a_4_set_response(const uint8_t *data, uint16_t length);
    if (length < 2) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    uint16_t resp_len = ((uint16_t)data[0] << 8) | data[1];
    if (resp_len > NFC_14A_4_MAX_APDU || length < 2 + resp_len)
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    nfc_tag_14a_4_set_response(&data[2], resp_len);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

/**
 * HF14A-4 set anti-collision data (UID/ATQA/SAK/ATS).
 * payload: uid_len(1) uid(n) atqa(2) sak(1) ats_len(1) ats(m)
 */
static data_frame_tx_t *cmd_processor_hf14a_4_set_anti_coll(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length < 1 || !is_valid_uid_size(data[0]) ||
            length < 1 + data[0] + 2 + 1 + 1 ||
            length < 1 + data[0] + 2 + 1 + 1 + data[1 + data[0] + 2 + 1]) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    nfc_tag_14a_coll_res_reference_t *info = get_coll_res_data(true);
    if (info == NULL) return data_frame_make(cmd, STATUS_HF_TAG_NO, 0, NULL);
    uint16_t offset = 0;
    *(info->size) = (nfc_tag_14a_uid_size)data[offset];
    offset++;
    memcpy(info->uid,  &data[offset], *(info->size));
    offset += *(info->size);
    memcpy(info->atqa, &data[offset], 2);
    offset += 2;
    info->sak[0]      = data[offset];
    offset++;
    info->ats->length = data[offset];
    offset++;
    memcpy(info->ats->data, &data[offset], info->ats->length);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

/**
 * HF14A-4 add static APDU response pair (pre-load before hw mode -e).
 * payload: cmd_len(1) cmd(n) resp_len(1) resp(m)
 * If cmd_len==0, clears all static responses.
 */
static data_frame_tx_t *cmd_processor_hf14a_4_static_resp(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length == 0) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    uint8_t cmd_len = data[0];
    if (cmd_len == 0) {
        nfc_tag_14a_4_clear_static_responses();
        return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
    }
    if (length < (uint16_t)(1 + cmd_len + 2)) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    /* resp_len is 2 bytes big-endian to support responses > 255 bytes */
    uint16_t resp_len = ((uint16_t)data[1 + cmd_len] << 8) | data[2 + cmd_len];
    if (length < (uint16_t)(1 + cmd_len + 2 + resp_len)) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    nfc_tag_14a_4_add_static_response(&data[1], cmd_len, &data[3 + cmd_len], (uint8_t)resp_len);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}

/**
 * HF14A scan keeping field alive after completion — identical to hf14a_scan
 * but registered without after_hf_reader_run so the field stays on and the
 * card remains in T=CL state for subsequent hf14a_raw APDU calls.
 */
static data_frame_tx_t *cmd_processor_hf14a_scan_keep(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    picc_14a_tag_t taginfo;
    status = pcd_14a_reader_scan_auto(&taginfo);
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    uint8_t payload[1 + sizeof(taginfo.uid) + sizeof(taginfo.atqa) + sizeof(taginfo.sak) + 1 + 254];
    uint16_t offset = 0;
    payload[offset++] = taginfo.uid_len;
    memcpy(&payload[offset], taginfo.uid, taginfo.uid_len);
    offset += taginfo.uid_len;
    memcpy(&payload[offset], taginfo.atqa, sizeof(taginfo.atqa));
    offset += sizeof(taginfo.atqa);
    payload[offset++] = taginfo.sak;
    payload[offset++] = taginfo.ats_len;
    memcpy(&payload[offset], taginfo.ats, taginfo.ats_len);
    offset += taginfo.ats_len;
    return data_frame_make(cmd, STATUS_HF_TAG_OK, offset, payload);
}


/**
 * HF14A-4 reader APDU — activate field, select card (with RATS), send one
 * ISO14443-4 T=CL APDU, return the response, keep field alive.
 *
 * This performs the full select+RATS+APDU sequence in a single firmware call,
 * avoiding the USB round-trip gap that would cause the card to lose power.
 *
 * payload: apdu_bytes (raw APDU, no PCB wrapping needed — added here)
 * returns: raw APDU response bytes (PCB stripped)
 */
static data_frame_tx_t *cmd_processor_hf14a_4_reader_apdu(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    if (length == 0 || length > 61) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    uint8_t resp_buf[64];    /* RC522 FIFO per chain block */
    uint8_t resp_chain[512]; /* reassembled chained response */
    uint16_t resp_chain_len = 0;
    uint16_t resp_bits = 0;

    /* Step 1: cycle field briefly to return card to IDLE state, then
     * do full select + RATS via scan_auto. This is needed because the card
     * may be in T=CL active state from a previous APDU exchange and won't
     * respond to REQA/WUPA until powered off. */
    pcd_14a_reader_antenna_off();
    bsp_delay_ms(5);
    pcd_14a_reader_reset();
    pcd_14a_reader_antenna_on();
    bsp_delay_ms(8);

    pcd_14a_reader_timeout_set(200);
    picc_14a_tag_t taginfo;
    status = pcd_14a_reader_scan_auto(&taginfo);
    if (status != STATUS_HF_TAG_OK) {
        pcd_14a_reader_timeout_set(DEF_COM_TIMEOUT);
        uint8_t dbg[2] = {0x01, status};
        return data_frame_make(cmd, STATUS_HF_TAG_NO, 2, dbg);
    }
    NRF_LOG_INFO("14A4_READER_APDU: scan_auto OK sak=%02x ats_len=%d",
                 taginfo.sak, taginfo.ats_len);

    /* Step 3: wrap APDU in I-block (PCB=0x02) and send */
    uint8_t frame_buf[64];
    frame_buf[0] = 0x02;  /* PCB: I-block, block_num=0, no CID, no NAD */
    memcpy(&frame_buf[1], data, length);
    crc_14a_append(frame_buf, length + 1);
    uint8_t frame_len = length + 1 + 2;

    NRF_LOG_INFO("14A4_READER_APDU: sending I-block, frame_len=%d", frame_len);

    pcd_14a_reader_timeout_set(600);
    resp_bits = 0;
    status = pcd_14a_reader_bytes_transfer(PCD_TRANSCEIVE,
                                           frame_buf, frame_len, resp_buf, &resp_bits, U8ARR_BIT_LEN(resp_buf));
    pcd_14a_reader_timeout_set(DEF_COM_TIMEOUT);

    NRF_LOG_INFO("14A4_READER_APDU: APDU transfer status=%d resp_bits=%d", status, resp_bits);

    if (status != STATUS_HF_TAG_OK || resp_bits < 8) {
        uint8_t dbg[6] = {0x03, status, (uint8_t)frame_len,
                          frame_buf[0], frame_buf[1], frame_buf[2]
                         };
        return data_frame_make(cmd, STATUS_HF_TAG_NO, 6, dbg);
    }

    uint8_t resp_bytes = resp_bits / 8;
    if (resp_bytes < 3) {
        uint8_t dbg[2] = {0x04, resp_bytes};
        return data_frame_make(cmd, STATUS_HF_ERR_CRC, 2, dbg);
    }

    /* Verify first block CRC and begin chaining reassembly */
    uint8_t crc_calc[2];
    crc_14a_calculate(resp_buf, resp_bytes - 2, crc_calc);
    if (resp_buf[resp_bytes - 2] != crc_calc[0] || resp_buf[resp_bytes - 1] != crc_calc[1]) {
        return data_frame_make(cmd, STATUS_HF_ERR_CRC, resp_bytes, resp_buf);
    }

    /* Copy data portion (strip PCB + CRC), then handle chaining */
    uint8_t resp_pcb = resp_buf[0];
    uint8_t dlen = resp_bytes - 3; /* subtract PCB(1) + CRC(2) */
    if (dlen > 0 && resp_chain_len + dlen < sizeof(resp_chain)) {
        memcpy(&resp_chain[resp_chain_len], &resp_buf[1], dlen);
        resp_chain_len += dlen;
    }

    /* ISO14443-4 chaining: PCB bit5 (0x20) set means more blocks follow */
    while (resp_pcb & 0x20) {
        uint8_t rack = 0xA2 | (resp_pcb & 0x01); /* R(ACK) block_num matches received I-block */
        uint8_t rack_frame[3];
        rack_frame[0] = rack;
        crc_14a_append(rack_frame, 1);
        resp_bits = 0;
        pcd_14a_reader_timeout_set(600);
        status = pcd_14a_reader_bytes_transfer(PCD_TRANSCEIVE,
                                               rack_frame, 3, resp_buf, &resp_bits, U8ARR_BIT_LEN(resp_buf));
        pcd_14a_reader_timeout_set(DEF_COM_TIMEOUT);
        if (status != STATUS_HF_TAG_OK || resp_bits < 24) break;
        resp_bytes = resp_bits / 8;
        crc_14a_calculate(resp_buf, resp_bytes - 2, crc_calc);
        if (resp_buf[resp_bytes - 2] != crc_calc[0] || resp_buf[resp_bytes - 1] != crc_calc[1]) break;
        resp_pcb = resp_buf[0];
        dlen = resp_bytes - 3;
        if (dlen > 0 && resp_chain_len + dlen < sizeof(resp_chain)) {
            memcpy(&resp_chain[resp_chain_len], &resp_buf[1], dlen);
            resp_chain_len += dlen;
        }
    }

    return data_frame_make(cmd, STATUS_HF_TAG_OK, resp_chain_len, resp_chain);
}

/* -----------------------------------------------------------------------
 * tcl_apdu_: ISO 14443-4 APDU helper used by cmd_processor_hf14a_4_emv_scan.
 * Sends one I-block, receives full response handling card-side chaining.
 * ----------------------------------------------------------------------- */
static bool tcl_apdu_(
    const uint8_t *apdu, uint8_t apdu_sz,
    uint8_t **rdata_ptr, uint16_t *rlen_ptr,
    uint8_t *abuf, uint8_t *rbuf, uint8_t *chain_buf,
    uint16_t *rbits_p, uint8_t *blk_p) {
    /* Build I-block: PCB + APDU + CRC */
    abuf[0] = 0x02 | (*blk_p & 0x01);
    memcpy(&abuf[1], apdu, apdu_sz);
    crc_14a_append(abuf, apdu_sz + 1);
    uint8_t frame_len = apdu_sz + 3;   /* PCB + APDU + CRC */

    /* Clear stale RxIRq before transmit.
     * bytes_transfer only clears ComIrqReg bit7 (Set1).
     * RxIRq (bit4) stays set from the previous receive and causes the
     * wait-loop to exit instantly, returning garbage from FIFO. */
    write_register_single(ComIrqReg, 0x7F);
    pcd_14a_reader_timeout_set(600);
    uint16_t rbits = 0;
    uint8_t st = pcd_14a_reader_bytes_transfer(
                     PCD_TRANSCEIVE, abuf, frame_len, rbuf, &rbits, 270u * 8u);
    if (st != STATUS_HF_TAG_OK || rbits < 24u) return false;

    uint16_t rb = rbits / 8u;
    uint8_t crc[2];
    crc_14a_calculate(rbuf, rb - 2u, crc);
    if (rbuf[rb - 2] != crc[0] || rbuf[rb - 1] != crc[1]) return false;

    *blk_p ^= 1;
    uint8_t  resp_pcb  = rbuf[0];
    uint16_t chain_len = 0;
    uint8_t  dlen      = (uint8_t)(rb - 3u);
    if (dlen > 0 && dlen < 512u) {
        memcpy(chain_buf, &rbuf[1], dlen);
        chain_len = dlen;
    }

    /* Handle card-side chaining ---------------------------------------- */
    uint16_t chain_rbits = 0;   /* hoisted: used in both WTX and R(ACK) paths */
    uint8_t  chain_st    = STATUS_HF_TAG_OK;
    while (resp_pcb & 0x20u) {
        if ((resp_pcb & 0xC0u) != 0x00u) {
            /* S-block: handle S(WTX), reject others.
             * Some Visa/MC cards send WTX (PCB=0xF2) before their FCI,
             * requesting more processing time. We must echo it back.
             * The WTXM byte was spuriously added to chain_buf — undo it. */
            if ((resp_pcb & 0xF0u) == 0xF0u) {
                chain_len -= dlen;       /* remove spurious WTXM byte(s) */
                uint8_t wtx_r[4];
                wtx_r[0] = resp_pcb;    /* mirror the S(WTX) PCB */
                wtx_r[1] = rbuf[1];     /* WTXM from last received frame */
                crc_14a_append(wtx_r, 2);
                write_register_single(ComIrqReg, 0x7F);
                pcd_14a_reader_timeout_set(600);
                chain_rbits = 0;
                chain_st = pcd_14a_reader_bytes_transfer(
                               PCD_TRANSCEIVE, wtx_r, 4, rbuf, &chain_rbits, 270u * 8u);
                if (chain_st != STATUS_HF_TAG_OK || chain_rbits < 24u) break;
                rb = chain_rbits / 8u;
                crc_14a_calculate(rbuf, rb - 2u, crc);
                if (rbuf[rb - 2] != crc[0] || rbuf[rb - 1] != crc[1]) break;
                resp_pcb = rbuf[0];
                dlen = (uint8_t)(rb - 3u);
                if (dlen > 0u && chain_len + dlen < 512u) {
                    memcpy(&chain_buf[chain_len], &rbuf[1], dlen);
                    chain_len += dlen;
                }
                continue; /* re-check while with new resp_pcb */
            }
            break; /* other S-blocks (DESELECT etc.): stop */
        }

        /* R(ACK) block_num must match the received I-block's block_num */
        uint8_t rf[3];
        rf[0] = 0xA2u | (resp_pcb & 0x01u);
        crc_14a_append(rf, 1);

        /* Use bytes_transfer for chain R(ACK) — clear stale RxIRq first */
        write_register_single(ComIrqReg, 0x7F);
        pcd_14a_reader_timeout_set(600);
        chain_rbits = 0;
        chain_st = pcd_14a_reader_bytes_transfer(
                       PCD_TRANSCEIVE, rf, 3, rbuf, &chain_rbits, 270u * 8u);
        if (chain_st != STATUS_HF_TAG_OK || chain_rbits < 24u) break;
        rb = chain_rbits / 8u;   /* bytes_transfer returns BIT count */

        crc_14a_calculate(rbuf, rb - 2u, crc);
        if (rbuf[rb - 2] != crc[0] || rbuf[rb - 1] != crc[1]) break;

        resp_pcb = rbuf[0];
        dlen = (uint8_t)(rb - 3u);
        if (dlen > 0u && chain_len + dlen < 512u) {
            memcpy(&chain_buf[chain_len], &rbuf[1], dlen);
            chain_len += dlen;
        }
    }

    *rdata_ptr = chain_buf;
    *rlen_ptr  = chain_len;
    return chain_len > 0u;
}

/**
 * HF14A-4 EMV scan — complete EMV card read in a single firmware call.
 *
 * Performs: field cycle → scan_auto (select+RATS) → PPSE → SELECT AID →
 * GPO → READ RECORDs, all without returning to the host between APDUs.
 *
 * Response format (packed, little-endian lengths):
 *   tag_info:    uid_len(1) uid(n) atqa(2) sak(1) ats_len(1) ats(m)
 *   num_apdus(1)
 *   for each APDU pair:
 *     cmd_len(1) cmd(n) resp_len(2 LE) resp(m)
 *
 * Returns STATUS_HF_TAG_NO if card not found.
 * Returns STATUS_HF_TAG_OK with packed data on success (partial data if
 * some APDUs fail — num_apdus reflects how many completed).
 */
static data_frame_tx_t *cmd_processor_hf14a_4_emv_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    static uint8_t out[NETDATA_MAX_DATA_LENGTH];
    uint16_t out_len = 0;

    /* ---- helpers -------------------------------------------------- */
    static uint8_t  abuf[64];   /* TX frame: PCB + APDU + CRC */
    static uint8_t  rbuf[270];  /* single-frame receive buffer: up to 256 bytes data + PCB + CRC + slack (FSDI=8 → FSD=256) */
    static uint8_t  chain_buf[512]; /* reassembled chained response */
    uint16_t rbits;
    uint8_t  blk = 0;  /* alternating block number */

    /* SEND_APDU: thin wrapper that calls the static tcl_apdu_ helper. */
#define SEND_APDU(ap, asz, rd, rl)         tcl_apdu_((ap),(asz),(rd),(rl),abuf,rbuf,chain_buf,&rbits,&blk)



    /* Append a cmd+resp pair to out buffer */
#define APPEND_PAIR(cmd_ptr, cmd_sz, resp_ptr, resp_sz) do {         if (out_len + 1 + (cmd_sz) + 2 + (resp_sz) < NETDATA_MAX_DATA_LENGTH) {             out[out_len++] = (uint8_t)(cmd_sz);             memcpy(&out[out_len], (cmd_ptr), (cmd_sz)); out_len += (cmd_sz);             out[out_len++] = (uint8_t)((resp_sz) & 0xFF);             out[out_len++] = (uint8_t)((resp_sz) >> 8);             memcpy(&out[out_len], (resp_ptr), (resp_sz)); out_len += (resp_sz);         }     } while(0)

    /* ---- Step 1: scan_auto ----------------------------------------- */
    bsp_delay_ms(10);
    static picc_14a_tag_t tag;
    memset(&tag, 0, sizeof(tag));
    status = pcd_14a_reader_scan_auto(&tag);
    if (status != STATUS_HF_TAG_OK) {
        bsp_delay_ms(20);
        memset(&tag, 0, sizeof(tag));
        status = pcd_14a_reader_scan_auto(&tag);
        if (status != STATUS_HF_TAG_OK) {
            return data_frame_make(cmd, STATUS_HF_TAG_NO, 0, NULL);
        }
    }

    /* After scan_auto completes RATS, give the RC522 time to settle.
     * The hf14a_scan_keep + hf14a_raw path works because the USB round-trip
     * (~2ms) gives the RC522 time to exit its post-receive state before
     * the next transceive. Replicate that delay here. */
    bsp_delay_ms(5);

    /* ---- Clear RC522 stale state after RATS ----------------------- */
    /* After scan_auto+RATS, CommandReg=0x0C (PCD_TRANSCEIVE) and
     * ComIrqReg=0x64 (RxIRq+TxIRq+b6 set). bytes_transfer's wait loop
     * reads ComIrqReg immediately after StartSend — if RxIRq is already
     * set it exits before the PPSE frame is even transmitted.
     *
     * Fix sequence:
     * 1. Idle the RC522 — stops active TRANSCEIVE state
     * 2. Wait for CommandReg to confirm idle (RC522 state machine settles)
     * 3. Clear all ComIrqReg interrupt flags
     * 4. Flush FIFO and clear StartSend bit */
    write_register_single(CommandReg, PCD_IDLE);
    /* Spin until CommandReg confirms idle (usually immediate) */
    {
        uint16_t _w = 0;
        while ((read_register_single(CommandReg) & 0x0F) != PCD_IDLE && _w++ < 1000);
    }
    write_register_single(ComIrqReg,  0x7F);          /* clear ALL IRQ flags */
    set_register_mask(FIFOLevelReg,   0x80);          /* flush FIFO */
    clear_register_mask(BitFramingReg, 0x80);         /* clear StartSend */

    /* ---- Pack tag info ------------------------------------------- */
    out[out_len++] = tag.uid_len;
    memcpy(&out[out_len], tag.uid, tag.uid_len);
    out_len += tag.uid_len;
    memcpy(&out[out_len], tag.atqa, 2);
    out_len += 2;
    out[out_len++] = tag.sak;
    out[out_len++] = tag.ats_len;
    memcpy(&out[out_len], tag.ats, tag.ats_len);
    out_len += tag.ats_len;

    /* Placeholder for num_apdus — fill in at end */
    uint16_t num_apdus_offset = out_len;
    out[out_len++] = 0;
    uint8_t num_apdus = 0;

    pcd_14a_reader_timeout_set(600);

    /* ---- Step 2: SELECT PPSE ------------------------------------- */
    static const uint8_t ppse_cmd[] = {
        0x00, 0xA4, 0x04, 0x00, 0x0E,
        0x32, 0x50, 0x41, 0x59, 0x2E, 0x53, 0x59, 0x53, 0x2E,
        0x44, 0x44, 0x46, 0x30, 0x31, 0x00
    };
    uint8_t *ppse_resp = NULL;
    uint16_t ppse_rlen = 0;
    {
        bool _ppse_ok = SEND_APDU(ppse_cmd, sizeof(ppse_cmd), &ppse_resp, &ppse_rlen);
        if (!_ppse_ok) {
            goto done;
        }
    }
    APPEND_PAIR(ppse_cmd, sizeof(ppse_cmd), ppse_resp, ppse_rlen);
    num_apdus++;

    /* ---- Re-establish T=CL after PPSE ----------------------------
     * The PPSE exchange leaves the RC522 in an unknown internal state.
     * Rather than trying to clear it piecemeal, do a full reset:
     * turn the field off briefly, rescan the card, re-run RATS.
     * This guarantees a clean RC522 state before SELECT AID.
     * blk resets to 0 because a new T=CL session starts after RATS. */
    pcd_14a_reader_antenna_off();
    bsp_delay_ms(10);
    {
        picc_14a_tag_t tag2;
        pcd_14a_reader_reset();
        pcd_14a_reader_antenna_on();
        bsp_delay_ms(8);
        if (pcd_14a_reader_scan_auto(&tag2) != STATUS_HF_TAG_OK) goto done;
    }
    blk = 0;   /* new T=CL session: block number restarts at 0 */

    /* ---- Extract first AID from PPSE ----------------------------- */
    uint8_t aid[16];
    uint8_t aid_len = 0;
    for (uint8_t i = 0; i + 1 < ppse_rlen; i++) {
        if (ppse_resp[i] == 0x4F && ppse_resp[i + 1] > 0 && ppse_resp[i + 1] <= 16) {
            aid_len = ppse_resp[i + 1];
            memcpy(aid, &ppse_resp[i + 2], aid_len);
            break;
        }
    }
    if (aid_len == 0) goto done;

    /* ---- Step 3: SELECT AID -------------------------------------- */
    uint8_t sel_cmd[32];
    uint8_t sel_len = 0;
    sel_cmd[sel_len++] = 0x00;
    sel_cmd[sel_len++] = 0xA4;
    sel_cmd[sel_len++] = 0x04;
    sel_cmd[sel_len++] = 0x00;
    sel_cmd[sel_len++] = aid_len;
    memcpy(&sel_cmd[sel_len], aid, aid_len);
    sel_len += aid_len;
    sel_cmd[sel_len++] = 0x00;

    uint8_t *sel_resp;
    uint16_t sel_rlen;
    if (!SEND_APDU(sel_cmd, sel_len, &sel_resp, &sel_rlen)) goto done;
    APPEND_PAIR(sel_cmd, sel_len, sel_resp, sel_rlen);
    num_apdus++;

    /* ---- Step 4: GPO — parse PDOL from SELECT AID FCI, fill zeros ------- */
    /* PDOL is tag 9F38 in the FCI (sel_resp). Parse it to know how many
     * bytes the card expects. Fill all fields with zeros (offline scan). */
    uint8_t pdol_len = 0;
    for (uint8_t pi = 0; pi + 2 < sel_rlen; pi++) {
        /* 2-byte tag detection: first byte has bits[4:0] == 0x1F */
        uint8_t ptag1 = sel_resp[pi];
        uint8_t ptag2 = (((ptag1 & 0x1F) == 0x1F) && pi + 1 < sel_rlen) ? sel_resp[pi + 1] : 0;
        uint16_t ftag = ((ptag1 & 0x1F) == 0x1F) ? (((uint16_t)ptag1 << 8) | ptag2) : ptag1;
        uint8_t flen_off = (((ptag1 & 0x1F) == 0x1F)) ? 2 : 1;
        if (pi + flen_off >= sel_rlen) break;
        uint8_t flen = sel_resp[pi + flen_off];
        if (ftag == 0x9F38) {
            /* Sum DOL field lengths to get total PDOL data size */
            uint8_t di = pi + flen_off + 1;
            uint8_t dend = di + flen;
            while (di < dend && di + 1 < sel_rlen) {
                uint8_t dol_tl = ((sel_resp[di] & 0x1F) == 0x1F) ? 2 : 1;
                if (di + dol_tl >= sel_rlen) break;
                pdol_len += sel_resp[di + dol_tl];
                di += dol_tl + 1;
            }
            break;
        }
        if (flen_off + flen < 255) pi += flen_off + flen - 1;
        else break;
    }
    /* ---- Step 5: GPO -----------------------------------------------
     * Build GPO from parsed PDOL. pdol_len from FCI may be 0 if truncated.
     * BUILD_GPO fills the PDOL data: TTQ = A0 00 00 00 for first 4 bytes
     * (MSD+EMV contactless, offline, no DDA), rest zeros.
     * TTQ=A0000000 is the lowest-security POS profile; Mastercard and Visa
     * contactless cards respond to it even without a full terminal setup. */
    static uint8_t gpo_buf[8 + 44]; /* static: keep off stack */
    /* PDOL template: TTQ first 4 bytes, zeros after.
     * TTQ A0000000: MSD+EMV contactless capable, offline, no CDA/DDA. */
    static const uint8_t gpo_pdol_template[44] = {
        0xA0, 0x00, 0x00, 0x00,  /* TTQ (9F66): MSD+cEMV, offline, no DDA */
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  /* Amount Authorised (9F02) */
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  /* Amount Other (9F03) */
        0x02, 0x08,                           /* Country Code (9F1A): Norway */
        0x00, 0x00, 0x00, 0x00, 0x00,         /* TVR (95) */
        0x09, 0x78,                           /* Currency (5F2A): EUR */
        0x25, 0x01, 0x01,                     /* Date (9A) */
        0x00,                                 /* Transaction Type (9C) */
        0x00, 0x00, 0x00, 0x00,               /* Unpredictable Number (9F37) */
        0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00,  /* extra zeros */
        0x00, 0x00, 0x00
    };
    uint8_t gpo_len = 0;
    uint8_t *gpo_resp = NULL;
    uint16_t gpo_rlen = 0;
    if (pdol_len > 44) pdol_len = 0;
#define BUILD_GPO(pl) do { \
        gpo_len = 0; \
        gpo_buf[gpo_len++]=0x80; gpo_buf[gpo_len++]=0xA8; \
        gpo_buf[gpo_len++]=0x00; gpo_buf[gpo_len++]=0x00; \
        gpo_buf[gpo_len++]=(uint8_t)((pl)+2); \
        gpo_buf[gpo_len++]=0x83; gpo_buf[gpo_len++]=(pl); \
        memcpy(&gpo_buf[gpo_len], gpo_pdol_template, \
               (pl) <= sizeof(gpo_pdol_template) ? (pl) : sizeof(gpo_pdol_template)); \
        if ((pl) > sizeof(gpo_pdol_template)) \
            memset(&gpo_buf[gpo_len + sizeof(gpo_pdol_template)], 0, \
                   (pl) - sizeof(gpo_pdol_template)); \
        gpo_len += (pl); \
        gpo_buf[gpo_len++]=0x00; \
    } while(0)
#define GPO_OK(rp,rl) ((rl)>=2 && \
        ((rp)[0]==0x77||(rp)[0]==0x80|| \
         ((rp)[(rl)-2]==0x90&&(rp)[(rl)-1]==0x00)))
    /* Attempt 1: use PDOL length from FCI (may be 0 if truncated) */
    BUILD_GPO(pdol_len);
    if (!SEND_APDU(gpo_buf, gpo_len, &gpo_resp, &gpo_rlen) ||
            !GPO_OK(gpo_resp, gpo_rlen)) {
        /* Attempt 2: try 4 bytes (TTQ only — some Visa/MC accept this) */
        if (pdol_len != 4) {
            BUILD_GPO(4);
            if (SEND_APDU(gpo_buf, gpo_len, &gpo_resp, &gpo_rlen) &&
                    GPO_OK(gpo_resp, gpo_rlen)) goto gpo_done;
        }
        /* Attempt 3: try 29 bytes (common Mastercard/Visa PDOL size) */
        if (pdol_len != 29) {
            BUILD_GPO(29);
            if (SEND_APDU(gpo_buf, gpo_len, &gpo_resp, &gpo_rlen) &&
                    GPO_OK(gpo_resp, gpo_rlen)) goto gpo_done;
        }
        /* Attempt 4: try 33 bytes (MC with Amount+Country+Currency fields) */
        if (pdol_len != 33) {
            BUILD_GPO(33);
            if (SEND_APDU(gpo_buf, gpo_len, &gpo_resp, &gpo_rlen) &&
                    GPO_OK(gpo_resp, gpo_rlen)) goto gpo_done;
        }
        /* Attempts 5-7: additional MC sizes (+TermType, +DataAuth, +IssuerAppData) */
        {
            static const uint8_t extra_pl[] = {34, 36, 38};
            for (uint8_t ei = 0; ei < sizeof(extra_pl); ei++) {
                uint8_t pl = extra_pl[ei];
                if (pl == pdol_len || pl == 4 || pl == 29 || pl == 33) continue;
                BUILD_GPO(pl);
                if (SEND_APDU(gpo_buf, gpo_len, &gpo_resp, &gpo_rlen) &&
                        GPO_OK(gpo_resp, gpo_rlen)) goto gpo_done;
            }
        }
        goto done;  /* all attempts failed */
    }
gpo_done:
#undef BUILD_GPO
#undef GPO_OK
    APPEND_PAIR(gpo_buf, gpo_len, gpo_resp, gpo_rlen);
    num_apdus++;
    uint8_t *afl = NULL;
    uint8_t afl_len = 0;
    if (gpo_rlen > 0 && gpo_resp[0] == 0x77) {
        /* Format 2: find tag 94 */
        for (uint8_t i = 2; i + 1 < gpo_rlen;) {
            uint8_t t = gpo_resp[i];
            uint8_t l = gpo_resp[i + 1];
            if (t == 0x94) { afl = &gpo_resp[i + 2]; afl_len = l; break; }
            i += 2 + l;
        }
    } else if (gpo_rlen > 3 && gpo_resp[0] == 0x80) {
        afl = &gpo_resp[3];
        afl_len = gpo_rlen - 3 - 2;
    }
    if (afl == NULL || afl_len == 0) goto done;

    /* Copy AFL to local buffer before READ RECORDs.
     * afl points into chain_buf which is overwritten by each SEND_APDU call.
     * Without this copy, the 2nd+ AFL entries become garbage after the first
     * READ RECORD, causing last=0xFF and up to 255 timeout loops per entry. */
    static uint8_t afl_buf[32];  /* max 8 AFL entries × 4 bytes */
    if (afl_len > sizeof(afl_buf)) afl_len = (uint8_t)sizeof(afl_buf);
    memcpy(afl_buf, afl, afl_len);
    afl = afl_buf;

    /* READ each record */
    for (uint8_t a = 0; a + 3 < afl_len; a += 4) {
        uint8_t sfi    = (afl[a] >> 3) & 0x1F;
        uint8_t rec_s  = afl[a + 1];
        uint8_t rec_e  = afl[a + 2];
        if (sfi == 0 || rec_s > rec_e) continue;
        for (uint8_t r = rec_s; r <= rec_e; r++) {
            uint8_t rr_cmd[5] = {0x00, 0xB2, r, (uint8_t)((sfi << 3) | 4), 0x00};
            uint8_t *rr_resp;
            uint16_t rr_rlen;
            if (!SEND_APDU(rr_cmd, 5, &rr_resp, &rr_rlen)) {
                /* RC522 FIFO is 64 bytes — records > 61 bytes fail.
                 * Skip silently rather than aborting the whole scan. */
                NRF_LOG_INFO("14A4_EMV_SCAN: READ RECORD SFI=%d rec=%d failed (response too large?)", sfi, r);
                continue;
            }
            APPEND_PAIR(rr_cmd, 5, rr_resp, rr_rlen);
            num_apdus++;
        }
    }

done:
    pcd_14a_reader_timeout_set(DEF_COM_TIMEOUT);
    out[num_apdus_offset] = num_apdus;
    /* Return HF_TAG_OK even with 0 APDUs so Python can see tag info */
    return data_frame_make(cmd, STATUS_HF_TAG_OK, out_len, out);
}

static data_frame_tx_t *cmd_processor_hf14a_4_debug_counters(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t buf[4];
    nfc_tag_14a_4_get_debug_counters(&buf[0], &buf[1], &buf[2], &buf[3]);
    return data_frame_make(cmd, STATUS_SUCCESS, 4, buf);
}

/**
 * Registers the experimental 14B commands may write: config/test pages 0x11..0x3F,
 * except TestPinEnReg/TestPinValueReg (0x33/0x34), which would enable output
 * drivers on the D1..D7 pins shared with the SPI bus.
 */
static bool hf14b_reg_writable(uint8_t reg) {
    return reg >= ModeReg && reg <= 0x3F && reg != TestPinEnReg && reg != TestPinValueReg;
}

/**
 * Experimental ISO14443-B test command.
 *
 * Lets the host write RC522 configuration registers (0x11..0x2F only), read
 * them back, and send raw frames, returning the raw FIFO/IRQ/error state.
 * Registered with before_reader_run (no automatic reset), so a session can
 * span several calls: flags decide when to reset and when to drop the field.
 * Any later 14A command resets the RC522 back to its normal 14A setup.
 *
 * request:  u8 flags (bit0: reset reader + field on first, bit1: keep field on after)
 *           u16 timeout_ms (BE)
 *           u8 n_regs, n_regs * { u8 reg, u8 value }
 *           u8 n_frames, n_frames * { u8 len, len bytes }
 * response: u8 VersionReg
 *           u8 n_regs, n_regs * { u8 reg, u8 readback }
 *           u8 n_frames, n_frames * { u8 status, u8 ComIrqReg, u8 ErrorReg, u8 RxLastBits, u8 rx_len, rx_len bytes }
 */
#define HF14B_TEST_MAX_REGS     24
#define HF14B_TEST_MAX_FRAMES   4
#define HF14B_TEST_MAX_TX       32
static data_frame_tx_t *cmd_processor_hf14b_raw_test(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    uint8_t out[3 + HF14B_TEST_MAX_REGS * 2 + HF14B_TEST_MAX_FRAMES * (5 + DEF_FIFO_LENGTH)];
    uint16_t in_pos = 0;
    uint16_t out_len = 0;

    if (length < 5) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t flags = data[in_pos++];
    uint16_t timeout_ms = ((uint16_t)data[in_pos] << 8) | data[in_pos + 1];
    in_pos += 2;
    if (timeout_ms == 0 || timeout_ms > 1000) {
        timeout_ms = DEF_COM_TIMEOUT;
    }

    // Validate the whole request before touching the hardware.
    uint8_t n_regs = data[in_pos++];
    uint16_t regs_pos = in_pos;
    if (n_regs > HF14B_TEST_MAX_REGS || in_pos + n_regs * 2 + 1 > length) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    for (uint8_t i = 0; i < n_regs; i++) {
        uint8_t reg = data[regs_pos + i * 2];
        // bit7 set = read-only entry (any register 0x00..0x3F), otherwise a write
        if (!(reg & 0x80) && !hf14b_reg_writable(reg)) {
            return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
        }
    }
    in_pos += n_regs * 2;
    uint8_t n_frames = data[in_pos++];
    uint16_t frames_pos = in_pos;
    if (n_frames > HF14B_TEST_MAX_FRAMES) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    for (uint8_t i = 0; i < n_frames; i++) {
        if (in_pos >= length) {
            return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
        }
        uint8_t len = data[in_pos++];
        if (len == 0 || len > HF14B_TEST_MAX_TX || in_pos + len > length) {
            return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
        }
        in_pos += len;
    }

    if (flags & 0x01) {
        pcd_14a_reader_reset();
        pcd_14a_reader_antenna_on();
        bsp_delay_ms(8);
    }

    out[out_len++] = read_register_single(VersionReg);

    out[out_len++] = n_regs;
    for (uint8_t i = 0; i < n_regs; i++) {
        uint8_t reg = data[regs_pos + i * 2];
        if (!(reg & 0x80)) {
            write_register_single(reg, data[regs_pos + i * 2 + 1]);
        }
    }
    for (uint8_t i = 0; i < n_regs; i++) {
        uint8_t reg = data[regs_pos + i * 2];
        out[out_len++] = reg;
        out[out_len++] = read_register_single(reg & 0x3F);
    }

    out[out_len++] = n_frames;
    in_pos = frames_pos;
    for (uint8_t i = 0; i < n_frames; i++) {
        uint8_t len = data[in_pos++];
        uint8_t irq = 0, err = 0, last_bits = 0;
        uint8_t rx_len = DEF_FIFO_LENGTH;
        uint16_t hdr = out_len;
        out_len += 5;
        uint8_t st = pcd_14b_test_transceive(&data[in_pos], len, &out[out_len], &rx_len,
                                             timeout_ms, &irq, &err, &last_bits);
        in_pos += len;
        out[hdr] = st;
        out[hdr + 1] = irq;
        out[hdr + 2] = err;
        out[hdr + 3] = last_bits;
        out[hdr + 4] = rx_len;
        out_len += rx_len;
    }

    if (!(flags & 0x02)) {
        pcd_14a_reader_antenna_off();
    }
    return data_frame_make(cmd, STATUS_HF_TAG_OK, out_len, out);
}

/**
 * Experimental ISO14443-B bit-bang command: the PCD->PICC frame is generated in
 * software by rewriting a driver conductance register once per SPI byte.
 *
 * request (BE): u8 flags (bit0 reset+field on, bit1 keep field)
 *               u8 mod_reg, u8 hi, u8 lo, u16 etu_q8,
 *               u8 sof_low, u8 sof_high, u8 eof_low, u8 egt,
 *               u8 rx_mode, u16 timeout_ms, u16 n_samples, u8 sample_reg,
 *               u8 n_regs, n_regs * { u8 reg, u8 value }   (see hf14b_reg_writable)
 *               u8 frame_len, frame (CRC already appended, <= 16 bytes)
 * response (BE): u16 wave_len, u32 tx_cycles, u32 rx_cycles,
 *               u8 timeout, u8 irq, u8 err, u8 coll, u8 status1, u8 last_bits,
 *               u8 fifo_len, fifo, u16 n_samples, samples
 */
static uint8_t s_hf14b_bb_samples[2048];
static uint8_t s_hf14b_bb_out[32 + 64 + 2048];
// SPERIMENTALE: carica un dump ST25TB nell'emulatore NFC-B.
// Load a real ST25TB image into the ACTIVE slot (which must already be an ST25TB type matching the
// size). Payload = the full image: 77 byte per il 512-bit — UID(8) | 16 blocchi x4 (64) | system(4) |
// chip_id(1) — oppure 525 byte per il 4K — UID(8) | 128 blocchi x4 (512) | system(4) | chip_id(1).
// set_image verifica che la dimensione corrisponda al tipo di slot.
static data_frame_tx_t *cmd_processor_st25tb_emu_set(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status;
    // 77 bytes = 512-bit image, 525 bytes = 4K image. set_image checks it matches the slot type.
    if (length != 77 && length != 525) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    bool ok = nfc_st25tb_set_image(data, length);
    return data_frame_make(cmd, ok ? STATUS_SUCCESS : STATUS_PAR_ERR, 0, NULL);
}

static data_frame_tx_t *cmd_processor_st25tb_get_emu(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status; (void)length; (void)data;
    // Diagnostics: return the exact ST25TB image the active slot is serving (UID + blocks + system +
    // chip), so a host can decode it and verify fidelity (e.g. MyKey credit) against the real card.
    static uint8_t image[525];   // max ST25TB image (4K); 512-bit uses 77
    if (!nfc_st25tb_get_image(image)) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    unsigned sz = nfc_st25tb_image_size();
    if (sz != 77 && sz != 525) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    return data_frame_make(cmd, STATUS_SUCCESS, sz, image);
}

/* ---------------------------------------------------------------- ISO15693 / NFC-V (DA VALIDARE) */

// Load a v1 image (rfid/iso15693/hf15_model.h) into the ACTIVE slot, which must be TAG_TYPE_ISO15693.
static data_frame_tx_t *cmd_processor_hf15_emu_set(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status;
    bool ok = length > 0 && nfc_hf15_set_image(data, length);
    return data_frame_make(cmd, ok ? STATUS_SUCCESS : STATUS_PAR_ERR, 0, NULL);
}

// Read back the active NFC-V slot's live image (RF writes included).
static data_frame_tx_t *cmd_processor_hf15_emu_get(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status; (void)length; (void)data;
    unsigned sz = 0;
    const uint8_t *img = nfc_hf15_image_view(&sz);
    if (!img || sz == 0) return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    return data_frame_make(cmd, STATUS_SUCCESS, (uint16_t)sz, (uint8_t *)img);   // copied into the TX frame
}

// Emulation decoder/radio counters, big endian, 28 bytes: pauses, frames, errors, eof_only (u16) |
// last_error, peak (u8) | last_pause_len, replies, late, windows (u16) | field_known, radio_ok (u8) |
// zero_i, zero_q (i32). With the NFCT lock-detector receiver: pauses = LOCKDETECT edges (2 per pause),
// frames = requests decoded up to the EOF (CRC not checked), errors = symbols off the grid after a SOF,
// late = requests left without a reply (bad CRC, not for this tag, unsupported, no time left in the
// window), eof_only = slot markers of 16-slot inventories; last_error, peak, last_pause_len,
// zero_i/q are 0 (ADC receiver only). The app reads the first 20 bytes.
static data_frame_tx_t *cmd_processor_hf15_emu_diag(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status; (void)length; (void)data;
    uint8_t out[32];
    unsigned n = nfc_hf15_radio_diag(out, sizeof(out));
    return data_frame_make(cmd, STATUS_SUCCESS, (uint16_t)n, out);
}

// DEBUG bring-up: dump a slice of the emulation RX edge log (4-byte entries: 31-bit DWT-cycle delta from
// the receive start | top bit = LOCKDETECT state). req: u16 offset (LE; 0xFFFF = re-arm). resp: u16 wr
// (LE, bytes captured when the log froze on the first decoded frame) + up to 250 bytes from that offset.
extern unsigned nfc_hf15_radio_capture(uint8_t *out, unsigned offset, unsigned max, unsigned *wr_out);
static data_frame_tx_t *cmd_processor_hf15_emu_capture(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status;
    unsigned offset = (length >= 2) ? ((unsigned)data[0] | ((unsigned)data[1] << 8)) : 0;
    uint8_t out[2 + 250];
    unsigned wr = 0;
    unsigned n = nfc_hf15_radio_capture(out + 2, offset, 250, &wr);
    out[0] = (uint8_t)(wr & 0xFF); out[1] = (uint8_t)(wr >> 8);
    return data_frame_make(cmd, STATUS_SUCCESS, (uint16_t)(2 + n), out);
}

/*
 * NFC-V reader transceive.
 * request (BE): u8 flags (bit0 reset + field on first, bit1 keep the field on after, bit2 return raw samples),
 *               u8 mod_reg, u8 hi, u8 lo, u16 period_q8, u16 n_samples, u32 us_per_sample_q16,
 *               u8 req_len, req[req_len] (WITHOUT CRC: the firmware appends it)
 * response:     u8 decoded, u8 channel, u8 scale, u16 sof_sample, u16 noise, u16 peak, u16 bits,
 *               u16 wave_len, u16 n_samples, u8 resp_len, resp[resp_len] (WITH CRC),
 *               then if bit2: u16 raw_len, raw samples (at most HF15_RAW_MAX)
 */
#define HF15_RAW_MAX 3800u
static data_frame_tx_t *cmd_processor_hf15_transceive(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    (void)status;
    if (length < 14) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    hf15_reader_params_t p;
    uint16_t pos = 0;
    uint8_t flags = data[pos++];
    p.mod_reg = data[pos++];
    p.hi = data[pos++];
    p.lo = data[pos++];
    p.period_q8 = ((uint16_t)data[pos] << 8) | data[pos + 1];
    pos += 2;
    p.n_samples = ((uint16_t)data[pos] << 8) | data[pos + 1];
    pos += 2;
    p.us_per_sample_q16 = ((uint32_t)data[pos] << 24) | ((uint32_t)data[pos + 1] << 16) |
                          ((uint32_t)data[pos + 2] << 8) | data[pos + 3];
    pos += 4;
    uint8_t req_len = data[pos++];
    if (req_len == 0 || pos + req_len > length) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    if (flags & 0x01) {
        pcd_14a_reader_reset();
        pcd_14a_reader_antenna_on();
        bsp_delay_ms(8);
    }
    static uint8_t resp[96];
    unsigned resp_len = 0;
    hf15_reader_result_t res;
    const uint8_t *raw = NULL;
    status = hf15_reader_transceive(&p, &data[pos], req_len, resp, sizeof(resp), &resp_len, &res, &raw);
    if (!(flags & 0x02)) {
        pcd_14a_reader_antenna_off();
    }
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }
    _Static_assert(24u + sizeof(resp) + 2u + HF15_RAW_MAX <= HF15_READER_SCRATCH_BYTES, "hf15 reply too big");
    uint8_t *o = hf15_reader_scratch();     // free waveform area of the RF workspace: no extra RAM
    uint16_t n = 0;
    o[n++] = res.decoded ? 1 : 0;
    o[n++] = res.diag.channel;
    o[n++] = res.diag.scale;
    o[n++] = res.diag.sof_sample >> 8;
    o[n++] = res.diag.sof_sample & 0xFF;
    o[n++] = res.diag.noise >> 8;
    o[n++] = res.diag.noise & 0xFF;
    o[n++] = res.diag.peak >> 8;
    o[n++] = res.diag.peak & 0xFF;
    o[n++] = res.diag.bits >> 8;
    o[n++] = res.diag.bits & 0xFF;
    o[n++] = res.wave_len >> 8;
    o[n++] = res.wave_len & 0xFF;
    o[n++] = res.n_samples >> 8;
    o[n++] = res.n_samples & 0xFF;
    o[n++] = (uint8_t)resp_len;
    memcpy(&o[n], resp, resp_len);
    n += resp_len;
    if ((flags & 0x04) && raw) {
        uint16_t raw_len = res.n_samples > HF15_RAW_MAX ? HF15_RAW_MAX : res.n_samples;
        o[n++] = raw_len >> 8;
        o[n++] = raw_len & 0xFF;
        memcpy(&o[n], raw, raw_len);
        n += raw_len;
    }
    return data_frame_make(cmd, STATUS_HF_TAG_OK, n, o);
}

static data_frame_tx_t *cmd_processor_hf14b_bitbang(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    hf14b_bb_params_t p;
    hf14b_bb_result_t res;
    uint16_t pos = 0;

    if (length < 18) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t flags = data[pos++];
    p.mod_reg = data[pos++];
    p.hi = data[pos++];
    p.lo = data[pos++];
    p.etu_q8 = ((uint16_t)data[pos] << 8) | data[pos + 1];
    pos += 2;
    p.sof_low = data[pos++];
    p.sof_high = data[pos++];
    p.eof_low = data[pos++];
    p.egt = data[pos++];
    p.rx_mode = data[pos++];
    p.timeout_ms = ((uint16_t)data[pos] << 8) | data[pos + 1];
    pos += 2;
    p.n_samples = ((uint16_t)data[pos] << 8) | data[pos + 1];
    pos += 2;
    p.sample_reg = data[pos++] & 0x3F;

    if (p.mod_reg < ModeReg || p.mod_reg > TCounterValueRegL || p.etu_q8 < 256 || p.rx_mode > 2 ||
            p.sof_low > 32 || p.sof_high > 32 || p.eof_low > 32 || p.egt > 32 ||
            p.n_samples > sizeof(s_hf14b_bb_samples)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    if (p.timeout_ms == 0 || p.timeout_ms > 1000) {
        p.timeout_ms = DEF_COM_TIMEOUT;
    }

    uint8_t n_regs = data[pos++];
    uint16_t regs_pos = pos;
    if (n_regs > 24 || pos + n_regs * 2 + 1 > length) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    for (uint8_t i = 0; i < n_regs; i++) {
        uint8_t reg = data[regs_pos + i * 2];
        if (!hf14b_reg_writable(reg)) {
            return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
        }
    }
    pos += n_regs * 2;
    bool raw_wave = (flags & 0x04) != 0;
    uint16_t frame_len;
    if (raw_wave) {
        // flags bit2: host-supplied waveform, u16 length + one mod_reg value per SPI byte
        if (pos + 2 > length) {
            return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
        }
        frame_len = ((uint16_t)data[pos] << 8) | data[pos + 1];
        pos += 2;
        if (frame_len == 0 || frame_len > 2048 || pos + frame_len > length) {
            return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
        }
    } else {
        frame_len = data[pos++];
        if (frame_len == 0 || frame_len > 16 || pos + frame_len > length) {
            return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
        }
    }

    if (flags & 0x01) {
        pcd_14a_reader_reset();
        pcd_14a_reader_antenna_on();
        bsp_delay_ms(8);
    }
    for (uint8_t i = 0; i < n_regs; i++) {
        write_register_single(data[regs_pos + i * 2], data[regs_pos + i * 2 + 1]);
    }

    if (raw_wave) {
        status = pcd_14b_wave_transceive(&p, &data[pos], frame_len, &res, s_hf14b_bb_samples);
    } else {
        status = pcd_14b_bitbang_transceive(&p, &data[pos], (uint8_t)frame_len, &res, s_hf14b_bb_samples);
    }

    if (!(flags & 0x02)) {
        pcd_14a_reader_antenna_off();
    }
    if (status != STATUS_HF_TAG_OK) {
        return data_frame_make(cmd, status, 0, NULL);
    }

    uint8_t *o = s_hf14b_bb_out;
    uint16_t n = 0;
    o[n++] = res.wave_len >> 8;
    o[n++] = res.wave_len & 0xFF;
    for (int8_t sh = 24; sh >= 0; sh -= 8) o[n++] = (res.tx_cycles >> sh) & 0xFF;
    for (int8_t sh = 24; sh >= 0; sh -= 8) o[n++] = (res.rx_cycles >> sh) & 0xFF;
    o[n++] = res.timeout;
    o[n++] = res.irq;
    o[n++] = res.err;
    o[n++] = res.coll;
    o[n++] = res.status1;
    o[n++] = res.last_bits;
    o[n++] = res.fifo_len;
    memcpy(&o[n], res.fifo, res.fifo_len);
    n += res.fifo_len;
    o[n++] = res.n_samples >> 8;
    o[n++] = res.n_samples & 0xFF;
    memcpy(&o[n], s_hf14b_bb_samples, res.n_samples);
    n += res.n_samples;
    o[n++] = res.spi_check;
    o[n++] = res.spi_check2;
    return data_frame_make(cmd, STATUS_HF_TAG_OK, n, o);
}

/*
 * ST25TB / SRIx TEAR-OFF.
 *
 * Sends one ISO14443-B WRITE (0x09) frame to the already-selected tag, lets the
 * EEPROM programming cycle run for `tear_us` microseconds, then yanks the RF
 * field for `off_us` microseconds before restoring it. Cutting power part-way
 * through the self-timed EEPROM write latches a partial/old value, which on the
 * OTP counter and lock blocks can raise a count that can normally only go down.
 *
 * The host is expected to have opened the session (INITIATE + SELECT) in the
 * immediately preceding commands; the field stays on between commands, so this
 * handler never resets. After the tear the field is back on but the PICC lost
 * power, so the host must re-INITIATE before reading the result back.
 *
 * request (BE): u8 mod_reg, u8 hi, u8 lo, u16 etu_q8, u8 sof_low, u8 sof_high,
 *               u8 eof_low, u8 egt, u16 tear_us, u16 off_us, u8 frame_len,
 *               frame (payload + CRC-B already appended, <= 16 bytes)
 * response:     u8 tx_ok (1 = the WRITE burst reported STATUS_HF_TAG_OK)
 */
static data_frame_tx_t *cmd_processor_hf14b_tearoff(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    hf14b_bb_params_t p;
    hf14b_bb_result_t res;
    if (length < 14) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint16_t pos = 0;
    p.mod_reg = data[pos++];
    p.hi = data[pos++];
    p.lo = data[pos++];
    p.etu_q8 = ((uint16_t)data[pos] << 8) | data[pos + 1];
    pos += 2;
    p.sof_low = data[pos++];
    p.sof_high = data[pos++];
    p.eof_low = data[pos++];
    p.egt = data[pos++];
    uint16_t tear_us = ((uint16_t)data[pos] << 8) | data[pos + 1];
    pos += 2;
    uint16_t off_us = ((uint16_t)data[pos] << 8) | data[pos + 1];
    pos += 2;
    uint8_t frame_len = data[pos++];

    p.rx_mode = 0;
    p.n_samples = 0;
    p.sample_reg = 0x3B;
    p.timeout_ms = DEF_COM_TIMEOUT;

    if (p.mod_reg < ModeReg || p.mod_reg > TCounterValueRegL || p.etu_q8 < 256 ||
            p.sof_low > 32 || p.sof_high > 32 || p.eof_low > 32 || p.egt > 32 ||
            frame_len == 0 || frame_len > 16 || pos + frame_len > length) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    if (off_us == 0) {
        off_us = 1500;              // default field gap so the PICC fully resets
    }
    if (off_us > 20000) {
        off_us = 20000;             // cap the busy-wait at 20 ms
    }

    // Field is already on (host opened the session); transmit the WRITE frame.
    status = pcd_14b_bitbang_transceive(&p, &data[pos], frame_len, &res, s_hf14b_bb_samples);

    // Precisely timed tear: let the EEPROM self-program, then cut the carrier.
    if (tear_us > 0) {
        bsp_delay_us(tear_us);
    }
    pcd_14a_reader_antenna_off();
    bsp_delay_us(off_us);
    pcd_14a_reader_antenna_on();

    uint8_t tx_ok = (status == STATUS_HF_TAG_OK) ? 1 : 0;
    return data_frame_make(cmd, STATUS_HF_TAG_OK, 1, &tx_ok);
}

/* ISO/IEC 13239 CRC-B over `len` bytes; writes the two-byte CRC at d[len], d[len+1]. */
static void crc14b_append(uint8_t *d, uint8_t len) {
    uint16_t crc = 0xFFFF;
    for (uint8_t i = 0; i < len; i++) {
        crc ^= d[i];
        for (uint8_t b = 0; b < 8; b++) {
            crc = (crc & 1) ? ((crc >> 1) ^ 0x8408) : (crc >> 1);
        }
    }
    crc = ~crc;
    d[len] = crc & 0xFF;
    d[len + 1] = (crc >> 8) & 0xFF;
}

/**
 * Read a run of ST25TB blocks in one call. The host must have an open session
 * (INITIATE/SELECT done) and passes the same bit-bang modulation parameters.
 * For each block the firmware transmits READ_BLOCK (0x08, block)+CRC and captures
 * the raw ADC samples; demodulation stays on the host (unchanged, CRC-gated), so
 * a sampling glitch can only cost a re-read, never corrupt data.
 *
 * request:  (same param block as HF14B_BITBANG up to sample_reg)
 *           u8 n_regs, n_regs*{u8 reg,u8 value}, u8 start, u8 count
 * response: for each block read: u8 block, u8 spi_check, u16 n_samples, samples
 *           (fewer than `count` blocks come back if the 4 KB frame fills up)
 */
/* True if the two trailing bytes of d[0..len) are a valid ISO13239 CRC-B. */
static bool crc14b_ok(const uint8_t *d, uint8_t len) {
    if (len < 3) {
        return false;
    }
    uint8_t tmp[24];
    if (len > sizeof(tmp)) {
        return false;
    }
    memcpy(tmp, d, len - 2);
    crc14b_append(tmp, (uint8_t)(len - 2));
    return tmp[len - 2] == d[len - 2] && tmp[len - 1] == d[len - 1];
}

/* ---- On-device BPSK demodulator (port of St25tb.bpskDecode) ---- */
#define RB_N 1152
static float s_dm_sig[RB_N];      // signed nibble samples, then mean-removed segment
static float s_dm_zr[RB_N];       // demixed real
static float s_dm_zi[RB_N];       // demixed imag
static float s_dm_azr[RB_N];      // moving-averaged real
static float s_dm_azi[RB_N];      // moving-averaged imag
static float s_dm_soft[RB_N];     // soft bit stream
#define RB_ETU 9.4186f            // samples per etu (128/13.56/1.0025)
#define RB_PI  3.14159265358979323846f

/* Decode one ISO14443-B PICC frame from ADC samples. ch 0 = Q (low nibble),
 * 1 = I (high nibble). Writes the frame (data + 2 CRC bytes) into out and
 * returns its length, or 0 on failure. */
static uint8_t st25_bpsk_decode(const uint8_t *samples, uint16_t ns, uint8_t ch, float thr,
                                float freq_in, float *freq_out, uint8_t *out, uint8_t out_cap) {
    if (ns < 20u * (uint16_t)RB_ETU || ns > RB_N) {
        return 0;
    }
    // 1) channel -> signed float
    for (uint16_t i = 0; i < ns; i++) {
        int v = ch ? (samples[i] >> 4) : (samples[i] & 0x0F);
        if (v > 7) v -= 16;
        s_dm_sig[i] = (float)v;
    }
    // 2) active span via sliding RMS (window 12). Incremental running sum/sumsq and a
    //    squared comparison (rms>thr  <=>  var>thr^2*cnt) avoid recomputing the window and
    //    the per-sample sqrtf — same result, ~10x less work in this hot loop.
    int first = -1, last = -1;
    {
        const float thr2 = thr * thr;
        float S = 0, Q = 0;          // running sum and sum of squares over [wlo, whi)
        int wlo = 0, whi = 0;
        for (uint16_t i = 0; i < ns; i++) {
            int lo = (int)i - 6; if (lo < 0) lo = 0;
            int hi = (int)i + 6; if (hi > (int)ns) hi = ns;
            while (whi < hi) { float v = s_dm_sig[whi]; S += v; Q += v * v; whi++; }   // lo/hi are
            while (wlo < lo) { float v = s_dm_sig[wlo]; S -= v; Q -= v * v; wlo++; }   // monotonic
            int cnt = hi - lo;
            float var = Q - S * S / (float)cnt;
            if (var > thr2 * (float)cnt) { if (first < 0) first = i; last = i; }
        }
    }
    if (first < 0) return 0;
    int a = first + 2, b = last;
    if (b <= a) return 0;
    int segN = b - a;
    if (segN < (int)(20.0f * RB_ETU) || segN > RB_N) return 0;
    // 3) mean-remove segment (in place at s_dm_sig[0..segN))
    float mean = 0; for (int k = 0; k < segN; k++) mean += s_dm_sig[a + k]; mean /= segN;
    for (int k = 0; k < segN; k++) s_dm_sig[k] = s_dm_sig[a + k] - mean;
    // 4) subcarrier frequency: reuse a cached estimate when given (fast path), otherwise
    //    search |sum seg^2 * exp(-i*4pi f n)|. The frequency is stable within a session, so
    //    searching once and reusing it across blocks avoids the per-block search cost.
    float bestF;
    if (freq_in > 0.0f) {
        bestF = freq_in;
    } else {
        bestF = 0; float bestS = -1;
        for (int pass = 0; pass < 2; pass++) {
            float lo, hi, inc;
            if (pass == 0) { lo = 0.10f; hi = 0.20f; inc = 0.0005f; }
            else { lo = bestF - 25 * 0.00002f; hi = bestF + 25 * 0.00002f; inc = 0.00002f; }
            for (float f = lo; f <= hi + 1e-9f; f += inc) {
                float wr = cosf(-4.0f * RB_PI * f), wi = sinf(-4.0f * RB_PI * f);
                float pr = 1, pi = 0, ar = 0, ai = 0;
                for (int k = 0; k < segN; k++) {
                    float sq = s_dm_sig[k] * s_dm_sig[k];
                    ar += sq * pr; ai += sq * pi;
                    float npr = pr * wr - pi * wi, npi = pr * wi + pi * wr; pr = npr; pi = npi;
                    if ((k & 63) == 0) { float mg = sqrtf(pr * pr + pi * pi); if (mg > 0) { pr /= mg; pi /= mg; } }
                }
                float s = sqrtf(ar * ar + ai * ai);
                if (s > bestS) { bestS = s; bestF = f; }
            }
        }
    }
    if (freq_out) *freq_out = bestF;
    // 5) demix: z[n] = seg[n] * exp(-i*2pi f n)
    {
        float wr = cosf(-2.0f * RB_PI * bestF), wi = sinf(-2.0f * RB_PI * bestF);
        float pr = 1, pi = 0;
        for (int k = 0; k < segN; k++) {
            s_dm_zr[k] = s_dm_sig[k] * pr; s_dm_zi[k] = s_dm_sig[k] * pi;
            float npr = pr * wr - pi * wi, npi = pr * wi + pi * wr; pr = npr; pi = npi;
            if ((k & 63) == 0) { float mg = sqrtf(pr * pr + pi * pi); if (mg > 0) { pr /= mg; pi /= mg; } }
        }
    }
    // 6) moving average window [-3,+3] into separate buffers (no in-place aliasing)
    for (int k = 0; k < segN; k++) {
        int lo = k - 3; if (lo < 0) lo = 0;
        int hi = k + 4; if (hi > segN) hi = segN;
        float sr = 0, si = 0; for (int j = lo; j < hi; j++) { sr += s_dm_zr[j]; si += s_dm_zi[j]; }
        int c = hi - lo; s_dm_azr[k] = sr / c; s_dm_azi[k] = si / c;
    }
    // 7) phase reference over first 4 etu
    int refLen = (int)(4.0f * RB_ETU);
    if (refLen > segN) refLen = segN;
    float refr = 0, refi = 0;
    for (int k = 0; k < refLen; k++) { refr += s_dm_azr[k]; refi += s_dm_azi[k]; }
    float ra = sqrtf(refr * refr + refi * refi);
    if (ra > 0) { refr /= ra; refi /= ra; } else { refr = 1; refi = 0; }
    // 8) soft decision: real(z * conj(ref))
    for (int k = 0; k < segN; k++) s_dm_soft[k] = s_dm_azr[k] * refr + s_dm_azi[k] * refi;
    // 9) SOF: first run of >= 8 etu negative
    int sof = -1;
    int lim = segN - (int)(10.0f * RB_ETU);
    for (int i = refLen; i < lim; ) {
        if (s_dm_soft[i] < 0) {
            int j = i; while (j < segN && s_dm_soft[j] < 0) j++;
            if ((j - i) >= (int)(8.0f * RB_ETU)) { sof = i; break; }
            i = j;
        }
        i++;
    }
    if (sof < 0) return 0;
    int j = sof; while (j < segN && s_dm_soft[j] < 0) j++;
    int kk = j; while (kk < segN && s_dm_soft[kk] > 0) kk++;
    // 10) sample 10-bit characters
    uint8_t len = 0;
    float pos = (float)kk;
    while (pos + 10.0f * RB_ETU <= (float)segN) {
        int bits[10];
        for (int nbit = 0; nbit < 10; nbit++) {
            int c = (int)(pos + (nbit + 0.5f) * RB_ETU);
            int lo = c - 2; if (lo < 0) lo = 0;
            int hi = c + 3; if (hi > segN) hi = segN;
            float s = 0; for (int t = lo; t < hi; t++) s += s_dm_soft[t];
            bits[nbit] = s > 0 ? 1 : 0;
        }
        if (bits[0] != 0 || bits[9] != 1) break;
        uint8_t byte = 0; for (int n = 0; n < 8; n++) byte |= bits[1 + n] << n;
        if (len >= out_cap) break;
        out[len++] = byte;
        int q = (int)(pos + 10.0f * RB_ETU) - 2;
        while (q < segN && s_dm_soft[q] > 0) q++;
        pos = (float)q;
    }
    return len;
}

static uint8_t s_hf14b_rb_out[4096];
static data_frame_tx_t *cmd_processor_hf14b_read_blocks(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    hf14b_bb_params_t p;
    uint16_t pos = 0;
    if (length < 19) {                               // 17-byte param block + start + count
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t flags = data[pos++];
    p.mod_reg = data[pos++];
    p.hi = data[pos++];
    p.lo = data[pos++];
    p.etu_q8 = ((uint16_t)data[pos] << 8) | data[pos + 1];
    pos += 2;
    p.sof_low = data[pos++];
    p.sof_high = data[pos++];
    p.eof_low = data[pos++];
    p.egt = data[pos++];
    p.rx_mode = data[pos++];
    p.timeout_ms = ((uint16_t)data[pos] << 8) | data[pos + 1];
    pos += 2;
    p.n_samples = ((uint16_t)data[pos] << 8) | data[pos + 1];
    pos += 2;
    p.sample_reg = data[pos++] & 0x3F;

    if (p.mod_reg < ModeReg || p.mod_reg > TCounterValueRegL || p.etu_q8 < 256 || p.rx_mode != 2 ||
            p.sof_low > 32 || p.sof_high > 32 || p.eof_low > 32 || p.egt > 32 ||
            p.n_samples == 0 || p.n_samples > sizeof(s_hf14b_bb_samples)) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    if (p.timeout_ms == 0 || p.timeout_ms > 1000) {
        p.timeout_ms = DEF_COM_TIMEOUT;
    }

    uint8_t n_regs = data[pos++];
    uint16_t regs_pos = pos;
    if (n_regs > 24 || pos + n_regs * 2 + 2 > length) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    for (uint8_t i = 0; i < n_regs; i++) {
        if (!hf14b_reg_writable(data[regs_pos + i * 2])) {
            return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
        }
    }
    pos += n_regs * 2;
    if (pos + 2 > length) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t start = data[pos++];
    uint8_t count = data[pos++];
    if (count == 0) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }

    if (flags & 0x01) {
        pcd_14a_reader_reset();
        pcd_14a_reader_antenna_on();
        bsp_delay_ms(8);
    }
    for (uint8_t i = 0; i < n_regs; i++) {
        write_register_single(data[regs_pos + i * 2], data[regs_pos + i * 2 + 1]);
    }

    hf14b_bb_result_t res;
    uint8_t *o = s_hf14b_rb_out;
    uint16_t n = 0;
    float freqCache = 0.0f;                           // subcarrier estimate reused across blocks
    int winTi = -1, winCh = -1;                       // last winning (threshold, channel) combo
    for (uint8_t k = 0; k < count; k++) {
        // worst case per block = blk+spi+flag + u16 len + samples
        if (n + 5u + p.n_samples > sizeof(s_hf14b_rb_out)) {
            break;                                   // frame full, host re-requests the rest
        }
        uint8_t blk = (uint8_t)(start + k);
        uint8_t frame[4];
        frame[0] = 0x08;
        frame[1] = blk;
        crc14b_append(frame, 2);
        // Read + decode on-device, retrying the RF read up to 3 times before falling back
        // to shipping raw samples. A fresh read (~1.5 ms) that decodes on-device is far
        // cheaper than the host re-reading the block over BLE, so this keeps the slow host
        // fallback down to essentially zero. Order matches the host: thr 1.5/1.0, ch Q/I.
        uint8_t dec[8];
        uint8_t declen = 0;
        for (int attempt = 0; attempt < 3 && declen == 0; attempt++) {
            pcd_14b_bitbang_transceive(&p, frame, 4, &res, s_hf14b_bb_samples);
            if (!(res.spi_check == 0x92 && res.n_samples > 0 && res.n_samples <= RB_N)) {
                continue;
            }
            float fUsed = 0;
            // The combo that worked on a previous block almost always wins again.
            if (freqCache > 0.0f && winTi >= 0) {
                float thr = (winTi == 0) ? 1.5f : 1.0f;
                uint8_t l = st25_bpsk_decode(s_hf14b_bb_samples, res.n_samples, (uint8_t)winCh, thr,
                                             freqCache, &fUsed, dec, sizeof(dec));
                if (l == 6 && crc14b_ok(dec, 6)) declen = 6;
            }
            // Fast path: reuse the cached subcarrier frequency (no per-block search).
            if (declen == 0 && freqCache > 0.0f) {
                for (int ti = 0; ti < 2 && declen == 0; ti++) {
                    float thr = (ti == 0) ? 1.5f : 1.0f;
                    for (uint8_t ch = 0; ch < 2 && declen == 0; ch++) {
                        uint8_t l = st25_bpsk_decode(s_hf14b_bb_samples, res.n_samples, ch, thr,
                                                     freqCache, &fUsed, dec, sizeof(dec));
                        if (l == 6 && crc14b_ok(dec, 6)) { declen = 6; winTi = ti; winCh = ch; }
                    }
                }
            }
            // Full frequency search to ESTABLISH the subcarrier once per batch.
            if (declen == 0 && freqCache == 0.0f) {
                for (int ti = 0; ti < 2 && declen == 0; ti++) {
                    float thr = (ti == 0) ? 1.5f : 1.0f;
                    for (uint8_t ch = 0; ch < 2 && declen == 0; ch++) {
                        uint8_t l = st25_bpsk_decode(s_hf14b_bb_samples, res.n_samples, ch, thr,
                                                     0.0f, &fUsed, dec, sizeof(dec));
                        if (l == 6 && crc14b_ok(dec, 6)) { declen = 6; freqCache = fUsed; winTi = ti; winCh = ch; }
                    }
                }
            }
        }
        o[n++] = blk;
        o[n++] = res.spi_check;

        if (declen == 6) {
            o[n++] = 1;                              // flag: decoded on device
            o[n++] = dec[0]; o[n++] = dec[1]; o[n++] = dec[2]; o[n++] = dec[3];
        } else {
            o[n++] = 0;                              // flag: raw samples, host demodulates
            o[n++] = res.n_samples >> 8;
            o[n++] = res.n_samples & 0xFF;
            memcpy(&o[n], s_hf14b_bb_samples, res.n_samples);
            n += res.n_samples;
        }
    }

    if (!(flags & 0x02)) {
        pcd_14a_reader_antenna_off();
    }
    return data_frame_make(cmd, STATUS_HF_TAG_OK, n, o);
}

/**
 * Experimental: on-device sweep looking for register values that "unlock" bits
 * of a target register (e.g. TxModeReg framing bits). For every value a of regA
 * (and every value b of regB, unless regB == 0xFF) it writes regA=a, regB=b,
 * target=value, reads target back and records a hit when (readback ^ value) & mask == 0.
 * The RC522 is soft-reset before and after the sweep; the RF field stays off.
 *
 * request:  u8 regA, u8 regB (0xFF = none), u8 target, u8 value, u8 mask, u8 max_hits,
 *           u8 n_pre, n_pre * { u8 reg, u8 value }  (written once before the sweep)
 * response: u32 iterations (BE), u8 n_hits, n_hits * { u8 a, u8 b, u8 readback }
 */
static data_frame_tx_t *cmd_processor_hf14b_unlock_scan(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    static uint8_t out[5 + 64 * 3];
    if (length < 7) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint8_t reg_a = data[0], reg_b = data[1], target = data[2], value = data[3], mask = data[4];
    uint8_t max_hits = data[5], n_pre = data[6];
    if (max_hits > 64) {
        max_hits = 64;
    }
    if (!hf14b_reg_writable(reg_a) || (reg_b != 0xFF && !hf14b_reg_writable(reg_b)) ||
            !hf14b_reg_writable(target) || 7 + n_pre * 2 > length || n_pre > 24) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    for (uint8_t i = 0; i < n_pre; i++) {
        if (!hf14b_reg_writable(data[7 + i * 2])) {
            return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
        }
    }

    pcd_14a_reader_reset();  // soft reset: all registers back to defaults, field off
    for (uint8_t i = 0; i < n_pre; i++) {
        write_register_single(data[7 + i * 2], data[8 + i * 2]);
    }

    uint32_t iterations = 0;
    uint8_t n_hits = 0;
    uint16_t b_count = (reg_b == 0xFF) ? 1 : 256;
    for (uint16_t a = 0; a < 256; a++) {
        for (uint16_t b = 0; b < b_count; b++) {
            write_register_single(reg_a, (uint8_t)a);
            if (reg_b != 0xFF) {
                write_register_single(reg_b, (uint8_t)b);
            }
            write_register_single(target, value);
            uint8_t rb = read_register_single(target);
            iterations++;
            if ((((rb ^ value) & mask) == 0) && n_hits < max_hits) {
                out[5 + n_hits * 3] = (uint8_t)a;
                out[6 + n_hits * 3] = (uint8_t)b;
                out[7 + n_hits * 3] = rb;
                n_hits++;
            }
            if ((iterations & 0xFF) == 0) {
                bsp_wdt_feed();
            }
        }
    }

    pcd_14a_reader_reset();
    out[0] = (iterations >> 24) & 0xFF;
    out[1] = (iterations >> 16) & 0xFF;
    out[2] = (iterations >> 8) & 0xFF;
    out[3] = iterations & 0xFF;
    out[4] = n_hits;
    return data_frame_make(cmd, STATUS_HF_TAG_OK, 5 + n_hits * 3, out);
}

/**
 * ISO14443-B dump vault: opaque blobs (format defined by the client) stored in
 * flash, one FDS record per index. Records hold a u16 length prefix so the exact
 * blob size survives the word padding of FDS.
 */
static uint8_t s_hf14b_vault_buf[FDS_HF14B_VAULT_MAX_SIZE + 4] __attribute__((aligned(4)));

static data_frame_tx_t *cmd_processor_hf14b_vault_save(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    // request: u8 index, blob
    if (length < 2 || data[0] >= FDS_HF14B_VAULT_SLOTS || length - 1 > FDS_HF14B_VAULT_MAX_SIZE) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint16_t blob_len = length - 1;
    s_hf14b_vault_buf[0] = blob_len >> 8;
    s_hf14b_vault_buf[1] = blob_len & 0xFF;
    memcpy(&s_hf14b_vault_buf[2], &data[1], blob_len);
    bool ok = fds_write_sync(FDS_HF14B_VAULT_FILE_ID, data[0] + 1, blob_len + 2, s_hf14b_vault_buf);
    return data_frame_make(cmd, ok ? STATUS_SUCCESS : STATUS_FLASH_WRITE_FAIL, 0, NULL);
}

static data_frame_tx_t *cmd_processor_hf14b_vault_load(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    // request: u8 index -> response: blob
    if (length != 1 || data[0] >= FDS_HF14B_VAULT_SLOTS) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    uint16_t len = sizeof(s_hf14b_vault_buf);
    if (!fds_read_sync(FDS_HF14B_VAULT_FILE_ID, data[0] + 1, &len, s_hf14b_vault_buf) || len < 2) {
        return data_frame_make(cmd, STATUS_FLASH_READ_FAIL, 0, NULL);
    }
    uint16_t blob_len = ((uint16_t)s_hf14b_vault_buf[0] << 8) | s_hf14b_vault_buf[1];
    if (blob_len + 2 > len) {
        return data_frame_make(cmd, STATUS_FLASH_READ_FAIL, 0, NULL);
    }
    return data_frame_make(cmd, STATUS_SUCCESS, blob_len, &s_hf14b_vault_buf[2]);
}

static data_frame_tx_t *cmd_processor_hf14b_vault_list(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    // response: u8 bitmap of used indexes
    uint8_t bitmap = 0;
    for (uint8_t i = 0; i < FDS_HF14B_VAULT_SLOTS; i++) {
        if (fds_is_exists(FDS_HF14B_VAULT_FILE_ID, i + 1)) {
            bitmap |= 1 << i;
        }
    }
    return data_frame_make(cmd, STATUS_SUCCESS, 1, &bitmap);
}

static data_frame_tx_t *cmd_processor_hf14b_vault_delete(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    // request: u8 index
    if (length != 1 || data[0] >= FDS_HF14B_VAULT_SLOTS) {
        return data_frame_make(cmd, STATUS_PAR_ERR, 0, NULL);
    }
    fds_delete_sync(FDS_HF14B_VAULT_FILE_ID, data[0] + 1);
    return data_frame_make(cmd, STATUS_SUCCESS, 0, NULL);
}
#endif
static cmd_data_map_t m_data_cmd_map[] = {
    {    DATA_CMD_GET_APP_VERSION,              NULL,                        cmd_processor_get_app_version,               NULL                   },
    {    DATA_CMD_GET_RESET_SOURCE,             NULL,                        cmd_processor_get_reset_source,              NULL                   },
    {    DATA_CMD_CHANGE_DEVICE_MODE,           NULL,                        cmd_processor_change_device_mode,            NULL                   },
    {    DATA_CMD_GET_DEVICE_MODE,              NULL,                        cmd_processor_get_device_mode,               NULL                   },
    {    DATA_CMD_SET_ACTIVE_SLOT,              NULL,                        cmd_processor_set_active_slot,               NULL                   },
    {    DATA_CMD_SET_SLOT_TAG_TYPE,            NULL,                        cmd_processor_set_slot_tag_type,             NULL                   },
    {    DATA_CMD_SET_SLOT_DATA_DEFAULT,        NULL,                        cmd_processor_set_slot_data_default,         NULL                   },
    {    DATA_CMD_SET_SLOT_ENABLE,              NULL,                        cmd_processor_set_slot_enable,               NULL                   },
    {    DATA_CMD_SET_SLOT_TAG_NICK,            NULL,                        cmd_processor_set_slot_tag_nick,             NULL                   },
    {    DATA_CMD_GET_SLOT_TAG_NICK,            NULL,                        cmd_processor_get_slot_tag_nick,             NULL                   },
    {    DATA_CMD_SLOT_DATA_CONFIG_SAVE,        NULL,                        cmd_processor_slot_data_config_save,         NULL                   },
    {    DATA_CMD_ENTER_BOOTLOADER,             NULL,                        cmd_processor_enter_bootloader,              NULL                   },
    {    DATA_CMD_GET_DEVICE_CHIP_ID,           NULL,                        cmd_processor_get_device_chip_id,            NULL                   },
    {    DATA_CMD_GET_DEVICE_ADDRESS,           NULL,                        cmd_processor_get_device_address,            NULL                   },
    {    DATA_CMD_SAVE_SETTINGS,                NULL,                        cmd_processor_save_settings,                 NULL                   },
    {    DATA_CMD_RESET_SETTINGS,               NULL,                        cmd_processor_reset_settings,                NULL                   },
    {    DATA_CMD_SET_ANIMATION_MODE,           NULL,                        cmd_processor_set_animation_mode,            NULL                   },
    {    DATA_CMD_GET_ANIMATION_MODE,           NULL,                        cmd_processor_get_animation_mode,            NULL                   },
    {    DATA_CMD_GET_GIT_VERSION,              NULL,                        cmd_processor_get_git_version,               NULL                   },
    {    DATA_CMD_GET_ACTIVE_SLOT,              NULL,                        cmd_processor_get_active_slot,               NULL                   },
    {    DATA_CMD_GET_SLOT_INFO,                NULL,                        cmd_processor_get_slot_info,                 NULL                   },
    {    DATA_CMD_WIPE_FDS,                     NULL,                        cmd_processor_wipe_fds,                      NULL                   },
    {    DATA_CMD_DELETE_SLOT_TAG_NICK,         NULL,                        cmd_processor_delete_slot_tag_nick,          NULL                   },
    {    DATA_CMD_GET_ENABLED_SLOTS,            NULL,                        cmd_processor_get_enabled_slots,             NULL                   },
    {    DATA_CMD_DELETE_SLOT_SENSE_TYPE,       NULL,                        cmd_processor_delete_slot_sense_type,        NULL                   },
    {    DATA_CMD_GET_BATTERY_INFO,             NULL,                        cmd_processor_get_battery_info,              NULL                   },
    {    DATA_CMD_GET_BATTERY_INFO_EX,          NULL,                        cmd_processor_get_battery_info_ex,           NULL                   },
    {    DATA_CMD_GET_BUTTON_PRESS_CONFIG,      NULL,                        cmd_processor_get_button_press_config,       NULL                   },
    {    DATA_CMD_SET_BUTTON_PRESS_CONFIG,      NULL,                        cmd_processor_set_button_press_config,       NULL                   },
    {    DATA_CMD_GET_LONG_BUTTON_PRESS_CONFIG, NULL,                        cmd_processor_get_long_button_press_config,  NULL                   },
    {    DATA_CMD_SET_LONG_BUTTON_PRESS_CONFIG, NULL,                        cmd_processor_set_long_button_press_config,  NULL                   },
    {    DATA_CMD_GET_BLE_PAIRING_KEY,          NULL,                        cmd_processor_get_ble_connect_key,           NULL                   },
    {    DATA_CMD_SET_BLE_PAIRING_KEY,          NULL,                        cmd_processor_set_ble_connect_key,           NULL                   },
    {    DATA_CMD_DELETE_ALL_BLE_BONDS,         NULL,                        cmd_processor_delete_all_ble_bonds,          NULL                   },
    {    DATA_CMD_GET_DEVICE_MODEL,             NULL,                        cmd_processor_get_device_model,              NULL                   },
    {    DATA_CMD_GET_DEVICE_SETTINGS,          NULL,                        cmd_processor_get_device_settings,           NULL                   },
    {    DATA_CMD_GET_DEVICE_CAPABILITIES,      NULL,                        cmd_processor_get_device_capabilities,       NULL                   },
    {    DATA_CMD_GET_BLE_PAIRING_ENABLE,       NULL,                        cmd_processor_get_ble_pairing_enable,        NULL                   },
    {    DATA_CMD_SET_BLE_PAIRING_ENABLE,       NULL,                        cmd_processor_set_ble_pairing_enable,        NULL                   },
    {    DATA_CMD_GET_SLEEP_TIMEOUT,            NULL,                        cmd_processor_get_sleep_timeout,             NULL                   },
    {    DATA_CMD_SET_SLEEP_TIMEOUT,            NULL,                        cmd_processor_set_sleep_timeout,             NULL                   },
    {    DATA_CMD_GET_ALL_SLOT_NICKS,           NULL,                        cmd_processor_get_all_slot_nicks,            NULL                   },
    {    DATA_CMD_GET_LONG_PRESS_THRESHOLD,     NULL,                        cmd_processor_get_long_press_threshold,      NULL                   },
    {    DATA_CMD_SET_LONG_PRESS_THRESHOLD,     NULL,                        cmd_processor_set_long_press_threshold,      NULL                   },
    {    DATA_CMD_GET_POLLING_ENABLE,           NULL,                        cmd_processor_get_polling_enable,            NULL                   },
    {    DATA_CMD_SET_POLLING_ENABLE,           NULL,                        cmd_processor_set_polling_enable,            NULL                   },
    {    DATA_CMD_GET_POLLING_INTERVAL,         NULL,                        cmd_processor_get_polling_interval,          NULL                   },
    {    DATA_CMD_SET_POLLING_INTERVAL,         NULL,                        cmd_processor_set_polling_interval,          NULL                   },
    {    DATA_CMD_GET_AB_REBOOT_ENABLE,         NULL,                        cmd_processor_get_ab_reboot_enable,          NULL                   },
    {    DATA_CMD_SET_AB_REBOOT_ENABLE,         NULL,                        cmd_processor_set_ab_reboot_enable,          NULL                   },

#if defined(PROJECT_CHAMELEON_ULTRA)

    {    DATA_CMD_HF14A_SCAN,                   before_hf_reader_run,        cmd_processor_hf14a_scan,                    after_hf_reader_run    },
    {    DATA_CMD_MF1_DETECT_SUPPORT,           before_hf_reader_run,        cmd_processor_mf1_detect_support,            after_hf_reader_run    },
    {    DATA_CMD_MF1_DETECT_PRNG,              before_hf_reader_run,        cmd_processor_mf1_detect_prng,               after_hf_reader_run    },
    {    DATA_CMD_MF1_STATIC_NESTED_ACQUIRE,    before_hf_reader_run,        cmd_processor_mf1_static_nested_acquire,     after_hf_reader_run    },
    {    DATA_CMD_MF1_DARKSIDE_ACQUIRE,         before_hf_reader_run,        cmd_processor_mf1_darkside_acquire,          after_hf_reader_run    },
    {    DATA_CMD_MF1_DETECT_NT_DIST,           before_hf_reader_run,        cmd_processor_mf1_detect_nt_dist,            after_hf_reader_run    },
    {    DATA_CMD_MF1_NESTED_ACQUIRE,           before_hf_reader_run,        cmd_processor_mf1_nested_acquire,            after_hf_reader_run    },
    {    DATA_CMD_MF1_ENC_NESTED_ACQUIRE,       before_hf_reader_run,        cmd_processor_mf1_enc_nested_acquire,        after_hf_reader_run    },

    {    DATA_CMD_MF1_AUTH_ONE_KEY_BLOCK,       before_hf_reader_run,        cmd_processor_mf1_auth_one_key_block,        after_hf_reader_run    },
    {    DATA_CMD_MF1_READ_ONE_BLOCK,           before_hf_reader_run,        cmd_processor_mf1_read_one_block,            after_hf_reader_run    },
    {    DATA_CMD_MF1_WRITE_ONE_BLOCK,          before_hf_reader_run,        cmd_processor_mf1_write_one_block,           after_hf_reader_run    },
    {    DATA_CMD_MF0_ULC_AUTH,                 before_hf_reader_run,        cmd_processor_mf0_ulc_auth,                  after_hf_reader_run    },
    {    DATA_CMD_MF0_ULC_READ,                 before_hf_reader_run,        cmd_processor_mf0_ulc_read,                  after_hf_reader_run    },
    {    DATA_CMD_MF0_ULC_WRITE,                before_hf_reader_run,        cmd_processor_mf0_ulc_write,                 after_hf_reader_run    },
    {    DATA_CMD_MF0_ULC_SET_KEY,              before_hf_reader_run,        cmd_processor_mf0_ulc_set_key,               after_hf_reader_run    },
    {    DATA_CMD_HF14A_RAW,                    before_reader_run,           cmd_processor_hf14a_raw,                     NULL                   },
    {    DATA_CMD_MF1_MANIPULATE_VALUE_BLOCK,   before_hf_reader_run,        cmd_processor_mf1_manipulate_value_block,    after_hf_reader_run    },
    {    DATA_CMD_MF1_CHECK_KEYS_OF_SECTORS,    before_hf_reader_run,        cmd_processor_mf1_check_keys_of_sectors,     after_hf_reader_run    },
    {    DATA_CMD_MF1_HARDNESTED_ACQUIRE,       before_hf_reader_run,        cmd_processor_mf1_hardnested_nonces_acquire, after_hf_reader_run    },
    {    DATA_CMD_MF1_CHECK_KEYS_ON_BLOCK,      before_hf_reader_run,        cmd_processor_mf1_check_keys_on_block,       after_hf_reader_run    },

    {    DATA_CMD_EM410X_SCAN,                  before_reader_run,           cmd_processor_em410x_scan,                   NULL                   },
    {    DATA_CMD_EM410X_WRITE_TO_T55XX,        before_reader_run,           cmd_processor_em410x_write_to_t55xx,         NULL                   },
    {    DATA_CMD_EM410X_ELECTRA_WRITE_TO_T55XX, before_reader_run,           cmd_processor_em410x_electra_write_to_t55xx, NULL                   },
    {    DATA_CMD_HIDPROX_SCAN,                 before_reader_run,           cmd_processor_hidprox_scan,                  NULL                   },
    {    DATA_CMD_HIDPROX_WRITE_TO_T55XX,       before_reader_run,           cmd_processor_hidprox_write_to_t55xx,        NULL                   },
    {    DATA_CMD_VIKING_SCAN,                  before_reader_run,           cmd_processor_viking_scan,                   NULL                   },
    {    DATA_CMD_VIKING_WRITE_TO_T55XX,        before_reader_run,           cmd_processor_viking_write_to_t55xx,         NULL                   },
    {    DATA_CMD_IOPROX_SCAN,                  before_reader_run,           cmd_processor_ioprox_scan,                   NULL                   },
    {    DATA_CMD_IOPROX_WRITE_TO_T55XX,        before_reader_run,           cmd_processor_ioprox_write_to_t55xx,         NULL                   },
    {    DATA_CMD_PAC_SCAN,                     before_reader_run,           cmd_processor_pac_scan,                      NULL                   },
    {    DATA_CMD_PAC_WRITE_TO_T55XX,           before_reader_run,           cmd_processor_pac_write_to_t55xx,            NULL                   },
    {    DATA_CMD_JABLOTRON_SCAN,               before_reader_run,           cmd_processor_jablotron_scan,                NULL                   },
    {    DATA_CMD_JABLOTRON_WRITE_TO_T55XX,     before_reader_run,           cmd_processor_jablotron_write_to_t55xx,      NULL                   },
    {    DATA_CMD_PYRAMID_SCAN,                 before_reader_run,           cmd_processor_pyramid_scan,                  NULL                   },
    {    DATA_CMD_AWID_SCAN,                    before_reader_run,           cmd_processor_awid_scan,                     NULL                   },
    {    DATA_CMD_AWID_WRITE_TO_T55XX,          before_reader_run,           cmd_processor_awid_write_to_t55xx,           NULL                   },
    {    DATA_CMD_PARADOX_SCAN,                 before_reader_run,           cmd_processor_paradox_scan,                  NULL                   },
    {    DATA_CMD_PARADOX_WRITE_TO_T55XX,       before_reader_run,           cmd_processor_paradox_write_to_t55xx,        NULL                   },
    {    DATA_CMD_PCF7931_RAW_SCAN,             before_reader_run,           cmd_processor_pcf7931_read,                  NULL                   },
    {    DATA_CMD_PCF7931_WRITE,                before_reader_run,           cmd_processor_pcf7931_write,                 NULL                   },
    {    DATA_CMD_T55XX_RAW_SCAN,               before_reader_run,           cmd_processor_t55xx_raw_scan,                NULL                   },
    {    DATA_CMD_T55XX_READ_BLOCK_PWD,         before_reader_run,           cmd_processor_t55xx_read_block_pwd,          NULL                   },
    {    DATA_CMD_LF_RAW_SCAN,                  before_reader_run,           cmd_processor_lf_raw_scan,                   NULL                   },
    {    DATA_CMD_IDTECK_WRITE_TO_T55XX,        before_reader_run,           cmd_processor_idteck_write_to_t55xx,         NULL                   },
    {    DATA_CMD_LF_T55XX_WRITE,               before_reader_run,           cmd_processor_lf_t55xx_write,                NULL                   },
    {    DATA_CMD_LF_T55XX_WRITE_FEATURES,      NULL,                        cmd_processor_lf_t55xx_write_features,       NULL                   },
    {    DATA_CMD_ADC_GENERIC_READ,             before_reader_run,           cmd_processor_generic_read,                  NULL                   },

    {    DATA_CMD_HF14A_SET_FIELD_ON,           before_reader_run,           cmd_processor_hf14a_set_field_on,            NULL                   },
    {    DATA_CMD_HF14A_SET_FIELD_OFF,          before_reader_run,           cmd_processor_hf14a_set_field_off,           NULL                   },

    {    DATA_CMD_HF14A_GET_CONFIG,             NULL,                        cmd_processor_hf14a_get_config,              NULL                   },
    {    DATA_CMD_HF14A_SET_CONFIG,             NULL,                        cmd_processor_hf14a_set_config,              NULL                   },

    {    DATA_CMD_IOPROX_DECODE_RAW,            NULL,                        cmd_processor_ioprox_decode_raw,             NULL                   },
    {    DATA_CMD_IOPROX_COMPOSE_ID,            NULL,                        cmd_processor_ioprox_compose_id,             NULL                   },
    {    DATA_CMD_EM4X05_SCAN,                  before_reader_run,           cmd_processor_em4x05_scan,                   NULL                   },
    {    DATA_CMD_EM4X05_LOGIN,                 before_reader_run,           cmd_processor_em4x05_login,                  NULL                   },
    {    DATA_CMD_LF_SNIFF,                     before_reader_run,           cmd_processor_lf_sniff,                      NULL                   },
    {    DATA_CMD_HF14A_SNIFF,                  NULL,                        cmd_processor_hf14a_sniff,                   NULL                   },
    {    DATA_CMD_HF14A_AUTH_TRACE,             before_hf_reader_run,        cmd_processor_hf14a_auth_trace,              after_hf_reader_run    },

#endif

    {    DATA_CMD_HF14A_GET_ANTI_COLL_DATA,     NULL,                        cmd_processor_hf14a_get_anti_coll_data,      NULL                   },
    {    DATA_CMD_HF14A_SET_ANTI_COLL_DATA,     NULL,                        cmd_processor_hf14a_set_anti_coll_data,      NULL                   },

    {    DATA_CMD_MF1_WRITE_EMU_BLOCK_DATA,     NULL,                        cmd_processor_mf1_write_emu_block_data,      NULL                   },
    {    DATA_CMD_MF1_SET_DETECTION_ENABLE,     NULL,                        cmd_processor_mf1_set_detection_enable,      NULL                   },
    {    DATA_CMD_MF1_GET_DETECTION_COUNT,      NULL,                        cmd_processor_mf1_get_detection_count,       NULL                   },
    {    DATA_CMD_MF1_GET_DETECTION_LOG,        NULL,                        cmd_processor_mf1_get_detection_log,         NULL                   },
    {    DATA_CMD_MF1_GET_DETECTION_ENABLE,     NULL,                        cmd_processor_mf1_get_detection_enable,      NULL                   },
    {    DATA_CMD_MF1_READ_EMU_BLOCK_DATA,      NULL,                        cmd_processor_mf1_read_emu_block_data,       NULL                   },
    {    DATA_CMD_MF1_GET_EMULATOR_CONFIG,      NULL,                        cmd_processor_mf1_get_emulator_config,       NULL                   },
    {    DATA_CMD_MF1_GET_PRNG_TYPE,            NULL,                        cmd_processor_mf1_get_prng_type,             NULL                   },
    {    DATA_CMD_MF1_SET_PRNG_TYPE,            NULL,                        cmd_processor_mf1_set_prng_type,             NULL                   },
    {    DATA_CMD_MF1_GET_GEN1A_MODE,           NULL,                        cmd_processor_mf1_get_gen1a_mode,            NULL                   },
    {    DATA_CMD_MF1_SET_GEN1A_MODE,           NULL,                        cmd_processor_mf1_set_gen1a_mode,            NULL                   },
    {    DATA_CMD_MF1_GET_GEN2_MODE,            NULL,                        cmd_processor_mf1_get_gen2_mode,             NULL                   },
    {    DATA_CMD_MF1_SET_GEN2_MODE,            NULL,                        cmd_processor_mf1_set_gen2_mode,             NULL                   },
    {    DATA_CMD_MF1_GET_BLOCK_ANTI_COLL_MODE, NULL,                        cmd_processor_mf1_get_block_anti_coll_mode,  NULL                   },
    {    DATA_CMD_MF1_SET_BLOCK_ANTI_COLL_MODE, NULL,                        cmd_processor_mf1_set_block_anti_coll_mode,  NULL                   },
    {    DATA_CMD_MF1_GET_WRITE_MODE,           NULL,                        cmd_processor_mf1_get_write_mode,            NULL                   },
    {    DATA_CMD_MF1_SET_WRITE_MODE,           NULL,                        cmd_processor_mf1_set_write_mode,            NULL                   },
    {    DATA_CMD_MF1_GET_FIELD_OFF_DO_RESET,   NULL,                        cmd_processor_mf1_get_field_off_do_reset,    NULL                   },
    {    DATA_CMD_MF1_SET_FIELD_OFF_DO_RESET,   NULL,                        cmd_processor_mf1_set_field_off_do_reset,    NULL                   },
    {    DATA_CMD_MF1_GET_NESTED_STATIC_NONCE,  NULL,                        cmd_processor_mf1_get_nested_static_nonce,   NULL                   },
    {    DATA_CMD_MF1_SET_NESTED_STATIC_NONCE,  NULL,                        cmd_processor_mf1_set_nested_static_nonce,   NULL                   },

    {    DATA_CMD_MF0_NTAG_GET_UID_MAGIC_MODE,    NULL,                      cmd_processor_mf0_ntag_get_uid_mode,         NULL                   },
    {    DATA_CMD_MF0_NTAG_SET_UID_MAGIC_MODE,    NULL,                      cmd_processor_mf0_ntag_set_uid_mode,         NULL                   },
    {    DATA_CMD_MF0_NTAG_READ_EMU_PAGE_DATA,    NULL,                      cmd_processor_mf0_ntag_read_emu_page_data,   NULL                   },
    {    DATA_CMD_MF0_NTAG_WRITE_EMU_PAGE_DATA,   NULL,                      cmd_processor_mf0_ntag_write_emu_page_data,  NULL                   },
    {    DATA_CMD_MF0_NTAG_GET_VERSION_DATA,      NULL,                      cmd_processor_mf0_ntag_get_version_data,     NULL                   },
    {    DATA_CMD_MF0_NTAG_SET_VERSION_DATA,      NULL,                      cmd_processor_mf0_ntag_set_version_data,     NULL                   },
    {    DATA_CMD_MF0_NTAG_GET_SIGNATURE_DATA,    NULL,                      cmd_processor_mf0_ntag_get_signature_data,   NULL                   },
    {    DATA_CMD_MF0_NTAG_SET_SIGNATURE_DATA,    NULL,                      cmd_processor_mf0_ntag_set_signature_data,   NULL                   },
    {    DATA_CMD_MF0_NTAG_GET_COUNTER_DATA,      NULL,                      cmd_processor_mf0_ntag_get_counter_data,     NULL                   },
    {    DATA_CMD_MF0_NTAG_SET_COUNTER_DATA,      NULL,                      cmd_processor_mf0_ntag_set_counter_data,     NULL                   },
    {    DATA_CMD_MF0_NTAG_RESET_AUTH_CNT,        NULL,                      cmd_processor_mf0_ntag_reset_auth_cnt,       NULL                   },
    {    DATA_CMD_MF0_NTAG_GET_PAGE_COUNT,        NULL,                      cmd_processor_mf0_ntag_get_emu_page_count,   NULL                   },
    {    DATA_CMD_MF0_NTAG_GET_WRITE_MODE,        NULL,                      cmd_processor_mf0_ntag_get_write_mode,       NULL                   },
    {    DATA_CMD_MF0_NTAG_SET_WRITE_MODE,        NULL,                      cmd_processor_mf0_ntag_set_write_mode,       NULL                   },
    {    DATA_CMD_MF0_NTAG_SET_DETECTION_ENABLE,  NULL,                      cmd_processor_mf0_ntag_set_detection_enable, NULL                   },
    {    DATA_CMD_MF0_NTAG_GET_DETECTION_COUNT,   NULL,                      cmd_processor_mf0_ntag_get_detection_count,  NULL                   },
    {    DATA_CMD_MF0_NTAG_GET_DETECTION_LOG,     NULL,                      cmd_processor_mf0_ntag_get_detection_log,    NULL                   },
    {    DATA_CMD_MF0_NTAG_GET_DETECTION_ENABLE,  NULL,                      cmd_processor_mf0_ntag_get_detection_enable, NULL                   },
    {    DATA_CMD_MF0_NTAG_GET_EMULATOR_CONFIG,   NULL,                      cmd_processor_mf0_get_emulator_config,       NULL                   },

    {    DATA_CMD_EM410X_SET_EMU_ID,              NULL,                      cmd_processor_em410x_set_emu_id,             NULL                   },
    {    DATA_CMD_EM410X_GET_EMU_ID,              NULL,                      cmd_processor_em410x_get_emu_id,             NULL                   },
    {    DATA_CMD_HIDPROX_SET_EMU_ID,             NULL,                      cmd_processor_hidprox_set_emu_id,            NULL                   },
    {    DATA_CMD_HIDPROX_GET_EMU_ID,             NULL,                      cmd_processor_hidprox_get_emu_id,            NULL                   },
    {    DATA_CMD_IOPROX_SET_EMU_ID,              NULL,                      cmd_processor_ioprox_set_emu_id,             NULL                   },
    {    DATA_CMD_IOPROX_GET_EMU_ID,              NULL,                      cmd_processor_ioprox_get_emu_id,             NULL                   },
    {    DATA_CMD_VIKING_SET_EMU_ID,              NULL,                      cmd_processor_viking_set_emu_id,             NULL                   },
    {    DATA_CMD_VIKING_GET_EMU_ID,              NULL,                      cmd_processor_viking_get_emu_id,             NULL                   },
    {    DATA_CMD_PAC_SET_EMU_ID,                 NULL,                      cmd_processor_pac_set_emu_id,                NULL                   },
    {    DATA_CMD_PAC_GET_EMU_ID,                 NULL,                      cmd_processor_pac_get_emu_id,                NULL                   },
    {    DATA_CMD_JABLOTRON_SET_EMU_ID,           NULL,                      cmd_processor_jablotron_set_emu_id,          NULL                   },
    {    DATA_CMD_JABLOTRON_GET_EMU_ID,           NULL,                      cmd_processor_jablotron_get_emu_id,          NULL                   },
    {    DATA_CMD_IDTECK_SET_EMU_ID,              NULL,                      cmd_processor_idteck_set_emu_id,             NULL                   },
    {    DATA_CMD_AWID_SET_EMU_ID,               NULL,                        cmd_processor_awid_set_emu_id,               NULL                   },
    {    DATA_CMD_AWID_GET_EMU_ID,               NULL,                        cmd_processor_awid_get_emu_id,               NULL                   },
    {    DATA_CMD_PARADOX_SET_EMU_ID,            NULL,                        cmd_processor_paradox_set_emu_id,            NULL                   },
    {    DATA_CMD_PARADOX_GET_EMU_ID,            NULL,                        cmd_processor_paradox_get_emu_id,            NULL                   },
    {    DATA_CMD_IDTECK_GET_EMU_ID,              NULL,                      cmd_processor_idteck_get_emu_id,             NULL                   },

    {    DATA_CMD_SEOS_READ_EMU_DATA,             NULL,                      cmd_processor_seos_read_emu_data,            NULL                   },
    {    DATA_CMD_SEOS_WRITE_EMU_DATA,            NULL,                      cmd_processor_seos_write_emu_data,           NULL                   },
    {    DATA_CMD_SEOS_WRITE_EMU_KEYS,            NULL,                      cmd_processor_seos_write_emu_keys,           NULL                   },

    /* ISO14443-4 T=CL emulation */
#if defined(PROJECT_CHAMELEON_ULTRA)
    /* ISO14443-4 T=CL emulation */
    {    DATA_CMD_HF14A_4_APDU_RECV,              NULL,                        cmd_processor_hf14a_4_apdu_recv,             NULL                   },
    {    DATA_CMD_HF14A_4_APDU_SEND,              NULL,                        cmd_processor_hf14a_4_apdu_send,             NULL                   },
    {    DATA_CMD_HF14A_4_SET_ANTI_COLL,          NULL,                        cmd_processor_hf14a_4_set_anti_coll,         NULL                   },
    {    DATA_CMD_HF14A_4_STATIC_RESP,            NULL,                        cmd_processor_hf14a_4_static_resp,           NULL                   },
    {    DATA_CMD_HF14A_4_READER_APDU,            before_hf_reader_run,        cmd_processor_hf14a_4_reader_apdu,           NULL                   },
    {    DATA_CMD_HF14A_4_EMV_SCAN,               before_hf_reader_run,        cmd_processor_hf14a_4_emv_scan,              NULL                   },
    {    6010,                                     NULL,                        cmd_processor_hf14a_4_debug_counters,        NULL                   },
    /* HF14A scan keeping field alive */
    {    DATA_CMD_HF14A_SCAN_KEEP,                before_hf_reader_run,        cmd_processor_hf14a_scan_keep,               NULL                   },
    /* experimental ISO14443-B test: no automatic reset, field handled by request flags */
    {    DATA_CMD_HF14B_RAW_TEST,                 before_reader_run,           cmd_processor_hf14b_raw_test,                NULL                   },
    {    DATA_CMD_HF14B_BITBANG,                  before_reader_run,           cmd_processor_hf14b_bitbang,                 NULL                   },
    {    DATA_CMD_ST25TB_EMU_SET,                 NULL,                        cmd_processor_st25tb_emu_set,                NULL                   },
    {    DATA_CMD_ST25TB_GET_EMU,                 NULL,                        cmd_processor_st25tb_get_emu,                NULL                   },
    {    DATA_CMD_HF14B_UNLOCK_SCAN,              before_reader_run,           cmd_processor_hf14b_unlock_scan,             NULL                   },
    {    DATA_CMD_HF14B_READ_BLOCKS,              before_reader_run,           cmd_processor_hf14b_read_blocks,             NULL                   },
    {    DATA_CMD_HF14B_TEAROFF,                  before_reader_run,           cmd_processor_hf14b_tearoff,                 NULL                   },
    {    DATA_CMD_HF14B_VAULT_SAVE,               NULL,                        cmd_processor_hf14b_vault_save,              NULL                   },
    {    DATA_CMD_HF14B_VAULT_LOAD,               NULL,                        cmd_processor_hf14b_vault_load,              NULL                   },
    {    DATA_CMD_HF14B_VAULT_LIST,               NULL,                        cmd_processor_hf14b_vault_list,              NULL                   },
    {    DATA_CMD_HF14B_VAULT_DELETE,             NULL,                        cmd_processor_hf14b_vault_delete,            NULL                   },
    /* ISO15693 / NFC-V (DA VALIDARE su device): reader transceive needs reader mode, emulation ones do not */
    {    DATA_CMD_HF15_TRANSCEIVE,                before_reader_run,           cmd_processor_hf15_transceive,               NULL                   },
    {    DATA_CMD_HF15_EMU_SET,                   NULL,                        cmd_processor_hf15_emu_set,                  NULL                   },
    {    DATA_CMD_HF15_EMU_GET,                   NULL,                        cmd_processor_hf15_emu_get,                  NULL                   },
    {    DATA_CMD_HF15_EMU_DIAG,                  NULL,                        cmd_processor_hf15_emu_diag,                 NULL                   },
    {    DATA_CMD_HF15_EMU_CAPTURE,               NULL,                        cmd_processor_hf15_emu_capture,              NULL                   },
#endif
};
data_frame_tx_t *cmd_processor_get_device_capabilities(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    size_t count = ARRAYLEN(m_data_cmd_map);
    uint16_t commands[count];
    memset(commands, 0, count * sizeof(uint16_t));

    for (size_t i = 0; i < count; i++) {
        commands[i] = U16HTONS(m_data_cmd_map[i].cmd);
    }

    return data_frame_make(cmd, STATUS_SUCCESS, count * sizeof(uint16_t), (uint8_t *)commands);
}

/**
 * @brief Auto select source to response
 *
 * @param resp data
 */
static void auto_response_data(data_frame_tx_t *resp) {
    // TODO Please select the reply source automatically according to the message source,
    //  and do not reply by checking the validity of the link layer by layer
    if (is_usb_working()) {
        usb_cdc_write(resp->buffer, resp->length);
    } else if (is_nus_working()) {
        nus_data_response(resp->buffer, resp->length);
    } else {
        NRF_LOG_ERROR("No connection valid found at response client.");
    }
}


/**@brief Function to process data frame(cmd)
 */
void on_data_frame_received(uint16_t cmd, uint16_t status, uint16_t length, uint8_t *data) {
    data_frame_tx_t *response = NULL;
    bool is_cmd_support = false;
    for (int i = 0; i < ARRAY_SIZE(m_data_cmd_map); i++) {
        if (m_data_cmd_map[i].cmd == cmd) {
            is_cmd_support = true;
            if (m_data_cmd_map[i].cmd_before != NULL) {
                data_frame_tx_t *before_resp = m_data_cmd_map[i].cmd_before(cmd, status, length, data);
                if (before_resp != NULL) {
                    // some problem found before run cmd.
                    response = before_resp;
                    break;
                }
            }
            if (m_data_cmd_map[i].cmd_processor != NULL) response = m_data_cmd_map[i].cmd_processor(cmd, status, length, data);
            if (m_data_cmd_map[i].cmd_after != NULL) {
                data_frame_tx_t *after_resp = m_data_cmd_map[i].cmd_after(cmd, status, length, data);
                if (after_resp != NULL) {
                    // some problem found after run cmd.
                    response = after_resp;
                    break;
                }
            }
            break;
        }
    }
    if (is_cmd_support) {
        // check and response
        if (response != NULL) {
            auto_response_data(response);
        }
    } else {
        // response cmd unsupported.
        response = data_frame_make(cmd, STATUS_INVALID_CMD, 0, NULL);
        auto_response_data(response);
        NRF_LOG_INFO("Data frame cmd invalid: %d,", cmd);
    }
}
