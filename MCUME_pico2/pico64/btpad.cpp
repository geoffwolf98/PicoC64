/*
 * btpad.cpp - Bluetooth gamepad support for PicoC64 (BTstack on the Pico 2 W CYW43)
 *
 * Classic HID gamepads (e.g. 8BitDo in Android/D-input mode) via hid_host, and
 * BLE "HID over GATT" gamepads (e.g. Amazon Luna) via hids_client. Based on the
 * BTstack examples hid_host_demo.c and hog_host_demo.c (BlueKitchen GmbH).
 *
 * Pairing keys are kept on the SD card (c64/BTPAIR.BIN) instead of the end of
 * flash: the SDK's flash bank is replaced at link time (--wrap) so nothing is
 * ever written to flash, which could belong to the uf2loader.
 *
 * Everything runs on core 0 from radio_poll().
 *
 * Part of PicoC64. Copyright (C) 2026 geoffwolf98 and PicoC64 contributors.
 * This program is free software: you can redistribute it and/or modify it under
 * the terms of the GNU General Public License as published by the Free Software
 * Foundation, either version 3 of the License, or (at your option) any later
 * version. It is distributed WITHOUT ANY WARRANTY; see the file COPYING.
 * Credits for the code PicoC64 builds on: PICOC64.md in the repository root.
 */
#include <stdio.h>
#include <string.h>
#include "pico/stdlib.h"
#include "pico/cyw43_arch.h"
#include "btstack.h"
#include "hal_flash_bank.h"
#include "btstack_tlv.h"
#include "ble/gatt-service/hids_client.h"
#include "btpad.h"
#include "radio.h"
extern "C" {
#include "ff.h"
}
#include "picoc64.h"   // generated from picoc64.gatt

/* ================================================================ SD-backed flash bank */

#define BANK_SIZE 4096
static uint8_t banks[2][BANK_SIZE];
static bool banks_loaded = false;
static const char *PAIRFILE = "c64/BTPAIR.BIN";

static void banks_load(void) {
    memset(banks, 0xFF, sizeof(banks));
    FIL f; UINT n;
    if (f_open(&f, PAIRFILE, FA_READ) == FR_OK) { f_read(&f, banks, sizeof(banks), &n); f_close(&f); }
    banks_loaded = true;
}
static bool banks_dirty = false;
static void banks_save_now(void) {
    FIL f; UINT n;
    banks_dirty = false;
    if (f_open(&f, PAIRFILE, FA_CREATE_ALWAYS | FA_WRITE) == FR_OK) { f_write(&f, banks, sizeof(banks), &n); f_close(&f); }
}
// BTstack writes its key store in many small pieces: collect them and write the
// file once things go quiet (btpad_service), so pairing is never held up by the SD card
static void banks_save(void) { banks_dirty = true; }
static uint32_t fb_get_size(void *) { return BANK_SIZE; }
static uint32_t fb_get_alignment(void *) { return 4; }
static void fb_erase(void *, int bank) { memset(banks[bank & 1], 0xFF, BANK_SIZE); banks_save(); }
static void fb_read(void *, int bank, uint32_t off, uint8_t *buf, uint32_t size) {
    if (off + size > BANK_SIZE) return;
    memcpy(buf, &banks[bank & 1][off], size);
}
static void fb_write(void *, int bank, uint32_t off, const uint8_t *data, uint32_t size) {
    if (off + size > BANK_SIZE) return;
    for (uint32_t i = 0; i < size; i++) banks[bank & 1][off + i] &= data[i];   // flash semantics
    banks_save();
}
static const hal_flash_bank_t sd_flash_bank = { fb_get_size, fb_get_alignment, fb_erase, fb_read, fb_write };

// replaces pico_flash_bank_instance() inside the SDK (linked with -Wl,--wrap=pico_flash_bank_instance)
extern "C" const hal_flash_bank_t *__wrap_pico_flash_bank_instance(void) {
    if (!banks_loaded) banks_load();
    return &sd_flash_bank;
}

/* ================================================================ state */

#define TLV_TAG_PAD (((uint32_t)'C' << 24) | ((uint32_t)'6' << 16) | ((uint32_t)'4' << 8) | 'P')

typedef struct {
    uint8_t type;            // 0 none, 1 classic, 2 BLE
    bd_addr_t addr;
    uint8_t addr_type;
    char name[24];
} saved_pad_t;

static saved_pad_t pad;
static int state = BTP_OFF;
static char status_text[40] = "Off";
static uint8_t hid_desc_storage[600];
static uint8_t hids_desc_storage[1024];
static uint16_t hid_cid = 0, hids_cid = 0;
static hci_con_handle_t le_handle = HCI_CON_HANDLE_INVALID;
static bool descriptor_ok = false;
static btstack_packet_callback_registration_t hci_cb, sm_cb;
static btstack_timer_source_t scan_timer;
static volatile int pad_bits = 0;      // BTP_UP/DOWN/LEFT/RIGHT/FIRE/... bitmask
static char last_buttons[40] = "";
static bool started = false;

int btpad_state(void) { return state; }
bool btpad_started(void) { return started; }
const char *btpad_status(void) { return status_text; }
int btpad_bits(void) { return pad_bits; }
const char *btpad_last_buttons(void) { return last_buttons; }
const char *btpad_axes(void);

#ifdef BTDIAG
// Diagnostic builds only (-DBTDIAG): every event is passed to a logger the Bluetooth screen
// sets, which draws it straight away, so after a hang the screen shows the last one handled.
void (*btpad_log)(const char *) = nullptr;
#define BTLOG(...) do { if (btpad_log) { char _l[48]; snprintf(_l, sizeof(_l), __VA_ARGS__); btpad_log(_l); } } while (0)
static void btlog_event(const char *who, uint8_t packet_type, uint8_t *packet, uint16_t size) {
    if (!btpad_log || packet_type != HCI_EVENT_PACKET) { if (btpad_log) BTLOG("%s type %02X len %u", who, packet_type, size); return; }
    uint8_t ev = packet[0];
    if (ev == 0x6E || ev == 0x13 || ev == 0x0E || ev == 0x0F) return;   // frequent and harmless: skip
    if (ev == 0x3E || ev == 0xEF || ev == 0xE8 || ev == 0xD8 || ev == 0xEE) BTLOG("%s ev %02X sub %02X len %u", who, ev, size > 2 ? packet[2] : 0, size);
    else BTLOG("%s ev %02X len %u", who, ev, size);
}
#else
#define BTLOG(...) do {} while (0)
#define btlog_event(...) do {} while (0)
#endif

static uint32_t state_since = 0;
static void set_status(int st, const char *txt) {
    BTLOG("status: %.36s", txt);
    if (st != state) state_since = to_ms_since_boot(get_absolute_time());
    state = st;
    snprintf(status_text, sizeof(status_text), "%s", txt);
}

static const btstack_tlv_t *tlv_impl;
static void *tlv_ctx;

static void pad_store(void) {
    btstack_tlv_get_instance(&tlv_impl, &tlv_ctx);
    if (tlv_impl) tlv_impl->store_tag(tlv_ctx, TLV_TAG_PAD, (const uint8_t *)&pad, sizeof(pad));
}
static bool pad_load(void) {
    btstack_tlv_get_instance(&tlv_impl, &tlv_ctx);
    if (!tlv_impl) return false;
    return tlv_impl->get_tag(tlv_ctx, TLV_TAG_PAD, (uint8_t *)&pad, sizeof(pad)) == (int)sizeof(pad) && pad.type;
}

/* ================================================================ report parsing */

static char axes_text[40] = "";
static char raw_text[48] = "";
const char *btpad_raw(void) { return raw_text; }
static void parse_report(const uint8_t *desc, uint16_t desc_len, const uint8_t *report, uint16_t len) {
    long ax = -1, ay = -1, ah = -1, rmin = 0, rmax = 0;
    btstack_hid_parser_t parser;
    btstack_hid_parser_init(&parser, desc, desc_len, HID_REPORT_TYPE_INPUT, report, len);
    int bits = 0;
    char btn[40]; int bl = 0; btn[0] = 0;
    while (btstack_hid_parser_has_more(&parser)) {
        uint16_t page, usage; int32_t value;
        btstack_hid_parser_get_field(&parser, &page, &usage, &value);
        int size = parser.descriptor_usage_item.size;
        int32_t lmin = parser.descriptor_usage_item.global_logical_minimum;
        int32_t lmax = parser.usage_iterator.global_logical_maximum;   // globals of the current main item
        if (page == 0x01) {
            if ((usage == 0x30 || usage == 0x31) && size > 1 && size <= 16) {   // X / Y stick
                // use the declared range (some pads send e.g. 0..255 in a 16-bit field)
                if (lmax <= lmin || (size < 31 && lmax > (int32_t)((1u << size) - 1))) lmax = (lmin < 0) ? (1 << (size - 1)) - 1 : (1 << size) - 1;  // max too big for signed item
                int32_t centre = (lmin + lmax) / 2;
                int32_t thr = (lmax - lmin) / 4;
                if (usage == 0x30) { ax = value; if (value < centre - thr) bits |= BTP_LEFT; if (value > centre + thr) bits |= BTP_RIGHT; }
                else               { ay = value; if (value < centre - thr) bits |= BTP_UP;   if (value > centre + thr) bits |= BTP_DOWN; }
                if (usage == 0x30) { rmin = lmin; rmax = lmax; }
            } else if (usage == 0x39) {                                          // hat switch
                int h = value - lmin;
                ah = value;
                static const int hat[8] = { BTP_UP, BTP_UP | BTP_RIGHT, BTP_RIGHT, BTP_DOWN | BTP_RIGHT,
                                            BTP_DOWN, BTP_DOWN | BTP_LEFT, BTP_LEFT, BTP_UP | BTP_LEFT };
                if (h >= 0 && h < 8) bits |= hat[h];
            } else if (usage >= 0x90 && usage <= 0x93 && value) {                // D-pad as buttons
                bits |= (usage == 0x90) ? BTP_UP : (usage == 0x91) ? BTP_DOWN : (usage == 0x92) ? BTP_RIGHT : BTP_LEFT;
            }
        } else if (page == 0x09 && value) {                                      // buttons
            if (bl < 34) bl += snprintf(btn + bl, sizeof(btn) - bl, "%d ", usage);
            switch (usage) {
                case 1:          bits |= BTP_FIRE; break;      // A
                case 2:          bits |= BTP_FIRE2; break;     // B (fire too, unless a .cjm maps it)
                case 4: case 5:  bits |= BTP_SPACE; break;     // X / Y (8BitDo D-input numbering)
                case 3:          bits |= BTP_SPACE; break;
                case 11:         bits |= BTP_RUNSTOP; break;   // Select
                case 12:         bits |= BTP_F1; break;        // Start
                default: break;
            }
        } else if (page == 0x0C && value) {                                      // consumer page (some BLE pads)
            if (usage == 0x223) bits |= BTP_RUNSTOP;   // AC Home
        }
    }
    if (bl) snprintf(last_buttons, sizeof(last_buttons), "%s", btn);
    if (ax >= 0 || ay >= 0 || ah >= 0)
        snprintf(axes_text, sizeof(axes_text), "X%ld Y%ld H%ld (%ld..%ld)", ax, ay, ah, rmin, rmax);
    pad_bits = bits;
}

/* ================================================================ BLE (HID over GATT) */

/* The Amazon Luna returns its report map from the start again when it is read past
 * byte 256, so the stored map is the real one followed by copies of itself (filling the
 * buffer). Parsing the copies puts the sticks and buttons on the wrong bits. Cut the map
 * where it starts repeating. */
static uint16_t desc_effective_len(const uint8_t *d, uint16_t len) {
    if (len < 32) return len;
    for (uint16_t k = 16; k + 8 <= len; k++)
        if (memcmp(d, d + k, 8) == 0) return k;
    return len;
}

static int hids_retries = 0;
static btstack_timer_source_t retry_timer;
static void hids_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size);
static void hids_retry(btstack_timer_source_t *) {
    if (le_handle == HCI_CON_HANDLE_INVALID || hids_cid) return;
    hids_client_connect(le_handle, hids_event, HID_PROTOCOL_MODE_REPORT, &hids_cid);
}
static void hids_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size) {
    btlog_event("HIDS", packet_type, packet, size);
    if (hci_event_packet_get_type(packet) != HCI_EVENT_GATTSERVICE_META) return;
    switch (hci_event_gattservice_meta_get_subevent_code(packet)) {
    case GATTSERVICE_SUBEVENT_HID_SERVICE_CONNECTED:
        if (gattservice_subevent_hid_service_connected_get_status(packet) == ERROR_CODE_SUCCESS) {
            pad.type = 2; pad_store();
            set_status(BTP_CONNECTED, "Connected (BLE)");
        } else {
            uint8_t st = gattservice_subevent_hid_service_connected_get_status(packet);
            hids_cid = 0;
            char t[40];
            if (hids_retries < 2 && le_handle != HCI_CON_HANDLE_INVALID) {   // discovery can collide with the pad's own; retry
                hids_retries++;
                snprintf(t, sizeof(t), "HID read error %02X, retry %d", st, hids_retries);
                set_status(BTP_CONNECTING, t);
                btstack_run_loop_set_timer(&retry_timer, 1500);
                btstack_run_loop_set_timer_handler(&retry_timer, hids_retry);
                btstack_run_loop_add_timer(&retry_timer);
            } else {
                snprintf(t, sizeof(t), "BLE HID service failed (%02X)", st);
                set_status(BTP_IDLE, t);
                gap_disconnect(le_handle);
            }
        }
        break;
    case GATTSERVICE_SUBEVENT_HID_SERVICE_DISCONNECTED:
        hids_cid = 0; pad_bits = 0;
        break;
    case GATTSERVICE_SUBEVENT_HID_REPORT: {
        uint8_t idx = gattservice_subevent_hid_report_get_service_index(packet);
        const uint8_t *d = hids_client_descriptor_storage_get_descriptor_data(hids_cid, idx);
        uint16_t dl = desc_effective_len(d, hids_client_descriptor_storage_get_descriptor_len(hids_cid, idx));
        const uint8_t *r = gattservice_subevent_hid_report_get_report(packet);
        uint16_t rl = gattservice_subevent_hid_report_get_report_len(packet);
        {   // raw bytes of the last report, shown on the Bluetooth screen
            int k = snprintf(raw_text, sizeof(raw_text), "s%d %d:", idx, rl);
            for (int i = 0; i < rl && k < (int)sizeof(raw_text) - 3; i++) k += snprintf(raw_text + k, sizeof(raw_text) - k, "%02X", r[i]);
        }
        parse_report(d, dl, r, rl);
        break;
    }
    default: break;
    }
}

static void sm_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size) {
    btlog_event("SM", packet_type, packet, size);
    if (packet_type != HCI_EVENT_PACKET) return;
    bool go = false;
    switch (hci_event_packet_get_type(packet)) {
    case SM_EVENT_JUST_WORKS_REQUEST: sm_just_works_confirm(sm_event_just_works_request_get_handle(packet)); break;
    case SM_EVENT_NUMERIC_COMPARISON_REQUEST: sm_numeric_comparison_confirm(sm_event_numeric_comparison_request_get_handle(packet)); break;
    case SM_EVENT_PAIRING_STARTED: set_status(BTP_CONNECTING, "Pairing (BLE) started..."); break;
    case SM_EVENT_PAIRING_COMPLETE:
        if (sm_event_pairing_complete_get_status(packet) == ERROR_CODE_SUCCESS) go = true;
        else {
            char t[40];
            snprintf(t, sizeof(t), "BLE pairing failed (%02X/%02X)", sm_event_pairing_complete_get_status(packet),
                     sm_event_pairing_complete_get_reason(packet));
            set_status(BTP_IDLE, t);
            gap_disconnect(le_handle);
        }
        break;
    case SM_EVENT_REENCRYPTION_COMPLETE: go = true; break;
    default: break;
    }
    if (go && le_handle != HCI_CON_HANDLE_INVALID && !hids_cid) {
        set_status(BTP_CONNECTING, "Reading pad (BLE)...");
        hids_client_connect(le_handle, hids_event, HID_PROTOCOL_MODE_REPORT, &hids_cid);
    }
}

/* ================================================================ scanning / connecting */

static void scan_stop(void) {
    gap_inquiry_stop();
    gap_stop_scan();
    btstack_run_loop_remove_timer(&scan_timer);
}

static void scan_timeout(btstack_timer_source_t *) {
    BTLOG("scan timeout");
    scan_stop();
    if (state == BTP_SCANNING) set_status(BTP_IDLE, "No pad found");
}

static void connect_saved(void) {
    if (pad.type == 1) {
        set_status(BTP_CONNECTING, "Reconnecting...");
        if (hid_host_connect(pad.addr, HID_PROTOCOL_MODE_REPORT_WITH_FALLBACK_TO_BOOT, &hid_cid) != ERROR_CODE_SUCCESS)
            set_status(BTP_IDLE, "Waiting for pad");
    } else if (pad.type == 2) {
        set_status(BTP_CONNECTING, "Reconnecting (BLE)...");
        gap_connect(pad.addr, (bd_addr_type_t)pad.addr_type);
    }
}

static void hci_event(uint8_t packet_type, uint16_t channel, uint8_t *packet, uint16_t size) {
    btlog_event("HCI", packet_type, packet, size);
    if (packet_type != HCI_EVENT_PACKET) return;
    bd_addr_t a;
    switch (hci_event_packet_get_type(packet)) {
    case BTSTACK_EVENT_STATE:
        if (btstack_event_state_get_state(packet) != HCI_STATE_WORKING) break;
        if (pad_load()) connect_saved();
        else set_status(BTP_IDLE, "On - no pad paired");
        break;

    case GAP_EVENT_INQUIRY_RESULT: {   // classic scan
        if (state != BTP_SCANNING) break;
        uint32_t cod = gap_event_inquiry_result_get_class_of_device(packet);
        if (((cod >> 8) & 0x1F) != 0x05) break;          // major class: peripheral
        gap_event_inquiry_result_get_bd_addr(packet, a);
        scan_stop();
        memset(&pad, 0, sizeof(pad));
        pad.type = 1; memcpy(pad.addr, a, 6);
        if (gap_event_inquiry_result_get_name_available(packet)) {
            int n = gap_event_inquiry_result_get_name_len(packet); if (n > 23) n = 23;
            memcpy(pad.name, gap_event_inquiry_result_get_name(packet), n);
        }
        set_status(BTP_CONNECTING, "Connecting...");
        hid_host_connect(pad.addr, HID_PROTOCOL_MODE_REPORT_WITH_FALLBACK_TO_BOOT, &hid_cid);
        break;
    }
    case GAP_EVENT_ADVERTISING_REPORT: {   // BLE scan
        if (state != BTP_SCANNING) break;
        const uint8_t *ad = gap_event_advertising_report_get_data(packet);
        uint8_t ad_len = gap_event_advertising_report_get_data_length(packet);
        if (!ad_data_contains_uuid16(ad_len, ad, ORG_BLUETOOTH_SERVICE_HUMAN_INTERFACE_DEVICE)) break;
        scan_stop();
        memset(&pad, 0, sizeof(pad));
        pad.type = 2;
        gap_event_advertising_report_get_address(packet, pad.addr);
        pad.addr_type = gap_event_advertising_report_get_address_type(packet);
        gap_delete_bonding((bd_addr_type_t)pad.addr_type, pad.addr);   // pad in pairing mode has dropped any old keys
        set_status(BTP_CONNECTING, "Connecting (BLE)...");
        gap_connect(pad.addr, (bd_addr_type_t)pad.addr_type);
        break;
    }
    case HCI_EVENT_META_GAP:
        if (hci_event_gap_meta_get_subevent_code(packet) != GAP_SUBEVENT_LE_CONNECTION_COMPLETE) break;
        if (gap_subevent_le_connection_complete_get_status(packet) != ERROR_CODE_SUCCESS) {
            // a reconnect cancelled by P (btpad_pair) ends here too: the search goes on
            if (state != BTP_SCANNING) set_status(BTP_IDLE, "BLE connect failed");
            break;
        }
        le_handle = gap_subevent_le_connection_complete_get_connection_handle(packet);
        hids_retries = 0;
        set_status(BTP_CONNECTING, "Pairing (BLE)...");
        sm_request_pairing(le_handle);
        break;

    case HCI_EVENT_ENCRYPTION_CHANGE:
        if (hci_event_encryption_change_get_connection_handle(packet) == le_handle && le_handle != HCI_CON_HANDLE_INVALID &&
            hci_event_encryption_change_get_status(packet) == ERROR_CODE_SUCCESS &&
            hci_event_encryption_change_get_encryption_enabled(packet) && state == BTP_CONNECTING && !hids_cid) {
            set_status(BTP_CONNECTING, "Reading pad (BLE)...");
            hids_client_connect(le_handle, hids_event, HID_PROTOCOL_MODE_REPORT, &hids_cid);
        }
        break;

    case HCI_EVENT_DISCONNECTION_COMPLETE:
        if (hci_event_disconnection_complete_get_connection_handle(packet) == le_handle) {
            le_handle = HCI_CON_HANDLE_INVALID; hids_cid = 0; pad_bits = 0;
            if (state == BTP_CONNECTED) set_status(BTP_IDLE, "Pad disconnected");
            else if (state == BTP_CONNECTING) {
                char t[40];
                snprintf(t, sizeof(t), "Disconnected (reason %02X)", hci_event_disconnection_complete_get_reason(packet));
                set_status(BTP_IDLE, t);
            }
        }
        break;

    case HCI_EVENT_PIN_CODE_REQUEST:
        hci_event_pin_code_request_get_bd_addr(packet, a);
        gap_pin_code_response(a, "0000");
        break;

    case HCI_EVENT_HID_META:
        switch (hci_event_hid_meta_get_subevent_code(packet)) {
        case HID_SUBEVENT_INCOMING_CONNECTION:   // a paired pad reconnecting by itself
            hid_host_accept_connection(hid_subevent_incoming_connection_get_hid_cid(packet), HID_PROTOCOL_MODE_REPORT_WITH_FALLBACK_TO_BOOT);
            break;
        case HID_SUBEVENT_CONNECTION_OPENED:
            if (hid_subevent_connection_opened_get_status(packet) != ERROR_CODE_SUCCESS) {
                hid_cid = 0;
                if (state != BTP_SCANNING) set_status(BTP_IDLE, pad.type ? "Pad not reachable" : "Connect failed");
                break;
            }
            hid_cid = hid_subevent_connection_opened_get_hid_cid(packet);
            descriptor_ok = false;
            hid_subevent_connection_opened_get_bd_addr(packet, a);
            if (pad.type != 1 || memcmp(pad.addr, a, 6)) { memset(&pad, 0, sizeof(pad)); pad.type = 1; memcpy(pad.addr, a, 6); }
            pad_store();
            set_status(BTP_CONNECTED, "Connected");
            break;
        case HID_SUBEVENT_DESCRIPTOR_AVAILABLE:
            descriptor_ok = hid_subevent_descriptor_available_get_status(packet) == ERROR_CODE_SUCCESS;
            break;
        case HID_SUBEVENT_REPORT: {
            const uint8_t *r = hid_subevent_report_get_report(packet);
            uint16_t len = hid_subevent_report_get_report_len(packet);
            if (!descriptor_ok || len < 2 || r[0] != 0xA1) break;
            parse_report(hid_descriptor_storage_get_descriptor_data(hid_cid),
                         hid_descriptor_storage_get_descriptor_len(hid_cid), r + 1, len - 1);
            break;
        }
        case HID_SUBEVENT_CONNECTION_CLOSED:
            hid_cid = 0; pad_bits = 0;
            if (state == BTP_CONNECTED) set_status(BTP_IDLE, "Pad disconnected");
            break;
        default: break;
        }
        break;
    default: break;
    }
}

/* ================================================================ public */

bool btpad_start(void) {
    if (started) {
        if (state == BTP_OFF) { hci_power_control(HCI_POWER_ON); set_status(BTP_STARTING, "Starting..."); }
        return true;
    }
    if (!radio_init()) { set_status(BTP_OFF, "Radio did not start"); return false; }
    started = true;

    l2cap_init();
    sm_init();
    sm_set_io_capabilities(IO_CAPABILITY_NO_INPUT_NO_OUTPUT);
    sm_set_authentication_requirements(SM_AUTHREQ_SECURE_CONNECTION | SM_AUTHREQ_BONDING);
    gatt_client_init();
    att_server_init(profile_data, NULL, NULL);
    hids_client_init(hids_desc_storage, sizeof(hids_desc_storage));
    hid_host_init(hid_desc_storage, sizeof(hid_desc_storage));
    hid_host_register_packet_handler(hci_event);

    gap_set_local_name("PicoC64");
    gap_set_class_of_device(0x2C0110);      // computer, handheld
    gap_ssp_set_io_capability(SSP_IO_CAPABILITY_NO_INPUT_NO_OUTPUT);
    gap_ssp_set_auto_accept(1);
    gap_set_default_link_policy_settings(LM_LINK_POLICY_ENABLE_SNIFF_MODE | LM_LINK_POLICY_ENABLE_ROLE_SWITCH);
    hci_set_master_slave_policy(HCI_ROLE_MASTER);
    gap_connectable_control(1);              // lets a paired pad reconnect by itself
    // BLE (re)connect scanning at ~7% duty (11.25 ms every 160 ms) instead of 50%: a pad that is
    // switched off no longer keeps the radio busy; reconnect still takes well under a second.
    // Connection interval 7.5-15 ms for responsive pads.
    gap_set_connection_parameters(0x0100, 0x0012, 6, 12, 0, 72, 0x10, 0x30);

    hci_cb.callback = hci_event;
    hci_add_event_handler(&hci_cb);
    sm_cb.callback = sm_event;
    sm_add_event_handler(&sm_cb);

    set_status(BTP_STARTING, "Starting...");
    hci_power_control(HCI_POWER_ON);
    return true;
}

/* The search starts 0.5 s after P: with the pad switched off, a reconnect attempt is still
 * pending (BLE: an LE create connection, classic: a page), and starting the inquiry and BLE
 * scan on top of it stopped the controller answering, which hung PicoCalc. btpad_pair cancels
 * the attempt first and gives the controller time to finish that. */
static btstack_timer_source_t pair_timer;
static void pair_start(btstack_timer_source_t *) {
    if (state == BTP_OFF) return;
    set_status(BTP_SCANNING, "Searching (put pad in pairing mode)");
    BTLOG("pair: inquiry start");
    gap_inquiry_start(12);                     // ~15 s classic inquiry
    BTLOG("pair: BLE scan start");
    gap_set_scan_parameters(0, 48, 48);
    gap_start_scan();                          // BLE scan in parallel
    BTLOG("pair: started");
    btstack_run_loop_set_timer(&scan_timer, 16000);
    btstack_run_loop_set_timer_handler(&scan_timer, scan_timeout);
    btstack_run_loop_add_timer(&scan_timer);
}

void btpad_pair(void) {
    if (state == BTP_OFF || state == BTP_STARTING) return;
    BTLOG("pair: cancel pending connections");
    btstack_run_loop_remove_timer(&scan_timer);
    btstack_run_loop_remove_timer(&pair_timer);
    scan_stop();                                   // an earlier search, if any
    gap_connect_cancel();                          // BLE reconnect still in progress
    if (hid_cid) hid_host_disconnect(hid_cid);     // classic: connected or still paging
    if (le_handle != HCI_CON_HANDLE_INVALID) gap_disconnect(le_handle);
    memset(&pad, 0, sizeof(pad));
    set_status(BTP_SCANNING, "Searching...");
    btstack_run_loop_set_timer(&pair_timer, 500);
    btstack_run_loop_set_timer_handler(&pair_timer, pair_start);
    btstack_run_loop_add_timer(&pair_timer);
}

void btpad_forget(void) {
    if (hid_cid) hid_host_disconnect(hid_cid);
    if (le_handle != HCI_CON_HANDLE_INVALID) gap_disconnect(le_handle);
    if (pad.type == 1) gap_drop_link_key_for_bd_addr(pad.addr);
    if (pad.type == 2) gap_delete_bonding((bd_addr_type_t)pad.addr_type, pad.addr);
    memset(&pad, 0, sizeof(pad));
    btstack_tlv_get_instance(&tlv_impl, &tlv_ctx);
    if (tlv_impl) tlv_impl->delete_tag(tlv_ctx, TLV_TAG_PAD);
    pad_bits = 0;
    if (state != BTP_OFF) set_status(BTP_IDLE, "Pad forgotten");
}

void btpad_stop(void) {
    if (!started || state == BTP_OFF) return;
    btpad_flush();
    scan_stop();
    hci_power_control(HCI_POWER_OFF);
    pad_bits = 0;
    set_status(BTP_OFF, "Off");
}

/* called from radio_poll(): flush pairing data to SD, give up on a stuck connection */
void btpad_service(void) {
    uint32_t now = to_ms_since_boot(get_absolute_time());
    static uint32_t last_write = 0;
    if (banks_dirty) {
        if (!last_write) last_write = now;
        if (now - last_write > 1500) { banks_save_now(); last_write = 0; }
    }
    if (state == BTP_CONNECTING && now - state_since > 25000) {
        if (le_handle != HCI_CON_HANDLE_INVALID) gap_disconnect(le_handle);
        if (hid_cid) hid_host_disconnect(hid_cid);
        set_status(BTP_IDLE, "Timed out - try P again");
    }
}
void btpad_flush(void) { if (banks_dirty) banks_save_now(); }
const char *btpad_axes(void) { return axes_text; }
