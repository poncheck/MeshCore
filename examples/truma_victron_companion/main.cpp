#include <Arduino.h>   // needed for PlatformIO
#include <Mesh.h>

#if defined(NRF52_PLATFORM)
  #include <InternalFileSystem.h>
#elif defined(RP2040_PLATFORM)
  #include <LittleFS.h>
#elif defined(ESP32)
  #include <SPIFFS.h>
#endif

#include <helpers/ArduinoHelpers.h>
#include <helpers/StaticPoolPacketManager.h>
#include <helpers/SimpleMeshTables.h>
#include <helpers/IdentityStore.h>
#include <RTClib.h>
#include <target.h>

/* ---------------------------------- CONFIGURATION ------------------------------------- */

#define FIRMWARE_VER_TEXT   "v2 (build: 4 Feb 2025)"

#ifndef LORA_FREQ
  #define LORA_FREQ   915.0
#endif
#ifndef LORA_BW
  #define LORA_BW     250
#endif
#ifndef LORA_SF
  #define LORA_SF     10
#endif
#ifndef LORA_CR
  #define LORA_CR      5
#endif
#ifndef LORA_TX_POWER
  #define LORA_TX_POWER  20
#endif

#ifndef MAX_CONTACTS
  #define MAX_CONTACTS         100
#endif

#include <helpers/BaseChatMesh.h>
#include "trumaframereader.hpp"
#include "trumalin.hpp"
#include "trumalivestatus.hpp"
#include "trumaauth.hpp"
#include "trumapairing.hpp"
#include "VictronScanner.h"
#include "trumavictronalert.hpp"

#define SEND_TIMEOUT_BASE_MILLIS          500
#define FLOOD_SEND_TIMEOUT_FACTOR         16.0f
#define DIRECT_SEND_PERHOP_FACTOR         6.0f
#define DIRECT_SEND_PERHOP_EXTRA_MILLIS   250

#define  PUBLIC_GROUP_PSK  "izOH6cXN6mrJ5e26oRXNcg=="

/* --------------------------- Truma LIN (read-only) --------------------------- */
// SAFETY: read-only -- same guarantee as firmware/lin_readonly_log, confirmed
// live against a real CP Plus. This NEVER writes to GPIO4 (transceiver RX
// pin), only listens on GPIO34. Handshake/write logic (trumahandshake,
// trumalinwriter, trumaanswerwindow) is deliberately NOT included yet --
// see README's "writes are deliberately deferred" rule. Reachable via the
// `truma status`/`truma raw` CLI commands below, sent from the MeshCore
// phone app's private encrypted CLI to THIS device treated as a normal
// contact (not a repeater admin session) -- so the app's built-in
// auto-flood/path-repair on a broken route applies, same as any text
// message to a contact. This matters because this node moves (camper).
#define TRUMA_LIN_RX_PIN 34  // transceiver TX -> us (data IN, input-only pin)
#define TRUMA_LIN_TX_PIN 4   // us -> transceiver RX -- UNUSED in this
                              // read-only build; HardwareSerial::begin()
                              // requires a TX pin argument regardless, but
                              // .write() is never called on this instance.
#define TRUMA_LIN_BAUD 9600

static HardwareSerial TrumaLinSerial(2);
static trumaframe::FrameReader truma_frame_reader;

static uint32_t truma_frames_seen = 0;
static uint32_t truma_checksum_errors = 0;
static uint32_t truma_parity_errors = 0;

static bool truma_have_status = false;
static trumalivestatus::CommandStatus truma_last_command_status;
static trumalivestatus::Status1 truma_last_status1;
static trumalivestatus::Status2 truma_last_status2;
// Raw PID 0x22 byte[1]. Shown as hex instead of inetbox.py's mapping: on
// this CP Plus 0xD0 (inetbox: "error") correlates with heating requested and
// 0x50 (inetbox: "boiler on") with heating off -- 132/141 vs 37/39 samples
// in logs/2026-12_lin_phase2_recovered.txt, confirmed live 2026-12-28.
static uint8_t truma_last_display_raw = 0;
static uint32_t truma_last_update_millis = 0;

static void truma_lin_begin() {
  // NOTE: begin() requires a TX pin argument even though .write() is never
  // called on this instance -- the ESP32 UART peripheral needs both pins
  // configured to initialize at all.
  TrumaLinSerial.begin(TRUMA_LIN_BAUD, SERIAL_8N1, TRUMA_LIN_RX_PIN, TRUMA_LIN_TX_PIN);
  Serial.printf("Truma LIN listening: RX=GPIO%d TX=GPIO%d(unused) @ %d baud\n",
                TRUMA_LIN_RX_PIN, TRUMA_LIN_TX_PIN, TRUMA_LIN_BAUD);
}

static void truma_lin_poll() {
  while (TrumaLinSerial.available()) {
    uint8_t b = (uint8_t)TrumaLinSerial.read();
    trumaframe::LinFrame frame;
    trumaframe::FeedResult result = truma_frame_reader.feed_byte(b, &frame);

    switch (result) {
      case trumaframe::FeedResult::FrameReady:
        truma_frames_seen++;
        if (frame.pid == 0x20) {
          trumalivestatus::parse_command_status(frame.data, &truma_last_command_status);
          truma_have_status = true;
          truma_last_update_millis = millis();
        } else if (frame.pid == 0x21) {
          trumalivestatus::parse_status_1(frame.data, &truma_last_status1);
          truma_have_status = true;
          truma_last_update_millis = millis();
        } else if (frame.pid == 0x22) {
          trumalivestatus::parse_status_2(frame.data, &truma_last_status2);
          truma_last_display_raw = frame.data[1];
          truma_have_status = true;
          truma_last_update_millis = millis();
        }
        break;
      case trumaframe::FeedResult::ChecksumError:
        truma_checksum_errors++;
        break;
      case trumaframe::FeedResult::ParityError:
        truma_parity_errors++;
        break;
      default:
        break;
    }
  }
}

// --- Victron BLE (read-only, "Instant Readout") -------------------------
// SmartShunt + SmartSolar MAC/key configured at build time (never
// transmitted anywhere, BLE passive scan only). VictronScanner::loop()
// itself runs every main loop() iteration (cheap: just a staleness
// check), but we only format/evaluate-for-alerts the latest reading
// every TRUMA_VICTRON_POLL_INTERVAL_MS, and only actually SEND a message
// when either a user asks (`victron status`) or the low-voltage latch
// fires.
#ifndef VICTRON_SHUNT_MAC_HEX
  #define VICTRON_SHUNT_MAC_HEX ""
#endif
#ifndef VICTRON_SHUNT_KEY_HEX
  #define VICTRON_SHUNT_KEY_HEX ""
#endif
#ifndef VICTRON_SOLAR_MAC_HEX
  #define VICTRON_SOLAR_MAC_HEX ""
#endif
#ifndef VICTRON_SOLAR_KEY_HEX
  #define VICTRON_SOLAR_KEY_HEX ""
#endif

constexpr uint32_t TRUMA_VICTRON_POLL_INTERVAL_MS = 10UL * 60UL * 1000UL; // 10 minutes, per explicit request

// Periodic unprompted report: every N minutes the current `victron status`
// line is sent as a direct message to the admin + every ACL user (same
// delivery path as the low-voltage alert -- private DMs, never the Public
// channel). Skipped when neither device has fresh data, so a T3 out of BLE
// range doesn't spam "no data". 0 disables. Override in platformio.local.ini.
#ifndef TRUMA_VICTRON_REPORT_INTERVAL_MIN
  #define TRUMA_VICTRON_REPORT_INTERVAL_MIN 60
#endif
static uint32_t truma_victron_last_report_millis = 0;

// Periodic flood advert interval (hours); 0 disables. Boot advert is
// separate (ENABLE_ADVERT_ON_BOOT).
#ifndef TRUMA_ADVERT_INTERVAL_HOURS
  #define TRUMA_ADVERT_INTERVAL_HOURS 12
#endif
static bool truma_victron_first_report_done = false;

static bool truma_victron_configured = false;
// Battery alerts (sampled every TRUMA_VICTRON_POLL_INTERVAL_MS):
//  - SoC from the SmartShunt is the primary signal (< 30 % for 2 polls,
//    clears at 40 %);
//  - voltage is a backup (< 11.8 V for 3 polls = 30 min, clears at 12.4 V),
//    used for the SmartSolar always and for the SmartShunt when it reports
//    no SoC. A single low sample is NOT an alert: on 2026-12-28 the Combi's
//    start pulled the bus from 12.1 V to 11.5 V in 30 s at 85 % SoC.
static trumavictronalert::LowVoltageLatch truma_shunt_soc_latch(
    trumavictronalert::DEFAULT_LOW_SOC_PERCENT, trumavictronalert::DEFAULT_CLEAR_SOC_PERCENT,
    trumavictronalert::DEFAULT_SOC_CONSECUTIVE);
static trumavictronalert::LowVoltageLatch truma_shunt_voltage_latch(
    trumavictronalert::DEFAULT_SUSTAINED_LOW_VOLTAGE, trumavictronalert::DEFAULT_CLEAR_VOLTAGE_THRESHOLD,
    trumavictronalert::DEFAULT_VOLTAGE_CONSECUTIVE);
static trumavictronalert::LowVoltageLatch truma_solar_voltage_latch(
    trumavictronalert::DEFAULT_SUSTAINED_LOW_VOLTAGE, trumavictronalert::DEFAULT_CLEAR_VOLTAGE_THRESHOLD,
    trumavictronalert::DEFAULT_VOLTAGE_CONSECUTIVE);
static uint32_t truma_victron_last_poll_millis = 0;

static void truma_victron_begin() {
  const char *shunt_mac_hex = VICTRON_SHUNT_MAC_HEX;
  const char *shunt_key_hex = VICTRON_SHUNT_KEY_HEX;
  const char *solar_mac_hex = VICTRON_SOLAR_MAC_HEX;
  const char *solar_key_hex = VICTRON_SOLAR_KEY_HEX;

  if (strlen(shunt_mac_hex) != 12 || strlen(shunt_key_hex) != 32 ||
      strlen(solar_mac_hex) != 12 || strlen(solar_key_hex) != 32) {
    Serial.println("Victron: MAC/key build flags not set (or wrong length) -- BLE scanning DISABLED.");
    return;
  }

  uint8_t shunt_mac[6], shunt_key[16], solar_mac[6], solar_key[16];
  bool ok = mesh::Utils::fromHex(shunt_mac, 6, shunt_mac_hex)
         && mesh::Utils::fromHex(shunt_key, 16, shunt_key_hex)
         && mesh::Utils::fromHex(solar_mac, 6, solar_mac_hex)
         && mesh::Utils::fromHex(solar_key, 16, solar_key_hex);
  if (!ok) {
    Serial.println("Victron: MAC/key build flags are not valid hex -- BLE scanning DISABLED.");
    return;
  }

  VictronScanner::begin(shunt_mac, shunt_key, solar_mac, solar_key);
  truma_victron_configured = true;
  Serial.println("Victron: BLE scanning started (SmartShunt + SmartSolar).");
}

// Formats the current Victron readings into `reply` (same style/length
// budget as truma_dispatch_command's replies). Separate from the alert
// check below -- this is pure formatting, called both for `victron
// status` and (with different wording) for alerts.
static void truma_format_victron_status(char *reply, size_t reply_cap) {
  if (!truma_victron_configured) {
    snprintf(reply, reply_cap, "victron not configured");
    return;
  }
  const auto &shunt = VictronScanner::getShunt();
  const auto &solar = VictronScanner::getSolar();

  char shunt_part[80];
  if (shunt.fresh && shunt.shunt.voltage.has_value()) {
    snprintf(shunt_part, sizeof(shunt_part), "shunt %.2fV %sA soc=%s%%",
             *shunt.shunt.voltage,
             shunt.shunt.current.has_value() ? String(*shunt.shunt.current, 1).c_str() : "?",
             shunt.shunt.soc.has_value() ? String(*shunt.shunt.soc, 0).c_str() : "?");
  } else {
    snprintf(shunt_part, sizeof(shunt_part), "shunt no data");
  }

  char solar_part[80];
  if (solar.fresh && solar.solar.battery_voltage.has_value()) {
    snprintf(solar_part, sizeof(solar_part), "solar %.2fV %sW today=%sWh",
             *solar.solar.battery_voltage,
             solar.solar.solar_power_w.has_value() ? String(*solar.solar.solar_power_w).c_str() : "?",
             solar.solar.yield_today_wh.has_value() ? String(*solar.solar.yield_today_wh, 0).c_str() : "?");
  } else {
    snprintf(solar_part, sizeof(solar_part), "solar no data");
  }

  snprintf(reply, reply_cap, "%s | %s", shunt_part, solar_part);
}

// Checks both batteries against the low-voltage latch and returns true
// (with `alert_text` filled) if EITHER one just transitioned into the low
// state THIS call -- the caller is responsible for broadcasting to admin
// + all users when this returns true. Returns false (including while a
// battery stays latched-low across repeated calls) otherwise -- the
// latch's one-shot-per-excursion behaviour is what prevents spamming a
// message every 10-minute poll while voltage is still low.
static bool truma_victron_check_alert(char *alert_text, size_t alert_cap) {
  if (!truma_victron_configured) return false;
  bool fired = false;
  const auto &shunt = VictronScanner::getShunt();
  const auto &solar = VictronScanner::getSolar();

  if (shunt.fresh && shunt.shunt.soc.has_value()) {
    if (truma_shunt_soc_latch.update(*shunt.shunt.soc)) {
      snprintf(alert_text, alert_cap, "ALERT: battery low, SoC %.0f%% (%.2fV)", *shunt.shunt.soc,
               shunt.shunt.voltage.has_value() ? *shunt.shunt.voltage : 0.0f);
      fired = true;
    }
  } else if (shunt.fresh && shunt.shunt.voltage.has_value() &&
             truma_shunt_voltage_latch.update(*shunt.shunt.voltage)) {
    snprintf(alert_text, alert_cap, "ALERT: SmartShunt battery low for 30 min (%.2fV)", *shunt.shunt.voltage);
    fired = true;
  }
  if (solar.fresh && solar.solar.battery_voltage.has_value() &&
      truma_solar_voltage_latch.update(*solar.solar.battery_voltage)) {
    snprintf(alert_text, alert_cap, "ALERT: SmartSolar battery low for 30 min (%.2fV)", *solar.solar.battery_voltage);
    fired = true;
  }
  return fired;
}
/* ------------------------------------------------------------------------ */

// --- Monotonic clock across reboots --------------------------------------
// The T3 has no battery-backed RTC: every boot the clock restarts at the
// same fallback epoch. MeshCore receivers drop an advert whose timestamp is
// <= the last one seen from that node (replay protection), so the boot
// advert was always silently discarded. We persist a "clock hint" to SPIFFS
// (on every advert, clock sync, and every 10 min) and on boot never let the
// clock be earlier than hint+1. The clock is still wrong by the downtime
// until a `clock sync`, but it only ever moves forward.
#define TRUMA_CLOCK_HINT_FILE "/clock_hint"
constexpr uint32_t TRUMA_CLOCK_HINT_SAVE_INTERVAL_MS = 10UL * 60UL * 1000UL;

static void truma_clock_hint_save(uint32_t t) {
  File f = SPIFFS.open(TRUMA_CLOCK_HINT_FILE, FILE_WRITE);
  if (!f) return;
  f.write((const uint8_t *)&t, sizeof(t));
  f.close();
}

static void truma_clock_hint_restore(mesh::RTCClock *rtc) {
  File f = SPIFFS.open(TRUMA_CLOCK_HINT_FILE, FILE_READ);
  if (!f) {
    Serial.println("Clock: no saved hint (first boot)");
    return;
  }
  uint32_t t = 0;
  bool ok = f.read((uint8_t *)&t, sizeof(t)) == sizeof(t);
  f.close();
  if (ok && t + 1 > rtc->getCurrentTime()) {
    rtc->setCurrentTime(t + 1);
    Serial.printf("Clock: restored from saved hint (%lu)\n", (unsigned long)(t + 1));
  }
}
/* ------------------------------------------------------------------------ */

// --- Access control -----------------------------------------------------
// Design per explicit requirement: communication happens over plain chat
// messages (onMessageRecv), not the separate admin/CLI terminal channel --
// so access MUST be checked here, in the message handler, not relied on
// implicitly. ADMIN_PUBKEY is compiled in (cannot be changed remotely,
// only set at build/flash time) -- the admin can add/remove additional
// user pubkeys at runtime via `truma adduser`/`truma deluser`, persisted
// to SPIFFS so they survive reboot.
#ifndef TRUMA_ADMIN_PUBKEY_HEX
  #define TRUMA_ADMIN_PUBKEY_HEX ""  // deliberately empty default: if not
  // set at build time, has_admin() stays false and EVERY message is
  // ignored (fail closed, not fail open).
#endif

#define TRUMA_USERS_FILE "/truma_users.bin"
// Admins claimed via the OLED pairing code (see trumapairing.hpp). Compiled-in
// admins are never written here. Cleared only over USB: `truma resetadmins`.
#define TRUMA_ADMINS_FILE "/truma_admins.bin"

static trumaauth::AccessControl truma_acl;

static void truma_auth_begin() {
  // TRUMA_ADMIN_PUBKEY_HEX: one or more 64-hex pubkeys, comma-separated.
  // Any malformed entry is skipped (logged); if none is valid, no admin is
  // configured and every message is ignored (fail closed).
  const char *p = TRUMA_ADMIN_PUBKEY_HEX;
  while (*p) {
    while (*p == ',' || *p == ' ') p++;
    const char *end = p;
    while (*end && *end != ',' && *end != ' ') end++;
    size_t len = (size_t)(end - p);
    if (len > 0) {
      char hex[trumaauth::KEY_SIZE * 2 + 1];
      uint8_t key[trumaauth::KEY_SIZE];
      if (len == trumaauth::KEY_SIZE * 2) {
        memcpy(hex, p, len);
        hex[len] = 0;
      }
      if (len == trumaauth::KEY_SIZE * 2 && mesh::Utils::fromHex(key, trumaauth::KEY_SIZE, hex)) {
        if (!truma_acl.add_admin(key)) Serial.println("Truma ACL: too many admins, extra entry ignored.");
      } else {
        Serial.println("Truma ACL: malformed entry in TRUMA_ADMIN_PUBKEY_HEX skipped.");
      }
    }
    p = end;
  }
  if (SPIFFS.exists(TRUMA_ADMINS_FILE)) {
    File f = SPIFFS.open(TRUMA_ADMINS_FILE, FILE_READ);
    if (f) {
      uint8_t key[trumaauth::KEY_SIZE];
      while (f.read(key, trumaauth::KEY_SIZE) == trumaauth::KEY_SIZE) {
        truma_acl.add_admin(key);
      }
      f.close();
    }
  }
  if (truma_acl.has_admin()) {
    Serial.printf("Truma ACL: %u admin key(s) configured.\n", (unsigned)truma_acl.admin_count());
  } else {
    Serial.println("Truma ACL: TRUMA_ADMIN_PUBKEY_HEX not set or invalid -- NO admin configured, all messages ignored.");
  }

  // Load persisted user list, if any.
  if (SPIFFS.exists(TRUMA_USERS_FILE)) {
    File f = SPIFFS.open(TRUMA_USERS_FILE, FILE_READ);
    if (f) {
      uint8_t key[trumaauth::KEY_SIZE];
      while (f.read(key, trumaauth::KEY_SIZE) == trumaauth::KEY_SIZE) {
        truma_acl.add_user(key);
      }
      f.close();
      Serial.printf("Truma ACL: loaded %u persisted user(s).\n", (unsigned)truma_acl.user_count());
    }
  }
}

// Appends one claimed admin to TRUMA_ADMINS_FILE.
static void truma_auth_append_claimed_admin(const uint8_t *pubkey) {
  File f = SPIFFS.open(TRUMA_ADMINS_FILE, FILE_APPEND);
  if (!f) return;
  f.write(pubkey, trumaauth::KEY_SIZE);
  f.close();
}

static trumapairing::PairingWindow truma_pairing;

// Called once from setup(), after the ACL is loaded: opens the pairing
// window only if there is no admin at all.
static void truma_pairing_begin() {
  if (truma_acl.has_admin()) return;
  truma_pairing.open(millis(), esp_random());
  Serial.printf("Truma ACL: NO ADMIN -- pairing open for %lu min, code %04lu (send DM \"claim %04lu\")\n",
                (unsigned long)(trumapairing::WINDOW_MS / 60000), (unsigned long)truma_pairing.code(),
                (unsigned long)truma_pairing.code());
}

static void truma_auth_save_users() {
  File f = SPIFFS.open(TRUMA_USERS_FILE, FILE_WRITE);
  if (!f) return;
  for (size_t i = 0; i < truma_acl.user_count(); i++) {
    f.write(truma_acl.user_pubkey(i), trumaauth::KEY_SIZE);
  }
  f.close();
}

// Core command dispatch, given an already-resolved access level -- no
// pubkey lookup here, so it's reusable for both the mesh path (looked up
// via ACL) and the USB serial path (always implicitly Admin, since USB
// access means physical access to the device).
static bool truma_dispatch_command(trumaauth::AccessLevel level, const char* command, char* reply) {
  if (strcmp(command, "truma help") == 0) {
    if (level == trumaauth::AccessLevel::Admin) {
      strcpy(reply, "truma: status raw adduser deluser listusers help | victron: status");
    } else {
      strcpy(reply, "truma: status raw help | victron: status");
    }
    return true;
  }
  if (strcmp(command, "truma status") == 0) {
    if (!truma_have_status) {
      strcpy(reply, "no data yet (check wiring)");
    } else {
      uint32_t age_secs = (millis() - truma_last_update_millis) / 1000;
      using trumalivestatus::short_name;
      snprintf(reply, 160, "room %.1f/%.1fC water %.1f/%.1fC %.1fV op=%s en=%s vent=%s disp=0x%02X st=%s (age %lus)",
               truma_last_status1.current_temp_room_celsius,
               truma_last_command_status.target_temp_room_celsius,
               truma_last_status1.current_temp_water_celsius,
               truma_last_command_status.target_temp_water_celsius,
               truma_last_status2.supply_voltage_volts,
               short_name(truma_last_status1.vent_or_operating_status),
               short_name(truma_last_command_status.energy_mode_2),
               short_name(truma_last_command_status.vent_mode),
               (unsigned)truma_last_display_raw,
               short_name(truma_last_status2.heating_status_2),
               (unsigned long)age_secs);
    }
    return true;
  }
  if (strcmp(command, "truma raw") == 0) {
    snprintf(reply, 160, "frames=%lu checksum_err=%lu parity_err=%lu",
             (unsigned long)truma_frames_seen, (unsigned long)truma_checksum_errors,
             (unsigned long)truma_parity_errors);
    return true;
  }
  if (strcmp(command, "victron status") == 0) {
    truma_format_victron_status(reply, 160);
    return true;
  }

  // Admin-only commands below.
  if (level != trumaauth::AccessLevel::Admin) {
    strcpy(reply, "err: admin only");
    return true;
  }

  if (memcmp(command, "truma adduser ", 14) == 0) {
    const char *hex = command + 14;
    if (strlen(hex) != trumaauth::KEY_SIZE * 2) {
      strcpy(reply, "err: expected 64 hex chars");
      return true;
    }
    uint8_t key[trumaauth::KEY_SIZE];
    if (!mesh::Utils::fromHex(key, trumaauth::KEY_SIZE, hex)) {
      strcpy(reply, "err: invalid hex");
      return true;
    }
    if (truma_acl.add_user(key)) {
      truma_auth_save_users();
      strcpy(reply, "OK - user added");
    } else {
      strcpy(reply, "err: user list full");
    }
    return true;
  }
  if (memcmp(command, "truma deluser ", 14) == 0) {
    const char *hex = command + 14;
    if (strlen(hex) != trumaauth::KEY_SIZE * 2) {
      strcpy(reply, "err: expected 64 hex chars");
      return true;
    }
    uint8_t key[trumaauth::KEY_SIZE];
    if (!mesh::Utils::fromHex(key, trumaauth::KEY_SIZE, hex)) {
      strcpy(reply, "err: invalid hex");
      return true;
    }
    if (truma_acl.remove_user(key)) {
      truma_auth_save_users();
      strcpy(reply, "OK - user removed");
    } else {
      strcpy(reply, "err: not a user");
    }
    return true;
  }
  if (strcmp(command, "truma listusers") == 0) {
    snprintf(reply, 160, "%u admin(s), %u user(s) authorized", (unsigned)truma_acl.admin_count(), (unsigned)truma_acl.user_count());
    return true;
  }

  return false;
}

// Mesh path: resolves the sender's access level from their pubkey via
// the ACL. Returns true if `command` was a truma-specific command
// (handled, `reply` filled in); false if the caller should fall through
// to its own handling (or just ignore it, for the plain-chat path).
// `sender_pubkey` must be exactly PUB_KEY_SIZE (32) bytes.
static bool truma_handle_command(const uint8_t *sender_pubkey, const char* command, char* reply) {
  trumaauth::AccessLevel level = truma_acl.check(sender_pubkey);
  if (level == trumaauth::AccessLevel::None) {
    return false; // not authorized -- caller must NOT send any reply (silent ignore)
  }
  return truma_dispatch_command(level, command, reply);
}

// USB serial path: physical access to the device is implicitly trusted
// at Admin level, bypassing the pubkey ACL entirely (there is no sender
// pubkey over a USB cable).
static bool truma_handle_command_as_admin(const char* command, char* reply) {
  return truma_dispatch_command(trumaauth::AccessLevel::Admin, command, reply);
}
/* ------------------------------------------------------------------------ */

// Believe it or not, this std C function is busted on some platforms!
static uint32_t _atoi(const char* sp) {
  uint32_t n = 0;
  while (*sp && *sp >= '0' && *sp <= '9') {
    n *= 10;
    n += (*sp++ - '0');
  }
  return n;
}

/* -------------------------------------------------------------------------------------- */

struct NodePrefs {  // persisted to file
  float airtime_factor;
  char node_name[32];
  double node_lat, node_lon;
  float freq;
  int8_t tx_power_dbm;
  uint8_t unused[3];
};

class MyMesh : public BaseChatMesh, ContactVisitor {
  FILESYSTEM* _fs;
  NodePrefs _prefs;
  uint32_t expected_ack_crc;
  ChannelDetails* _public;
  unsigned long last_msg_sent;
  ContactInfo* curr_recipient;
  char command[512+10];
  uint8_t tmp_buf[256];
  char hex_buf[512];

  const char* getTypeName(uint8_t type) const {
    if (type == ADV_TYPE_CHAT) return "Chat";
    if (type == ADV_TYPE_REPEATER) return "Repeater";
    if (type == ADV_TYPE_ROOM) return "Room";
    return "??";  // unknown
  }

  void loadContacts() {
    if (_fs->exists("/contacts")) {
    #if defined(RP2040_PLATFORM)
      File file = _fs->open("/contacts", "r");
    #else
      File file = _fs->open("/contacts");
    #endif
      if (file) {
        bool full = false;
        while (!full) {
          ContactInfo c;
          uint8_t pub_key[32];
          uint8_t unused;
          uint32_t reserved;

          bool success = (file.read(pub_key, 32) == 32);
          success = success && (file.read((uint8_t *) &c.name, 32) == 32);
          success = success && (file.read(&c.type, 1) == 1);
          success = success && (file.read(&c.flags, 1) == 1);
          success = success && (file.read(&unused, 1) == 1);
          success = success && (file.read((uint8_t *) &reserved, 4) == 4);
          success = success && (file.read((uint8_t *) &c.out_path_len, 1) == 1);
          success = success && (file.read((uint8_t *) &c.last_advert_timestamp, 4) == 4);
          success = success && (file.read(c.out_path, 64) == 64);
          c.gps_lat = c.gps_lon = 0;   // not yet supported

          if (!success) break;  // EOF

          c.id = mesh::Identity(pub_key);
          c.lastmod = 0;
          if (!addContact(c)) full = true;
        }
        file.close();
      }
    }
  }

  void saveContacts() {
#if defined(NRF52_PLATFORM)
    _fs->remove("/contacts");
    File file = _fs->open("/contacts", FILE_O_WRITE);
#elif defined(RP2040_PLATFORM)
    File file = _fs->open("/contacts", "w");
#else
    File file = _fs->open("/contacts", "w", true);
#endif
    if (file) {
      ContactsIterator iter = startContactsIterator();
      ContactInfo c;
      uint8_t unused = 0;
      uint32_t reserved = 0;

      while (iter.hasNext(this, c)) {
        bool success = (file.write(c.id.pub_key, 32) == 32);
        success = success && (file.write((uint8_t *) &c.name, 32) == 32);
        success = success && (file.write(&c.type, 1) == 1);
        success = success && (file.write(&c.flags, 1) == 1);
        success = success && (file.write(&unused, 1) == 1);
        success = success && (file.write((uint8_t *) &reserved, 4) == 4);
        success = success && (file.write((uint8_t *) &c.out_path_len, 1) == 1);
        success = success && (file.write((uint8_t *) &c.last_advert_timestamp, 4) == 4);
        success = success && (file.write(c.out_path, 64) == 64);

        if (!success) break;  // write failed
      }
      file.close();
    }
  }

  void setClock(uint32_t timestamp) {
    uint32_t curr = getRTCClock()->getCurrentTime();
    if (timestamp > curr) {
      getRTCClock()->setCurrentTime(timestamp);
      truma_clock_hint_save(timestamp);
      Serial.println("   (OK - clock set!)");
    } else {
      Serial.println("   (ERR: clock cannot go backwards)");
    }
  }

  void importCard(const char* command) {
    while (*command == ' ') command++;   // skip leading spaces
    if (memcmp(command, "meshcore://", 11) == 0) {
      command += 11;  // skip the prefix
      char *ep = strchr(command, 0);  // find end of string
      while (ep > command) {
        ep--;
        if (mesh::Utils::isHexChar(*ep)) break;  // found tail end of card
        *ep = 0;  // remove trailing spaces and other junk
      }
      int len = strlen(command);
      if (len % 2 == 0) {
        len >>= 1;  // halve, for num bytes
        if (mesh::Utils::fromHex(tmp_buf, len, command)) {
          importContact(tmp_buf, len);
          return;
        }
      }
    }
    Serial.println("   error: invalid format");
  }

protected:
  float getAirtimeBudgetFactor() const override {
    return _prefs.airtime_factor;
  }

  int calcRxDelay(float score, uint32_t air_time) const override {
    return 0;  // disable rxdelay
  }

  bool allowPacketForward(const mesh::Packet* packet) override {
    return true;
  }

  void onDiscoveredContact(ContactInfo& contact, bool is_new, uint8_t path_len, const uint8_t* path) override {
    // TODO: if not in favs,  prompt to add as fav(?)

    Serial.printf("ADVERT from -> %s\n", contact.name);
    Serial.printf("  type: %s\n", getTypeName(contact.type));
    Serial.print("   public key: "); mesh::Utils::printHex(Serial, contact.id.pub_key, PUB_KEY_SIZE); Serial.println();

    saveContacts();
  }

  void onContactPathUpdated(const ContactInfo& contact) override {
    Serial.printf("PATH to: %s, path_len=%d\n", contact.name, (uint32_t) contact.out_path_len);
    saveContacts();
  }

  ContactInfo* processAck(const uint8_t *data) override {
    if (memcmp(data, &expected_ack_crc, 4) == 0) {     // got an ACK from recipient
      Serial.printf("   Got ACK! (round trip: %d millis)\n", _ms->getMillis() - last_msg_sent);
      // NOTE: the same ACK can be received multiple times!
      expected_ack_crc = 0;  // reset our expected hash, now that we have received ACK
      return NULL;  // TODO: really should return ContactInfo pointer 
    }

    //uint32_t crc;
    //memcpy(&crc, data, 4);
    //MESH_DEBUG_PRINTLN("unknown ACK received: %08X (expected: %08X)", crc, expected_ack_crc);
    return NULL;
  }

  void onMessageRecv(const ContactInfo& from, mesh::Packet* pkt, uint32_t sender_timestamp, const char *text) override {
    Serial.printf("(%s) MSG -> from %s\n", pkt->isRouteDirect() ? "DIRECT" : "FLOOD", from.name);
    Serial.printf("   %s\n", text);

    {
      auto claim = truma_pairing.try_claim(millis(), text);
      if (claim == trumapairing::ClaimResult::Accepted) {
        if (truma_acl.add_admin(from.id.pub_key)) {
          truma_auth_append_claimed_admin(from.id.pub_key);
          Serial.printf("   (pairing: %s is now ADMIN)\n", from.name);
          uint32_t expected_ack, est_timeout;
          sendMessage(from, getRTCClock()->getCurrentTime(), 0, "OK - you are now admin", expected_ack, est_timeout);
        }
        return;
      }
      if (claim == trumapairing::ClaimResult::WrongCode) {
        Serial.printf("   (pairing: wrong code from %s)\n", from.name);
        return;  // silent to sender
      }
    }

    if (strcmp(text, "clock sync") == 0) {  // special text command
      // ACL-gated: an unauthorized sender could otherwise move our clock
      // (wrong timestamps on reports; a clock set far back can make
      // MeshCore reject later traffic as stale). Silent ignore, same as
      // every other command from a non-ACL sender.
      if (truma_acl.check(from.id.pub_key) != trumaauth::AccessLevel::None) {
        setClock(sender_timestamp + 1);
      } else {
        Serial.println("   (clock sync from unauthorized sender ignored)");
      }
      return;
    }

    // Truma commands over plain chat, per explicit design: access is
    // checked by pubkey inside truma_handle_command -- any sender NOT on
    // the admin/user list is silently ignored (no reply sent at all),
    // so unauthorized senders get no indication the command even landed.
    char reply[160];
    if (truma_handle_command(from.id.pub_key, text, reply)) {
      uint32_t expected_ack;
      uint32_t est_timeout;
      int result = sendMessage(from, getRTCClock()->getCurrentTime(), 0, reply, expected_ack, est_timeout);
      if (result == MSG_SEND_FAILED) {
        Serial.println("   (truma reply: send FAILED)");
      } else {
        Serial.printf("   (truma reply sent: %s)\n", reply);
      }
    }
  }

  void onCommandDataRecv(const ContactInfo& from, mesh::Packet* pkt, uint32_t sender_timestamp, const char *text) override {
  }

  void onCLICommandRecv(const ContactInfo& contact, mesh::Packet* pkt, uint32_t sender_timestamp, const char *text, char* reply) override {
    // Deliberately NOT routing truma commands through here -- per explicit
    // design, all truma communication goes over plain chat (onMessageRecv
    // above), checked against the pubkey ACL. This admin/CLI channel is
    // left to MeshCore's own built-in commands only.
  }

  void onSignedMessageRecv(const ContactInfo& from, mesh::Packet* pkt, uint32_t sender_timestamp, const uint8_t *sender_prefix, const char *text) override {
  }

  void onChannelMessageRecv(const mesh::GroupChannel& channel, mesh::Packet* pkt, uint32_t timestamp, const char *text) override {
    if (pkt->isRouteDirect()) {
      Serial.printf("PUBLIC CHANNEL MSG -> (Direct!)\n");
    } else {
      Serial.printf("PUBLIC CHANNEL MSG -> (Flood) hops %d\n", pkt->path_len);
    }
    Serial.printf("   %s\n", text);
  }

  uint8_t onContactRequest(const ContactInfo& contact, uint32_t sender_timestamp, const uint8_t* data, uint8_t len, uint8_t* reply) override {
    return 0;  // unknown
  }

  void onContactResponse(const ContactInfo& contact, const uint8_t* data, uint8_t len) override {
    // not supported
  }

  uint32_t calcFloodTimeoutMillisFor(uint32_t pkt_airtime_millis) const override {
    return SEND_TIMEOUT_BASE_MILLIS + (FLOOD_SEND_TIMEOUT_FACTOR * pkt_airtime_millis);
  }
  uint32_t calcDirectTimeoutMillisFor(uint32_t pkt_airtime_millis, uint8_t path_len) const override {
    uint8_t path_hash_count = path_len & 63;
    return SEND_TIMEOUT_BASE_MILLIS + 
         ( (pkt_airtime_millis*DIRECT_SEND_PERHOP_FACTOR + DIRECT_SEND_PERHOP_EXTRA_MILLIS) * (path_hash_count + 1));
  }

  void onSendTimeout() override {
    Serial.println("   ERROR: timed out, no ACK.");
  }

public:
  MyMesh(mesh::Radio& radio, StdRNG& rng, mesh::RTCClock& rtc, SimpleMeshTables& tables)
     : BaseChatMesh(radio, *new ArduinoMillis(), rng, rtc, *new StaticPoolPacketManager(16), tables)
  {
    // defaults
    memset(&_prefs, 0, sizeof(_prefs));
    _prefs.airtime_factor = 1.0;
#ifdef TRUMA_NODE_NAME
    StrHelper::strncpy(_prefs.node_name, TRUMA_NODE_NAME, sizeof(_prefs.node_name));  // only used when no saved prefs exist (fresh/erased flash)
#else
    strcpy(_prefs.node_name, "NONAME");
#endif
    _prefs.freq = LORA_FREQ;
    _prefs.tx_power_dbm = LORA_TX_POWER;

    command[0] = 0;
    curr_recipient = NULL;
  }

  float getFreqPref() const { return _prefs.freq; }
  int8_t getTxPowerPref() const { return _prefs.tx_power_dbm; }

  void begin(FILESYSTEM& fs) {
    _fs = &fs;

    BaseChatMesh::begin();

  #if defined(NRF52_PLATFORM)
    IdentityStore store(fs, "");
  #elif defined(RP2040_PLATFORM)
    IdentityStore store(fs, "/identity");
    store.begin();
  #else
    IdentityStore store(fs, "/identity");
  #endif
    if (!store.load("_main", self_id, _prefs.node_name, sizeof(_prefs.node_name))) {  // legacy: node_name was from identity file
      // Need way to get some entropy to seed RNG
      Serial.println("Press ENTER to generate key:");
      char c = 0;
      while (c != '\n') {   // wait for ENTER to be pressed
        if (Serial.available()) c = Serial.read();
      }
      ((StdRNG *)getRNG())->begin(millis());

      self_id = mesh::LocalIdentity(getRNG());  // create new random identity
      int count = 0;
      while (count < 10 && (self_id.pub_key[0] == 0x00 || self_id.pub_key[0] == 0xFF)) {  // reserved id hashes
        self_id = mesh::LocalIdentity(getRNG()); count++;
      }
      store.save("_main", self_id);
    }

    // load persisted prefs
    if (_fs->exists("/node_prefs")) {
    #if defined(RP2040_PLATFORM)
      File file = _fs->open("/node_prefs", "r");
    #else
      File file = _fs->open("/node_prefs");
    #endif
      if (file) {
        file.read((uint8_t *) &_prefs, sizeof(_prefs));
        file.close();
      }
    }

    loadContacts();
    _public = addChannel("Public", PUBLIC_GROUP_PSK); // pre-configure Andy's public channel
  }

  void savePrefs() {
#if defined(NRF52_PLATFORM)
    _fs->remove("/node_prefs");
    File file = _fs->open("/node_prefs", FILE_O_WRITE);
#elif defined(RP2040_PLATFORM)
    File file = _fs->open("/node_prefs", "w");
#else
    File file = _fs->open("/node_prefs", "w", true);
#endif
    if (file) {
      file.write((const uint8_t *)&_prefs, sizeof(_prefs));
      file.close();
    }
  }

  void showWelcome() {
    Serial.println("===== MeshCore Chat Terminal =====");
    Serial.println();
    Serial.printf("WELCOME  %s\n", _prefs.node_name);
    mesh::Utils::printHex(Serial, self_id.pub_key, PUB_KEY_SIZE);
    Serial.println();
    Serial.println("   (enter 'help' for basic commands)");
    Serial.println();
  }

  void sendSelfAdvert(int delay_millis) {
    auto pkt = createSelfAdvert(_prefs.node_name, _prefs.node_lat, _prefs.node_lon);
    if (pkt) {
      truma_clock_hint_save(getRTCClock()->getCurrentTime());
      sendFlood(pkt, delay_millis);
    }
  }

  // Sends `text` to the admin (if known as a contact) and every
  // authorized user -- used for unprompted alerts (low battery), not for
  // replies to a command (those go to the specific requester only, via
  // onMessageRecv's own sendMessage() call). A contact only exists in our
  // contacts[] list if it has advertised at least once (same requirement
  // as any normal MeshCore messaging) -- an admin/user who has never
  // advertised simply won't receive this, there is no other delivery
  // path.
  void broadcastToAuthorized(const char* text) {
    for (size_t i = 0; i < truma_acl.admin_count(); i++) {
      sendToPubkeyIfKnownContact(truma_acl.admin_pubkey(i), text);
    }
    for (size_t i = 0; i < truma_acl.user_count(); i++) {
      sendToPubkeyIfKnownContact(truma_acl.user_pubkey(i), text);
    }
  }

  void sendToPubkeyIfKnownContact(const uint8_t* pubkey, const char* text) {
    ContactInfo* contact = lookupContactByPubKey(pubkey, trumaauth::KEY_SIZE);
    if (contact == NULL) {
      Serial.println("   (broadcast: recipient not a known contact yet, skipped)");
      return;
    }
    uint32_t expected_ack;
    uint32_t est_timeout;
    int result = sendMessage(*contact, getRTCClock()->getCurrentTime(), 0, text, expected_ack, est_timeout);
    Serial.printf("   (broadcast to %s: %s)\n", contact->name, result == MSG_SEND_FAILED ? "FAILED" : "sent");
  }

  // ContactVisitor
  void onContactVisit(const ContactInfo& contact) override {
    Serial.printf("   %s - ", contact.name);
    char tmp[40];
    int32_t secs = contact.last_advert_timestamp - getRTCClock()->getCurrentTime();
    AdvertTimeHelper::formatRelativeTimeDiff(tmp, secs, false);
    Serial.println(tmp);
  }

  void handleCommand(const char* command) {
    while (*command == ' ') command++;  // skip leading spaces

    // USB serial = physical access to the device -- treated as trusted
    // (same level as admin), independent of the mesh pubkey ACL. Reuses
    // the same command dispatch as the mesh path for consistency, but
    // bypasses the ACL check by calling the dispatch logic directly with
    // an implicit admin level instead of truma_handle_command's pubkey
    // lookup.
    if (strcmp(command, "truma resetadmins") == 0) {  // USB only, never over the mesh
      SPIFFS.remove(TRUMA_ADMINS_FILE);
      Serial.println("   claimed admins removed -- reboot; if no compiled-in admin remains, pairing opens");
      return;
    }

    char truma_reply[160];
    if (truma_handle_command_as_admin(command, truma_reply)) {
      Serial.printf("   %s\n", truma_reply);
      return;
    }

    if (memcmp(command, "send ", 5) == 0) {
      if (curr_recipient) {
        const char *text = &command[5];
        uint32_t est_timeout;

        int result = sendMessage(*curr_recipient, getRTCClock()->getCurrentTime(), 0, text, expected_ack_crc, est_timeout);
        if (result == MSG_SEND_FAILED) {
          Serial.println("   ERROR: unable to send.");
        } else {
          last_msg_sent = _ms->getMillis();
          Serial.printf("   (message sent - %s)\n", result == MSG_SEND_SENT_FLOOD ? "FLOOD" : "DIRECT");
        }
      } else {
        Serial.println("   ERROR: no recipient selected (use 'to' cmd).");
      }
    } else if (memcmp(command, "public ", 7) == 0) {  // send GroupChannel msg
      uint8_t temp[5+MAX_TEXT_LEN+32];
      uint32_t timestamp = getRTCClock()->getCurrentTime();
      memcpy(temp, &timestamp, 4);   // mostly an extra blob to help make packet_hash unique
      temp[4] = 0;  // attempt and flags

      sprintf((char *) &temp[5], "%s: %s", _prefs.node_name, &command[7]);  // <sender>: <msg>
      temp[5 + MAX_TEXT_LEN] = 0;  // truncate if too long

      int len = strlen((char *) &temp[5]);
      auto pkt = createGroupDatagram(PAYLOAD_TYPE_GRP_TXT, _public->channel, temp, 5 + len);
      if (pkt) {
        sendFlood(pkt);
        Serial.println("   Sent.");
      } else {
        Serial.println("   ERROR: unable to send");
      }
    } else if (memcmp(command, "list", 4) == 0) {  // show Contact list, by most recent
      int n = 0;
      if (command[4] == ' ') {  // optional param, last 'N'
        n = atoi(&command[5]);
      }
      scanRecentContacts(n, this);
    } else if (strcmp(command, "clock") == 0) {    // show current time
      uint32_t now = getRTCClock()->getCurrentTime();
      DateTime dt = DateTime(now);
      Serial.printf(   "%02d:%02d - %d/%d/%d UTC\n", dt.hour(), dt.minute(), dt.day(), dt.month(), dt.year());
    } else if (memcmp(command, "time ", 5) == 0) {  // set time (to epoch seconds)
      uint32_t secs = _atoi(&command[5]);
      setClock(secs);
    } else if (memcmp(command, "to ", 3) == 0) {  // set current recipient
      curr_recipient = searchContactsByPrefix(&command[3]);
      if (curr_recipient) {
        Serial.printf("   Recipient %s now selected.\n", curr_recipient->name);
      } else {
        Serial.println("   Error: Name prefix not found.");
      }
    } else if (strcmp(command, "to") == 0) {    // show current recipient
      if (curr_recipient) {
         Serial.printf("   Current: %s\n", curr_recipient->name);
      } else {
         Serial.println("   Err: no recipient selected");
      }
    } else if (strcmp(command, "advert") == 0) {
      auto pkt = createSelfAdvert(_prefs.node_name, _prefs.node_lat, _prefs.node_lon);
      truma_clock_hint_save(getRTCClock()->getCurrentTime());
      if (pkt) {
        sendZeroHop(pkt);
        Serial.println("   (advert sent, zero hop).");
      } else {
        Serial.println("   ERR: unable to send");
      }
    } else if (strcmp(command, "reset path") == 0) {
      if (curr_recipient) {
        resetPathTo(*curr_recipient);
        saveContacts();
        Serial.println("   Done.");
      }
    } else if (memcmp(command, "card", 4) == 0) {
      Serial.printf("Hello %s\n", _prefs.node_name);
      auto pkt = createSelfAdvert(_prefs.node_name, _prefs.node_lat, _prefs.node_lon);
      truma_clock_hint_save(getRTCClock()->getCurrentTime());
      if (pkt) {
        uint8_t len =  pkt->writeTo(tmp_buf);
        releasePacket(pkt);  // undo the obtainNewPacket()

        mesh::Utils::toHex(hex_buf, tmp_buf, len);
        Serial.println("Your MeshCore biz card:");
        Serial.print("meshcore://"); Serial.println(hex_buf);
        Serial.println();
      } else {
        Serial.println("  Error");
      }
    } else if (memcmp(command, "import ", 7) == 0) {
      importCard(&command[7]);
    } else if (memcmp(command, "set ", 4) == 0) {
      const char* config = &command[4];
      if (memcmp(config, "af ", 3) == 0) {
        _prefs.airtime_factor = atof(&config[3]);
        savePrefs();
        Serial.println("  OK");
      } else if (memcmp(config, "name ", 5) == 0) {
        StrHelper::strncpy(_prefs.node_name, &config[5], sizeof(_prefs.node_name));
        savePrefs();
        Serial.println("  OK");
      } else if (memcmp(config, "lat ", 4) == 0) {
        _prefs.node_lat = atof(&config[4]);
        savePrefs();
        Serial.println("  OK");
      } else if (memcmp(config, "lon ", 4) == 0) {
        _prefs.node_lon = atof(&config[4]);
        savePrefs();
        Serial.println("  OK");
      } else if (memcmp(config, "tx ", 3) == 0) {
        _prefs.tx_power_dbm = atoi(&config[3]);
        savePrefs();
        Serial.println("  OK - reboot to apply");
      } else if (memcmp(config, "freq ", 5) == 0) {
        _prefs.freq = atof(&config[5]);
        savePrefs();
        Serial.println("  OK - reboot to apply");
      } else {
        Serial.printf("  ERROR: unknown config: %s\n", config);
      }
    } else if (memcmp(command, "ver", 3) == 0) {
      Serial.println(FIRMWARE_VER_TEXT);
    } else if (memcmp(command, "help", 4) == 0) {
      Serial.println("Commands:");
      Serial.println("   set {name|lat|lon|freq|tx|af} {value}");
      Serial.println("   card");
      Serial.println("   import {biz card}");
      Serial.println("   clock");
      Serial.println("   time <epoch-seconds>");
      Serial.println("   list {n}");
      Serial.println("   to <recipient name or prefix>");
      Serial.println("   to");
      Serial.println("   send <text>");
      Serial.println("   advert");
      Serial.println("   reset path");
      Serial.println("   public <text>");
    } else {
      Serial.print("   ERROR: unknown command: "); Serial.println(command);
    }
  }

  void loop() {
    BaseChatMesh::loop();

    int len = strlen(command);
    // `command` must stay NUL-terminated within its bounds. If it ever isn't,
    // strlen() above can return >= sizeof(command) and the loop below would then
    // index past the buffer, so clamp defensively.
    if (len >= (int)sizeof(command)) {
      command[0] = 0;
      len = 0;
    }
    while (Serial.available() && len < sizeof(command)-1) {
      char c = Serial.read();
      if (c != '\n') { 
        command[len++] = c;
        command[len] = 0;
      }
      Serial.print(c);
    }
    if (len == sizeof(command)-1) {  // buffer full: treat as a completed line
      command[sizeof(command)-2] = '\r';  // place end-of-line marker inside the buffer
      command[sizeof(command)-1] = 0;     // keep the buffer NUL-terminated
    }

    if (len > 0 && command[len - 1] == '\r') {  // received complete line
      command[len - 1] = 0;  // replace newline with C string null terminator

      handleCommand(command);
      command[0] = 0;  // reset command buffer
    }
  }
};

StdRNG fast_rng;
SimpleMeshTables tables;
MyMesh the_mesh(radio_driver, fast_rng, rtc_clock, tables);

void halt() {
  while (1) ;
}

void setup() {
  Serial.begin(115200);

  board.begin();

#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.begin();
#endif

  if (!radio_init()) { halt(); }

  fast_rng.begin(radio_driver.getRngSeed());

#if defined(NRF52_PLATFORM)
  InternalFS.begin();
  the_mesh.begin(InternalFS);
#elif defined(RP2040_PLATFORM)
  LittleFS.begin();
  the_mesh.begin(LittleFS);
#elif defined(ESP32)
  SPIFFS.begin(true);
  the_mesh.begin(SPIFFS);
#else
  #error "need to define filesystem"
#endif

  radio_driver.setParams(the_mesh.getFreqPref(), LORA_BW, LORA_SF, LORA_CR);
  radio_driver.setTxPower(the_mesh.getTxPowerPref());

  truma_clock_hint_restore(the_mesh.getRTCClock());  // before any advert/message is timestamped
  truma_auth_begin();
  truma_pairing_begin();
  truma_lin_begin();
  truma_victron_begin();

#ifdef DISPLAY_CLASS
  if (display.begin()) {
    display.startFrame();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.print("Truma-Victron");
    display.endFrame();
  }
#endif

  the_mesh.showWelcome();

  // send out initial Advertisement to the mesh
#if ENABLE_ADVERT_ON_BOOT == 1
  the_mesh.sendSelfAdvert(1200);   // add slight delay
#endif
}

void loop() {
  the_mesh.loop();
  truma_lin_poll();
  VictronScanner::loop();

  if (truma_victron_configured &&
      (millis() - truma_victron_last_poll_millis) >= TRUMA_VICTRON_POLL_INTERVAL_MS) {
    truma_victron_last_poll_millis = millis();
    char alert_text[160];
    if (truma_victron_check_alert(alert_text, sizeof(alert_text))) {
      Serial.printf("Victron: %s\n", alert_text);
      the_mesh.broadcastToAuthorized(alert_text);
    }
  }

  {
    static uint32_t last_clock_hint_save = 0;
    if (millis() - last_clock_hint_save >= TRUMA_CLOCK_HINT_SAVE_INTERVAL_MS) {
      last_clock_hint_save = millis();
      truma_clock_hint_save(the_mesh.getRTCClock()->getCurrentTime());
    }
  }

#if TRUMA_ADVERT_INTERVAL_HOURS > 0
  // Periodic flood advert (boot advert alone isn't enough for a node left
  // unattended: after a reboot in poor coverage nobody may hear it for
  // days). Same 12h default as MeshCore repeaters.
  {
    static uint32_t last_advert_millis = 0;
    if (millis() - last_advert_millis >= (uint32_t)TRUMA_ADVERT_INTERVAL_HOURS * 3600UL * 1000UL) {
      last_advert_millis = millis();
      Serial.println("Periodic advert (flood)");
      the_mesh.sendSelfAdvert(0);
    }
  }
#endif

#if TRUMA_VICTRON_REPORT_INTERVAL_MIN > 0
  // First report ~5 min after boot (gives BLE time to collect readings and
  // the mesh time to learn paths), then every interval.
  {
    const uint32_t interval_ms = (uint32_t)TRUMA_VICTRON_REPORT_INTERVAL_MIN * 60UL * 1000UL;
    const uint32_t due_ms = truma_victron_first_report_done ? interval_ms : 5UL * 60UL * 1000UL;
    if (truma_victron_configured && (millis() - truma_victron_last_report_millis) >= due_ms) {
      truma_victron_last_report_millis = millis();
      truma_victron_first_report_done = true;
      if (VictronScanner::getShunt().fresh || VictronScanner::getSolar().fresh) {
        char report[160];
        char status[150];
        truma_format_victron_status(status, sizeof(status));
        snprintf(report, sizeof(report), "VIC %s", status);
        Serial.printf("Victron report: %s\n", report);
        the_mesh.broadcastToAuthorized(report);
      } else {
        Serial.println("Victron report skipped: no fresh BLE data");
      }
    }
  }
#endif

#ifdef DISPLAY_CLASS
  static uint32_t last_display_render = 0;
  if (millis() - last_display_render > 1000) {
    last_display_render = millis();
    display.startFrame();
    display.setTextSize(1);
    display.setCursor(0, 0);
    display.print("Truma-Victron");

    char line[32];
    snprintf(line, sizeof(line), "LIN f=%lu cs=%lu p=%lu",
             (unsigned long)truma_frames_seen, (unsigned long)truma_checksum_errors,
             (unsigned long)truma_parity_errors);
    display.setCursor(0, 12);
    display.print(line);

    const auto &shunt = VictronScanner::getShunt();
    const auto &solar = VictronScanner::getSolar();
    snprintf(line, sizeof(line), "VE shunt=%s solar=%s",
             (truma_victron_configured && shunt.fresh) ? "ok" : "--",
             (truma_victron_configured && solar.fresh) ? "ok" : "--");
    display.setCursor(0, 24);
    display.print(line);

    if (truma_pairing.is_open(millis())) {
      truma_pairing.format_banner(millis(), line, sizeof(line));
    } else if (!truma_acl.has_admin()) {
      snprintf(line, sizeof(line), "ACL: NO ADMIN");
    } else {
      snprintf(line, sizeof(line), "ACL %u adm + %u usr",
               (unsigned)truma_acl.admin_count(), (unsigned)truma_acl.user_count());
    }
    display.setCursor(0, 36);
    display.print(line);

    display.endFrame();
  }
#endif

  rtc_clock.tick();
#ifdef HAS_EXTERNAL_WATCHDOG
  external_watchdog.loop();
#endif
}
