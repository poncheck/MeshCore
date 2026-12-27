#pragma once

// Admin pairing ("claim") window for a node with NO admin configured.
//
// Flow: on boot, if the ACL has no admin at all (none compiled in, none
// persisted), the firmware opens a time-limited window, shows a random
// numeric code on the OLED and sends a boot advert. The first DM
// "claim <code>" with the correct code inside the window makes that sender
// an admin; the window then closes for good.
//
// Why a code and not "first DM wins": the boot advert is a FLOOD, so it
// reaches the whole mesh, not just people standing next to the device.
// The code proves physical presence (only someone looking at the screen
// knows it).
//
// Safety properties (host-tested, test/test_trumapairing.cpp):
//  - window is only ever opened once per boot, and only if no admin exists;
//  - it closes permanently on: success, timeout, or MAX_ATTEMPTS wrong codes
//    (4-digit code + 5 attempts => 0.05% brute-force chance per boot);
//  - no code path re-opens it within the same boot.
//
// Pure logic, no Arduino dependencies: the caller supplies millis() and the
// random code.

#include <cstdint>
#include <cstdio>
#include <cstring>

namespace trumapairing {

constexpr uint32_t WINDOW_MS = 10UL * 60UL * 1000UL; // 10 minutes
constexpr uint8_t MAX_ATTEMPTS = 5;

enum class ClaimResult { NotOpen, WrongCode, Accepted };

class PairingWindow {
public:
    // Opens the window (only the first call per object does anything).
    // `code` is reduced to 4 digits (0000-9999).
    void open(uint32_t now_ms, uint32_t code) {
        if (used_) return;
        used_ = true;
        open_ = true;
        opened_at_ = now_ms;
        code_ = code % 10000;
        attempts_ = 0;
    }

    bool is_open(uint32_t now_ms) {
        if (open_ && (now_ms - opened_at_) >= WINDOW_MS) open_ = false;
        return open_;
    }

    uint32_t code() const { return code_; }

    uint32_t remaining_ms(uint32_t now_ms) {
        if (!is_open(now_ms)) return 0;
        return WINDOW_MS - (now_ms - opened_at_);
    }

    // `text` is the full DM text. Returns NotOpen for anything that is not
    // a "claim ..." message or when the window is closed (caller then falls
    // through to normal handling / silent ignore).
    ClaimResult try_claim(uint32_t now_ms, const char *text) {
        if (!is_open(now_ms)) return ClaimResult::NotOpen;
        if (strncmp(text, "claim ", 6) != 0) return ClaimResult::NotOpen;
        const char *digits = text + 6;
        bool numeric = strlen(digits) == 4;
        uint32_t value = 0;
        for (size_t i = 0; numeric && i < 4; i++) {
            if (digits[i] < '0' || digits[i] > '9') numeric = false;
            else value = value * 10 + (uint32_t)(digits[i] - '0');
        }
        if (numeric && value == code_) {
            open_ = false;
            return ClaimResult::Accepted;
        }
        attempts_++;
        if (attempts_ >= MAX_ATTEMPTS) open_ = false;
        return ClaimResult::WrongCode;
    }

    // "CLAIM 0421 9:59" for the OLED (needs >= 16 bytes).
    void format_banner(uint32_t now_ms, char *out, size_t cap) {
        uint32_t secs = remaining_ms(now_ms) / 1000;
        snprintf(out, cap, "CLAIM %04lu %lu:%02lu", (unsigned long)code_,
                 (unsigned long)(secs / 60), (unsigned long)(secs % 60));
    }

private:
    bool used_ = false;
    bool open_ = false;
    uint32_t opened_at_ = 0;
    uint32_t code_ = 0;
    uint8_t attempts_ = 0;
};

} // namespace trumapairing
