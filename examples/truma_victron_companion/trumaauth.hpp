#pragma once
// Pure-logic access control for Truma mesh commands: one fixed admin
// pubkey (compiled in, cannot be changed over the air) plus a dynamic
// list of authorized user pubkeys the admin can add/remove at runtime.
// Messages from any OTHER pubkey are to be silently ignored by the
// caller -- this class only answers "is this sender allowed, and at
// what level", it has no Arduino/mesh dependency so it's host-testable.
//
// Design per explicit user requirement: communication happens over
// plain chat messages (not the separate CLI/admin terminal channel),
// so access control must be enforced in the message handler itself --
// anyone's normal chat message could otherwise reach truma_handle_cli_command.

#include <cstdint>
#include <cstddef>
#include <cstring>
#include <array>

namespace trumaauth {

// NOTE: deliberately NOT named PUB_KEY_SIZE -- MeshCore itself defines a
// global preprocessor macro of that exact name (`#define PUB_KEY_SIZE 32`
// in its mesh headers), which would textually replace any
// `trumaauth::PUB_KEY_SIZE` with `trumaauth::32` before the compiler even
// sees the namespace -- a real failure mode, not a hypothetical one.
constexpr size_t KEY_SIZE = 32;
constexpr size_t MAX_ADMINS = 4; // compiled in, comma-separated TRUMA_ADMIN_PUBKEY_HEX
constexpr size_t MAX_USERS = 8; // generous for "a handful of family/crew members", not unbounded

enum class AccessLevel { None, User, Admin };

class AccessControl {
public:
    // `admin_pubkey` must point to KEY_SIZE bytes; this class does
    // not own/copy any lifetime beyond the pointer's -- callers should
    // pass a pointer to storage that outlives this object (e.g. a
    // compiled-in constant array), matching how ContactInfo::id.pub_key
    // is used elsewhere in this codebase (raw pointer comparisons).
    // Multiple compiled-in admins are supported (TRUMA_ADMIN_PUBKEY_HEX is
    // a comma-separated list). set_admin() keeps its old name and now
    // ADDS an admin. Returns false if the admin table is full; re-adding
    // the same key is a no-op (true).
    bool set_admin(const uint8_t *admin_pubkey) { return add_admin(admin_pubkey); }

    bool add_admin(const uint8_t *admin_pubkey) {
        if (is_admin(admin_pubkey)) return true;
        if (admin_count_ >= MAX_ADMINS) return false;
        memcpy(admins_[admin_count_].data(), admin_pubkey, KEY_SIZE);
        admin_count_++;
        return true;
    }

    bool has_admin() const { return admin_count_ > 0; }

    // Returns a pointer to the admin pubkey (KEY_SIZE bytes), valid only
    // if has_admin() is true -- callers must check has_admin() first.
    const uint8_t* admin_pubkey(size_t i = 0) const { return admins_[i].data(); }
    size_t admin_count() const { return admin_count_; }

    AccessLevel check(const uint8_t *pubkey) const {
        if (is_admin(pubkey)) {
            return AccessLevel::Admin;
        }
        for (size_t i = 0; i < user_count_; i++) {
            if (memcmp(pubkey, users_[i].data(), KEY_SIZE) == 0) {
                return AccessLevel::User;
            }
        }
        return AccessLevel::None;
    }

    // Returns true if added (or already present), false if the user
    // list is full. Adding the admin's own key or a duplicate key is a
    // harmless no-op (returns true) rather than an error -- callers
    // don't need to pre-check membership.
    bool add_user(const uint8_t *pubkey) {
        if (is_admin(pubkey)) return true; // already admin
        for (size_t i = 0; i < user_count_; i++) {
            if (memcmp(pubkey, users_[i].data(), KEY_SIZE) == 0) return true; // already present
        }
        if (user_count_ >= MAX_USERS) return false;
        memcpy(users_[user_count_].data(), pubkey, KEY_SIZE);
        user_count_++;
        return true;
    }

    // Returns true if removed, false if the key wasn't in the user list
    // (removing a non-member, or trying to remove the admin, is simply
    // "not removed" -- the admin key is not stored in users_[] at all so
    // it can never be accidentally removed via this path).
    bool remove_user(const uint8_t *pubkey) {
        for (size_t i = 0; i < user_count_; i++) {
            if (memcmp(pubkey, users_[i].data(), KEY_SIZE) == 0) {
                // shift remaining entries down, keep the array dense
                for (size_t j = i; j + 1 < user_count_; j++) {
                    users_[j] = users_[j + 1];
                }
                user_count_--;
                return true;
            }
        }
        return false;
    }

    size_t user_count() const { return user_count_; }
    const uint8_t* user_pubkey(size_t i) const { return users_[i].data(); }

private:
    bool is_admin(const uint8_t *pubkey) const {
        for (size_t i = 0; i < admin_count_; i++) {
            if (memcmp(pubkey, admins_[i].data(), KEY_SIZE) == 0) return true;
        }
        return false;
    }

    std::array<uint8_t, KEY_SIZE> admins_[MAX_ADMINS]{};
    size_t admin_count_ = 0;

    std::array<uint8_t, KEY_SIZE> users_[MAX_USERS]{};
    size_t user_count_ = 0;
};

} // namespace trumaauth
