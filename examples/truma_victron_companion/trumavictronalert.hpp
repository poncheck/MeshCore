#pragma once
// Pure-logic low-voltage alert state machine for Victron readings. No
// Arduino/BLE dependency -- host-testable, same pattern as the rest of
// this project.
//
// Design: a single "fires once per excursion below threshold" latch per
// battery (shunt vs solar-side battery voltage), with hysteresis so a
// voltage bouncing right around the threshold doesn't spam a message
// every poll cycle. The alert re-arms only once voltage has recovered
// above a higher "clear" threshold -- a deliberately wider band than the
// trigger threshold (not symmetric), matching how low-battery monitoring
// is conventionally done (avoid chatter at the boundary).

#include <cstdint>

namespace trumavictronalert {

// Defaults chosen for a 12V lead-acid/LiFePO4 system: most "low battery"
// guidance for 12V systems puts the warning threshold around 12.0-12.2V
// and don't-worry-until-recovered around 12.4V+. These are deliberately
// named constants (not magic numbers inline) so they can be tuned without
// hunting through logic -- NOT independently verified against a specific
// battery chemistry spec, treat as a starting point to adjust once real
// readings are observed.
constexpr float DEFAULT_LOW_VOLTAGE_THRESHOLD = 12.0f;
constexpr float DEFAULT_CLEAR_VOLTAGE_THRESHOLD = 12.4f;

// Companion defaults (2026-12-28, after observing heater-start sag):
// SoC is the primary signal when the SmartShunt provides it; voltage is a
// backup that must stay low for several polls.
constexpr float DEFAULT_LOW_SOC_PERCENT = 30.0f;
constexpr float DEFAULT_CLEAR_SOC_PERCENT = 40.0f;
constexpr uint8_t DEFAULT_SOC_CONSECUTIVE = 2;      // 2 polls (20 min at 10-min polling)
constexpr float DEFAULT_SUSTAINED_LOW_VOLTAGE = 11.8f;
constexpr uint8_t DEFAULT_VOLTAGE_CONSECUTIVE = 3;  // 3 polls (30 min at 10-min polling)

class LowVoltageLatch {
public:
    // required_consecutive: how many consecutive samples below
    // low_threshold are needed to fire (1 = fire on the first one, the
    // original behaviour). Works for any "lower is worse" value: volts or
    // state-of-charge percent.
    LowVoltageLatch(float low_threshold = DEFAULT_LOW_VOLTAGE_THRESHOLD,
                     float clear_threshold = DEFAULT_CLEAR_VOLTAGE_THRESHOLD,
                     uint8_t required_consecutive = 1)
        : low_threshold_(low_threshold), clear_threshold_(clear_threshold),
          required_consecutive_(required_consecutive ? required_consecutive : 1) {}

    // Feed a new voltage reading. Returns true EXACTLY on the transition
    // into the low state (i.e. "fire an alert now") -- true only once per
    // excursion, not on every subsequent call while still low. Returns
    // false otherwise, including while already-latched-low on later
    // readings, and while normal/recovering.
    bool update(float value) {
        if (!is_low_) {
            // Debounce: only a SUSTAINED excursion fires. A single sample
            // below the threshold (e.g. voltage sag while the Combi's blower
            // and glow plug start up -- observed 12.1 V -> 11.5 V within
            // 30 s on a battery at 85 % SoC) is not a flat battery.
            if (value < low_threshold_) {
                if (below_count_ < 255) below_count_++;
                if (below_count_ >= required_consecutive_) {
                    is_low_ = true;
                    below_count_ = 0;
                    return true; // fresh, sustained transition into low -- alert now
                }
            } else {
                below_count_ = 0;
            }
            return false;
        } else {
            // currently latched low -- only clear once voltage has
            // recovered past the (higher) clear threshold.
            if (value >= clear_threshold_) {
                is_low_ = false;
            }
            return false; // never re-fires while already latched, even if
                           // voltage dips further
        }
    }

    bool is_low() const { return is_low_; }

private:
    float low_threshold_;
    float clear_threshold_;
    uint8_t required_consecutive_;
    uint8_t below_count_ = 0;
    bool is_low_ = false;
};

} // namespace trumavictronalert
