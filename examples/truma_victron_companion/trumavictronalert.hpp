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

class LowVoltageLatch {
public:
    LowVoltageLatch(float low_threshold = DEFAULT_LOW_VOLTAGE_THRESHOLD,
                     float clear_threshold = DEFAULT_CLEAR_VOLTAGE_THRESHOLD)
        : low_threshold_(low_threshold), clear_threshold_(clear_threshold) {}

    // Feed a new voltage reading. Returns true EXACTLY on the transition
    // into the low state (i.e. "fire an alert now") -- true only once per
    // excursion, not on every subsequent call while still low. Returns
    // false otherwise, including while already-latched-low on later
    // readings, and while normal/recovering.
    bool update(float voltage) {
        if (!is_low_) {
            if (voltage < low_threshold_) {
                is_low_ = true;
                return true; // fresh transition into low -- alert now
            }
            return false;
        } else {
            // currently latched low -- only clear once voltage has
            // recovered past the (higher) clear threshold.
            if (voltage >= clear_threshold_) {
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
    bool is_low_ = false;
};

} // namespace trumavictronalert
