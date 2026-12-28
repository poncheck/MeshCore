#pragma once
// Decodes the three LIN broadcast frames CP Plus sends cyclically on a
// live bus -- PID 0x20 ("command status"), PID 0x21 ("status 1"), PID
// 0x22 ("status 2") -- confirmed present on a real bus (762 frames seen
// in a Phase-1 listen-only test, in the recurring cycle
// 0x3C -> 0x3D -> 0x20 -> 0x21 -> 0x22).
//
// Unlike the SID 0xBB main status buffer (trumastatus.hpp, delivered via
// the multi-frame transport layer, requires slave registration first),
// these three PIDs are plain, unaddressed LIN broadcasts -- ANY listener
// on the bus can decode them with zero handshake, zero slave role, zero
// risk of ever writing anything. This makes them the best next read-only
// target: more live status detail without touching the answering logic
// at all.
//
// Port of inetbox.py's InetboxApp.parse_command_status / parse_status_1 /
// parse_status_2 (see inetbox/inetbox.py), field layout and every mapping
// table copied verbatim from that reference -- not reverse-engineered
// independently. Each field's exact meaning is still partially unknown in
// the upstream project itself (several fields are named "unknown_byte_N"
// there too) -- this port preserves that honestly rather than guessing.

#include <cstdint>
#include <cstddef>

namespace trumalivestatus {

// --- PID 0x20: "command status" -------------------------------------

enum class EnergyMixRaw : uint8_t { Electricity, GasOrMix, Unknown };
EnergyMixRaw energy_mix_raw_from_code(uint8_t code);

enum class EnergyMode : uint8_t { Gas, MixElectricity1, MixElectricity2, Unknown };
EnergyMode energy_mode_from_code(uint8_t code);

enum class EnergyMode2 : uint8_t { Gas, Electricity, GasElectricity, Unknown };
EnergyMode2 energy_mode2_from_code(uint8_t code);

enum class VentMode : uint8_t { Off, Eco, High, Vent1, Vent2, Vent3, Vent4, Vent5, Unknown };
VentMode vent_mode_from_code(uint8_t code);

struct CommandStatus {
    double target_temp_room_celsius = 0.0;
    double target_temp_water_celsius = 0.0; // raw decoded temp; map via trumaconv::water_temp_code_to_target if you need the Off/Eco/High/Boost enum
    EnergyMixRaw energy_mix_raw = EnergyMixRaw::Unknown;
    EnergyMode energy_mode = EnergyMode::Unknown;
    EnergyMode2 energy_mode_2 = EnergyMode2::Unknown;
    VentMode vent_mode = VentMode::Unknown;
    uint8_t unknown_byte_6 = 0;
    uint8_t unknown_byte_7 = 0;
};

// `payload` must be exactly 8 bytes (the LIN data field for PID 0x20).
void parse_command_status(const uint8_t payload[8], CommandStatus *out);

// --- PID 0x21: "status 1" (current room/water temps) ----------------

enum class VentOrOperatingStatus : uint8_t { Off, On, OnPlusAirvent, Airvent, Error, FatalError, Unknown };
VentOrOperatingStatus vent_or_operating_status_from_code(uint8_t code);

struct Status1 {
    double current_temp_room_celsius = 0.0;
    double current_temp_water_celsius = 0.0;
    uint8_t unknown_byte_3 = 0;
    uint8_t unknown_byte_4 = 0;
    VentOrOperatingStatus vent_or_operating_status = VentOrOperatingStatus::Unknown;
    uint8_t unknown_byte_6 = 0;
    uint8_t unknown_byte_7 = 0;
};

void parse_status_1(const uint8_t payload[8], Status1 *out);

// --- PID 0x22: "status 2" (supply voltage, display/heating status) --

enum class CpPlusDisplayStatus : uint8_t { HeatingOn, StandbyAcOn, StandbyAcOff, Error, FatalError, BoilerOn, BoilerOff, Unknown };
CpPlusDisplayStatus cp_plus_display_status_from_code(uint8_t code);

enum class HeatingStatus : uint8_t { BoilerEcoDone, BoilerEcoHeating, BoilerHotDone, BoilerHotHeating, Unknown };
HeatingStatus heating_status_from_code(uint8_t code);

enum class HeatingStatus2 : uint8_t { Normal, Error, FatalErrorMaybe, NormalMaybe, Unknown };
HeatingStatus2 heating_status2_from_code(uint8_t code);

struct Status2 {
    double supply_voltage_volts = 0.0; // byte[0] / 10
    CpPlusDisplayStatus display_status = CpPlusDisplayStatus::Unknown;
    HeatingStatus heating_status = HeatingStatus::Unknown;
    HeatingStatus2 heating_status_2 = HeatingStatus2::Unknown;
    uint8_t unknown_byte_4 = 0;
    uint8_t unknown_byte_5 = 0;
    uint8_t unknown_byte_6 = 0;
    uint8_t unknown_byte_7 = 0;
};

void parse_status_2(const uint8_t payload[8], Status2 *out);

// --- Short names for status/chat output (<= 8 chars, never NULL) -------
const char *short_name(EnergyMode2 v);
const char *short_name(VentMode v);
const char *short_name(VentOrOperatingStatus v);
const char *short_name(CpPlusDisplayStatus v);
const char *short_name(HeatingStatus2 v);

} // namespace trumalivestatus
