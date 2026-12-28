#include "trumalivestatus.hpp"
#include "trumaconv.hpp"

namespace trumalivestatus {

EnergyMixRaw energy_mix_raw_from_code(uint8_t code) {
    // ENERGY_MIX_MAPPING = {0x00: "electricity", 0xFA: "gas/mix"}
    switch (code) {
        case 0x00: return EnergyMixRaw::Electricity;
        case 0xFA: return EnergyMixRaw::GasOrMix;
        default: return EnergyMixRaw::Unknown;
    }
}

EnergyMode energy_mode_from_code(uint8_t code) {
    // ENERGY_MODE_MAPPING = {0x00: "gas", 0x09: "mix/electricity 1", 0x12: "mix/electricity 2"}
    switch (code) {
        case 0x00: return EnergyMode::Gas;
        case 0x09: return EnergyMode::MixElectricity1;
        case 0x12: return EnergyMode::MixElectricity2;
        default: return EnergyMode::Unknown;
    }
}

EnergyMode2 energy_mode2_from_code(uint8_t code) {
    // ENERGY_MODE_2_MAPPING = {0x1: "Gas", 0x2: "Electricity", 0x3: "Gas/Electricity"}
    // Caller must mask to the low nibble first (databytes[5] & 0x0F), same as inetbox.py.
    switch (code) {
        case 0x1: return EnergyMode2::Gas;
        case 0x2: return EnergyMode2::Electricity;
        case 0x3: return EnergyMode2::GasElectricity;
        default: return EnergyMode2::Unknown;
    }
}

VentMode vent_mode_from_code(uint8_t code) {
    // VENT_MODE_MAPPING = {0x00:"Off",0xB:"Eco",0xD:"High",0x1:"Vent 1",...0x5:"Vent 5"}
    // Caller must shift first (databytes[5] >> 4), same as inetbox.py.
    switch (code) {
        case 0x00: return VentMode::Off;
        case 0xB: return VentMode::Eco;
        case 0xD: return VentMode::High;
        case 0x1: return VentMode::Vent1;
        case 0x2: return VentMode::Vent2;
        case 0x3: return VentMode::Vent3;
        case 0x4: return VentMode::Vent4;
        case 0x5: return VentMode::Vent5;
        default: return VentMode::Unknown;
    }
}

void parse_command_status(const uint8_t payload[8], CommandStatus *out) {
    // Port of inetbox.py InetboxApp.parse_command_status (PID 0x20):
    //   target_temp_room = temp_code_to_decimal(data[0] | (data[1]&0x0F)<<8)
    //   target_temp_water = water_temp_code_to_string(data[2]<<4 | (data[1]&0xF0)>>4)
    //   energy_mix   = ENERGY_MIX_MAPPING[data[3]]
    //   energy_mode  = ENERGY_MODE_MAPPING[data[4]]
    //   energy_mode_2= ENERGY_MODE_2_MAPPING[data[5] & 0x0F]
    //   vent_mode    = VENT_MODE_MAPPING[data[5] >> 4]
    //   unknown_byte_6/7 = data[6]/data[7] (verbatim, meaning not known upstream either)
    uint16_t room_code = static_cast<uint16_t>(payload[0]) | (static_cast<uint16_t>(payload[1] & 0x0F) << 8);
    uint16_t water_code = (static_cast<uint16_t>(payload[2]) << 4) | ((payload[1] & 0xF0) >> 4);

    out->target_temp_room_celsius = trumaconv::temp_code_to_celsius(room_code);
    out->target_temp_water_celsius = trumaconv::temp_code_to_celsius(water_code);
    out->energy_mix_raw = energy_mix_raw_from_code(payload[3]);
    out->energy_mode = energy_mode_from_code(payload[4]);
    out->energy_mode_2 = energy_mode2_from_code(payload[5] & 0x0F);
    out->vent_mode = vent_mode_from_code(payload[5] >> 4);
    out->unknown_byte_6 = payload[6];
    out->unknown_byte_7 = payload[7];
}

VentOrOperatingStatus vent_or_operating_status_from_code(uint8_t code) {
    // VENT_OR_OPERATING_STATUS = {0x01:"off",0x22:"on + airvent",0x02:"on",
    //                              0x31:"error (?)",0x32:"fatal error",0x21:"airvent (?)"}
    switch (code) {
        case 0x01: return VentOrOperatingStatus::Off;
        case 0x02: return VentOrOperatingStatus::On;
        case 0x22: return VentOrOperatingStatus::OnPlusAirvent;
        case 0x21: return VentOrOperatingStatus::Airvent;
        case 0x31: return VentOrOperatingStatus::Error;
        case 0x32: return VentOrOperatingStatus::FatalError;
        default: return VentOrOperatingStatus::Unknown;
    }
}

void parse_status_1(const uint8_t payload[8], Status1 *out) {
    // Port of inetbox.py InetboxApp.parse_status_1 (PID 0x21):
    //   current_temp_room  = temp_code_to_decimal(data[0] | (data[1]&0x0F)<<8)
    //   current_temp_water = temp_code_to_decimal(data[2]<<4 | (data[1]&0xF0)>>4)
    //   unknown_byte_3/4   = data[3]/data[4] (verbatim)
    //   vent_or_something_status = VENT_OR_OPERATING_STATUS[data[5]]
    //   unknown_byte_6/7   = data[6]/data[7] (verbatim)
    uint16_t room_code = static_cast<uint16_t>(payload[0]) | (static_cast<uint16_t>(payload[1] & 0x0F) << 8);
    uint16_t water_code = (static_cast<uint16_t>(payload[2]) << 4) | ((payload[1] & 0xF0) >> 4);

    out->current_temp_room_celsius = trumaconv::temp_code_to_celsius(room_code);
    out->current_temp_water_celsius = trumaconv::temp_code_to_celsius(water_code);
    out->unknown_byte_3 = payload[3];
    out->unknown_byte_4 = payload[4];
    out->vent_or_operating_status = vent_or_operating_status_from_code(payload[5]);
    out->unknown_byte_6 = payload[6];
    out->unknown_byte_7 = payload[7];
}

CpPlusDisplayStatus cp_plus_display_status_from_code(uint8_t code) {
    // CP_PLUS_DISPLAY_STATUS_MAPPING = {0xF0:"heating on",0x20:"standby ac on",
    //   0x00:"standby ac off",0xD0:"error",0x70:"fatal error",0x50:"boiler on",0x40:"boiler off"}
    switch (code) {
        case 0xF0: return CpPlusDisplayStatus::HeatingOn;
        case 0x20: return CpPlusDisplayStatus::StandbyAcOn;
        case 0x00: return CpPlusDisplayStatus::StandbyAcOff;
        case 0xD0: return CpPlusDisplayStatus::Error;
        case 0x70: return CpPlusDisplayStatus::FatalError;
        case 0x50: return CpPlusDisplayStatus::BoilerOn;
        case 0x40: return CpPlusDisplayStatus::BoilerOff;
        default: return CpPlusDisplayStatus::Unknown;
    }
}

HeatingStatus heating_status_from_code(uint8_t code) {
    // HEATING_STATUS_MAPPING = {0x10:"boiler eco done",0x11:"boiler eco heating",
    //   0x30:"boiler hot done",0x31:"boiler hot heating"}
    switch (code) {
        case 0x10: return HeatingStatus::BoilerEcoDone;
        case 0x11: return HeatingStatus::BoilerEcoHeating;
        case 0x30: return HeatingStatus::BoilerHotDone;
        case 0x31: return HeatingStatus::BoilerHotHeating;
        default: return HeatingStatus::Unknown;
    }
}

HeatingStatus2 heating_status2_from_code(uint8_t code) {
    // HEATING_STATUS_2_MAPPING = {0x04:"normal",0x05:"error",0xFF:"fatal error (?)",0xFE:"normal (?)"}
    switch (code) {
        case 0x04: return HeatingStatus2::Normal;
        case 0x05: return HeatingStatus2::Error;
        case 0xFF: return HeatingStatus2::FatalErrorMaybe;
        case 0xFE: return HeatingStatus2::NormalMaybe;
        default: return HeatingStatus2::Unknown;
    }
}

void parse_status_2(const uint8_t payload[8], Status2 *out) {
    // Port of inetbox.py InetboxApp.parse_status_2 (PID 0x22):
    //   voltage = data[0] / 10  (decimal, one decimal place)
    //   cp_plus_display_status = CP_PLUS_DISPLAY_STATUS_MAPPING[data[1]]
    //   heating_status   = HEATING_STATUS_MAPPING[data[2]]
    //   heating_status_2 = HEATING_STATUS_2_MAPPING[data[3]]
    //   unknown_byte_4..7 = data[4..7] (verbatim)
    out->supply_voltage_volts = static_cast<double>(payload[0]) / 10.0;
    out->display_status = cp_plus_display_status_from_code(payload[1]);
    out->heating_status = heating_status_from_code(payload[2]);
    out->heating_status_2 = heating_status2_from_code(payload[3]);
    out->unknown_byte_4 = payload[4];
    out->unknown_byte_5 = payload[5];
    out->unknown_byte_6 = payload[6];
    out->unknown_byte_7 = payload[7];
}

const char *short_name(EnergyMode2 v) {
    switch (v) {
        case EnergyMode2::Gas: return "gas";
        case EnergyMode2::Electricity: return "el";
        case EnergyMode2::GasElectricity: return "gas+el";
        default: return "?";
    }
}

const char *short_name(VentMode v) {
    switch (v) {
        case VentMode::Off: return "off";
        case VentMode::Eco: return "eco";
        case VentMode::High: return "high";
        case VentMode::Vent1: return "v1";
        case VentMode::Vent2: return "v2";
        case VentMode::Vent3: return "v3";
        case VentMode::Vent4: return "v4";
        case VentMode::Vent5: return "v5";
        default: return "?";
    }
}

const char *short_name(VentOrOperatingStatus v) {
    switch (v) {
        case VentOrOperatingStatus::Off: return "off";
        case VentOrOperatingStatus::On: return "on";
        case VentOrOperatingStatus::OnPlusAirvent: return "on+air";
        case VentOrOperatingStatus::Airvent: return "air";
        case VentOrOperatingStatus::Error: return "ERR";
        case VentOrOperatingStatus::FatalError: return "FATAL";
        default: return "?";
    }
}

const char *short_name(CpPlusDisplayStatus v) {
    switch (v) {
        case CpPlusDisplayStatus::HeatingOn: return "heat";
        case CpPlusDisplayStatus::StandbyAcOn: return "stby+ac";
        case CpPlusDisplayStatus::StandbyAcOff: return "stby";
        case CpPlusDisplayStatus::Error: return "ERR";
        case CpPlusDisplayStatus::FatalError: return "FATAL";
        case CpPlusDisplayStatus::BoilerOn: return "boil";
        case CpPlusDisplayStatus::BoilerOff: return "boiloff";
        default: return "?";
    }
}

const char *short_name(HeatingStatus2 v) {
    switch (v) {
        case HeatingStatus2::Normal: return "ok";
        case HeatingStatus2::Error: return "ERR";
        case HeatingStatus2::FatalErrorMaybe: return "FATAL?";
        case HeatingStatus2::NormalMaybe: return "ok?";
        default: return "?";
    }
}

} // namespace trumalivestatus
