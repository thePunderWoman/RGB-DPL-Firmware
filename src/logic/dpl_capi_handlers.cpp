#include "logic/dpl_capi_handlers.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

namespace {

using capabilities::ErrorReason;
using capabilities::LightState;
using capabilities::ParamType;
using capabilities::Result;
using capabilities::Span;
using capabilities::TelemType;
using capabilities::kAllItems;

// ---- LIGHT v1 tables ----

static const char* const kTopBlockModes[] = {
    "Classic", "Horizontal", "Paired", "Chaos", "Single",
};
static const char* const kCbiModes[] = {
    "Organic", "ESB", "Rainbow", "Sparkle", "Heart", "Smiley", "Matrix Rain",
};
static const char* const kLdplModes[] = {
    "Breathing", "Rainbow", "Off", "Personality",
};
static const char* const kCslModes[] = {
    "Off", "Default", "Static", "Glow", "Running 1", "Running 2", "Running 3", "Running 4",
};

// ---- PARAM v1 tables ----

static const char* const kSchemeOptions[] = {
    "CLASSIC", "BLUE", "PINK", "GREEN", "CYBERPUNK", "FOREST", "SUNSET", "CUSTOM",
};
static const char* const kPersonalityOptions[] = {
    "NORMAL", "HAPPY", "GRUMPY", "EXCITED", "SLEEPY",
};

static constexpr uint8_t kSchemeOptionCount =
    static_cast<uint8_t>(sizeof(kSchemeOptions) / sizeof(kSchemeOptions[0]));
static constexpr uint8_t kPersonalityOptionCount =
    static_cast<uint8_t>(sizeof(kPersonalityOptions) / sizeof(kPersonalityOptions[0]));

// Default firmware values for PARAM,RESET.
static constexpr uint8_t kDefaultBrightness = 25;
static constexpr uint8_t kDefaultScheme = 0;       // CLASSIC
static constexpr uint8_t kDefaultPersonality = 0;  // NORMAL
static constexpr uint8_t kDefaultAnimSpeed = 5;
static constexpr uint8_t kDefaultCbiSpeed = 3;
static constexpr uint8_t kDefaultCslSpeed = 5;
static constexpr uint8_t kDefaultCslBrightness = 25;
static constexpr bool kDefaultBargraphSplit = false;
static constexpr bool kDefaultSequenceMode = false;
static constexpr bool kDefaultVoltageMon = false;
static constexpr uint8_t kDefaultProfile = 0;
static constexpr int32_t kDefaultLimitRedMv = 11500;
static constexpr int32_t kDefaultLimitYellowMv = 12000;
static constexpr int32_t kDefaultLimitGreenMv = 12500;
static constexpr int32_t kDefaultLimitChargeMv = 13000;

static constexpr uint8_t kParamCount = 15;
static constexpr uint8_t kTelemCount = 5;

static int32_t parseIntSpan(Span s) {
    char buf[24];
    size_t n = s.size < sizeof(buf) - 1 ? s.size : sizeof(buf) - 1;
    if (n > 0) memcpy(buf, s.data, n);
    buf[n] = '\0';
    return static_cast<int32_t>(strtol(buf, nullptr, 10));
}

static uint8_t findOptionIndex(Span value, const char* const* opts, uint8_t count) {
    for (uint8_t i = 0; i < count; i++) {
        if (value.equals(opts[i])) return i;
    }
    return 0xFF;
}

static void resetSingleParam(DplCapiIO& io, uint8_t index) {
    switch (index) {
        case 0: io.setMasterBrightness(kDefaultBrightness); break;
        case 1: io.setColorScheme(kDefaultScheme); break;
        case 2: io.setPersonality(kDefaultPersonality); break;
        case 3: io.setAnimSpeed(kDefaultAnimSpeed); break;
        case 4: io.setCbiSpeed(kDefaultCbiSpeed); break;
        case 5: io.setCslSpeed(kDefaultCslSpeed); break;
        case 6: io.setCslBrightness(kDefaultCslBrightness); break;
        case 7: io.setBargraphSplit(kDefaultBargraphSplit); break;
        case 8: io.setSequenceMode(kDefaultSequenceMode); break;
        case 9: io.setVoltageMonitorEnabled(kDefaultVoltageMon); break;
        case 10: io.setDefaultProfile(kDefaultProfile); break;
        case 11: io.setVoltageLimitMv(DplCapiIO::kLimitRed, kDefaultLimitRedMv); break;
        case 12: io.setVoltageLimitMv(DplCapiIO::kLimitYellow, kDefaultLimitYellowMv); break;
        case 13: io.setVoltageLimitMv(DplCapiIO::kLimitGreen, kDefaultLimitGreenMv); break;
        case 14: io.setVoltageLimitMv(DplCapiIO::kLimitCharge, kDefaultLimitChargeMv); break;
        default: break;
    }
}

}  // namespace

// ============================================================================
// DplLightHandler
// ============================================================================

uint8_t DplLightHandler::lightCount() {
    return DplCapiIO::kZoneCount;
}

void DplLightHandler::lightRecord(uint8_t index, capabilities::LightRecord& record) {
    record = capabilities::LightRecord();
    record.index = index;
    record.state = io_.isZoneOn(index) ? LightState::kOn : LightState::kOff;
    record.hasBrightness = true;
    record.hasMode = true;

    switch (index) {
        case DplCapiIO::kZoneDataPanel:
            record.group = Span::of("Body/DataPanel");
            record.label = Span::of("Data Panel");
            record.flags = Span::of("PBM");
            record.brightness = io_.masterBrightness();
            record.hasColor = false;
            record.mode = io_.topBlocksMode();
            record.modeCount = static_cast<uint8_t>(sizeof(kTopBlockModes) / sizeof(kTopBlockModes[0]));
            break;
        case DplCapiIO::kZoneCbi:
            record.group = Span::of("Body/CBI");
            record.label = Span::of("CBI Matrix");
            record.flags = Span::of("PBCM");
            record.brightness = io_.masterBrightness();
            record.hasColor = true;
            record.color = io_.zoneColorRgb(index) & 0xFFFFFFu;
            record.mode = io_.cbiMode();
            record.modeCount = static_cast<uint8_t>(sizeof(kCbiModes) / sizeof(kCbiModes[0]));
            break;
        case DplCapiIO::kZoneLdpl:
            record.group = Span::of("Body/LDPL");
            record.label = Span::of("Large Data Panel");
            record.flags = Span::of("PBCM");
            record.brightness = io_.masterBrightness();
            record.hasColor = true;
            record.color = io_.zoneColorRgb(index) & 0xFFFFFFu;
            record.mode = io_.ldplMode();
            record.modeCount = static_cast<uint8_t>(sizeof(kLdplModes) / sizeof(kLdplModes[0]));
            break;
        case DplCapiIO::kZoneCsl:
            record.group = Span::of("Body/CSL");
            record.label = Span::of("Coin Slot Logics");
            record.flags = Span::of("PBCM");
            record.brightness = io_.cslBrightness();
            record.hasColor = true;
            record.color = io_.zoneColorRgb(index) & 0xFFFFFFu;
            record.mode = io_.cslMode();
            record.modeCount = static_cast<uint8_t>(sizeof(kCslModes) / sizeof(kCslModes[0]));
            break;
        default:
            break;
    }
}

Span DplLightHandler::lightModeName(uint8_t index, uint8_t modeIndex) {
    switch (index) {
        case DplCapiIO::kZoneDataPanel:
            return modeIndex < (sizeof(kTopBlockModes) / sizeof(kTopBlockModes[0]))
                       ? Span::of(kTopBlockModes[modeIndex])
                       : Span{};
        case DplCapiIO::kZoneCbi:
            return modeIndex < (sizeof(kCbiModes) / sizeof(kCbiModes[0]))
                       ? Span::of(kCbiModes[modeIndex])
                       : Span{};
        case DplCapiIO::kZoneLdpl:
            return modeIndex < (sizeof(kLdplModes) / sizeof(kLdplModes[0]))
                       ? Span::of(kLdplModes[modeIndex])
                       : Span{};
        case DplCapiIO::kZoneCsl:
            return modeIndex < (sizeof(kCslModes) / sizeof(kCslModes[0]))
                       ? Span::of(kCslModes[modeIndex])
                       : Span{};
        default:
            return Span{};
    }
}

Result DplLightHandler::setLightPower(uint8_t index, bool on) {
    if (index == kAllItems) {
        for (uint8_t z = 0; z < DplCapiIO::kZoneCount; z++) {
            io_.setZonePower(z, on);
        }
        return Result::success();
    }
    if (index >= DplCapiIO::kZoneCount) {
        return Result::failure(ErrorReason::kIndex);
    }
    io_.setZonePower(index, on);
    return Result::success();
}

Result DplLightHandler::setLightBrightness(uint8_t index, uint8_t percent) {
    if (percent > 100) {
        return Result::failure(ErrorReason::kRange);
    }
    if (index == kAllItems) {
        if (percent == 0) {
            for (uint8_t z = 0; z < DplCapiIO::kZoneCount; z++) {
                io_.setZonePower(z, false);
            }
        } else {
            io_.setMasterBrightness(percent);
            io_.setCslBrightness(percent);
        }
        return Result::success();
    }
    if (index >= DplCapiIO::kZoneCount) {
        return Result::failure(ErrorReason::kIndex);
    }
    if (percent == 0) {
        io_.setZonePower(index, false);
        return Result::success();
    }
    if (index == DplCapiIO::kZoneCsl) {
        io_.setCslBrightness(percent);
    } else {
        io_.setMasterBrightness(percent);
    }
    return Result::success();
}

Result DplLightHandler::setLightColor(uint8_t index, uint32_t rgb) {
    rgb &= 0xFFFFFFu;
    if (index == kAllItems) {
        io_.setZoneColorRgb(DplCapiIO::kZoneCbi, rgb);
        io_.setZoneColorRgb(DplCapiIO::kZoneLdpl, rgb);
        io_.setZoneColorRgb(DplCapiIO::kZoneCsl, rgb);
        return Result::success();
    }
    if (index == DplCapiIO::kZoneDataPanel) {
        return Result::failure(ErrorReason::kUnknown);
    }
    if (index >= DplCapiIO::kZoneCount) {
        return Result::failure(ErrorReason::kIndex);
    }
    io_.setZoneColorRgb(index, rgb);
    return Result::success();
}

Result DplLightHandler::setLightMode(uint8_t index, uint8_t modeIndex, bool random) {
    if (random) {
        return Result::failure(ErrorReason::kUnknown);
    }
    switch (index) {
        case DplCapiIO::kZoneDataPanel:
            if (modeIndex >= (sizeof(kTopBlockModes) / sizeof(kTopBlockModes[0]))) {
                return Result::failure(ErrorReason::kRange);
            }
            io_.setTopBlocksMode(modeIndex);
            return Result::success();
        case DplCapiIO::kZoneCbi:
            if (modeIndex >= (sizeof(kCbiModes) / sizeof(kCbiModes[0]))) {
                return Result::failure(ErrorReason::kRange);
            }
            io_.setCbiMode(modeIndex);
            return Result::success();
        case DplCapiIO::kZoneLdpl:
            if (modeIndex >= (sizeof(kLdplModes) / sizeof(kLdplModes[0]))) {
                return Result::failure(ErrorReason::kRange);
            }
            io_.setLdplMode(modeIndex);
            return Result::success();
        case DplCapiIO::kZoneCsl:
            if (modeIndex >= (sizeof(kCslModes) / sizeof(kCslModes[0]))) {
                return Result::failure(ErrorReason::kRange);
            }
            io_.setCslMode(modeIndex);
            return Result::success();
        default:
            return Result::failure(ErrorReason::kIndex);
    }
}

// ============================================================================
// DplTelemHandler
// ============================================================================

uint8_t DplTelemHandler::telemCount() {
    return kTelemCount;
}

void DplTelemHandler::telemRecord(uint8_t index, capabilities::TelemRecord& record) {
    record = capabilities::TelemRecord();
    record.index = index;
    record.flags = Span{};

    switch (index) {
        case 0: {
            float v = io_.batteryVolts();
            snprintf(valueBuf_, sizeof(valueBuf_), "%.2f", static_cast<double>(v));
            record.group = Span::of("Power");
            record.key = Span::of("batt_v");
            record.type = TelemType::kDec;
            record.unit = Span::of("V");
            record.label = Span::of("Battery Voltage");
            if (io_.voltageMonitorEnabled()) {
                float redV = static_cast<float>(io_.voltageLimitMv(DplCapiIO::kLimitRed)) / 1000.0f;
                float yellowV = static_cast<float>(io_.voltageLimitMv(DplCapiIO::kLimitYellow)) / 1000.0f;
                if (v < redV) {
                    record.flags = Span::of("F");
                } else if (v < yellowV) {
                    record.flags = Span::of("W");
                }
            }
            record.value = Span::of(valueBuf_);
            break;
        }
        case 1:
            record.group = Span::of("Body/Doors");
            record.key = Span::of("left_door");
            record.type = TelemType::kBool;
            record.unit = Span{};
            record.label = Span::of("Left Door Switch");
            record.value = Span::of(io_.leftDoorOpen() ? "1" : "0");
            break;
        case 2:
            record.group = Span::of("Body/Doors");
            record.key = Span::of("right_door");
            record.type = TelemType::kBool;
            record.unit = Span{};
            record.label = Span::of("Right Door Switch");
            record.value = Span::of(io_.rightDoorOpen() ? "1" : "0");
            break;
        case 3:
            snprintf(valueBuf_, sizeof(valueBuf_), "%lu",
                     static_cast<unsigned long>(io_.freeHeapBytes()));
            record.group = Span::of("System");
            record.key = Span::of("free_heap");
            record.type = TelemType::kInt;
            record.unit = Span::of("B");
            record.label = Span::of("Free Heap");
            record.value = Span::of(valueBuf_);
            break;
        case 4: {
            const char* reason = io_.resetReasonText();
            if (reason == nullptr) reason = "Unknown";
            strncpy(valueBuf_, reason, sizeof(valueBuf_) - 1);
            valueBuf_[sizeof(valueBuf_) - 1] = '\0';
            record.group = Span::of("System");
            record.key = Span::of("reset_reason");
            record.type = TelemType::kStr;
            record.unit = Span{};
            record.flags = Span::of(io_.resetReasonWarning() ? "W" : "");
            record.label = Span::of("Last Reset Reason");
            record.value = Span::of(valueBuf_);
            break;
        }
        default:
            break;
    }
}

// ============================================================================
// DplParamHandler
// ============================================================================

uint8_t DplParamHandler::paramCount() {
    return kParamCount;
}

void DplParamHandler::paramRecord(uint8_t index, capabilities::ParamRecord& record) {
    record = capabilities::ParamRecord();
    record.index = index;
    record.flags = Span{};
    valueBuf_[0] = '\0';

    switch (index) {
        case 0:
            record.group = Span::of("Display");
            record.key = Span::of("brightness");
            record.type = ParamType::kInt;
            record.hasMin = true; record.min = 1;
            record.hasMax = true; record.max = 100;
            snprintf(valueBuf_, sizeof(valueBuf_), "%u", io_.masterBrightness());
            record.value = Span::of(valueBuf_);
            record.label = Span::of("Master Brightness");
            break;
        case 1: {
            uint8_t s = io_.colorScheme();
            record.group = Span::of("Display");
            record.key = Span::of("scheme");
            record.type = ParamType::kEnum;
            record.optCount = kSchemeOptionCount;
            record.value = Span::of(s < kSchemeOptionCount ? kSchemeOptions[s] : kSchemeOptions[0]);
            record.label = Span::of("Color Scheme");
            break;
        }
        case 2: {
            uint8_t p = io_.personality();
            record.group = Span::of("Display");
            record.key = Span::of("personality");
            record.type = ParamType::kEnum;
            record.optCount = kPersonalityOptionCount;
            record.value = Span::of(p < kPersonalityOptionCount ? kPersonalityOptions[p] : kPersonalityOptions[0]);
            record.label = Span::of("Personality");
            break;
        }
        case 3:
            record.group = Span::of("Display");
            record.key = Span::of("anim_speed");
            record.type = ParamType::kInt;
            record.hasMin = true; record.min = 1;
            record.hasMax = true; record.max = 10;
            snprintf(valueBuf_, sizeof(valueBuf_), "%u", io_.animSpeed());
            record.value = Span::of(valueBuf_);
            record.label = Span::of("DPL Speed");
            break;
        case 4:
            record.group = Span::of("Display");
            record.key = Span::of("cbi_speed");
            record.type = ParamType::kInt;
            record.hasMin = true; record.min = 1;
            record.hasMax = true; record.max = 10;
            snprintf(valueBuf_, sizeof(valueBuf_), "%u", io_.cbiSpeed());
            record.value = Span::of(valueBuf_);
            record.label = Span::of("CBI Speed");
            break;
        case 5:
            record.group = Span::of("Display");
            record.key = Span::of("csl_speed");
            record.type = ParamType::kInt;
            record.hasMin = true; record.min = 1;
            record.hasMax = true; record.max = 10;
            snprintf(valueBuf_, sizeof(valueBuf_), "%u", io_.cslSpeed());
            record.value = Span::of(valueBuf_);
            record.label = Span::of("CSL Speed");
            break;
        case 6:
            record.group = Span::of("Display");
            record.key = Span::of("csl_brightness");
            record.type = ParamType::kInt;
            record.hasMin = true; record.min = 1;
            record.hasMax = true; record.max = 100;
            snprintf(valueBuf_, sizeof(valueBuf_), "%u", io_.cslBrightness());
            record.value = Span::of(valueBuf_);
            record.label = Span::of("CSL Brightness");
            break;
        case 7:
            record.group = Span::of("Display");
            record.key = Span::of("bargraph_split");
            record.type = ParamType::kBool;
            record.value = Span::of(io_.bargraphSplit() ? "1" : "0");
            record.label = Span::of("Bargraph Split");
            break;
        case 8:
            record.group = Span::of("Display");
            record.key = Span::of("sequence_mode");
            record.type = ParamType::kBool;
            record.value = Span::of(io_.sequenceMode() ? "1" : "0");
            record.label = Span::of("Sequence Auto-Cycle");
            break;
        case 9:
            record.group = Span::of("Power");
            record.key = Span::of("voltage_mon");
            record.type = ParamType::kBool;
            record.value = Span::of(io_.voltageMonitorEnabled() ? "1" : "0");
            record.label = Span::of("Voltage Monitor");
            break;
        case 10:
            record.group = Span::of("Profiles");
            record.key = Span::of("default_profile");
            record.type = ParamType::kInt;
            record.hasMin = true; record.min = 0;
            record.hasMax = true; record.max = 5;
            snprintf(valueBuf_, sizeof(valueBuf_), "%u", io_.defaultProfile());
            record.value = Span::of(valueBuf_);
            record.label = Span::of("Default Boot Profile");
            break;
        case 11:
            record.group = Span::of("Power");
            record.key = Span::of("limit_red_mv");
            record.type = ParamType::kInt;
            record.flags = Span::of("A");
            record.hasMin = true; record.min = 5000;
            record.hasMax = true; record.max = 30000;
            snprintf(valueBuf_, sizeof(valueBuf_), "%ld",
                     static_cast<long>(io_.voltageLimitMv(DplCapiIO::kLimitRed)));
            record.value = Span::of(valueBuf_);
            record.label = Span::of("Red Voltage Limit (mV)");
            break;
        case 12:
            record.group = Span::of("Power");
            record.key = Span::of("limit_yellow_mv");
            record.type = ParamType::kInt;
            record.flags = Span::of("A");
            record.hasMin = true; record.min = 5000;
            record.hasMax = true; record.max = 30000;
            snprintf(valueBuf_, sizeof(valueBuf_), "%ld",
                     static_cast<long>(io_.voltageLimitMv(DplCapiIO::kLimitYellow)));
            record.value = Span::of(valueBuf_);
            record.label = Span::of("Yellow Limit (mV)");
            break;
        case 13:
            record.group = Span::of("Power");
            record.key = Span::of("limit_green_mv");
            record.type = ParamType::kInt;
            record.flags = Span::of("A");
            record.hasMin = true; record.min = 5000;
            record.hasMax = true; record.max = 30000;
            snprintf(valueBuf_, sizeof(valueBuf_), "%ld",
                     static_cast<long>(io_.voltageLimitMv(DplCapiIO::kLimitGreen)));
            record.value = Span::of(valueBuf_);
            record.label = Span::of("Green Limit (mV)");
            break;
        case 14:
            record.group = Span::of("Power");
            record.key = Span::of("limit_charge_mv");
            record.type = ParamType::kInt;
            record.flags = Span::of("A");
            record.hasMin = true; record.min = 5000;
            record.hasMax = true; record.max = 30000;
            snprintf(valueBuf_, sizeof(valueBuf_), "%ld",
                     static_cast<long>(io_.voltageLimitMv(DplCapiIO::kLimitCharge)));
            record.value = Span::of(valueBuf_);
            record.label = Span::of("Charge Limit (mV)");
            break;
        default:
            break;
    }
}

Span DplParamHandler::paramOption(uint8_t index, uint8_t optIndex) {
    if (index == 1 && optIndex < kSchemeOptionCount) {
        return Span::of(kSchemeOptions[optIndex]);
    }
    if (index == 2 && optIndex < kPersonalityOptionCount) {
        return Span::of(kPersonalityOptions[optIndex]);
    }
    return Span{};
}

Result DplParamHandler::setParam(uint8_t index, Span value) {
    switch (index) {
        case 0:
            io_.setMasterBrightness(static_cast<uint8_t>(parseIntSpan(value)));
            return Result::success();
        case 1: {
            uint8_t s = findOptionIndex(value, kSchemeOptions, kSchemeOptionCount);
            if (s == 0xFF) return Result::failure(ErrorReason::kRange);
            io_.setColorScheme(s);
            return Result::success();
        }
        case 2: {
            uint8_t p = findOptionIndex(value, kPersonalityOptions, kPersonalityOptionCount);
            if (p == 0xFF) return Result::failure(ErrorReason::kRange);
            io_.setPersonality(p);
            return Result::success();
        }
        case 3:
            io_.setAnimSpeed(static_cast<uint8_t>(parseIntSpan(value)));
            return Result::success();
        case 4:
            io_.setCbiSpeed(static_cast<uint8_t>(parseIntSpan(value)));
            return Result::success();
        case 5:
            io_.setCslSpeed(static_cast<uint8_t>(parseIntSpan(value)));
            return Result::success();
        case 6:
            io_.setCslBrightness(static_cast<uint8_t>(parseIntSpan(value)));
            return Result::success();
        case 7:
            io_.setBargraphSplit(value.equals("1"));
            return Result::success();
        case 8:
            io_.setSequenceMode(value.equals("1"));
            return Result::success();
        case 9:
            io_.setVoltageMonitorEnabled(value.equals("1"));
            return Result::success();
        case 10:
            io_.setDefaultProfile(static_cast<uint8_t>(parseIntSpan(value)));
            return Result::success();
        case 11:
            io_.setVoltageLimitMv(DplCapiIO::kLimitRed, parseIntSpan(value));
            return Result::success();
        case 12:
            io_.setVoltageLimitMv(DplCapiIO::kLimitYellow, parseIntSpan(value));
            return Result::success();
        case 13:
            io_.setVoltageLimitMv(DplCapiIO::kLimitGreen, parseIntSpan(value));
            return Result::success();
        case 14:
            io_.setVoltageLimitMv(DplCapiIO::kLimitCharge, parseIntSpan(value));
            return Result::success();
        default:
            return Result::failure(ErrorReason::kIndex);
    }
}

Result DplParamHandler::saveParams() {
    return io_.saveAll() ? Result::success() : Result::failure(ErrorReason::kStorage);
}

Result DplParamHandler::resetParams(uint8_t index) {
    if (index == kAllItems) {
        for (uint8_t i = 0; i < kParamCount; i++) {
            resetSingleParam(io_, i);
        }
        return Result::success();
    }
    if (index >= kParamCount) {
        return Result::failure(ErrorReason::kIndex);
    }
    resetSingleParam(io_, index);
    return Result::success();
}

// ============================================================================
// DplSystemHandler
// ============================================================================

Result DplSystemHandler::stopBoard() {
    io_.stopAll();
    return Result::success();
}

Result DplSystemHandler::saveBoard() {
    return io_.saveAll() ? Result::success() : Result::failure(ErrorReason::kStorage);
}

Result DplSystemHandler::resetBoard() {
    io_.resetDefaults();
    return Result::success();
}

Result DplSystemHandler::rebootBoard() {
    io_.scheduleReboot();
    return Result::success();
}
