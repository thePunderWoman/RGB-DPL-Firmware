#include "logic/dpl_capi_commands.h"

namespace {

using capabilities::ArgType;
using capabilities::Span;

struct DplArgDef {
    const char* name;
    ArgType type;
    const char* flags;
    bool hasMin;
    int32_t min;
    bool hasMax;
    int32_t max;
    const char* defaultValue;
    const char* detail;
};

struct DplCommandEntry {
    const char* command;
    const char* description;
    const char* group;
    const char* flags;
    uint8_t argCount;
    const DplArgDef* args;
};

static const DplArgDef kBrightArgs[] = {
    {"pct", ArgType::kInt, "", true, 1, true, 100, "25", "%"},
};

static const DplArgDef kSchemeArgs[] = {
    {"scheme", ArgType::kEnum, "", false, 0, false, 0, "CLASSIC",
     "CLASSIC|BLUE|PINK|GREEN|CYBERPUNK|FOREST|SUNSET"},
};

static const DplArgDef kPersonalityArgs[] = {
    {"pers", ArgType::kEnum, "", false, 0, false, 0, "NORMAL",
     "NORMAL|HAPPY|GRUMPY|EXCITED|SLEEPY"},
};

static const DplArgDef kSpeedArgs[] = {
    {"speed", ArgType::kInt, "", true, 1, true, 10, "5", ""},
};

static const DplArgDef kColorArgs[] = {
    {"section", ArgType::kInt, "", true, 0, true, 12, "0", ""},
    {"rgb", ArgType::kRgb, "", false, 0, false, 0, "0000FF", ""},
};

static const DplArgDef kTopBlocksArgs[] = {
    {"mode", ArgType::kInt, "", true, 0, true, 4, "0", ""},
};

static const DplArgDef kBargraphArgs[] = {
    {"style", ArgType::kEnum, "", false, 0, false, 0, "CLASSIC", "CLASSIC|SPLIT"},
};

static const DplArgDef kCbiModeArgs[] = {
    {"mode", ArgType::kInt, "", true, 0, true, 6, "0", ""},
};

static const DplArgDef kCbiSpeedArgs[] = {
    {"speed", ArgType::kInt, "", true, 1, true, 10, "3", ""},
};

static const DplArgDef kLdplModeArgs[] = {
    {"mode", ArgType::kInt, "", true, 0, true, 3, "0", ""},
};

static const DplArgDef kCslModeArgs[] = {
    {"mode", ArgType::kInt, "", true, 0, true, 7, "1", ""},
};

static const DplArgDef kCslSpeedArgs[] = {
    {"speed", ArgType::kInt, "", true, 1, true, 10, "5", ""},
};

static const DplArgDef kCslBrightArgs[] = {
    {"pct", ArgType::kInt, "", true, 1, true, 100, "25", "%"},
};

static const DplArgDef kProfileSlotArgs[] = {
    {"slot", ArgType::kInt, "", true, 1, true, 5, "1", ""},
};

static const DplArgDef kDefaultSlotArgs[] = {
    {"slot", ArgType::kInt, "", true, 0, true, 5, "0", ""},
};

// Order is each command's stable CAPI index (28 entries).
static const DplCommandEntry kDplCommands[] = {
    // Power (6)
    {"DPL:ALLON", "Turn all LED panels on", "Power", "", 0, nullptr},
    {"DPL:ALLOFF", "Turn all LED panels off", "Power", "", 0, nullptr},
    {"DPL:DPON", "Turn Data Panel and CSL on", "Power", "", 0, nullptr},
    {"DPL:DPOFF", "Turn Data Panel and CSL off", "Power", "", 0, nullptr},
    {"DPL:CBION", "Turn CBI matrix on", "Power", "", 0, nullptr},
    {"DPL:CBIOFF", "Turn CBI matrix off", "Power", "", 0, nullptr},

    // Display (7)
    {"DPL:BRIGHTNESS {pct}", "Set master LED brightness", "Display", "T", 1, kBrightArgs},
    {"DPL:SCHEME {scheme}", "Select global color scheme", "Display", "T", 1, kSchemeArgs},
    {"DPL:PERSONALITY {pers}", "Select animation personality", "Display", "T", 1, kPersonalityArgs},
    {"DPL:SPEED {speed}", "Set DPL animation speed", "Display", "T", 1, kSpeedArgs},
    {"DPL:COLOR {section} {rgb}", "Set custom RGB color for a section", "Display", "T", 2, kColorArgs},
    {"DPL:SEQUENCE ON", "Enable animation auto-cycle", "Display", "", 0, nullptr},
    {"DPL:SEQUENCE OFF", "Disable animation auto-cycle", "Display", "", 0, nullptr},

    // DataPanel (2)
    {"DPL:TOPBLOCKS {mode}", "Set TopBlocks mode (0-4)", "DataPanel", "T", 1, kTopBlocksArgs},
    {"DPL:BARGRAPH {style}", "Set bargraph style", "DataPanel", "T", 1, kBargraphArgs},

    // CBI (4)
    {"DPL:CBIMODE {mode}", "Set CBI display mode (0-6)", "CBI", "T", 1, kCbiModeArgs},
    {"DPL:CBISPEED {speed}", "Set CBI animation speed", "CBI", "T", 1, kCbiSpeedArgs},
    {"DPL:VOLTAGE ON", "Enable CBI voltage monitor", "CBI", "", 0, nullptr},
    {"DPL:VOLTAGE OFF", "Disable CBI voltage monitor", "CBI", "", 0, nullptr},

    // External (4)
    {"DPL:LDPLMODE {mode}", "Set LDPL mode (0-3)", "External", "T", 1, kLdplModeArgs},
    {"DPL:CSLMODE {mode}", "Set CSL mode (0-7)", "External", "T", 1, kCslModeArgs},
    {"DPL:CSLSPEED {speed}", "Set CSL animation speed", "External", "T", 1, kCslSpeedArgs},
    {"DPL:CSLBRIGHTNESS {pct}", "Set CSL relative brightness", "External", "T", 1, kCslBrightArgs},

    // Profiles (3)
    {"DPL:LOAD {slot}", "Load saved EEPROM profile (1-5)", "Profiles", "T", 1, kProfileSlotArgs},
    {"DPL:SAVE {slot}", "Save current settings to profile (1-5)", "Profiles", "TA", 1, kProfileSlotArgs},
    {"DPL:DEFAULT {slot}", "Set boot profile (0 disables auto-load)", "Profiles", "TA", 1, kDefaultSlotArgs},

    // System (2)
    {"DPL:SCANSTRIPS", "Light strips A-G white 3s each to check wiring", "System", "A", 0, nullptr},
    {"DPL:REBOOT", "Reboot the RGB-DPL controller", "System", "AD", 0, nullptr},
};

static constexpr uint8_t kDplCommandCount =
    static_cast<uint8_t>(sizeof(kDplCommands) / sizeof(kDplCommands[0]));

}  // namespace

uint8_t DplCommands::commandCount() {
    return kDplCommandCount;
}

void DplCommands::commandRecord(uint8_t index, capabilities::CommandRecord& record,
                                capabilities::Span& description) {
    if (index >= kDplCommandCount) {
        record.index = index;
        record.hasDuration = false;
        record.durationMs = 0;
        record.command = Span{};
        record.group = Span{};
        record.flags = Span{};
        description = Span{};
        return;
    }

    const DplCommandEntry& entry = kDplCommands[index];
    record.index = index;
    record.hasDuration = false;
    record.durationMs = 0;
    record.command = Span::of(entry.command);
    record.group = Span::of(entry.group);
    record.flags = Span::of(entry.flags);
    description = Span::of(entry.description);
}

uint8_t DplCommands::commandArgCount(uint8_t index) {
    if (index >= kDplCommandCount) {
        return 0;
    }
    return kDplCommands[index].argCount;
}

void DplCommands::commandArg(uint8_t index, uint8_t argIndex,
                             capabilities::CommandArgRecord& arg) {
    if (index >= kDplCommandCount || argIndex >= kDplCommands[index].argCount) {
        arg = capabilities::CommandArgRecord();
        arg.commandIndex = index;
        arg.argIndex = argIndex;
        return;
    }

    const DplArgDef& def = kDplCommands[index].args[argIndex];
    arg.commandIndex = index;
    arg.argIndex = argIndex;
    arg.name = Span::of(def.name);
    arg.type = def.type;
    arg.flags = Span::of(def.flags);
    arg.hasMin = def.hasMin;
    arg.min = def.min;
    arg.hasMax = def.hasMax;
    arg.max = def.max;
    arg.defaultValue = Span::of(def.defaultValue);
    arg.detail = Span::of(def.detail);
}
