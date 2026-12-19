#pragma once

// Hardware-free helpers for CAPI line detection, DPL: command prefix
// stripping, and profile bounds clamping.

#include <stdint.h>
#include <string.h>

inline bool isCapiLine(const char* line) {
    return line != nullptr && strncmp(line, "CAPI,", 5) == 0;
}

inline char toUpperAscii(char c) {
    return (c >= 'a' && c <= 'z') ? static_cast<char>(c - ('a' - 'A')) : c;
}

// Skips leading spaces and an optional case-insensitive "DPL:" prefix (plus
// any spaces after the colon). Returns a pointer into `line`.
inline char* stripDplPrefix(char* line) {
    if (line == nullptr) {
        return nullptr;
    }
    while (*line == ' ' || *line == '\t') {
        line++;
    }
    if (toUpperAscii(line[0]) == 'D' &&
        toUpperAscii(line[1]) == 'P' &&
        toUpperAscii(line[2]) == 'L' &&
        line[3] == ':') {
        line += 4;
        while (*line == ' ' || *line == '\t') {
            line++;
        }
    }
    return line;
}

inline uint8_t clampU8(uint8_t val, uint8_t lo, uint8_t hi) {
    if (val < lo) return lo;
    if (val > hi) return hi;
    return val;
}

inline int hexDigitValue(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return 10 + (c - 'a');
    if (c >= 'A' && c <= 'F') return 10 + (c - 'A');
    return -1;
}

// Parses a 6-digit hex RGB color string ("RRGGBB" or "#RRGGBB",
// case-insensitive). Returns false if malformed.
inline bool parseHexRgb(const char* text, uint8_t& r, uint8_t& g, uint8_t& b) {
    if (text == nullptr) {
        return false;
    }
    if (text[0] == '#') {
        text++;
    }
    if (strlen(text) != 6) {
        return false;
    }
    int d[6];
    for (int i = 0; i < 6; i++) {
        d[i] = hexDigitValue(text[i]);
        if (d[i] < 0) {
            return false;
        }
    }
    r = static_cast<uint8_t>((d[0] << 4) | d[1]);
    g = static_cast<uint8_t>((d[2] << 4) | d[3]);
    b = static_cast<uint8_t>((d[4] << 4) | d[5]);
    return true;
}

struct ProfileBounds {
    uint8_t brightness;
    uint8_t animSpeed;
    uint8_t cbiSpeed;
    uint8_t colorScheme;
    uint8_t personality;
    uint8_t ldplMode;
    uint8_t cbiMode;
    uint8_t cslMode;
    uint8_t topBlocksMode;
    uint8_t cslSpeed;
    uint8_t cslBrightness;
};

// Guards against zero or out-of-range values loaded from EEPROM (e.g., animSpeed
// or cbiSpeed == 0 would divide by zero when computing animation timer intervals).
inline void clampProfileBounds(ProfileBounds& p, uint8_t schemeCount, uint8_t persCount,
                               uint8_t topBlocksCount) {
    p.brightness = clampU8(p.brightness, 1, 100);
    p.animSpeed = clampU8(p.animSpeed, 1, 10);
    p.cbiSpeed = clampU8(p.cbiSpeed, 1, 10);
    p.colorScheme = (schemeCount > 0 && p.colorScheme < schemeCount) ? p.colorScheme : 0;
    p.personality = (persCount > 0 && p.personality < persCount) ? p.personality : 0;
    p.ldplMode = (p.ldplMode <= 3) ? p.ldplMode : 0;
    p.cbiMode = (p.cbiMode <= 6) ? p.cbiMode : 0;
    p.cslMode = (p.cslMode <= 7) ? p.cslMode : 0;
    p.topBlocksMode = (topBlocksCount > 0 && p.topBlocksMode < topBlocksCount) ? p.topBlocksMode : 0;
    p.cslSpeed = clampU8(p.cslSpeed, 1, 10);
    p.cslBrightness = clampU8(p.cslBrightness, 1, 100);
}
