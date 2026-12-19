#include <capabilities/board.h>
#include <capabilities/board_link.h>
#include <capabilities/checksum.h>
#include <capabilities/reply.h>
#include <string.h>
#include <unity.h>

#include <set>
#include <string>
#include <vector>

#include "capi_config.h"
#include "logic/dpl_capi_commands.h"
#include "logic/dpl_capi_handlers.h"
#include "logic/dpl_command_prefix.h"

using capabilities::Board;
using capabilities::BoardDescription;
using capabilities::BoardLink;
using capabilities::BoardLinkSink;
using capabilities::ChecksumStatus;
using capabilities::CommandArgRecord;
using capabilities::CommandRecord;
using capabilities::Reply;
using capabilities::ReplyKind;
using capabilities::Span;

namespace {

static const uint8_t kSerialOrigin = 0;
static const uint8_t kSerialPath = 1;
static const uint8_t kMeshPath = 2;

static const BoardDescription kDesc = {
    CAPI_BOARD_ID,
    CAPI_BOARD_NAME,
    CAPI_BOARD_TYPE,
    "6.3.0-ESP32+g1234567",
    "2026-12-19",
    CAPI_DESCRIPTION,
    0,
    CAPI_COMMAND_PREFIXES,
};

struct SentLine {
    uint8_t origin;
    std::string line;
};

class FakeSink : public BoardLinkSink {
public:
    uint32_t currentTime = 0;
    uint16_t delayMs = 120;
    int sendBudget = 1000;
    std::vector<SentLine> sent;

    uint32_t nowMs() override { return currentTime; }

    bool canSend(uint8_t origin) override {
        (void)origin;
        return sendBudget > 0;
    }

    void send(uint8_t origin, const char* line, size_t size) override {
        if (sendBudget > 0) sendBudget--;
        sent.push_back(SentLine{origin, std::string(line, size)});
    }

    uint16_t rollCallDelay() override { return delayMs; }
};

class FakeIO : public DplCapiIO {
public:
    bool zoneOn[4] = {false, false, false, false};
    uint8_t masterBright = 25;
    uint8_t cslBright = 25;
    uint32_t colors[4] = {0, 0xFF0000, 0x0000FF, 0x00FF00};
    uint8_t topMode = 0;
    uint8_t cbiModeVal = 0;
    uint8_t ldplModeVal = 0;
    uint8_t cslModeVal = 1;
    uint8_t scheme = 0;
    uint8_t pers = 0;
    uint8_t animSpd = 5;
    uint8_t cbiSpd = 3;
    uint8_t cslSpd = 5;
    bool split = false;
    bool seq = false;
    bool voltMon = false;
    uint8_t defProf = 0;
    int32_t limits[4] = {11500, 12000, 12500, 13000};
    float volts = 12.60f;
    bool leftOpen = true;
    bool rightOpen = false;
    uint32_t heap = 210000;
    const char* resetText = "Power-on";
    bool resetWarn = false;
    bool saveShouldSucceed = true;
    int saveCalls = 0;
    int resetCalls = 0;
    int stopCalls = 0;
    bool rebootScheduled = false;

    bool isZoneOn(uint8_t z) const override { return z < 4 ? zoneOn[z] : false; }
    void setZonePower(uint8_t z, bool on) override {
        if (z < 4) zoneOn[z] = on;
    }

    uint8_t masterBrightness() const override { return masterBright; }
    void setMasterBrightness(uint8_t pct) override { masterBright = pct; }
    uint8_t cslBrightness() const override { return cslBright; }
    void setCslBrightness(uint8_t pct) override { cslBright = pct; }

    uint32_t zoneColorRgb(uint8_t z) const override { return z < 4 ? colors[z] : 0; }
    void setZoneColorRgb(uint8_t z, uint32_t rgb) override {
        if (z < 4) colors[z] = rgb;
    }

    uint8_t topBlocksMode() const override { return topMode; }
    void setTopBlocksMode(uint8_t m) override { topMode = m; }
    uint8_t cbiMode() const override { return cbiModeVal; }
    void setCbiMode(uint8_t m) override { cbiModeVal = m; }
    uint8_t ldplMode() const override { return ldplModeVal; }
    void setLdplMode(uint8_t m) override { ldplModeVal = m; }
    uint8_t cslMode() const override { return cslModeVal; }
    void setCslMode(uint8_t m) override { cslModeVal = m; }

    uint8_t colorScheme() const override { return scheme; }
    void setColorScheme(uint8_t s) override { scheme = s; }
    uint8_t personality() const override { return pers; }
    void setPersonality(uint8_t p) override { pers = p; }
    uint8_t animSpeed() const override { return animSpd; }
    void setAnimSpeed(uint8_t s) override { animSpd = s; }
    uint8_t cbiSpeed() const override { return cbiSpd; }
    void setCbiSpeed(uint8_t s) override { cbiSpd = s; }
    uint8_t cslSpeed() const override { return cslSpd; }
    void setCslSpeed(uint8_t s) override { cslSpd = s; }
    bool bargraphSplit() const override { return split; }
    void setBargraphSplit(bool s) override { split = s; }
    bool sequenceMode() const override { return seq; }
    void setSequenceMode(bool on) override { seq = on; }
    bool voltageMonitorEnabled() const override { return voltMon; }
    void setVoltageMonitorEnabled(bool on) override { voltMon = on; }
    uint8_t defaultProfile() const override { return defProf; }
    void setDefaultProfile(uint8_t slot) override { defProf = slot; }
    int32_t voltageLimitMv(uint8_t which) const override { return which < 4 ? limits[which] : 0; }
    void setVoltageLimitMv(uint8_t which, int32_t mv) override {
        if (which < 4) limits[which] = mv;
    }

    float batteryVolts() const override { return volts; }
    bool leftDoorOpen() const override { return leftOpen; }
    bool rightDoorOpen() const override { return rightOpen; }
    uint32_t freeHeapBytes() const override { return heap; }
    const char* resetReasonText() const override { return resetText; }
    bool resetReasonWarning() const override { return resetWarn; }

    bool saveAll() override {
        saveCalls++;
        return saveShouldSucceed;
    }
    void resetDefaults() override {
        resetCalls++;
        masterBright = 25;
        scheme = 0;
    }
    void stopAll() override {
        stopCalls++;
        for (int i = 0; i < 4; i++) zoneOn[i] = false;
    }
    void scheduleReboot() override { rebootScheduled = true; }
};

struct TestRig {
    FakeIO io;
    FakeSink sink;
    DplCommands cmds;
    DplLightHandler lights{io};
    DplTelemHandler telem{io};
    DplParamHandler params{io};
    DplSystemHandler sys{io};
    Board board{kDesc, nullptr, &cmds, 42};
    BoardLink link{board, sink};

    TestRig() {
        board.setSystemHandler(&sys);
        board.setLightHandler(&lights);
        board.setTelemHandler(&telem);
        board.setParamHandler(&params);
        board.setCommandPrefixFlags(CAPI_COMMAND_PREFIX_FLAGS);
    }
};

std::string withChecksum(const char* body) {
    char buf[capabilities::kRequestBufferSize];
    size_t len = strlen(body);
    TEST_ASSERT_TRUE(len + 3 < sizeof(buf));
    memcpy(buf, body, len);
    capabilities::writeChecksum(buf, len, buf + len);
    return std::string(buf, len + 3);
}

void assertValidReply(const std::string& line) {
    TEST_ASSERT_TRUE_MESSAGE(line.size() <= capabilities::kMaxReplyLength, line.c_str());
    size_t bodySize = 0;
    TEST_ASSERT_EQUAL_MESSAGE(ChecksumStatus::kValid,
                              capabilities::checkChecksum(line.c_str(), line.size(), bodySize),
                              line.c_str());
    TEST_ASSERT_EQUAL_UINT32_MESSAGE(line.size() - 3, bodySize, line.c_str());
    TEST_ASSERT_TRUE_MESSAGE(line.rfind("CAPI,RGBDPL,", 0) == 0, line.c_str());
    Reply parsed = {};
    TEST_ASSERT_TRUE_MESSAGE(capabilities::parseReply(line.c_str(), line.size(), parsed),
                             line.c_str());
}

void pumpAll(TestRig& rig) {
    int guard = 0;
    while (guard++ < 300) {
        size_t before = rig.sink.sent.size();
        rig.sink.sendBudget = 1;
        rig.link.poll();
        if (rig.sink.sent.size() == before) break;
    }
}

void test_prefix_and_hex_rgb() {
    TEST_ASSERT_TRUE(isCapiLine("CAPI,*,WHO?,A1"));
    TEST_ASSERT_FALSE(isCapiLine("DPL:ALLON"));
    TEST_ASSERT_FALSE(isCapiLine(nullptr));

    char buf1[] = "DPL:CBIMODE 1";
    TEST_ASSERT_EQUAL_STRING("CBIMODE 1", stripDplPrefix(buf1));
    char buf2[] = "  dpl:   SCHEME PINK";
    TEST_ASSERT_EQUAL_STRING("SCHEME PINK", stripDplPrefix(buf2));
    char buf3[] = "ALLON";
    TEST_ASSERT_EQUAL_STRING("ALLON", stripDplPrefix(buf3));

    uint8_t r = 0, g = 0, b = 0;
    TEST_ASSERT_TRUE(parseHexRgb("FF0080", r, g, b));
    TEST_ASSERT_EQUAL_UINT8(0xFF, r);
    TEST_ASSERT_EQUAL_UINT8(0x00, g);
    TEST_ASSERT_EQUAL_UINT8(0x80, b);

    TEST_ASSERT_TRUE(parseHexRgb("#00ff10", r, g, b));
    TEST_ASSERT_EQUAL_UINT8(0x00, r);
    TEST_ASSERT_EQUAL_UINT8(0xFF, g);
    TEST_ASSERT_EQUAL_UINT8(0x10, b);

    TEST_ASSERT_FALSE(parseHexRgb("12345", r, g, b));
    TEST_ASSERT_FALSE(parseHexRgb("1234567", r, g, b));
    TEST_ASSERT_FALSE(parseHexRgb("GGGGGG", r, g, b));
    TEST_ASSERT_FALSE(parseHexRgb(nullptr, r, g, b));
}

void test_clamp_profile_bounds() {
    ProfileBounds bad = {0, 0, 0, 99, 99, 99, 99, 99, 99, 0, 0};
    clampProfileBounds(bad, 8, 5, 5);
    TEST_ASSERT_EQUAL_UINT8(1, bad.brightness);
    TEST_ASSERT_EQUAL_UINT8(1, bad.animSpeed);
    TEST_ASSERT_EQUAL_UINT8(1, bad.cbiSpeed);
    TEST_ASSERT_EQUAL_UINT8(0, bad.colorScheme);
    TEST_ASSERT_EQUAL_UINT8(0, bad.personality);
    TEST_ASSERT_EQUAL_UINT8(0, bad.ldplMode);
    TEST_ASSERT_EQUAL_UINT8(0, bad.cbiMode);
    TEST_ASSERT_EQUAL_UINT8(0, bad.cslMode);
    TEST_ASSERT_EQUAL_UINT8(0, bad.topBlocksMode);
    TEST_ASSERT_EQUAL_UINT8(1, bad.cslSpeed);
    TEST_ASSERT_EQUAL_UINT8(1, bad.cslBrightness);
}

void test_command_templates_and_list() {
    TestRig rig;
    uint8_t count = rig.cmds.commandCount();
    TEST_ASSERT_EQUAL_UINT8(28, count);

    std::set<std::string> seen;
    uint8_t totalArgs = 0;
    for (uint8_t i = 0; i < count; i++) {
        CommandRecord rec = {};
        Span desc = {};
        rig.cmds.commandRecord(i, rec, desc);
        TEST_ASSERT_EQUAL_UINT8(i, rec.index);
        TEST_ASSERT_TRUE(rec.command.size >= 1 && rec.command.size <= capabilities::kMaxCommandLength);
        TEST_ASSERT_TRUE(rec.group.size >= 1 && rec.group.size <= capabilities::kMaxGroupLength);
        TEST_ASSERT_TRUE(desc.size >= 1 && desc.size <= capabilities::kMaxDescriptionLength);
        std::string cmd(rec.command.data, rec.command.size);
        TEST_ASSERT_TRUE_MESSAGE(cmd.rfind("DPL:", 0) == 0, cmd.c_str());
        TEST_ASSERT_TRUE_MESSAGE(seen.insert(cmd).second, cmd.c_str());

        uint8_t ac = rig.cmds.commandArgCount(i);
        totalArgs = static_cast<uint8_t>(totalArgs + ac);
        for (uint8_t a = 0; a < ac; a++) {
            CommandArgRecord arg = {};
            rig.cmds.commandArg(i, a, arg);
            TEST_ASSERT_EQUAL_UINT8(i, arg.commandIndex);
            TEST_ASSERT_EQUAL_UINT8(a, arg.argIndex);
            TEST_ASSERT_TRUE(arg.name.size >= 1 && arg.name.size <= capabilities::kMaxKeyLength);
            TEST_ASSERT_TRUE(arg.detail.size <= capabilities::kMaxArgDetailLength);
        }
    }
    TEST_ASSERT_EQUAL_UINT8(17, totalArgs);

    rig.sink.sendBudget = 1;
    std::string req = withChecksum("CAPI,RGBDPL,CMD,LIST?");
    TEST_ASSERT_TRUE(rig.link.handle(req.c_str(), 1));
    pumpAll(rig);

    // 28 REC + 17 ARG + 28 DESC + 1 END = 74 lines.
    TEST_ASSERT_EQUAL_UINT32(74, rig.sink.sent.size());
    for (const auto& s : rig.sink.sent) {
        assertValidReply(s.line);
    }
    TEST_ASSERT_TRUE(rig.sink.sent.back().line.find(",CMD,END*") != std::string::npos);
}

void test_discovery_caps_v05() {
    TestRig rig;
    std::string req = withChecksum("CAPI,RGBDPL,CAPS?");
    TEST_ASSERT_TRUE(rig.link.handle(req.c_str(), 2));

    std::vector<std::string> caps;
    std::vector<std::pair<std::string, std::string>> prefixes;
    for (const auto& s : rig.sink.sent) {
        assertValidReply(s.line);
        Reply r = {};
        TEST_ASSERT_TRUE(capabilities::parseReply(s.line.c_str(), s.line.size(), r));
        if (r.kind == ReplyKind::kCapability) {
            std::string entry(r.entry.name.data, r.entry.name.size);
            if (r.entry.hasCount) entry += ":" + std::to_string(r.entry.count);
            caps.push_back(entry);
        } else if (r.kind == ReplyKind::kPrefix) {
            prefixes.emplace_back(std::string(r.text.data, r.text.size),
                                  std::string(r.flags.data, r.flags.size));
        }
    }

    TEST_ASSERT_EQUAL_UINT32(5, caps.size());
    TEST_ASSERT_EQUAL_STRING("CMD:28", caps[0].c_str());
    TEST_ASSERT_EQUAL_STRING("SYS", caps[1].c_str());
    TEST_ASSERT_EQUAL_STRING("LIGHT:4", caps[2].c_str());
    TEST_ASSERT_EQUAL_STRING("TELEM:5", caps[3].c_str());
    TEST_ASSERT_EQUAL_STRING("PARAM:15", caps[4].c_str());

    TEST_ASSERT_EQUAL_UINT32(15, prefixes.size());
    TEST_ASSERT_EQUAL_STRING("DPL:", prefixes[0].first.c_str());
    TEST_ASSERT_EQUAL_STRING("I", prefixes[0].second.c_str());
    TEST_ASSERT_EQUAL_STRING("ALLON", prefixes[1].first.c_str());
    TEST_ASSERT_EQUAL_STRING("IW", prefixes[1].second.c_str());
}

void test_light_capability() {
    TestRig rig;
    uint16_t startRev = rig.board.configRev();

    // LIST? returns 4 zones + END.
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,LIST?").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT32(5, rig.sink.sent.size());
    for (const auto& s : rig.sink.sent) assertValidReply(s.line);

    // MODES?,1 returns 7 CBI modes + END.
    rig.sink.sent.clear();
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,MODES?,1").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT32(8, rig.sink.sent.size());
    for (const auto& s : rig.sink.sent) assertValidReply(s.line);
    TEST_ASSERT_TRUE(rig.sink.sent[6].line.find(",LIGHT,MODE,1,6,Matrix Rain*") != std::string::npos);

    // POWER single & all.
    rig.sink.sent.clear();
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,POWER,1,1").c_str(), 1));
    TEST_ASSERT_TRUE(rig.io.zoneOn[1]);
    TEST_ASSERT_FALSE(rig.io.zoneOn[0]);
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,POWER,*,1").c_str(), 1));
    TEST_ASSERT_TRUE(rig.io.zoneOn[0] && rig.io.zoneOn[3]);

    // BRIGHT 0 powers off zone; 60 updates master or CSL.
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,BRIGHT,3,0").c_str(), 1));
    TEST_ASSERT_FALSE(rig.io.zoneOn[3]);
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,BRIGHT,3,60").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT8(60, rig.io.cslBright);
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,BRIGHT,0,80").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT8(80, rig.io.masterBright);

    // COLOR: zone 0 refused with unknown; zone 1 and * succeed.
    rig.sink.sent.clear();
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,COLOR,0,FF00FF").c_str(), 1));
    TEST_ASSERT_TRUE(rig.sink.sent.back().line.find(",LIGHT,ERR,COLOR,0,unknown*") != std::string::npos);
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,COLOR,1,112233").c_str(), 1));
    TEST_ASSERT_EQUAL_HEX32(0x112233, rig.io.colors[1]);
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,COLOR,*,445566").c_str(), 1));
    TEST_ASSERT_EQUAL_HEX32(0x445566, rig.io.colors[2]);
    TEST_ASSERT_EQUAL_HEX32(0x445566, rig.io.colors[3]);

    // MODE: valid, out-of-range, random R refused.
    rig.sink.sent.clear();
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,MODE,2,3").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT8(3, rig.io.ldplModeVal);
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,MODE,2,9").c_str(), 1));
    TEST_ASSERT_TRUE(rig.sink.sent.back().line.find(",LIGHT,ERR,MODE,2,range*") != std::string::npos);
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,LIGHT,MODE,2,R").c_str(), 1));
    TEST_ASSERT_TRUE(rig.sink.sent.back().line.find(",LIGHT,ERR,MODE,2,unknown*") != std::string::npos);

    // LIGHT ops must NOT bump config_rev or set dirty.
    TEST_ASSERT_EQUAL_UINT16(startRev, rig.board.configRev());
    TEST_ASSERT_FALSE(rig.board.dirty());
}

void test_telem_capability() {
    TestRig rig;
    rig.io.voltMon = true;
    rig.io.volts = 11.10f;  // below 11.5V red limit -> F flag
    rig.io.resetText = "Brownout";
    rig.io.resetWarn = true;

    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,TELEM,LIST?").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT32(6, rig.sink.sent.size());
    for (const auto& s : rig.sink.sent) assertValidReply(s.line);
    TEST_ASSERT_TRUE(rig.sink.sent[0].line.find(",batt_v,dec,V,F,11.10,") != std::string::npos);
    TEST_ASSERT_TRUE(rig.sink.sent[4].line.find(",reset_reason,str,,W,Brownout,") != std::string::npos);

    rig.sink.sent.clear();
    rig.io.volts = 11.80f;  // between 11.5V and 12.0V -> W flag
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,TELEM,POLL?").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT32(6, rig.sink.sent.size());
    for (const auto& s : rig.sink.sent) assertValidReply(s.line);
    TEST_ASSERT_TRUE(rig.sink.sent[0].line.find(",TELEM,VAL,0,W,11.80*") != std::string::npos);
}

void test_param_capability() {
    TestRig rig;
    uint16_t startRev = rig.board.configRev();

    // LIST? -> 15 params + END.
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,PARAM,LIST?").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT32(16, rig.sink.sent.size());
    for (const auto& s : rig.sink.sent) assertValidReply(s.line);

    // OPTS?,1 -> 8 schemes + END; OPTS?,2 -> 5 personalities + END.
    rig.sink.sent.clear();
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,PARAM,OPTS?,1").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT32(9, rig.sink.sent.size());
    rig.sink.sent.clear();
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,PARAM,OPTS?,2").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT32(6, rig.sink.sent.size());

    // SET int/enum/bool valid + out-of-range error.
    rig.sink.sent.clear();
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,PARAM,SET,0,75").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT8(75, rig.io.masterBright);
    TEST_ASSERT_TRUE(rig.board.dirty());
    TEST_ASSERT_NOT_EQUAL(startRev, rig.board.configRev());

    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,PARAM,SET,1,PINK").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT8(2, rig.io.scheme);
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,PARAM,SET,7,1").c_str(), 1));
    TEST_ASSERT_TRUE(rig.io.split);

    rig.sink.sent.clear();
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,PARAM,SET,0,150").c_str(), 1));
    TEST_ASSERT_TRUE(rig.sink.sent.back().line.find(",PARAM,ERR,SET,0,range*") != std::string::npos);

    // SAVE failure -> storage error keeps dirty; success clears dirty.
    rig.io.saveShouldSucceed = false;
    rig.sink.sent.clear();
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,PARAM,SAVE").c_str(), 1));
    TEST_ASSERT_TRUE(rig.sink.sent.back().line.find(",PARAM,ERR,SAVE,-,storage*") != std::string::npos);
    TEST_ASSERT_TRUE(rig.board.dirty());

    rig.io.saveShouldSucceed = true;
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,PARAM,SAVE").c_str(), 1));
    TEST_ASSERT_FALSE(rig.board.dirty());

    // RESET single and *.
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,PARAM,RESET,0").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT8(25, rig.io.masterBright);
    TEST_ASSERT_TRUE(rig.board.dirty());
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,PARAM,RESET,*").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT8(0, rig.io.scheme);
    TEST_ASSERT_FALSE(rig.io.split);
}

void test_sys_capability_and_silent_stop() {
    TestRig rig;
    rig.io.zoneOn[0] = rig.io.zoneOn[1] = rig.io.zoneOn[2] = rig.io.zoneOn[3] = true;

    // Broadcast STOP must be silent and stop all zones.
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,*,SYS,STOP").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT32(0, rig.sink.sent.size());
    TEST_ASSERT_EQUAL_INT(1, rig.io.stopCalls);
    TEST_ASSERT_FALSE(rig.io.zoneOn[0] || rig.io.zoneOn[1] || rig.io.zoneOn[2] || rig.io.zoneOn[3]);

    // Unicast STOP replies OK.
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,SYS,STOP").c_str(), 1));
    TEST_ASSERT_EQUAL_UINT32(1, rig.sink.sent.size());
    assertValidReply(rig.sink.sent[0].line);
    TEST_ASSERT_TRUE(rig.sink.sent[0].line.find(",SYS,OK,STOP,-*") != std::string::npos);

    // RESET / SAVE / REBOOT.
    rig.sink.sent.clear();
    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,SYS,RESET").c_str(), 1));
    TEST_ASSERT_EQUAL_INT(1, rig.io.resetCalls);
    TEST_ASSERT_TRUE(rig.board.dirty());

    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,SYS,SAVE").c_str(), 1));
    TEST_ASSERT_EQUAL_INT(1, rig.io.saveCalls);
    TEST_ASSERT_FALSE(rig.board.dirty());

    TEST_ASSERT_TRUE(rig.link.handle(withChecksum("CAPI,RGBDPL,SYS,REBOOT").c_str(), 1));
    TEST_ASSERT_TRUE(rig.io.rebootScheduled);
    TEST_ASSERT_TRUE(rig.sink.sent.back().line.find(",SYS,OK,REBOOT,-*") != std::string::npos);
}

void test_roll_call_delay_dedup_and_path_locking() {
    TestRig rig;
    rig.sink.delayMs = 120;
    rig.sink.currentTime = 1000;

    std::string who = withChecksum("CAPI,*,WHO?,A1");
    TEST_ASSERT_TRUE(rig.link.handle(who.c_str(), 1));
    TEST_ASSERT_EQUAL_UINT8(kMeshPath, rig.link.activePath());
    TEST_ASSERT_EQUAL_UINT32(0, rig.sink.sent.size());

    // Duplicate nonce on serial ignored.
    TEST_ASSERT_TRUE(rig.link.handle(who.c_str(), kSerialOrigin));
    TEST_ASSERT_EQUAL_UINT8(kMeshPath, rig.link.activePath());

    rig.sink.currentTime = 1119;
    rig.link.poll();
    TEST_ASSERT_EQUAL_UINT32(0, rig.sink.sent.size());

    rig.sink.currentTime = 1120;
    rig.link.poll();
    TEST_ASSERT_EQUAL_UINT32(1, rig.sink.sent.size());
    assertValidReply(rig.sink.sent[0].line);
    TEST_ASSERT_TRUE(rig.sink.sent[0].line.find(",CAPS,HERE,A1,1,RGB-DPL Panel Lights,6.3.0-ESP32+g1234567,2026-12-19,42*") != std::string::npos);

    // Non-WHO? on serial while locked to mesh is ignored.
    rig.sink.sent.clear();
    std::string caps = withChecksum("CAPI,RGBDPL,CAPS?");
    TEST_ASSERT_TRUE(rig.link.handle(caps.c_str(), kSerialOrigin));
    TEST_ASSERT_EQUAL_UINT32(0, rig.sink.sent.size());

    // pathLost unlocks serial.
    rig.link.pathLost(kMeshPath);
    TEST_ASSERT_EQUAL_UINT8(BoardLink::kNoPath, rig.link.activePath());
    TEST_ASSERT_TRUE(rig.link.handle(caps.c_str(), kSerialOrigin));
    TEST_ASSERT_TRUE(rig.sink.sent.size() > 0);
    TEST_ASSERT_EQUAL_UINT8(kSerialOrigin, rig.sink.sent[0].origin);
    TEST_ASSERT_EQUAL_UINT8(kMeshPath, kMeshPath);
    TEST_ASSERT_EQUAL_UINT8(kSerialPath, kSerialPath);
}

}  // namespace

void setUp() {}
void tearDown() {}

int main() {
    UNITY_BEGIN();
    RUN_TEST(test_prefix_and_hex_rgb);
    RUN_TEST(test_clamp_profile_bounds);
    RUN_TEST(test_command_templates_and_list);
    RUN_TEST(test_discovery_caps_v05);
    RUN_TEST(test_light_capability);
    RUN_TEST(test_telem_capability);
    RUN_TEST(test_param_capability);
    RUN_TEST(test_sys_capability_and_silent_stop);
    RUN_TEST(test_roll_call_delay_dedup_and_path_locking);
    return UNITY_END();
}
