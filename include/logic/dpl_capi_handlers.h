#pragma once

// Hardware-free CapabilitiesAPI v0.5.0 handlers for RGB-DPL:
//   - LIGHT v1 (4 zones: Data Panel, CBI Matrix, LDPL, CSL)
//   - TELEM v1 (5 channels: battery voltage, left/right doors, free heap, reset reason)
//   - PARAM v1 (15 typed configuration parameters)
//   - SYS v1   (STOP, SAVE, RESET, REBOOT)

#include <capabilities/board.h>
#include <stdint.h>

class DplCapiIO {
public:
    // Zone IDs for LIGHT v1.
    static constexpr uint8_t kZoneDataPanel = 0;
    static constexpr uint8_t kZoneCbi = 1;
    static constexpr uint8_t kZoneLdpl = 2;
    static constexpr uint8_t kZoneCsl = 3;
    static constexpr uint8_t kZoneCount = 4;

    // Voltage limit selectors.
    static constexpr uint8_t kLimitRed = 0;
    static constexpr uint8_t kLimitYellow = 1;
    static constexpr uint8_t kLimitGreen = 2;
    static constexpr uint8_t kLimitCharge = 3;

    // Zone power
    virtual bool isZoneOn(uint8_t zone) const = 0;
    virtual void setZonePower(uint8_t zone, bool on) = 0;

    // Brightness (1-100)
    virtual uint8_t masterBrightness() const = 0;
    virtual void setMasterBrightness(uint8_t pct) = 0;
    virtual uint8_t cslBrightness() const = 0;
    virtual void setCslBrightness(uint8_t pct) = 0;

    // RGB colors (0xRRGGBB)
    virtual uint32_t zoneColorRgb(uint8_t zone) const = 0;
    virtual void setZoneColorRgb(uint8_t zone, uint32_t rgb) = 0;

    // Panel animation modes
    virtual uint8_t topBlocksMode() const = 0;
    virtual void setTopBlocksMode(uint8_t mode) = 0;
    virtual uint8_t cbiMode() const = 0;
    virtual void setCbiMode(uint8_t mode) = 0;
    virtual uint8_t ldplMode() const = 0;
    virtual void setLdplMode(uint8_t mode) = 0;
    virtual uint8_t cslMode() const = 0;
    virtual void setCslMode(uint8_t mode) = 0;

    // Config parameters
    virtual uint8_t colorScheme() const = 0;
    virtual void setColorScheme(uint8_t scheme) = 0;
    virtual uint8_t personality() const = 0;
    virtual void setPersonality(uint8_t pers) = 0;
    virtual uint8_t animSpeed() const = 0;
    virtual void setAnimSpeed(uint8_t speed) = 0;
    virtual uint8_t cbiSpeed() const = 0;
    virtual void setCbiSpeed(uint8_t speed) = 0;
    virtual uint8_t cslSpeed() const = 0;
    virtual void setCslSpeed(uint8_t speed) = 0;
    virtual bool bargraphSplit() const = 0;
    virtual void setBargraphSplit(bool split) = 0;
    virtual bool sequenceMode() const = 0;
    virtual void setSequenceMode(bool on) = 0;
    virtual bool voltageMonitorEnabled() const = 0;
    virtual void setVoltageMonitorEnabled(bool on) = 0;
    virtual uint8_t defaultProfile() const = 0;
    virtual void setDefaultProfile(uint8_t slot) = 0;
    virtual int32_t voltageLimitMv(uint8_t which) const = 0;
    virtual void setVoltageLimitMv(uint8_t which, int32_t mv) = 0;

    // Telemetry
    virtual float batteryVolts() const = 0;
    virtual bool leftDoorOpen() const = 0;
    virtual bool rightDoorOpen() const = 0;
    virtual uint32_t freeHeapBytes() const = 0;
    virtual const char* resetReasonText() const = 0;
    virtual bool resetReasonWarning() const = 0;

    // Persistence & System
    virtual bool saveAll() = 0;
    virtual void resetDefaults() = 0;
    virtual void stopAll() = 0;
    virtual void scheduleReboot() = 0;

protected:
    ~DplCapiIO() {}
};

class DplLightHandler : public capabilities::LightHandler {
public:
    explicit DplLightHandler(DplCapiIO& io) : io_(io) {}

    uint8_t lightCount() override;
    void lightRecord(uint8_t index, capabilities::LightRecord& record) override;
    capabilities::Span lightModeName(uint8_t index, uint8_t modeIndex) override;
    capabilities::Result setLightPower(uint8_t index, bool on) override;
    capabilities::Result setLightBrightness(uint8_t index, uint8_t percent) override;
    capabilities::Result setLightColor(uint8_t index, uint32_t rgb) override;
    capabilities::Result setLightMode(uint8_t index, uint8_t modeIndex, bool random) override;

private:
    DplCapiIO& io_;
};

class DplTelemHandler : public capabilities::TelemHandler {
public:
    explicit DplTelemHandler(DplCapiIO& io) : io_(io) {}

    uint8_t telemCount() override;
    void telemRecord(uint8_t index, capabilities::TelemRecord& record) override;

private:
    DplCapiIO& io_;
    char valueBuf_[capabilities::kMaxTelemValueLength + 1] = {};
};

class DplParamHandler : public capabilities::ParamHandler {
public:
    explicit DplParamHandler(DplCapiIO& io) : io_(io) {}

    uint8_t paramCount() override;
    void paramRecord(uint8_t index, capabilities::ParamRecord& record) override;
    capabilities::Span paramOption(uint8_t index, uint8_t optIndex) override;
    capabilities::Result setParam(uint8_t index, capabilities::Span value) override;
    capabilities::Result saveParams() override;
    capabilities::Result resetParams(uint8_t index) override;

private:
    DplCapiIO& io_;
    char valueBuf_[capabilities::kMaxParamValueLength + 1] = {};
};

class DplSystemHandler : public capabilities::SystemHandler {
public:
    explicit DplSystemHandler(DplCapiIO& io) : io_(io) {}

    capabilities::Result stopBoard() override;
    capabilities::Result saveBoard() override;
    capabilities::Result resetBoard() override;
    capabilities::Result rebootBoard() override;

private:
    DplCapiIO& io_;
};
