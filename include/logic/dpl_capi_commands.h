#pragma once

// Hardware-free CapabilitiesAPI v0.5.0 CMD handler exposing RGB-DPL's
// grouped, flagged, and parameterized DPL:-prefixed commands.

#include <capabilities/board.h>
#include <stdint.h>

class DplCommands : public capabilities::CommandHandler {
public:
    uint8_t commandCount() override;
    void commandRecord(uint8_t index, capabilities::CommandRecord& record,
                       capabilities::Span& description) override;
    uint8_t commandArgCount(uint8_t index) override;
    void commandArg(uint8_t index, uint8_t argIndex,
                    capabilities::CommandArgRecord& arg) override;
};
