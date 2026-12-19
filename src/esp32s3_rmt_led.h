#pragma once

// Time-multiplexed native ESP-IDF 5.x RMT TX driver for driving 7 WS2811/WS2812B
// strips on an ESP32-S3 using a single hardware RMT TX channel.
//
// Why this exists instead of FastLED's built-in drivers:
//   - FastLED's default RMT5 driver holds one RMT TX channel per strip, and the
//     ESP32-S3 only has 4 TX channels for our 7 strips.
//   - FastLED 3.10.3's FASTLED_USES_ESP32S3_I2S parallel LCD_CAM driver has a
//     TOCTOU semaphore deadlock in show()/flush_ready(), uninitialized config
//     structs, hijacks GPIO 0, and allocates DMA buffers in Quad-SPI PSRAM
//     where WiFi/ESP-NOW stalls cause TX underruns and solid-white latch-up.
//
// This controller borrows one RMT TX channel, sends each strip sequentially
// from a small static internal-SRAM buffer, switches the GPIO matrix between
// strips with rmt_tx_switch_gpio(), and uses a bounded 50 ms wait timeout so
// it can never deadlock loopTask.

#ifdef ESP32

#include <FastLED.h>
#include <driver/gpio.h>
#include <driver/rmt_encoder.h>
#include <driver/rmt_tx.h>
#include <esp_timer.h>
#include <stddef.h>
#include <stdint.h>

inline void esp32s3RmtPreinitPins(const int* pins, size_t count) {
    for (size_t i = 0; i < count; i++) {
        gpio_num_t g = static_cast<gpio_num_t>(pins[i]);
        gpio_reset_pin(g);
        gpio_set_direction(g, GPIO_MODE_OUTPUT);
        gpio_set_level(g, 0);
    }
}

class Esp32S3RmtBus {
public:
    static Esp32S3RmtBus& instance() {
        static Esp32S3RmtBus bus;
        return bus;
    }

    bool init(int initialPin) {
        if (chan_ && encoder_) {
            return true;
        }
        if (initFailed_) {
            return false;
        }

        const size_t blockChoices[] = {192, 96, 48};
        esp_err_t err = ESP_FAIL;
        for (size_t i = 0; i < 3; i++) {
            rmt_tx_channel_config_t tx_cfg = {};
            tx_cfg.gpio_num = static_cast<gpio_num_t>(initialPin);
            tx_cfg.clk_src = RMT_CLK_SRC_DEFAULT;
            tx_cfg.resolution_hz = 10000000;  // 10 MHz (100 ns per tick)
            tx_cfg.mem_block_symbols = blockChoices[i];
            tx_cfg.trans_queue_depth = 1;
            tx_cfg.intr_priority = 3;
            tx_cfg.flags.with_dma = 0;
            tx_cfg.flags.init_level = 0;
            err = rmt_new_tx_channel(&tx_cfg, &chan_);
            if (err == ESP_OK && chan_) {
                break;
            }
            chan_ = nullptr;
        }

        if (err != ESP_OK || !chan_) {
            initFailed_ = true;
            return false;
        }

        rmt_bytes_encoder_config_t enc_cfg = {};
        enc_cfg.bit0.duration0 = 4;  // 400 ns HIGH
        enc_cfg.bit0.level0 = 1;
        enc_cfg.bit0.duration1 = 8;  // 800 ns LOW
        enc_cfg.bit0.level1 = 0;
        enc_cfg.bit1.duration0 = 8;  // 800 ns HIGH
        enc_cfg.bit1.level0 = 1;
        enc_cfg.bit1.duration1 = 4;  // 400 ns LOW
        enc_cfg.bit1.level1 = 0;
        enc_cfg.flags.msb_first = 1;

        err = rmt_new_bytes_encoder(&enc_cfg, &encoder_);
        if (err != ESP_OK || !encoder_) {
            rmt_del_channel(chan_);
            chan_ = nullptr;
            encoder_ = nullptr;
            initFailed_ = true;
            return false;
        }

        currentPin_ = initialPin;
        return true;
    }

    void beginFrame() {
        if (frameActive_) {
            return;
        }
        frameActive_ = true;
        if (lastFrameEndUs_ != 0) {
            int64_t elapsed = esp_timer_get_time() - lastFrameEndUs_;
            if (elapsed >= 0 && elapsed < kResetLatchUs) {
                delayMicroseconds(static_cast<uint32_t>(kResetLatchUs - elapsed));
            }
        }
    }

    bool transmit(int pin, const uint8_t* bytes, size_t len) {
        if (!bytes || len == 0) {
            return false;
        }
        if (!chan_ || !encoder_) {
            if (!init(pin)) {
                return false;
            }
        }

        if (pin != currentPin_) {
            int prevPin = currentPin_;
            esp_err_t swErr = rmt_tx_switch_gpio(chan_, static_cast<gpio_num_t>(pin), false);
            if (swErr != ESP_OK) {
                return false;
            }
            if (prevPin >= 0) {
                gpio_num_t pg = static_cast<gpio_num_t>(prevPin);
                gpio_set_direction(pg, GPIO_MODE_OUTPUT);
                gpio_set_level(pg, 0);
            }
            currentPin_ = pin;
        }

        if (rmt_enable(chan_) != ESP_OK) {
            return false;
        }

        rmt_transmit_config_t tx_run = {};
        tx_run.loop_count = 0;
        tx_run.flags.eot_level = 0;

        esp_err_t txErr = rmt_transmit(chan_, encoder_, bytes, len, &tx_run);
        if (txErr == ESP_OK) {
            rmt_tx_wait_all_done(chan_, kTxTimeoutMs);
        }

        rmt_disable(chan_);
        return txErr == ESP_OK;
    }

    void endFrame() {
        if (!frameActive_) {
            return;
        }
        frameActive_ = false;
        lastFrameEndUs_ = esp_timer_get_time();
    }

private:
    static constexpr int64_t kResetLatchUs = 300;
    static constexpr int kTxTimeoutMs = 50;

    rmt_channel_handle_t chan_ = nullptr;
    rmt_encoder_handle_t encoder_ = nullptr;
    int currentPin_ = -1;
    int64_t lastFrameEndUs_ = 0;
    bool frameActive_ = false;
    bool initFailed_ = false;
};

template <int DATA_PIN, EOrder RGB_ORDER = GRB>
class Esp32S3RmtController : public CPixelLEDController<RGB_ORDER> {
public:
    void init() override {
        gpio_num_t g = static_cast<gpio_num_t>(DATA_PIN);
        gpio_reset_pin(g);
        gpio_set_direction(g, GPIO_MODE_OUTPUT);
        gpio_set_level(g, 0);
    }

    uint16_t getMaxRefreshRate() const override { return 400; }

protected:
    void* beginShowLeds(int nleds) override {
        void* data = CPixelLEDController<RGB_ORDER>::beginShowLeds(nleds);
        Esp32S3RmtBus::instance().beginFrame();
        return data;
    }

    void showPixels(PixelController<RGB_ORDER>& pixels) override {
        static uint8_t sTxBuf[kMaxLedsPerStrip * 3];

        Esp32S3RmtBus::instance().beginFrame();

        size_t n = 0;
        while (pixels.has(1) && n < kMaxLedsPerStrip) {
            uint8_t b0 = 0;
            uint8_t b1 = 0;
            uint8_t b2 = 0;
            pixels.loadAndScaleRGB(&b0, &b1, &b2);
            sTxBuf[n * 3 + 0] = b0;
            sTxBuf[n * 3 + 1] = b1;
            sTxBuf[n * 3 + 2] = b2;
            n++;
            pixels.advanceData();
            pixels.stepDithering();
        }

        if (n > 0) {
            Esp32S3RmtBus::instance().transmit(DATA_PIN, sTxBuf, n * 3);
        }
    }

    void endShowLeds(void* data) override {
        CPixelLEDController<RGB_ORDER>::endShowLeds(data);
        Esp32S3RmtBus::instance().endFrame();
    }

private:
    static constexpr size_t kMaxLedsPerStrip = 64;
};

#endif  // ESP32
