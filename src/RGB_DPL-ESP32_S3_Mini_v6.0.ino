/*
 * ============================================================================
 * Enhanced RGB-DPL/CBI/LDPL/CSL Controller v6.0
 * For Printed-Droid R2-D2 Replica Display Systems
 * ============================================================================
 *
 * OVERVIEW:
 * ESP32-S3 build for DPL, CBI, LDPL, and CSL using WS2811/WS2812B LEDs.
 * This is the current mainline version and extends the hardened v5.8 base
 * with a dedicated CSL output and configurable VCC commands.
 *
 * MAIN FEATURES:
 * - Fully addressable RGB control for all panels
 * - DPL, CBI, LDPL, and dedicated CSL support
 * - User profiles, color schemes, and personality modes in EEPROM
 * - Serial CLI plus I2C slave support
 * - Configurable voltage monitor via VM / VL / RR
 * - Watchdog, safer timing, and improved buffer handling
 * - LDPL naming in the current UI / CLI
 *
 * VERSION HISTORY:
 * - v5.7: Added fifth TopBlocks animation mode
 * - v5.8: Hardened ESP32-S3 build with watchdog, safer timing, and better buffers
 * - v6.0: Added CSL output, LDPL naming, and configurable VCC commands
 * - v6.1: Added WCB (Wireless Communication Board) ESP-NOW networking
 * - v6.2: Boots fully dark (no self-test flash); added ALLOFF/ALLON,
 *   CBIOFF/CBION, DPOFF/DPON blackout commands
 * - v6.3: Replaced buggy FastLED S3 I2S driver with time-multiplexed RMT5
 *   driver; fixed TWDT reconfigure, boot EEPROM writes, WCB RX queue, and
 *   frame throttling; added CapabilitiesAPI v0.5.0 (board RGBDPL: LIGHT,
 *   TELEM, PARAM, SYS, CMD templates, BoardLink, I/IW prefixes)
 *
 * VERSION 6.0 CHANGES:
 * - Added dedicated CSL output on GPIO13 with 36 LEDs
 * - Added CSL commands: CSLMODE / CSLSPEED / CSLBRIGHTNESS
 * - Renamed Large Logic to LDPL in the current UI and CLI
 * - Kept LLMODE as compatibility alias
 * - Added VCC configuration commands: VM / VL / RR
 * - Default voltage divider set to 100k / 10k
 * - Default voltage thresholds set to 11.5 / 12.0 / 12.5 / 13.0
 *
 * VERSION 6.1 CHANGES:
 * - Joins a WCB (Wireless Communication Board) ESP-NOW mesh via the WCB_Client
 *   library, so any WCB peer can drive this controller with the same commands
 *   as the serial CLI
 * - Added WCB <oct2> <oct3> <password> <quantity> <deviceID> / WCB OFF command
 *   to configure networking at runtime (saved to EEPROM, applied on reboot)
 * - Advertises itself on the mesh as "RGB-DPL" via WDP so it shows up by name
 *   in ?WDP,LIST / the WCB config tool
 *
 * HARDWARE & PINOUT:
 * - Strip A (8 LEDs, D4):  Bottom white (6) + Large red (2)
 * - Strip B (28 LEDs, D5): VU meter
 * - Strip C (24 LEDs, D6): Blue column (6) + Bargraph (18)
 * - Strip D (18 LEDs, D7): Top yellow (9) + Top green (9)
 * - Strip E (43 LEDs, D8): LDPL
 * - Strip F (23 LEDs, D9): CBI matrix (20) + status (3)
 * - Strip G (36 LEDs, D13): CSL
 * - Inputs: D10 left door, D11 right door, D12 voltage monitor
 *
 * ARDUINO IDE NOTES:
 * - Board: LOLIN S3 Mini or ESP32S3 Dev Module
 * - USB CDC On Boot: Enabled
 * - USB Mode: Hardware CDC and JTAG
 * - Upload Mode: UART0 / Hardware CDC
 * - Flash Size: according to board
 * - Partition Scheme: Default / spiffs is fine
 *
 * SERIAL COMMANDS (9600 baud, newline terminated)
 *
 * --- System & Profiles ---
 * CONFIG, EXIT, RESET/REBOOT, SCANSTRIPS, HELP, STATUS, INFO
 * SAVE <1-5>, LOAD <1-5>, DEFAULT <0-5>
 *
 * --- Global Settings ---
 * BRIGHTNESS <1-100>, SPEED <1-10>, CBISPEED <1-10>
 * SCHEME <name|num>, PERSONALITY <0-4>
 * SEQUENCE <ON|OFF>, VOLTAGE <ON|OFF>
 * VM <0|1>, VL <RED YELLOW GREEN CHARGE>, RR <R1 R2>
 * COLOR <section> <R> <G> <B>
 *
 * --- Panel Modes & Quick Keys ---
 * LDPLMODE <0-3>   (LLMODE kept as alias)
 * CBIMODE <0-6>
 * CSLMODE <0-7>
 * CSLSPEED <1-10>
 * CSLBRIGHTNESS <1-100>
 * BARGRAPH <SPLIT|CLASSIC>
 * TOPBLOCKS <0-4>
 * P0-P4, S0-S7
 *
 * --- Blackout ---
 * ALLOFF, ALLON   (device boots with ALLOFF active; any other command wakes it)
 * CBIOFF, CBION
 * DPOFF, DPON     (Data Panel / LDPL)
 *
 * --- WCB Networking ---
 * WCB <OCT2> <OCT3> <PASSWORD> <QUANTITY> <DEVICEID>
 * WCB OFF
 */



// ============================================================================
// Libraries
// ============================================================================
#include <FastLED.h>
#include <EEPROM.h>
#include <Wire.h>
#include <esp_task_wdt.h>
#include <esp_system.h>
#include <esp_random.h>
#include <freertos/queue.h>
#include <WCB_Client.h>
#include <CapabilitiesAPI.h>
#include <capabilities/board_link.h>

#include "capi_config.h"
#include "esp32s3_rmt_led.h"
#include "logic/dpl_capi_commands.h"
#include "logic/dpl_capi_handlers.h"
#include "logic/dpl_command_prefix.h"

#if __has_include("build_info.h")
#include "build_info.h"
#endif
#ifndef BUILD_FIRMWARE_SUFFIX
#define BUILD_FIRMWARE_SUFFIX ""
#endif
#ifndef BUILD_FIRMWARE_DATE
#define BUILD_FIRMWARE_DATE ""
#endif

// ============================================================================
// System Configuration Constants
// ============================================================================
#define VERSION "6.3.0-ESP32"
#define SYSTEM_VOLTAGE 12

// Watchdog timer (10 seconds)
#define WDT_TIMEOUT 10

// Serial configuration
#define SERIAL_BAUD 9600
#define SERIAL_BUFFER_SIZE 128
#define SERIAL_TIMEOUT_MS 500

// LED frame rate cap (40 FPS active, 2 Hz idle re-blank)
#define LED_FRAME_INTERVAL_MS 25
#define LED_DARK_REFRESH_MS 500

// Animation timing constants
#define TOPBLOCK_BASE_INTERVAL 200
#define BLUE_BASE_INTERVAL 500
#define BARGRAPH_BASE_INTERVAL 200
#define BOTTOM_BASE_INTERVAL 200
#define RED_BASE_INTERVAL 500
#define CBI_BASE_INTERVAL 100
#define CBI_ESB_INTERVAL 800
#define LARGLOGIC_BASE_INTERVAL 15
#define SEQUENCE_INTERVAL 15000

// CBI special patterns
#define SPECIAL_PATTERN_INTERVAL 200

// Startup sequence timing
#define STARTUP_LED_DELAY 5
#define STARTUP_FLASH_DELAY 50

// ============================================================================
// ANSI Color Codes (Fixed escape sequences)
// ============================================================================
#define ANSI_COLOR_RED     "\x1b[31m"
#define ANSI_COLOR_GREEN   "\x1b[32m"
#define ANSI_COLOR_YELLOW  "\x1b[33m"
#define ANSI_COLOR_CYAN    "\x1b[36m"
#define ANSI_STYLE_BOLD    "\x1b[1m"
#define ANSI_COLOR_RESET   "\x1b[0m"

// ============================================================================
// Pin Definitions (Safe pins for ESP32-S3 Mini)
// ============================================================================
#define LEFT_DOOR_PIN  10
#define RIGHT_DOOR_PIN 11
#define ANALOG_INPUT   12

// LED Data Pins
#define DATA_PIN_A 4
#define DATA_PIN_B 5
#define DATA_PIN_C 6
#define DATA_PIN_D 7
#define DATA_PIN_E 8
#define DATA_PIN_F 9
#define DATA_PIN_G 13

// LED Counts per strip
#define NUM_LEDS_A 8
#define NUM_LEDS_B 28
#define NUM_LEDS_C 24
#define NUM_LEDS_D 18
#define NUM_LEDS_E 43
#define NUM_LEDS_F 23
#define NUM_LEDS_G 36
#define TOTAL_LEDS (NUM_LEDS_A + NUM_LEDS_B + NUM_LEDS_C + NUM_LEDS_D + NUM_LEDS_E + NUM_LEDS_F + NUM_LEDS_G)

// CBI Matrix configuration
#define CBI_MATRIX_LEDS 20
#define CBI_STATUS_LEDS 3

// ============================================================================
// Voltage Monitor Configuration (Universal 12V-24V)
// ============================================================================
float GREEN_VCC, YELLOW_VCC, RED_VCC;
#define DEFAULT_VOLTAGE_R1 100000.0f
#define DEFAULT_VOLTAGE_R2 10000.0f
#define DEFAULT_LIMIT_RED 11.5f
#define DEFAULT_LIMIT_YELLOW 12.0f
#define DEFAULT_LIMIT_GREEN 12.5f
#define DEFAULT_LIMIT_CHARGE 13.0f
#define ADC_MAX_VALUE 4095.0f
#define ADC_REFERENCE_VOLTAGE 3.3f

// ============================================================================
// Configuration Enumerations
// ============================================================================
enum ColorScheme { 
    CLASSIC, BLUE, PINK, GREEN, CYBERPUNK, FOREST, SUNSET, CUSTOM, 
    SCHEME_COUNT 
};

enum Personality { 
    NORMAL, HAPPY, GRUMPY, EXCITED, SLEEPY, 
    PERS_COUNT 
};

enum LEDSection { 
    SEC_TOP_YELLOW, SEC_TOP_GREEN, SEC_BLUE_COLUMN, 
    SEC_BARGRAPH_LOW, SEC_BARGRAPH_MID, SEC_BARGRAPH_HIGH, 
    SEC_BOTTOM_WHITE, SEC_RED_LARGE, SEC_VU_METER, 
    SEC_CBI_MATRIX, SEC_CBI_STATUS, SEC_LDPL, SEC_CSL,
    SEC_COUNT 
};

enum TopBlocksMode {
    TOPBLOCKS_CLASSIC = 0,
    TOPBLOCKS_HORIZONTAL = 1,
    TOPBLOCKS_PAIRED = 2,
    TOPBLOCKS_CHAOS = 3,
    TOPBLOCKS_SINGLE = 4,
    TOPBLOCKS_MODE_COUNT = 5
};

// ============================================================================
// Configuration Structures
// ============================================================================
struct UserProfile {
    char name[16];
    uint8_t brightness;
    uint8_t animSpeed;
    uint8_t cbiSpeed;
    uint8_t colorScheme;
    uint8_t personality;
    uint8_t ldplMode;
    uint8_t cbiMode;
    uint8_t cslMode;
    bool bargraphSplit;
    bool sequenceMode;
    bool voltageMonitorEnabled;
    uint8_t topBlocksMode;
    uint8_t cslSpeed;
    uint8_t cslBrightness;
    CRGB customColors[SEC_COUNT];
    uint16_t checksum;
};

struct SystemConfig {
    uint8_t defaultProfile;
    uint16_t bootCount;
    float voltageR1;
    float voltageR2;
    float limitRed;
    float limitYellow;
    float limitGreen;
    float limitCharge;
    bool monitorVccEnabled;
    bool wcbEnabled;
    uint8_t wcbOct2;
    uint8_t wcbOct3;
    char wcbPassword[40];
    uint8_t wcbQuantity;
    uint8_t wcbDeviceID;
    uint16_t checksum;
};

// ============================================================================
// PROGMEM Data (Patterns & Lookup Tables) - CORRECTED SIZES
// ============================================================================
const int8_t SMILEY_PATTERN[20] PROGMEM = { 
    0, 1, 1, 1, 0, 
    1, 0, 0, 0, 1, 
    1, 1, 0, 1, 1, 
    0, 0, 1, 0, 0
};

const int8_t HEART_PATTERN[20] PROGMEM = { 
    0, 1, 0, 1, 0, 
    1, 1, 1, 1, 1, 
    1, 1, 1, 1, 1, 
    0, 1, 1, 1, 0
};

const int8_t ESB_PATTERNS[28][20] PROGMEM = {
    {0,0,0,0,0, 0,0,0,0,0, 0,0,0,1,0, 0,0,0,1,0},
    {0,0,0,0,0, 0,0,0,0,0, 0,0,0,1,0, 0,0,0,0,0},
    {0,0,0,0,0, 0,0,0,1,0, 0,0,0,1,0, 0,0,0,0,0},
    {1,0,0,0,0, 0,0,0,1,0, 0,0,0,1,0, 1,1,0,0,0},
    {0,0,0,1,0, 0,0,0,1,0, 0,0,0,1,0, 1,1,0,0,0},
    {0,0,0,1,0, 0,0,0,1,0, 0,0,0,1,0, 0,1,0,0,0},
    {0,0,0,1,0, 0,0,0,1,0, 0,0,0,1,0, 0,0,0,0,0},
    {0,0,0,1,0, 0,0,0,0,0, 0,0,0,1,0, 0,0,0,1,0},
    {0,0,0,1,0, 0,0,1,1,0, 0,0,0,0,0, 0,0,1,1,0},
    {0,0,0,0,0, 0,0,0,1,0, 0,0,0,0,0, 0,0,0,0,0},
    {0,0,0,0,0, 0,0,0,0,0, 0,0,0,1,0, 0,0,0,0,0},
    {0,0,0,0,0, 0,0,0,1,0, 0,0,0,1,0, 0,0,0,0,0},
    {0,0,0,0,0, 0,0,0,1,0, 0,0,0,0,0, 0,0,0,1,0},
    {1,0,0,0,0, 0,0,0,1,0, 0,0,0,1,0, 1,0,1,1,0},
    {1,0,0,0,0, 0,1,0,1,0, 0,0,0,1,0, 1,0,1,0,0},
    {1,0,0,0,0, 0,1,0,1,0, 0,0,0,1,0, 1,0,0,0,0},
    {1,0,0,0,0, 0,0,1,0,0, 0,0,0,1,0, 1,1,0,0,0},
    {1,0,0,0,0, 0,0,0,1,0, 0,0,0,1,0, 1,1,0,0,0},
    {0,0,0,0,0, 0,0,0,1,0, 0,0,0,0,0, 0,0,0,0,0},
    {1,0,0,0,0, 0,0,0,1,0, 0,0,0,1,0, 0,1,1,0,0},
    {1,0,0,0,0, 1,0,0,0,0, 0,1,0,1,0, 0,0,0,0,0},
    {0,0,0,0,0, 0,0,1,0,0, 0,1,0,1,1, 0,1,0,0,0},
    {0,0,0,0,0, 0,0,0,1,1, 0,1,0,1,1, 0,1,0,0,0},
    {0,0,0,0,0, 0,0,0,1,0, 0,1,0,1,1, 0,1,0,0,0},
    {1,0,0,0,1, 0,0,1,0,0, 0,1,0,0,1, 0,1,0,0,0},
    {0,0,0,0,0, 0,0,0,0,0, 0,0,0,0,1, 0,0,0,0,0},
    {0,0,0,0,0, 0,0,0,1,0, 0,1,0,0,1, 0,1,0,0,0},
    {0,0,0,0,0, 0,0,0,1,0, 0,1,0,0,1, 0,1,0,0,0}
};

// Personality parameters: [speed_mult*10, cbi_mult*10, hue_shift, organic_offset]
const int8_t PERSONALITY_PARAMS[][4] PROGMEM = { 
    {10, 10, 0, 4},    // NORMAL
    {15, 12, 30, 5},   // HAPPY
    {5, 8, -30, 3},    // GRUMPY
    {20, 15, 0, 6},    // EXCITED
    {3, 5, -60, 2}     // SLEEPY
};

// Color scheme names for help menu
const char scheme_name_0[] PROGMEM = "CLASSIC";
const char scheme_name_1[] PROGMEM = "BLUE";
const char scheme_name_2[] PROGMEM = "PINK";
const char scheme_name_3[] PROGMEM = "GREEN";
const char scheme_name_4[] PROGMEM = "CYBERPUNK";
const char scheme_name_5[] PROGMEM = "FOREST";
const char scheme_name_6[] PROGMEM = "SUNSET";
const char scheme_name_7[] PROGMEM = "CUSTOM";

const char* const SCHEME_NAMES[] PROGMEM = {
    scheme_name_0, scheme_name_1, scheme_name_2, scheme_name_3,
    scheme_name_4, scheme_name_5, scheme_name_6, scheme_name_7
};

// ============================================================================
// Reset Reason Diagnostics
// ============================================================================
// Captured once at boot, printed to Serial and exposed via INFO. The one way
// to tell a brownout (power sag — the usual cause of a strip stuck solid
// white with no serial response, see the LED-init-first comment in setup())
// apart from a watchdog panic or a normal power-on, after the fact.
esp_reset_reason_t gBootResetReason;

const __FlashStringHelper* resetReasonString(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_POWERON:  return F("Power-on");
        case ESP_RST_EXT:      return F("External pin reset");
        case ESP_RST_SW:       return F("Software reset (RESET/REBOOT command)");
        case ESP_RST_PANIC:    return F("Panic / exception");
        case ESP_RST_INT_WDT:  return F("Interrupt watchdog");
        case ESP_RST_TASK_WDT: return F("Task watchdog (a loop() call hung)");
        case ESP_RST_WDT:      return F("Other watchdog");
        case ESP_RST_BROWNOUT: return F("Brownout (power sag under load)");
        case ESP_RST_SDIO:     return F("SDIO reset");
        default:                return F("Unknown");
    }
}

const char* resetReasonShort(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_POWERON:  return "Power-on";
        case ESP_RST_EXT:      return "External reset";
        case ESP_RST_SW:       return "Software reset";
        case ESP_RST_PANIC:    return "Panic/exception";
        case ESP_RST_INT_WDT:  return "Interrupt WDT";
        case ESP_RST_TASK_WDT: return "Task WDT";
        case ESP_RST_WDT:      return "Other WDT";
        case ESP_RST_BROWNOUT: return "Brownout";
        case ESP_RST_SDIO:     return "SDIO reset";
        default:               return "Unknown";
    }
}

bool resetReasonIsWarning(esp_reset_reason_t reason) {
    switch (reason) {
        case ESP_RST_PANIC:
        case ESP_RST_INT_WDT:
        case ESP_RST_TASK_WDT:
        case ESP_RST_WDT:
        case ESP_RST_BROWNOUT:
            return true;
        default:
            return false;
    }
}

// ============================================================================
// Global Variables & Objects
// ============================================================================
CRGB leds_a[NUM_LEDS_A];
CRGB leds_b[NUM_LEDS_B];
CRGB leds_c[NUM_LEDS_C];
CRGB leds_d[NUM_LEDS_D];
CRGB leds_e[NUM_LEDS_E];
CRGB leds_f[NUM_LEDS_F];
CRGB leds_g[NUM_LEDS_G];

UserProfile currentProfile;
SystemConfig sysConfig;
bool configMode = false;
CRGB colorTable[SEC_COUNT];

// Blackout state — device boots fully dark (no self-test flash, no animation)
// and only lights up once a real command is received. Each panel group has
// its own independent flag (rather than one shared master switch) so CBIOFF/
// CBION and DPOFF/DPON only ever affect their own panel, never each other or
// the rest of the display.
//
// On this build, "Data Panel" (DPOFF/DPON) = strips A-D — the physical Data
// Panel door (bottom white/red, VU meter, blue column/bargraph, top yellow/
// green) — which is why blackoutRest, not blackoutLDPL, is what those
// commands touch. blackoutRest also covers CSL (strip G), which has no
// dedicated on/off command of its own; harmless since this build has no CSL
// panel installed. blackoutLDPL covers strip E (LDPL/"Large Logic"), a
// separate, currently-unpopulated panel this build doesn't have — it's still
// wired up (LDPLMODE, ALLOFF/ALLON) for builds that do have it installed.
bool blackoutCBI = true;
bool blackoutLDPL = true;
bool blackoutRest = true;
bool blackoutCSL = true;

// Animation state variables
uint8_t gHue = 0;
uint8_t lHue = 0;
uint8_t esbCounter = 0;
byte bargraphData[2] = {3, 3};

// Serial command buffer
char serialBuffer[SERIAL_BUFFER_SIZE];
byte serialBufferPos = 0;
bool isWaitingForCommand = false;
uint32_t lastSerialActivityTime = 0;

// I2C with critical section protection (CORRECTED for ISR use)
portMUX_TYPE i2cMux = portMUX_INITIALIZER_UNLOCKED;
volatile uint8_t i2cCommand = 0;
volatile bool i2cCommandReady = false;

// WCB networking — commands arrive on the ESP-NOW/WiFi task, not loop(), so
// they're pushed into a FreeRTOS queue and drained on loopTask.
struct WcbRxItem {
    uint8_t senderID;
    char command[SERIAL_BUFFER_SIZE];
};
WCB_Client* wcbClient = nullptr;
QueueHandle_t wcbRxQueue = nullptr;
static const UBaseType_t WCB_RX_QUEUE_DEPTH = 8;

// CapabilitiesAPI (CAPI) — served on both USB Serial and WCB mesh.
static const uint8_t kCapiSerialOrigin = 0;
capabilities::Board* capiBoard = nullptr;
capabilities::BoardLink* capiLink = nullptr;
static uint32_t lastMeshCapiSendMs = 0;
static const uint32_t kMeshCapiSpacingMs = 10;
uint8_t activeProfileSlot = 0;
bool pendingReboot = false;
uint32_t rebootAtMs = 0;

// EEPROM availability flag (false if EEPROM.begin() failed; runs in RAM).
bool eepromReady = false;

// LED refresh throttling state.
bool wasAllDark = true;
uint32_t lastLedShowMs = 0;

inline void markSettingsChanged() {
    if (capiBoard) capiBoard->settingsChanged();
}

inline void markSettingsSaved() {
    if (capiBoard) capiBoard->settingsSaved();
}

// ============================================================================
// Overflow-Safe Timer Class
// ============================================================================
class Timer {
private:
    uint32_t lastTime;
    uint32_t interval;
    
public:
    Timer(uint32_t ms) : lastTime(0), interval(ms) {}
    
    void setInterval(uint32_t ms) {
        interval = ms;
    }
    
    // Overflow-safe timer check
    bool ready() {
        uint32_t currentTime = millis();
        uint32_t elapsed = currentTime - lastTime;
        
        if (elapsed >= interval) {
            lastTime = currentTime;
            return true;
        }
        return false;
    }
    
    void reset() {
        lastTime = millis();
    }
};

// Animation timers
Timer topBlockTimer(TOPBLOCK_BASE_INTERVAL);
Timer blueTimer(BLUE_BASE_INTERVAL);
Timer bargraphTimer(BARGRAPH_BASE_INTERVAL);
Timer bottomTimer(BOTTOM_BASE_INTERVAL);
Timer redTimer(RED_BASE_INTERVAL);
Timer cbiTimer(CBI_BASE_INTERVAL);
Timer ldplTimer(LARGLOGIC_BASE_INTERVAL);
Timer cslTimer(80);
Timer sequenceTimer(SEQUENCE_INTERVAL);

// ============================================================================
// EEPROM Management
// ============================================================================
#define EEPROM_MAGIC 0xDEAD
#define EEPROM_SYS_ADDR 0
#define EEPROM_PROFILE_ADDR(x) (sizeof(SystemConfig) + ((x) * sizeof(UserProfile)))
const int EEPROM_SIZE = sizeof(SystemConfig) + (5 * sizeof(UserProfile));

uint16_t calculateChecksum(void* data, size_t size) {
    uint16_t sum = 0;
    uint8_t* bytes = (uint8_t*)data;
    for (size_t i = 0; i < size - 2; i++) {
        sum += bytes[i];
    }
    return sum ^ EEPROM_MAGIC;
}

bool saveSystemConfig() {
    if (!eepromReady) {
        return false;
    }
    sysConfig.checksum = calculateChecksum(&sysConfig, sizeof(SystemConfig));
    EEPROM.put(EEPROM_SYS_ADDR, sysConfig);
    return EEPROM.commit();
}

bool loadSystemConfig() {
    EEPROM.get(EEPROM_SYS_ADDR, sysConfig);
    
    if (sysConfig.checksum != calculateChecksum(&sysConfig, sizeof(SystemConfig))) {
        Serial.println(F("System config invalid, initializing defaults"));
        sysConfig.defaultProfile = 0;
        sysConfig.bootCount = 1;
        sysConfig.voltageR1 = DEFAULT_VOLTAGE_R1;
        sysConfig.voltageR2 = DEFAULT_VOLTAGE_R2;
        sysConfig.limitRed = DEFAULT_LIMIT_RED;
        sysConfig.limitYellow = DEFAULT_LIMIT_YELLOW;
        sysConfig.limitGreen = DEFAULT_LIMIT_GREEN;
        sysConfig.limitCharge = DEFAULT_LIMIT_CHARGE;
        sysConfig.monitorVccEnabled = false;
        sysConfig.wcbEnabled = false;
        sysConfig.wcbOct2 = 0;
        sysConfig.wcbOct3 = 0;
        sysConfig.wcbPassword[0] = '\0';
        sysConfig.wcbQuantity = 0;
        sysConfig.wcbDeviceID = 0;
        return saveSystemConfig();
    }

    // Do not write EEPROM on normal valid boot: avoids flash wear and brownout
    // corruption risk during power-up.
    return true;
}

// Forward declarations
void applyProfile();
void updateColorTable();

bool loadProfile(uint8_t profileNum) {
    if (profileNum >= 5) {
        Serial.println(F("ERROR: Invalid profile number"));
        return false;
    }
    
    UserProfile temp;
    EEPROM.get(EEPROM_PROFILE_ADDR(profileNum), temp);
    
    if (temp.checksum == calculateChecksum(&temp, sizeof(UserProfile))) {
        ProfileBounds bounds = {
            temp.brightness,
            temp.animSpeed,
            temp.cbiSpeed,
            temp.colorScheme,
            temp.personality,
            temp.ldplMode,
            temp.cbiMode,
            temp.cslMode,
            temp.topBlocksMode,
            temp.cslSpeed,
            temp.cslBrightness
        };
        clampProfileBounds(bounds, SCHEME_COUNT, PERS_COUNT, TOPBLOCKS_MODE_COUNT);
        temp.brightness = bounds.brightness;
        temp.animSpeed = bounds.animSpeed;
        temp.cbiSpeed = bounds.cbiSpeed;
        temp.colorScheme = bounds.colorScheme;
        temp.personality = bounds.personality;
        temp.ldplMode = bounds.ldplMode;
        temp.cbiMode = bounds.cbiMode;
        temp.cslMode = bounds.cslMode;
        temp.topBlocksMode = bounds.topBlocksMode;
        temp.cslSpeed = bounds.cslSpeed;
        temp.cslBrightness = bounds.cslBrightness;
        temp.name[sizeof(temp.name) - 1] = '\0';

        currentProfile = temp;
        currentProfile.voltageMonitorEnabled = sysConfig.monitorVccEnabled;
        activeProfileSlot = profileNum;
        applyProfile();
        Serial.print(F("Loaded profile "));
        Serial.println(profileNum + 1);
        return true;
    } else {
        Serial.print(F("Profile "));
        Serial.print(profileNum + 1);
        Serial.println(F(" is empty or corrupted"));
        return false;
    }
}

bool saveProfile(uint8_t profileNum) {
    if (profileNum >= 5) {
        Serial.println(F("ERROR: Invalid profile number"));
        return false;
    }
    if (!eepromReady) {
        Serial.println(F("ERROR: EEPROM unavailable"));
        return false;
    }
    
    currentProfile.checksum = calculateChecksum(&currentProfile, sizeof(UserProfile));
    EEPROM.put(EEPROM_PROFILE_ADDR(profileNum), currentProfile);
    
    if (EEPROM.commit()) {
        activeProfileSlot = profileNum;
        markSettingsSaved();
        Serial.print(F("Saved to profile "));
        Serial.println(profileNum + 1);
        return true;
    } else {
        Serial.println(F("ERROR: EEPROM commit failed"));
        return false;
    }
}

void initDefaultProfile() {
    strcpy(currentProfile.name, "Default");
    currentProfile.brightness = 25;
    currentProfile.animSpeed = 5;
    currentProfile.cbiSpeed = 3;
    currentProfile.colorScheme = CLASSIC;
    currentProfile.personality = NORMAL;
    currentProfile.ldplMode = 0;
    currentProfile.cbiMode = 0;
    currentProfile.cslMode = 1;
    currentProfile.bargraphSplit = false;
    currentProfile.topBlocksMode = TOPBLOCKS_CLASSIC;
    currentProfile.sequenceMode = false;
    currentProfile.voltageMonitorEnabled = sysConfig.monitorVccEnabled;
    currentProfile.cslSpeed = 5;
    currentProfile.cslBrightness = 25;
    memset(currentProfile.customColors, 0, sizeof(currentProfile.customColors));
    applyProfile();
}

// ============================================================================
// Color Management
// ============================================================================
void updateColorTable() {
    // Apply base color scheme
    switch (currentProfile.colorScheme) {
        case CLASSIC:
            colorTable[SEC_TOP_YELLOW] = CRGB::Yellow;
            colorTable[SEC_TOP_GREEN] = CRGB::Green;
            colorTable[SEC_BLUE_COLUMN] = CRGB::Blue;
            colorTable[SEC_BARGRAPH_LOW] = CRGB::Green;
            colorTable[SEC_BARGRAPH_MID] = CRGB::Yellow;
            colorTable[SEC_BARGRAPH_HIGH] = CRGB::Red;
            colorTable[SEC_BOTTOM_WHITE] = CRGB::White;
            colorTable[SEC_RED_LARGE] = CRGB::Red;
            colorTable[SEC_CBI_MATRIX] = CRGB::Red;
            colorTable[SEC_CBI_STATUS] = CRGB::Red;
            colorTable[SEC_LDPL] = CRGB::Blue;
            colorTable[SEC_CSL] = CRGB::Blue;
            break;
            
        case BLUE:
            colorTable[SEC_TOP_YELLOW] = CRGB::Cyan;
            colorTable[SEC_TOP_GREEN] = CRGB::Blue;
            colorTable[SEC_BLUE_COLUMN] = CRGB::DeepSkyBlue;
            colorTable[SEC_BARGRAPH_LOW] = CRGB::Blue;
            colorTable[SEC_BARGRAPH_MID] = CRGB::Cyan;
            colorTable[SEC_BARGRAPH_HIGH] = CRGB::White;
            colorTable[SEC_BOTTOM_WHITE] = CRGB::LightBlue;
            colorTable[SEC_RED_LARGE] = CRGB::Blue;
            colorTable[SEC_CBI_MATRIX] = CRGB::Blue;
            colorTable[SEC_CBI_STATUS] = CRGB::White;
            colorTable[SEC_LDPL] = CRGB::DeepSkyBlue;
            colorTable[SEC_CSL] = CRGB::Blue;
            break;
            
        case PINK:
            colorTable[SEC_TOP_YELLOW] = CRGB::HotPink;
            colorTable[SEC_TOP_GREEN] = CRGB::Magenta;
            colorTable[SEC_BLUE_COLUMN] = CRGB::DeepPink;
            colorTable[SEC_BARGRAPH_LOW] = CRGB::HotPink;
            colorTable[SEC_BARGRAPH_MID] = CRGB::DeepPink;
            colorTable[SEC_BARGRAPH_HIGH] = CRGB::Magenta;
            colorTable[SEC_BOTTOM_WHITE] = CRGB::HotPink;
            colorTable[SEC_RED_LARGE] = CRGB::DeepPink;
            colorTable[SEC_CBI_MATRIX] = CRGB::Magenta;
            colorTable[SEC_CBI_STATUS] = CRGB::HotPink;
            colorTable[SEC_LDPL] = CRGB::Magenta;
            colorTable[SEC_CSL] = CRGB::DeepPink;
            break;
            
        case GREEN:
            colorTable[SEC_TOP_YELLOW] = CRGB::YellowGreen;
            colorTable[SEC_TOP_GREEN] = CRGB::Green;
            colorTable[SEC_BLUE_COLUMN] = CRGB::SeaGreen;
            colorTable[SEC_BARGRAPH_LOW] = CRGB::DarkGreen;
            colorTable[SEC_BARGRAPH_MID] = CRGB::Green;
            colorTable[SEC_BARGRAPH_HIGH] = CRGB::Lime;
            colorTable[SEC_BOTTOM_WHITE] = CRGB::PaleGreen;
            colorTable[SEC_RED_LARGE] = CRGB::ForestGreen;
            colorTable[SEC_CBI_MATRIX] = CRGB::Green;
            colorTable[SEC_CBI_STATUS] = CRGB::Lime;
            colorTable[SEC_LDPL] = CRGB::SeaGreen;
            colorTable[SEC_CSL] = CRGB::Green;
            break;
            
        case CYBERPUNK:
            colorTable[SEC_TOP_YELLOW] = CRGB::Magenta;
            colorTable[SEC_TOP_GREEN] = CRGB::Purple;
            colorTable[SEC_BLUE_COLUMN] = CRGB::Cyan;
            colorTable[SEC_BARGRAPH_LOW] = CRGB::DeepPink;
            colorTable[SEC_BARGRAPH_MID] = CRGB::Cyan;
            colorTable[SEC_BARGRAPH_HIGH] = CRGB::Yellow;
            colorTable[SEC_BOTTOM_WHITE] = CRGB::LightCyan;
            colorTable[SEC_RED_LARGE] = CRGB::Magenta;
            colorTable[SEC_CBI_MATRIX] = CRGB::Cyan;
            colorTable[SEC_CBI_STATUS] = CRGB::Yellow;
            colorTable[SEC_LDPL] = CRGB::Cyan;
            colorTable[SEC_CSL] = CRGB::DeepPink;
            break;
            
        case FOREST:
            colorTable[SEC_TOP_YELLOW] = CRGB::Orange;
            colorTable[SEC_TOP_GREEN] = CRGB::DarkGreen;
            colorTable[SEC_BLUE_COLUMN] = CRGB::SeaGreen;
            colorTable[SEC_BARGRAPH_LOW] = CRGB::Green;
            colorTable[SEC_BARGRAPH_MID] = CRGB::Brown;
            colorTable[SEC_BARGRAPH_HIGH] = CRGB::Orange;
            colorTable[SEC_BOTTOM_WHITE] = CRGB::LightGoldenrodYellow;
            colorTable[SEC_RED_LARGE] = CRGB::DarkOrange;
            colorTable[SEC_CBI_MATRIX] = CRGB::DarkGreen;
            colorTable[SEC_CBI_STATUS] = CRGB::Orange;
            colorTable[SEC_LDPL] = CRGB::DarkGreen;
            colorTable[SEC_CSL] = CRGB::Orange;
            break;
            
        case SUNSET:
            colorTable[SEC_TOP_YELLOW] = CRGB::OrangeRed;
            colorTable[SEC_TOP_GREEN] = CRGB::DarkViolet;
            colorTable[SEC_BLUE_COLUMN] = CRGB::Orange;
            colorTable[SEC_BARGRAPH_LOW] = CRGB::Orange;
            colorTable[SEC_BARGRAPH_MID] = CRGB::Red;
            colorTable[SEC_BARGRAPH_HIGH] = CRGB::DarkViolet;
            colorTable[SEC_BOTTOM_WHITE] = CRGB::Gold;
            colorTable[SEC_RED_LARGE] = CRGB::OrangeRed;
            colorTable[SEC_CBI_MATRIX] = CRGB::DarkViolet;
            colorTable[SEC_CBI_STATUS] = CRGB::OrangeRed;
            colorTable[SEC_LDPL] = CRGB::DarkViolet;
            colorTable[SEC_CSL] = CRGB::Orange;
            break;
            
        case CUSTOM:
            memcpy(colorTable, currentProfile.customColors, sizeof(colorTable));
            break;
    }
    
    // Apply personality hue shift
    int8_t persParams[4];
    memcpy_P(persParams, PERSONALITY_PARAMS[currentProfile.personality], sizeof(persParams));
    int8_t hueShift = persParams[2];
    
    if (hueShift != 0) {
        for (int i = 0; i < SEC_COUNT; i++) {
            CHSV hsv = rgb2hsv_approximate(colorTable[i]);
            hsv.h = (uint8_t)((int16_t)hsv.h + hueShift);
            colorTable[i] = hsv;
        }
    }
}

void applyProfile() {
    // Only update brightness if it changed
    static uint8_t lastBrightness = 255;
    if (currentProfile.brightness != lastBrightness) {
        FastLED.setBrightness(map(currentProfile.brightness, 1, 100, 10, 255));
        lastBrightness = currentProfile.brightness;
    }
    updateColorTable();
}

// ============================================================================
// I2C Handler (CORRECTED - Using Critical Sections for ISR)
// ============================================================================
void i2cReceiveEvent(int bytes) {
    if (Wire.available()) {
        portENTER_CRITICAL_ISR(&i2cMux);
        i2cCommand = Wire.read();
        i2cCommandReady = true;
        portEXIT_CRITICAL_ISR(&i2cMux);
    }
}

void processI2CCommand() {
    // The flag was already reset in a thread-safe way in loop()
    // Future: Add I2C command handling here using the value of 'i2cCommand'
}

// ============================================================================
// WCB Networking & CapabilitiesAPI Sink
// ============================================================================
// Called on the ESP-NOW/WiFi task whenever a command arrives from a WCB peer.
// Keep this minimal: no Serial I/O, no blocking — enqueue for loopTask.
void onWcbCommand(uint8_t senderID, const char* command) {
    if (wcbRxQueue == nullptr || command == nullptr) {
        return;
    }

    size_t len = strlen(command);
    while (len > 0 && (command[len - 1] == '\r' || command[len - 1] == '\n')) {
        len--;
    }
    if (len == 0) {
        return;
    }

    WcbRxItem item;
    item.senderID = senderID;
    if (len >= sizeof(item.command)) {
        len = sizeof(item.command) - 1;
    }
    memcpy(item.command, command, len);
    item.command[len] = '\0';
    xQueueSend(wcbRxQueue, &item, 0);
}

float readBatteryVolts() {
    int rawValue = analogRead(ANALOG_INPUT);
    float vout = (rawValue * ADC_REFERENCE_VOLTAGE) / ADC_MAX_VALUE;
    float divider = sysConfig.voltageR2 / (sysConfig.voltageR1 + sysConfig.voltageR2);
    if (divider <= 0.0f) return 0.0f;
    return vout / divider;
}

class FirmwareCapiIO : public DplCapiIO {
public:
    bool isZoneOn(uint8_t zone) const override {
        switch (zone) {
            case kZoneDataPanel: return !blackoutRest;
            case kZoneCbi:       return !blackoutCBI;
            case kZoneLdpl:      return !blackoutLDPL;
            case kZoneCsl:       return !blackoutCSL;
            default:             return false;
        }
    }

    void setZonePower(uint8_t zone, bool on) override {
        switch (zone) {
            case kZoneDataPanel: blackoutRest = !on; break;
            case kZoneCbi:       blackoutCBI = !on; break;
            case kZoneLdpl:      blackoutLDPL = !on; break;
            case kZoneCsl:       blackoutCSL = !on; break;
            default:             break;
        }
    }

    uint8_t masterBrightness() const override { return currentProfile.brightness; }
    void setMasterBrightness(uint8_t pct) override {
        currentProfile.brightness = clampU8(pct, 1, 100);
        applyProfile();
    }

    uint8_t cslBrightness() const override { return currentProfile.cslBrightness; }
    void setCslBrightness(uint8_t pct) override {
        currentProfile.cslBrightness = clampU8(pct, 1, 100);
    }

    uint32_t zoneColorRgb(uint8_t zone) const override {
        LEDSection sec = zoneSection(zone);
        const CRGB& c = colorTable[sec];
        return (static_cast<uint32_t>(c.r) << 16) |
               (static_cast<uint32_t>(c.g) << 8) |
               static_cast<uint32_t>(c.b);
    }

    void setZoneColorRgb(uint8_t zone, uint32_t rgb) override {
        LEDSection sec = zoneSection(zone);
        if (currentProfile.colorScheme != CUSTOM) {
            memcpy(currentProfile.customColors, colorTable, sizeof(currentProfile.customColors));
        }
        currentProfile.customColors[sec] = CRGB(
            static_cast<uint8_t>((rgb >> 16) & 0xFF),
            static_cast<uint8_t>((rgb >> 8) & 0xFF),
            static_cast<uint8_t>(rgb & 0xFF));
        currentProfile.colorScheme = CUSTOM;
        applyProfile();
    }

    uint8_t topBlocksMode() const override { return currentProfile.topBlocksMode; }
    void setTopBlocksMode(uint8_t mode) override {
        if (mode < TOPBLOCKS_MODE_COUNT) currentProfile.topBlocksMode = mode;
    }

    uint8_t cbiMode() const override { return currentProfile.cbiMode; }
    void setCbiMode(uint8_t mode) override {
        if (mode <= 6) currentProfile.cbiMode = mode;
    }

    uint8_t ldplMode() const override { return currentProfile.ldplMode; }
    void setLdplMode(uint8_t mode) override {
        if (mode <= 3) currentProfile.ldplMode = mode;
    }

    uint8_t cslMode() const override { return currentProfile.cslMode; }
    void setCslMode(uint8_t mode) override {
        if (mode <= 7) currentProfile.cslMode = mode;
    }

    uint8_t colorScheme() const override { return currentProfile.colorScheme; }
    void setColorScheme(uint8_t scheme) override {
        if (scheme < SCHEME_COUNT) {
            currentProfile.colorScheme = scheme;
            applyProfile();
        }
    }

    uint8_t personality() const override { return currentProfile.personality; }
    void setPersonality(uint8_t pers) override {
        if (pers < PERS_COUNT) {
            currentProfile.personality = pers;
            applyProfile();
        }
    }

    uint8_t animSpeed() const override { return currentProfile.animSpeed; }
    void setAnimSpeed(uint8_t speed) override { currentProfile.animSpeed = clampU8(speed, 1, 10); }

    uint8_t cbiSpeed() const override { return currentProfile.cbiSpeed; }
    void setCbiSpeed(uint8_t speed) override { currentProfile.cbiSpeed = clampU8(speed, 1, 10); }

    uint8_t cslSpeed() const override { return currentProfile.cslSpeed; }
    void setCslSpeed(uint8_t speed) override { currentProfile.cslSpeed = clampU8(speed, 1, 10); }

    bool bargraphSplit() const override { return currentProfile.bargraphSplit; }
    void setBargraphSplit(bool split) override { currentProfile.bargraphSplit = split; }

    bool sequenceMode() const override { return currentProfile.sequenceMode; }
    void setSequenceMode(bool on) override { currentProfile.sequenceMode = on; }

    bool voltageMonitorEnabled() const override { return currentProfile.voltageMonitorEnabled; }
    void setVoltageMonitorEnabled(bool on) override {
        currentProfile.voltageMonitorEnabled = on;
        sysConfig.monitorVccEnabled = on;
    }

    uint8_t defaultProfile() const override { return sysConfig.defaultProfile; }
    void setDefaultProfile(uint8_t slot) override {
        if (slot <= 5) sysConfig.defaultProfile = slot;
    }

    int32_t voltageLimitMv(uint8_t which) const override {
        switch (which) {
            case kLimitRed:    return static_cast<int32_t>(sysConfig.limitRed * 1000.0f + 0.5f);
            case kLimitYellow: return static_cast<int32_t>(sysConfig.limitYellow * 1000.0f + 0.5f);
            case kLimitGreen:  return static_cast<int32_t>(sysConfig.limitGreen * 1000.0f + 0.5f);
            case kLimitCharge: return static_cast<int32_t>(sysConfig.limitCharge * 1000.0f + 0.5f);
            default:           return 0;
        }
    }

    void setVoltageLimitMv(uint8_t which, int32_t mv) override {
        float volts = static_cast<float>(mv) / 1000.0f;
        switch (which) {
            case kLimitRed:    sysConfig.limitRed = volts; break;
            case kLimitYellow: sysConfig.limitYellow = volts; break;
            case kLimitGreen:  sysConfig.limitGreen = volts; break;
            case kLimitCharge: sysConfig.limitCharge = volts; break;
            default:           break;
        }
    }

    float batteryVolts() const override { return readBatteryVolts(); }
    bool leftDoorOpen() const override { return digitalRead(LEFT_DOOR_PIN) == LOW; }
    bool rightDoorOpen() const override { return digitalRead(RIGHT_DOOR_PIN) == LOW; }
    uint32_t freeHeapBytes() const override { return ESP.getFreeHeap(); }
    const char* resetReasonText() const override { return resetReasonShort(gBootResetReason); }
    bool resetReasonWarning() const override { return resetReasonIsWarning(gBootResetReason); }

    bool saveAll() override {
        bool sysOk = saveSystemConfig();
        bool profOk = saveProfile(activeProfileSlot);
        return sysOk && profOk;
    }

    void resetDefaults() override {
        sysConfig.limitRed = DEFAULT_LIMIT_RED;
        sysConfig.limitYellow = DEFAULT_LIMIT_YELLOW;
        sysConfig.limitGreen = DEFAULT_LIMIT_GREEN;
        sysConfig.limitCharge = DEFAULT_LIMIT_CHARGE;
        sysConfig.monitorVccEnabled = false;
        sysConfig.defaultProfile = 0;
        initDefaultProfile();
    }

    void stopAll() override {
        blackoutCBI = true;
        blackoutLDPL = true;
        blackoutRest = true;
        blackoutCSL = true;
    }

    void scheduleReboot() override {
        pendingReboot = true;
        rebootAtMs = millis() + 200;
    }

private:
    static LEDSection zoneSection(uint8_t zone) {
        switch (zone) {
            case kZoneCbi:  return SEC_CBI_MATRIX;
            case kZoneLdpl: return SEC_LDPL;
            case kZoneCsl:  return SEC_CSL;
            default:        return SEC_TOP_YELLOW;
        }
    }
};

class FirmwareCapiSink : public capabilities::BoardLinkSink {
public:
    uint32_t nowMs() override { return millis(); }

    bool canSend(uint8_t origin) override {
        if (origin == kCapiSerialOrigin) {
            return Serial.availableForWrite() >= static_cast<int>(capabilities::kReplyBufferSize) + 2;
        }
        return wcbClient != nullptr && (millis() - lastMeshCapiSendMs) >= kMeshCapiSpacingMs;
    }

    void send(uint8_t origin, const char* line, size_t size) override {
        if (origin == kCapiSerialOrigin) {
            Serial.write(reinterpret_cast<const uint8_t*>(line), size);
            Serial.write('\n');
            return;
        }
        if (wcbClient == nullptr || size > capabilities::kMaxReplyLength) {
            return;
        }
        char buf[capabilities::kReplyBufferSize];
        memcpy(buf, line, size);
        buf[size] = '\0';
        lastMeshCapiSendMs = millis();
        wcbClient->send(origin, buf);
    }

    uint16_t rollCallDelay() override {
        return static_cast<uint16_t>(esp_random() % 251);
    }
};

FirmwareCapiIO capiIO;
FirmwareCapiSink capiSink;
DplCommands dplCommands;
DplLightHandler dplLights(capiIO);
DplTelemHandler dplTelem(capiIO);
DplParamHandler dplParams(capiIO);
DplSystemHandler dplSystem(capiIO);

// ============================================================================
// Help & Status Display
// ============================================================================
void printHelp() {
    Serial.println(F(""));
    Serial.println(ANSI_STYLE_BOLD ANSI_COLOR_CYAN "=== R2-D2 Display Controller v6.0 ===" ANSI_COLOR_RESET);
    Serial.println(F("Syntax: COMMAND <parameter>"));
    
    Serial.println(ANSI_STYLE_BOLD ANSI_COLOR_YELLOW "\n== SYSTEM ==" ANSI_COLOR_RESET);
    Serial.println(F("  CONFIG              - Enter configuration mode"));
    Serial.println(F("  EXIT                - Exit configuration mode"));
    Serial.println(F("  RESET / REBOOT      - Restart the controller"));
    Serial.println(F("  SCANSTRIPS          - Light strips A-G solid white, 3s each, to identify wiring"));
    Serial.println(F("  HELP                - Show this help"));
    Serial.println(F("  STATUS              - Display current settings"));
    Serial.println(F("  INFO                - System information & diagnostics"));
    Serial.println(F("  SAVE <1-5>          - Save current settings to profile"));
    Serial.println(F("  LOAD <1-5>          - Load settings from profile"));
    Serial.println(F("  DEFAULT <0-5>       - Set boot profile (0=disabled)"));
    
    Serial.println(ANSI_STYLE_BOLD ANSI_COLOR_YELLOW "\n== GLOBAL SETTINGS ==" ANSI_COLOR_RESET);
    Serial.println(F("  BRIGHTNESS <1-100>  - Master brightness"));
    Serial.println(F("  SPEED <1-10>        - DPL animation speed"));
    Serial.println(F("  CBISPEED <1-10>     - CBI animation speed"));
    Serial.println(F("  SEQUENCE <ON|OFF>   - Auto-cycle animations"));
    Serial.println(F("  VOLTAGE <ON|OFF>    - CBI voltage monitor"));
    Serial.println(F("  VM <0|1>            - Global VCC monitor enable"));
    Serial.println(F("  VL <R Y G C>        - VCC limits red/yellow/green/charge"));
    Serial.println(F("  RR <R1 R2>          - Voltage divider resistor values"));
    Serial.println(F("  PERSONALITY <0-4>   - 0:Normal 1:Happy 2:Grumpy 3:Excited 4:Sleepy"));
    Serial.println(F("  SCHEME <name|num>   - Color scheme (see list below)"));
    Serial.println(F("  COLOR <s r g b>     - Custom section color (0-12; 11=LDPL, 12=CSL)"));
    
    Serial.println(ANSI_STYLE_BOLD ANSI_COLOR_YELLOW "\n-- Color Schemes --" ANSI_COLOR_RESET);
    for (int i = 0; i < SCHEME_COUNT; i++) {
        const char* namePtr = (const char*)pgm_read_ptr(&SCHEME_NAMES[i]);
        Serial.print(F("  "));
        Serial.print(i);
        Serial.print(F(": "));
        Serial.println(namePtr);  // Direct print from PROGMEM - more efficient
    }
    
    Serial.println(ANSI_STYLE_BOLD ANSI_COLOR_YELLOW "\n== PANEL MODES ==" ANSI_COLOR_RESET);
    Serial.println(F("  LDPLMODE <0-3>      - LDPL (0:Breathe 1:Rainbow 2:Off 3:Personality)"));
    Serial.println(F("  LLMODE <0-3>        - Legacy alias for LDPLMODE"));
    Serial.println(F("  CBIMODE <0-6>       - CBI Display (0:Organic 1:ESB 2:Rainbow...)"));
    Serial.println(F("  CSLMODE <0-7>       - CSL (0:Off 1:Default 2:Static 3:Glow 4-7:Running)"));
    Serial.println(F("  CSLSPEED <1-10>     - CSL animation speed"));
    Serial.println(F("  CSLBRIGHTNESS <1-100> - CSL relative brightness"));
    Serial.println(F("  BARGRAPH <SPLIT|CLASSIC> - Bargraph style"));
    Serial.println(F("  TOPBLOCKS <0-4>     - 0:Classic 1:Horizontal 2:Paired 3:Chaos 4:Single"));

    Serial.println(ANSI_STYLE_BOLD ANSI_COLOR_YELLOW "\n== BLACKOUT ==" ANSI_COLOR_RESET);
    Serial.println(F("  ALLOFF / ALLON      - All panels off/on (boots off; commands wake only the panel(s) they drive)"));
    Serial.println(F("  CBIOFF / CBION      - CBI matrix off/on"));
    Serial.println(F("  DPOFF / DPON        - Data panel off/on (strips A-D + CSL)"));

    Serial.println(ANSI_STYLE_BOLD ANSI_COLOR_YELLOW "\n== WCB NETWORKING ==" ANSI_COLOR_RESET);
    Serial.println(F("  WCB <OCT2> <OCT3> <PASSWORD> <QTY> <ID> - Configure & enable, reboots to apply"));
    Serial.println(F("  WCB OFF             - Disable, reboots to apply"));
    Serial.println(F("============================================"));
}

void printStatus() {
    Serial.println(F("\n=== Current Status ==="));
    Serial.print(F("CBI: ")); Serial.print(blackoutCBI ? F("OFF") : F("ON"));
    Serial.print(F(" | Data Panel: ")); Serial.print(blackoutRest ? F("OFF") : F("ON"));
    Serial.print(F(" | LDPL (not installed): ")); Serial.println(blackoutLDPL ? F("OFF") : F("ON"));
    Serial.print(F("Profile: ")); Serial.println(currentProfile.name);
    Serial.print(F("Brightness: ")); Serial.print(currentProfile.brightness);
    Serial.print(F("% | Speed: ")); Serial.print(currentProfile.animSpeed);
    Serial.print(F(" | CBI Speed: ")); Serial.println(currentProfile.cbiSpeed);
    
    Serial.print(F("Personality: "));
    switch(currentProfile.personality) {
        case NORMAL: Serial.print(F("Normal")); break;
        case HAPPY: Serial.print(F("Happy")); break;
        case GRUMPY: Serial.print(F("Grumpy")); break;
        case EXCITED: Serial.print(F("Excited")); break;
        case SLEEPY: Serial.print(F("Sleepy")); break;
    }
    Serial.print(F(" | Scheme: "));
    Serial.println(currentProfile.colorScheme);
    
    Serial.print(F("Sequence: "));
    Serial.print(currentProfile.sequenceMode ? "ON" : "OFF");
    Serial.print(F(" | Voltage: "));
    Serial.println(currentProfile.voltageMonitorEnabled ? "ON" : "OFF");
    
    Serial.print(F("LDPL Mode: ")); Serial.print(currentProfile.ldplMode);
    Serial.print(F(" | CBI Mode: ")); Serial.print(currentProfile.cbiMode);
    Serial.print(F(" | CSL Mode: ")); Serial.println(currentProfile.cslMode);

    Serial.print(F("CSL Speed: ")); Serial.print(currentProfile.cslSpeed);
    Serial.print(F(" | CSL Brightness: ")); Serial.print(currentProfile.cslBrightness);
    Serial.println(F("%"));

    Serial.print(F("VCC Divider: "));
    Serial.print(sysConfig.voltageR1, 0);
    Serial.print(F("/"));
    Serial.print(sysConfig.voltageR2, 0);
    Serial.print(F(" | Limits R/Y/G/C: "));
    Serial.print(sysConfig.limitRed, 2);
    Serial.print(F("/"));
    Serial.print(sysConfig.limitYellow, 2);
    Serial.print(F("/"));
    Serial.print(sysConfig.limitGreen, 2);
    Serial.print(F("/"));
    Serial.println(sysConfig.limitCharge, 2);

    Serial.print(F(" | Bargraph: "));
    Serial.println(currentProfile.bargraphSplit ? "Split" : "Classic");
    
    Serial.print(F("Top Blocks: "));
    Serial.println(currentProfile.topBlocksMode);

    Serial.print(F("WCB: "));
    if (sysConfig.wcbEnabled) {
        Serial.print(F("ON | oct2/oct3: "));
        Serial.print(sysConfig.wcbOct2);
        Serial.print(F("/"));
        Serial.print(sysConfig.wcbOct3);
        Serial.print(F(" | ID: "));
        Serial.print(sysConfig.wcbDeviceID);
        Serial.print(F(" / "));
        Serial.print(sysConfig.wcbQuantity);
        Serial.print(F(" | Client: "));
        Serial.println(wcbClient ? F("running") : F("not started"));
    } else {
        Serial.println(F("OFF"));
    }
    Serial.println(F("====================="));
}

// ============================================================================
// Serial Command Parser
// ============================================================================
void processSerialCommand(char* cmdBuffer) {
    // Work directly with cmdBuffer to avoid extra copy. Callers pass either
    // the local-serial buffer or a WCB-received command, each independent so
    // one source can never clobber a command the other is mid-parsing.
    cmdBuffer = stripDplPrefix(cmdBuffer);
    char* command = strtok(cmdBuffer, " ");
    if (command == NULL) return;
    
    // Convert command to uppercase in-place
    for (char* p = command; *p; p++) {
        *p = toupper(*p);
    }
    
    // Get first argument and convert to uppercase
    char* arg1 = strtok(NULL, " ");
    if (arg1 != NULL) {
        for (char* p = arg1; *p; p++) {
            *p = toupper(*p);
        }
    }

    // Wake only the panel(s) a given command actually drives — CBI, LDPL, and
    // Rest (the Data Panel — strips A-D, plus CSL/G) are independently
    // blacked out, so a CBI-only command (e.g. CBIMODE) must never light up
    // the Data Panel as a side effect, and vice versa. This has to classify
    // the command by name/target before the real dispatch below runs it, so
    // the mapping is kept in one place here rather than threaded through
    // every individual handler.
    bool wakeCBI = false, wakeLDPL = false, wakeRest = false, wakeCSL = false;
    if (strcmp(command, "BRIGHTNESS") == 0 || strcmp(command, "SCHEME") == 0 ||
        strcmp(command, "PERSONALITY") == 0 || strcmp(command, "SEQUENCE") == 0) {
        // Global: touches colorTable/brightness for every section, or cycles
        // all mode groups at once.
        wakeCBI = wakeLDPL = wakeRest = wakeCSL = true;
    } else if (strcmp(command, "CBIMODE") == 0 || strcmp(command, "CBISPEED") == 0 ||
               strcmp(command, "VOLTAGE") == 0 || strcmp(command, "VM") == 0 ||
               strcmp(command, "VL") == 0 || strcmp(command, "RR") == 0) {
        // VOLTAGE/VM/VL/RR only ever affect the CBI status LEDs (getVCC()).
        wakeCBI = true;
    } else if (strcmp(command, "LDPLMODE") == 0 || strcmp(command, "LLMODE") == 0) {
        wakeLDPL = true;
    } else if (strcmp(command, "CSLMODE") == 0 || strcmp(command, "CSLSPEED") == 0 ||
               strcmp(command, "CSLBRIGHTNESS") == 0) {
        wakeCSL = true;
    } else if (strcmp(command, "TOPBLOCKS") == 0 || strcmp(command, "BARGRAPH") == 0 ||
               strcmp(command, "SPEED") == 0) {
        wakeRest = true;
    } else if (strcmp(command, "COLOR") == 0) {
        uint8_t section = arg1 ? atoi(arg1) : 255;
        if (section == SEC_CBI_MATRIX || section == SEC_CBI_STATUS) wakeCBI = true;
        else if (section == SEC_LDPL) wakeLDPL = true;
        else if (section == SEC_CSL) wakeCSL = true;
        else wakeRest = true;
    } else if (strlen(command) == 2) {
        // Legacy quick keys: L<mode>/C<mode> target one panel; P<n>/S<n>
        // (personality/scheme) are global like their full-name equivalents.
        if (command[0] == 'L') wakeLDPL = true;
        else if (command[0] == 'C') wakeCBI = true;
        else if (command[0] == 'P' || command[0] == 'S') wakeCBI = wakeLDPL = wakeRest = wakeCSL = true;
    }

    if (wakeCBI && blackoutCBI) {
        blackoutCBI = false;
        Serial.println(F("CBI waking from blackout"));
    }
    if (wakeLDPL && blackoutLDPL) {
        blackoutLDPL = false;
        Serial.println(F("Data panel waking from blackout"));
    }
    if (wakeRest && blackoutRest) {
        blackoutRest = false;
        Serial.println(F("Other panels waking from blackout"));
    }
    if (wakeCSL && blackoutCSL) {
        blackoutCSL = false;
        Serial.println(F("CSL waking from blackout"));
    }

    // === System Commands ===
    if (strcmp(command, "CONFIG") == 0) {
        configMode = true;
        Serial.println(F("\n>>> CONFIG MODE ENABLED <<<"));
        printHelp();
        return;
    }
    
    if (strcmp(command, "EXIT") == 0) {
        configMode = false;
        fill_solid(leds_e, 3, CRGB::Black);
        Serial.println(F("<<< Config Mode Exited >>>"));
        return;
    }

    if (strcmp(command, "RESET") == 0 || strcmp(command, "REBOOT") == 0) {
        Serial.println(F("Resetting..."));
        delay(200);
        ESP.restart();
        return;
    }

    if (strcmp(command, "SCANSTRIPS") == 0) {
        Serial.println(F("Scanning strips A-G, 3s each solid white. Watch the board..."));
        CRGB* stripPtrs[] = {leds_a, leds_b, leds_c, leds_d, leds_e, leds_f, leds_g};
        const int stripCounts[] = {NUM_LEDS_A, NUM_LEDS_B, NUM_LEDS_C, NUM_LEDS_D,
                                    NUM_LEDS_E, NUM_LEDS_F, NUM_LEDS_G};
        const char stripLetters[] = {'A', 'B', 'C', 'D', 'E', 'F', 'G'};
        for (int s = 0; s < 7; s++) {
            FastLED.clear();
            fill_solid(stripPtrs[s], stripCounts[s], CRGB::White);
            FastLED.show();
            Serial.print(F("Strip ")); Serial.print(stripLetters[s]);
            Serial.print(F(" (")); Serial.print(stripCounts[s]);
            Serial.println(F(" LEDs) is lit now"));
            Serial.flush();
            esp_task_wdt_reset();
            delay(3000);
            esp_task_wdt_reset();
        }
        FastLED.clear();
        FastLED.show();
        Serial.println(F("Scan complete."));
        return;
    }

    if (strcmp(command, "HELP") == 0) {
        printHelp();
        return;
    }
    
    if (strcmp(command, "STATUS") == 0) {
        printStatus();
        return;
    }
    
    if (strcmp(command, "INFO") == 0) {
        Serial.println(F("\n=== System Information ==="));
        Serial.print(F("Version: ")); Serial.println(VERSION);
        Serial.print(F("CAPI Board ID: ")); Serial.println(CAPI_BOARD_ID);
        Serial.print(F("CAPI Firmware: ")); Serial.println(VERSION BUILD_FIRMWARE_SUFFIX);
        Serial.print(F("Free Heap: ")); Serial.print(ESP.getFreeHeap()); Serial.println(F(" bytes"));
        Serial.print(F("Total LEDs: ")); Serial.println(TOTAL_LEDS);
        Serial.print(F("Boot Count: ")); Serial.println(sysConfig.bootCount);
        Serial.print(F("Last Reset Reason: ")); Serial.println(resetReasonString(gBootResetReason));
        Serial.print(F("R1/R2: "));
        Serial.print(sysConfig.voltageR1, 0);
        Serial.print(F("/"));
        Serial.println(sysConfig.voltageR2, 0);
        Serial.print(F("Voltage Limits (R/Y/G/C): "));
        Serial.print(sysConfig.limitRed, 2);
        Serial.print(F(" / "));
        Serial.print(sysConfig.limitYellow, 2);
        Serial.print(F(" / "));
        Serial.print(sysConfig.limitGreen, 2);
        Serial.print(F(" / "));
        Serial.println(sysConfig.limitCharge, 2);
        return;
    }
    
    // === Profile Commands ===
    if (strcmp(command, "SAVE") == 0) {
        if (arg1 != NULL) {
            int profileNum = atoi(arg1) - 1;
            saveProfile(profileNum);
        } else {
            Serial.println(F("ERROR: SAVE requires profile number (1-5)"));
        }
        return;
    }
    
    if (strcmp(command, "LOAD") == 0) {
        if (arg1 != NULL) {
            int profileNum = atoi(arg1) - 1;
            if (loadProfile(profileNum)) {
                markSettingsChanged();
            }
        } else {
            Serial.println(F("ERROR: LOAD requires profile number (1-5)"));
        }
        return;
    }
    
    if (strcmp(command, "DEFAULT") == 0) {
        if (arg1 != NULL) {
            int val = atoi(arg1);
            if (val >= 0 && val <= 5) {
                sysConfig.defaultProfile = val;
                if (saveSystemConfig()) {
                    Serial.print(F("Default profile set to: "));
                    Serial.println(val);
                } else {
                    Serial.println(F("ERROR: Failed to save config"));
                }
            } else {
                Serial.println(F("ERROR: DEFAULT must be 0-5 (0=off)"));
            }
        } else {
            Serial.println(F("ERROR: DEFAULT requires value (0-5, 0=off)"));
        }
        return;
    }
    
    // === Global Settings ===
    if (strcmp(command, "BRIGHTNESS") == 0) {
        if (arg1 != NULL) {
            int val = atoi(arg1);
            if (val >= 1 && val <= 100) {
                currentProfile.brightness = val;
                applyProfile();
                markSettingsChanged();
                Serial.print(F("Brightness: ")); Serial.println(val);
            } else {
                Serial.println(F("ERROR: Brightness must be 1-100"));
            }
        } else {
            Serial.println(F("ERROR: BRIGHTNESS requires value (1-100)"));
        }
        return;
    }
    
    if (strcmp(command, "SPEED") == 0) {
        if (arg1 != NULL) {
            int val = atoi(arg1);
            if (val >= 1 && val <= 10) {
                currentProfile.animSpeed = val;
                markSettingsChanged();
                Serial.print(F("DPL Speed: ")); Serial.println(val);
            } else {
                Serial.println(F("ERROR: Speed must be 1-10"));
            }
        } else {
            Serial.println(F("ERROR: SPEED requires value (1-10)"));
        }
        return;
    }
    
    if (strcmp(command, "CBISPEED") == 0) {
        if (arg1 != NULL) {
            int val = atoi(arg1);
            if (val >= 1 && val <= 10) {
                currentProfile.cbiSpeed = val;
                markSettingsChanged();
                Serial.print(F("CBI Speed: ")); Serial.println(val);
            } else {
                Serial.println(F("ERROR: CBI Speed must be 1-10"));
            }
        } else {
            Serial.println(F("ERROR: CBISPEED requires value (1-10)"));
        }
        return;
    }
    
    if (strcmp(command, "PERSONALITY") == 0) {
        if (arg1 != NULL) {
            int8_t val = -1;
            if (strcmp(arg1, "NORMAL") == 0) val = NORMAL;
            else if (strcmp(arg1, "HAPPY") == 0) val = HAPPY;
            else if (strcmp(arg1, "GRUMPY") == 0) val = GRUMPY;
            else if (strcmp(arg1, "EXCITED") == 0) val = EXCITED;
            else if (strcmp(arg1, "SLEEPY") == 0) val = SLEEPY;
            else if (arg1[0] >= '0' && arg1[0] <= '9') {
                int parsed = atoi(arg1);
                if (parsed >= 0 && parsed < PERS_COUNT) {
                    val = parsed;
                }
            }

            if (val >= 0 && val < PERS_COUNT) {
                currentProfile.personality = val;
                applyProfile();
                markSettingsChanged();
                Serial.println(F("Personality updated"));
            } else {
                Serial.println(F("ERROR: Personality must be 0-4 or name"));
            }
        } else {
            Serial.println(F("ERROR: PERSONALITY requires value (0-4 or name)"));
        }
        return;
    }
    
    if (strcmp(command, "SCHEME") == 0) {
        if (arg1 != NULL) {
            int8_t newScheme = -1;
            
            // Check named schemes
            if (strcmp(arg1, "CLASSIC") == 0) newScheme = CLASSIC;
            else if (strcmp(arg1, "BLUE") == 0) newScheme = BLUE;
            else if (strcmp(arg1, "PINK") == 0) newScheme = PINK;
            else if (strcmp(arg1, "GREEN") == 0) newScheme = GREEN;
            else if (strcmp(arg1, "CYBERPUNK") == 0) newScheme = CYBERPUNK;
            else if (strcmp(arg1, "FOREST") == 0) newScheme = FOREST;
            else if (strcmp(arg1, "SUNSET") == 0) newScheme = SUNSET;
            else if (strcmp(arg1, "CUSTOM") == 0) newScheme = CUSTOM;
            else {
                // Try numeric
                int schemeNum = atoi(arg1);
                if (schemeNum >= 0 && schemeNum < SCHEME_COUNT) {
                    newScheme = schemeNum;
                }
            }
            
            if (newScheme != -1) {
                currentProfile.colorScheme = newScheme;
                applyProfile();
                markSettingsChanged();
                Serial.println(F("Scheme updated"));
            } else {
                Serial.println(F("ERROR: Invalid scheme. Type HELP for list"));
            }
        } else {
            Serial.println(F("ERROR: SCHEME requires name or number"));
        }
        return;
    }
    
    if (strcmp(command, "COLOR") == 0) {
        if (arg1 != NULL) {
            char* arg2 = strtok(NULL, " ");
            char* arg3 = strtok(NULL, " ");
            char* arg4 = strtok(NULL, " ");
            uint8_t section = atoi(arg1);
            uint8_t r = 0, g = 0, b = 0;
            bool validColor = false;

            if (arg2 && arg3 && arg4) {
                r = atoi(arg2);
                g = atoi(arg3);
                b = atoi(arg4);
                validColor = true;
            } else if (arg2 && !arg3 && parseHexRgb(arg2, r, g, b)) {
                validColor = true;
            }

            if (validColor) {
                if (section < SEC_COUNT) {
                    // Seed customColors from whatever is currently on screen
                    // before switching to CUSTOM, so sections that have never
                    // been individually set keep their current appearance
                    // instead of defaulting to black (customColors' memset
                    // default) the first time CUSTOM is entered.
                    if (currentProfile.colorScheme != CUSTOM) {
                        memcpy(currentProfile.customColors, colorTable, sizeof(currentProfile.customColors));
                    }
                    currentProfile.customColors[section] = CRGB(r, g, b);
                    currentProfile.colorScheme = CUSTOM;
                    applyProfile();
                    markSettingsChanged();
                    Serial.println(F("Custom color set"));
                } else {
                    Serial.println(F("ERROR: Invalid section"));
                }
            } else {
                Serial.println(F("ERROR: COLOR requires: section(0-12) R G B or RRGGBB"));
            }
        } else {
            Serial.println(F("ERROR: COLOR requires: section(0-12) R G B or RRGGBB"));
        }
        return;
    }
    
    if (strcmp(command, "SEQUENCE") == 0) {
        if (arg1 != NULL) {
            if (strcmp(arg1, "ON") == 0) {
                currentProfile.sequenceMode = true;
                markSettingsChanged();
                Serial.println(F("Sequence: ON"));
            } else if (strcmp(arg1, "OFF") == 0) {
                currentProfile.sequenceMode = false;
                markSettingsChanged();
                Serial.println(F("Sequence: OFF"));
            } else {
                Serial.println(F("ERROR: Use ON or OFF"));
            }
        } else {
            Serial.println(F("ERROR: SEQUENCE requires ON or OFF"));
        }
        return;
    }
    
    if (strcmp(command, "VOLTAGE") == 0) {
        if (arg1 != NULL) {
            if (strcmp(arg1, "ON") == 0) {
                currentProfile.voltageMonitorEnabled = true;
                sysConfig.monitorVccEnabled = true;
                saveSystemConfig();
                markSettingsChanged();
                Serial.println(F("Voltage Monitor: ON"));
            } else if (strcmp(arg1, "OFF") == 0) {
                currentProfile.voltageMonitorEnabled = false;
                sysConfig.monitorVccEnabled = false;
                saveSystemConfig();
                markSettingsChanged();
                Serial.println(F("Voltage Monitor: OFF"));
            } else {
                Serial.println(F("ERROR: Use ON or OFF"));
            }
        } else {
            Serial.println(F("ERROR: VOLTAGE requires ON or OFF"));
        }
        return;
    }

    if (strcmp(command, "VM") == 0) {
        if (arg1 != NULL) {
            if (strcmp(arg1, "1") == 0 || strcmp(arg1, "ON") == 0) {
                currentProfile.voltageMonitorEnabled = true;
                sysConfig.monitorVccEnabled = true;
                saveSystemConfig();
                markSettingsChanged();
                Serial.println(F("OK"));
            } else if (strcmp(arg1, "0") == 0 || strcmp(arg1, "OFF") == 0) {
                currentProfile.voltageMonitorEnabled = false;
                sysConfig.monitorVccEnabled = false;
                saveSystemConfig();
                markSettingsChanged();
                Serial.println(F("OK"));
            } else {
                Serial.println(F("ERROR: VM requires 0 or 1"));
            }
        } else {
            Serial.println(F("ERROR: VM requires 0 or 1"));
        }
        return;
    }

    if (strcmp(command, "VL") == 0) {
        if (arg1 != NULL) {
            char* arg2 = strtok(NULL, " ");
            char* arg3 = strtok(NULL, " ");
            char* arg4 = strtok(NULL, " ");
            if (arg2 && arg3 && arg4) {
                sysConfig.limitRed = atof(arg1);
                sysConfig.limitYellow = atof(arg2);
                sysConfig.limitGreen = atof(arg3);
                sysConfig.limitCharge = atof(arg4);
                saveSystemConfig();
                markSettingsChanged();
                Serial.println(F("OK"));
            } else {
                Serial.println(F("ERROR: VL requires RED YELLOW GREEN CHARGE"));
            }
        } else {
            Serial.println(F("ERROR: VL requires RED YELLOW GREEN CHARGE"));
        }
        return;
    }

    if (strcmp(command, "RR") == 0) {
        if (arg1 != NULL) {
            char* arg2 = strtok(NULL, " ");
            if (arg2) {
                sysConfig.voltageR1 = atof(arg1);
                sysConfig.voltageR2 = atof(arg2);
                saveSystemConfig();
                markSettingsChanged();
                Serial.println(F("OK"));
            } else {
                Serial.println(F("ERROR: RR requires R1 R2"));
            }
        } else {
            Serial.println(F("ERROR: RR requires R1 R2"));
        }
        return;
    }

    // === WCB Networking ===
    if (strcmp(command, "WCB") == 0) {
        if (arg1 != NULL && strcmp(arg1, "OFF") == 0) {
            sysConfig.wcbEnabled = false;
            if (saveSystemConfig()) {
                Serial.println(F("WCB disabled. Rebooting to apply..."));
                delay(200);
                ESP.restart();
            } else {
                Serial.println(F("ERROR: Failed to save config"));
            }
            return;
        }

        char* arg2 = arg1 ? strtok(NULL, " ") : NULL; // oct3
        char* arg3 = arg2 ? strtok(NULL, " ") : NULL; // password
        char* arg4 = arg3 ? strtok(NULL, " ") : NULL; // quantity
        char* arg5 = arg4 ? strtok(NULL, " ") : NULL; // deviceID

        if (arg1 && arg2 && arg3 && arg4 && arg5) {
            long oct2 = strtol(arg1, NULL, 0);
            long oct3 = strtol(arg2, NULL, 0);
            int quantity = atoi(arg4);
            int deviceId = atoi(arg5);

            if (oct2 >= 0 && oct2 <= 255 && oct3 >= 0 && oct3 <= 255 &&
                quantity >= 1 && quantity <= WCB_MAX_BOARDS &&
                deviceId >= 1 && deviceId <= WCB_MAX_BOARDS &&
                strlen(arg3) < sizeof(sysConfig.wcbPassword)) {
                sysConfig.wcbOct2 = (uint8_t)oct2;
                sysConfig.wcbOct3 = (uint8_t)oct3;
                strncpy(sysConfig.wcbPassword, arg3, sizeof(sysConfig.wcbPassword) - 1);
                sysConfig.wcbPassword[sizeof(sysConfig.wcbPassword) - 1] = '\0';
                sysConfig.wcbQuantity = (uint8_t)quantity;
                sysConfig.wcbDeviceID = (uint8_t)deviceId;
                sysConfig.wcbEnabled = true;
                if (saveSystemConfig()) {
                    Serial.println(F("WCB configured. Rebooting to apply..."));
                    delay(200);
                    ESP.restart();
                } else {
                    Serial.println(F("ERROR: Failed to save config"));
                }
            } else {
                Serial.println(F("ERROR: Invalid WCB parameters"));
            }
        } else {
            Serial.println(F("ERROR: WCB requires OCT2 OCT3 PASSWORD QUANTITY DEVICEID (or WCB OFF)"));
        }
        return;
    }

    // === Panel Modes ===
    if (strcmp(command, "LDPLMODE") == 0 || strcmp(command, "LLMODE") == 0) {
        if (arg1 != NULL) {
            int val = atoi(arg1);
            if (val >= 0 && val <= 3) {
                currentProfile.ldplMode = val;
                markSettingsChanged();
                Serial.println(F("LDPL mode updated"));
            } else {
                Serial.println(F("ERROR: LDPLMODE must be 0-3"));
            }
        } else {
            Serial.println(F("ERROR: LDPLMODE requires value (0-3)"));
        }
        return;
    }
    
    if (strcmp(command, "CBIMODE") == 0) {
        if (arg1 != NULL) {
            int val = atoi(arg1);
            if (val >= 0 && val <= 6) {
                currentProfile.cbiMode = val;
                markSettingsChanged();
                Serial.println(F("CBI mode updated"));
            } else {
                Serial.println(F("ERROR: CBIMODE must be 0-6"));
            }
        } else {
            Serial.println(F("ERROR: CBIMODE requires value (0-6)"));
        }
        return;
    }

    if (strcmp(command, "CSLMODE") == 0) {
        if (arg1 != NULL) {
            int val = atoi(arg1);
            if (val >= 0 && val <= 7) {
                currentProfile.cslMode = val;
                markSettingsChanged();
                Serial.println(F("CSL mode updated"));
            } else {
                Serial.println(F("ERROR: CSLMODE must be 0-7"));
            }
        } else {
            Serial.println(F("ERROR: CSLMODE requires value (0-7)"));
        }
        return;
    }

    if (strcmp(command, "CSLSPEED") == 0) {
        if (arg1 != NULL) {
            int val = atoi(arg1);
            if (val >= 1 && val <= 10) {
                currentProfile.cslSpeed = val;
                markSettingsChanged();
                Serial.println(F("CSL speed updated"));
            } else {
                Serial.println(F("ERROR: CSLSPEED must be 1-10"));
            }
        } else {
            Serial.println(F("ERROR: CSLSPEED requires value (1-10)"));
        }
        return;
    }

    if (strcmp(command, "CSLBRIGHTNESS") == 0) {
        if (arg1 != NULL) {
            int val = atoi(arg1);
            if (val >= 1 && val <= 100) {
                currentProfile.cslBrightness = val;
                markSettingsChanged();
                Serial.println(F("CSL brightness updated"));
            } else {
                Serial.println(F("ERROR: CSLBRIGHTNESS must be 1-100"));
            }
        } else {
            Serial.println(F("ERROR: CSLBRIGHTNESS requires value (1-100)"));
        }
        return;
    }
    
    if (strcmp(command, "BARGRAPH") == 0) {
        if (arg1 != NULL) {
            if (strcmp(arg1, "SPLIT") == 0) {
                currentProfile.bargraphSplit = true;
                markSettingsChanged();
                Serial.println(F("Bargraph: Split"));
            } else if (strcmp(arg1, "CLASSIC") == 0) {
                currentProfile.bargraphSplit = false;
                markSettingsChanged();
                Serial.println(F("Bargraph: Classic"));
            } else {
                Serial.println(F("ERROR: Use SPLIT or CLASSIC"));
            }
        } else {
            Serial.println(F("ERROR: BARGRAPH requires SPLIT or CLASSIC"));
        }
        return;
    }
    
    if (strcmp(command, "TOPBLOCKS") == 0) {
        if (arg1 != NULL) {
            int mode = atoi(arg1);
            if (mode >= 0 && mode < TOPBLOCKS_MODE_COUNT) {
                currentProfile.topBlocksMode = mode;
                markSettingsChanged();
                Serial.print(F("Top Blocks mode: "));
                Serial.println(mode);
            } else {
                Serial.println(F("ERROR: TOPBLOCKS must be 0-4"));
            }
        } else {
            Serial.println(F("ERROR: TOPBLOCKS requires value (0-4)"));
        }
        return;
    }

    // === Blackout Commands ===
    if (strcmp(command, "ALLOFF") == 0) {
        blackoutCBI = true;
        blackoutLDPL = true;
        blackoutRest = true;
        blackoutCSL = true;
        markSettingsChanged();
        Serial.println(F("All panels off"));
        return;
    }

    if (strcmp(command, "ALLON") == 0) {
        blackoutCBI = false;
        blackoutLDPL = false;
        blackoutRest = false;
        blackoutCSL = false;
        markSettingsChanged();
        Serial.println(F("All panels on"));
        return;
    }

    if (strcmp(command, "CBIOFF") == 0) {
        blackoutCBI = true;
        markSettingsChanged();
        Serial.println(F("CBI off"));
        return;
    }

    if (strcmp(command, "CBION") == 0) {
        blackoutCBI = false;
        markSettingsChanged();
        Serial.println(F("CBI on"));
        return;
    }

    if (strcmp(command, "DPOFF") == 0) {
        blackoutRest = true;
        blackoutCSL = true;
        markSettingsChanged();
        Serial.println(F("Data panel off"));
        return;
    }

    if (strcmp(command, "DPON") == 0) {
        blackoutRest = false;
        blackoutCSL = false;
        markSettingsChanged();
        Serial.println(F("Data panel on"));
        return;
    }

    // === Legacy Quick Commands ===
    if (command[0] == 'L' && strlen(command) == 2) {
        int mode = command[1] - '0';
        if (mode >= 0 && mode <= 3) {
            currentProfile.ldplMode = mode;
            markSettingsChanged();
            Serial.print(F("LDPL Mode: ")); Serial.println(mode);
            return;
        }
    }
    
    if (command[0] == 'C' && strlen(command) == 2) {
        int mode = command[1] - '0';
        if (mode >= 0 && mode <= 6) {
            currentProfile.cbiMode = mode;
            markSettingsChanged();
            Serial.print(F("CBI Mode: ")); Serial.println(mode);
            return;
        }
    }
    
    if (command[0] == 'P' && strlen(command) == 2) {
        int pers = command[1] - '0';
        if (pers >= 0 && pers < PERS_COUNT) {
            currentProfile.personality = pers;
            applyProfile();
            markSettingsChanged();
            Serial.print(F("Personality: ")); Serial.println(pers);
            return;
        }
    }
    
    if (command[0] == 'S' && strlen(command) == 2) {
        int scheme = command[1] - '0';
        if (scheme >= 0 && scheme < SCHEME_COUNT) {
            currentProfile.colorScheme = scheme;
            applyProfile();
            markSettingsChanged();
            Serial.print(F("Scheme: ")); Serial.println(scheme);
            return;
        }
    }
    
    // Unknown command
    Serial.println(F("Unknown command. Type HELP for list."));
}

// ============================================================================
// Config Mode Handler
// ============================================================================
void handleConfigMode() {
    static uint8_t blinkState = 0;
    EVERY_N_MILLISECONDS(500) {
        blinkState = !blinkState;
        fill_solid(leds_e, 3, blinkState ? CRGB::Blue : CRGB::Black);
        FastLED.show();
    }
}

// ============================================================================
// Animation Functions - DPL Panels
// ============================================================================
byte organicRandom(byte mode) {
    int8_t persParams[4];
    memcpy_P(persParams, PERSONALITY_PARAMS[currentProfile.personality], sizeof(persParams));
    mode = constrain(mode + (persParams[3] - 4), 0, 6);
    
    switch (mode) {
        case 0: return (random(256) & random(256) & random(256) & random(256));
        case 1: return (random(256) & random(256) & random(256));
        case 2: return (random(256) & random(256));
        case 3: return random(256);
        case 4: return (random(256) | random(256));
        case 5: return (random(256) | random(256) | random(256));
        case 6: return (random(256) | random(256) | random(256) | random(256));
        default: return random(256);
    }
}

void updateTopBlocks() {
    fill_solid(leds_d, NUM_LEDS_D, CRGB::Black);
    
    auto getPixelIndex = [](int col, int row) -> int {
        return (col < 3) ? (col + row * 3) : ((col - 3) + 9 + row * 3);
    };
    
    switch(currentProfile.topBlocksMode) {
        case TOPBLOCKS_CLASSIC: {
            int mask = random(64);
            if (bitRead(mask, 0)) { leds_d[0] = colorTable[SEC_TOP_YELLOW]; leds_d[3] = colorTable[SEC_TOP_YELLOW]; }
            if (bitRead(mask, 1)) { leds_d[3] = colorTable[SEC_TOP_YELLOW]; leds_d[6] = colorTable[SEC_TOP_YELLOW]; }
            if (bitRead(mask, 2)) { leds_d[1] = colorTable[SEC_TOP_YELLOW]; leds_d[4] = colorTable[SEC_TOP_YELLOW]; }
            if (bitRead(mask, 3)) { leds_d[4] = colorTable[SEC_TOP_YELLOW]; leds_d[7] = colorTable[SEC_TOP_YELLOW]; }
            if (bitRead(mask, 4)) { leds_d[2] = colorTable[SEC_TOP_YELLOW]; leds_d[5] = colorTable[SEC_TOP_YELLOW]; }
            if (bitRead(mask, 5)) { leds_d[5] = colorTable[SEC_TOP_YELLOW]; leds_d[8] = colorTable[SEC_TOP_YELLOW]; }
            
            int mask2 = random(64);
            if (bitRead(mask2, 0)) { leds_d[9]  = colorTable[SEC_TOP_GREEN]; leds_d[12] = colorTable[SEC_TOP_GREEN]; }
            if (bitRead(mask2, 1)) { leds_d[12] = colorTable[SEC_TOP_GREEN]; leds_d[15] = colorTable[SEC_TOP_GREEN]; }
            if (bitRead(mask2, 2)) { leds_d[10] = colorTable[SEC_TOP_GREEN]; leds_d[13] = colorTable[SEC_TOP_GREEN]; }
            if (bitRead(mask2, 3)) { leds_d[13] = colorTable[SEC_TOP_GREEN]; leds_d[16] = colorTable[SEC_TOP_GREEN]; }
            if (bitRead(mask2, 4)) { leds_d[11] = colorTable[SEC_TOP_GREEN]; leds_d[14] = colorTable[SEC_TOP_GREEN]; }
            if (bitRead(mask2, 5)) { leds_d[14] = colorTable[SEC_TOP_GREEN]; leds_d[17] = colorTable[SEC_TOP_GREEN]; }
            break;
        }
        
        case TOPBLOCKS_HORIZONTAL: {
            int row = random(3);
            for (int col = 0; col < 6; col++) {
                leds_d[getPixelIndex(col, row)] = (col < 3) ? 
                    colorTable[SEC_TOP_YELLOW] : colorTable[SEC_TOP_GREEN];
            }
            break;
        }
        
        case TOPBLOCKS_PAIRED: {
            int pair = random(2);
            for (int col = 0; col < 6; col++) {
                CRGB color = (col < 3) ? colorTable[SEC_TOP_YELLOW] : colorTable[SEC_TOP_GREEN];
                leds_d[getPixelIndex(col, pair)] = color;
                leds_d[getPixelIndex(col, pair + 1)] = color;
            }
            break;
        }
        
        case TOPBLOCKS_CHAOS: {
            for (int col = 0; col < 6; col++) {
                CRGB color = (col < 3) ? colorTable[SEC_TOP_YELLOW] : colorTable[SEC_TOP_GREEN];
                int pattern = random(6);
                switch(pattern) {
                    case 1: leds_d[getPixelIndex(col, 0)] = color; break;
                    case 2: leds_d[getPixelIndex(col, 1)] = color; break;
                    case 3: leds_d[getPixelIndex(col, 2)] = color; break;
                    case 4:
                        leds_d[getPixelIndex(col, 0)] = color;
                        leds_d[getPixelIndex(col, 1)] = color;
                        break;
                    case 5:
                        leds_d[getPixelIndex(col, 1)] = color;
                        leds_d[getPixelIndex(col, 2)] = color;
                        break;
                }
            }
            break;
        }
        
        case TOPBLOCKS_SINGLE: {
            leds_d[random(9)] = colorTable[SEC_TOP_YELLOW];
            leds_d[9 + random(9)] = colorTable[SEC_TOP_GREEN];
            break;
        }
    }
}

void updateBlueLEDs() {
    byte pattern = organicRandom(4);
    for (int i = 0; i < 6; i++) {
        leds_c[i * 4] = bitRead(pattern, i) ? colorTable[SEC_BLUE_COLUMN] : CRGB::Black;
    }
}

byte updateBar(byte* data, byte maxVal) {
    *data = constrain((int)(*data) + (random(3) - 1), 1, maxVal);
    return *data;
}

void updateBargraph() {
    if (currentProfile.bargraphSplit) {
        for (int bar = 0; bar < 2; bar++) {
            updateBar(&bargraphData[bar], 6);
        }
    } else {
        bargraphData[1] = updateBar(&bargraphData[0], 6);
    }
    
    for (int level = 0; level < 6; level++) {
        int baseIndex = (5 - level) * 4 + 1;
        
        CRGB colorL = (level < bargraphData[0]) ? 
            (level >= 4 ? colorTable[SEC_BARGRAPH_HIGH] : 
             level >= 2 ? colorTable[SEC_BARGRAPH_MID] : 
             colorTable[SEC_BARGRAPH_LOW]) : CRGB::Black;
        
        CRGB colorR = (level < bargraphData[1]) ? 
            (level >= 4 ? colorTable[SEC_BARGRAPH_HIGH] : 
             level >= 2 ? colorTable[SEC_BARGRAPH_MID] : 
             colorTable[SEC_BARGRAPH_LOW]) : CRGB::Black;
        
        leds_c[baseIndex] = colorL;
        leds_c[baseIndex + 1] = colorR;
        leds_c[baseIndex + 2] = colorL;
    }
}

void updateBottomLEDs() {
    byte pattern = organicRandom(4);
    for (int i = 0; i < 6; i++) {
        leds_a[i] = bitRead(pattern, i) ? colorTable[SEC_BOTTOM_WHITE] : CRGB::Black;
    }
}

void updateRedLEDs() {
    leds_a[6] = random(2) ? colorTable[SEC_RED_LARGE] : CRGB::Black;
    leds_a[7] = random(2) ? colorTable[SEC_RED_LARGE] : CRGB::Black;
}

void updateVuMeter() {
    if (currentProfile.colorScheme == PINK) {
        static const TProgmemRGBPalette16 pinkPalette_p PROGMEM = {
            CRGB::DeepPink, CRGB::HotPink, CRGB::HotPink, CRGB::White,
            CRGB::HotPink, CRGB::DeepPink, CRGB::Red, CRGB::DeepPink,
            CRGB::DeepPink, CRGB::HotPink, CRGB::White, CRGB::White,
            CRGB::HotPink, CRGB::Red, CRGB::Red, CRGB::DeepPink
        };
        uint8_t pulse = beatsin8(45, 60, 255);
        uint8_t colorIndex = millis() / 15;
        fill_palette(leds_b, NUM_LEDS_B, colorIndex, 8, pinkPalette_p, pulse, LINEARBLEND);
    }
    else if (currentProfile.personality == HAPPY) {
        fill_rainbow(leds_b, NUM_LEDS_B, gHue, 7);
    }
    else if (currentProfile.personality == SLEEPY) {
        fill_solid(leds_b, NUM_LEDS_B, CHSV(160, 255, beatsin8(10, 30, 100)));
    }
    else {
        uint8_t beat = beatsin8(62, 64, 255);
        for (int i = 0; i < NUM_LEDS_B / 2; i++) {
            leds_b[i] = leds_b[NUM_LEDS_B - 1 - i] = CHSV(gHue + (i * 4), 255, beat);
        }
    }
}

// ============================================================================
// CBI Panel Functions
// ============================================================================
void getVCC() {
    float vin = readBatteryVolts();
    
    leds_f[20] = (vin >= sysConfig.limitGreen) ? CRGB::Green : CRGB::Black;
    leds_f[21] = (vin < sysConfig.limitGreen && vin >= sysConfig.limitYellow) ? CRGB::Yellow : CRGB::Black;
    leds_f[22] = (vin < sysConfig.limitYellow) ? CRGB::Red : CRGB::Black;
}

void drawHeart() {
    int8_t pattern[20];
    memcpy_P(pattern, HEART_PATTERN, sizeof(pattern));
    for (int i = 0; i < 20; i++) {
        leds_f[i] = pattern[i] ? CRGB::Red : CRGB::Black;
    }
}

void drawSmiley() {
    int8_t pattern[20];
    memcpy_P(pattern, SMILEY_PATTERN, sizeof(pattern));
    for (int i = 0; i < 20; i++) {
        leds_f[i] = pattern[i] ? CRGB::Yellow : CRGB::Black;
    }
}

void matrixRain() {
    uint8_t count = currentProfile.voltageMonitorEnabled ? CBI_MATRIX_LEDS : NUM_LEDS_F;
    fadeToBlackBy(leds_f, count, 20);
    
    if (random8() < 30) {
        leds_f[random(5)] = CRGB::Green;
    }
    
    for (int r = 3; r > 0; r--) {
        for (int c = 0; c < 5; c++) {
            int srcIdx = (r - 1) * 5 + c;
            int dstIdx = r * 5 + c;
            if (leds_f[srcIdx].g > 0) {
                leds_f[dstIdx] = leds_f[srcIdx];
                leds_f[srcIdx].fadeToBlackBy(100);
            }
        }
    }
}

void updateCBIESB() {
    int8_t pattern[20];
    memcpy_P(pattern, ESB_PATTERNS[esbCounter], sizeof(pattern));
    for (int i = 0; i < 20; i++) {
        leds_f[i] = pattern[i] ? colorTable[SEC_CBI_MATRIX] : CRGB::Black;
    }
    esbCounter = (esbCounter + 1) % 28;
}

void updateCBILEDs() {
    static uint16_t specialCounter = 0;
    bool specialActive = false;
    
    uint8_t matrixCount = currentProfile.voltageMonitorEnabled ? CBI_MATRIX_LEDS : NUM_LEDS_F;
    
    if (currentProfile.personality == HAPPY && (specialCounter++ % SPECIAL_PATTERN_INTERVAL == 0)) {
        drawSmiley();
        specialActive = true;
    }
    else if (currentProfile.colorScheme == PINK && (specialCounter++ % SPECIAL_PATTERN_INTERVAL == 0)) {
        drawHeart();
        specialActive = true;
    }
    
    if (!specialActive) {
        switch (currentProfile.cbiMode) {
            case 0: // Organic
                for (int r = 0; r < 4; r++) {
                    byte p = organicRandom(random(4, 6));
                    for (int c = 0; c < 5; c++) {
                        leds_f[r * 5 + c] = bitRead(p, c) ? 
                            colorTable[SEC_CBI_MATRIX] : CRGB::Black;
                    }
                }
                break;
                
            case 1: // ESB
                updateCBIESB();
                break;
                
            case 2: // Rainbow
                fill_rainbow(leds_f, matrixCount, gHue, 7);
                break;
                
            case 3: // Sparkle
                fadeToBlackBy(leds_f, matrixCount, 10);
                leds_f[random16(matrixCount)] += CHSV(gHue + random8(64), 200, 255);
                break;
                
            case 4: // Heart
                drawHeart();
                break;
                
            case 5: // Smiley
                drawSmiley();
                break;
                
            case 6: // Matrix Rain
                matrixRain();
                break;
        }
    }
    
    if (currentProfile.voltageMonitorEnabled) {
        getVCC();
    }
}

// ============================================================================
// LDPL Functions
// ============================================================================
CRGB scaleModuleColor(const CRGB& color, uint8_t percent) {
    CRGB scaled = color;
    scaled.nscale8_video(map(percent, 1, 100, 10, 255));
    return scaled;
}

void updateCSL() {
    static uint8_t cslOffset = 0;
    fadeToBlackBy(leds_g, NUM_LEDS_G, 32);

    CRGB cslBase = scaleModuleColor(colorTable[SEC_CSL], currentProfile.cslBrightness);
    uint8_t glow = beatsin8(10 + currentProfile.cslSpeed, 20, 255);

    switch (currentProfile.cslMode) {
        case 0: // Off
            fill_solid(leds_g, NUM_LEDS_G, CRGB::Black);
            break;

        case 1: // Default
            for (int i = 0; i < NUM_LEDS_G; i += 6) {
                int pos = (i + cslOffset) % NUM_LEDS_G;
                leds_g[pos] = cslBase;
            }
            break;

        case 2: // Static color
            fill_solid(leds_g, NUM_LEDS_G, cslBase);
            break;

        case 3: { // Color glow
            CRGB glowColor = cslBase;
            glowColor.nscale8_video(glow);
            fill_solid(leds_g, NUM_LEDS_G, glowColor);
            break;
        }

        case 4: // Running lights 1
            for (int i = 0; i < NUM_LEDS_G; i += 3) {
                leds_g[(i + cslOffset) % NUM_LEDS_G] = cslBase;
            }
            break;

        case 5: // Running lights 2
            leds_g[cslOffset % NUM_LEDS_G] = cslBase;
            leds_g[(NUM_LEDS_G - 1 - cslOffset) % NUM_LEDS_G] = cslBase;
            break;

        case 6: // Running lights 3
            for (int i = 0; i < NUM_LEDS_G; i++) {
                if (((i + cslOffset) % 8) < 3) {
                    leds_g[i] = cslBase;
                }
            }
            break;

        case 7: { // Running lights 4
            int pos = beatsin16(10 + currentProfile.cslSpeed * 3, 0, NUM_LEDS_G - 1);
            leds_g[pos] = cslBase;
            if (pos > 0) leds_g[pos - 1] = scaleModuleColor(cslBase, currentProfile.cslBrightness / 2 + 1);
            if (pos < NUM_LEDS_G - 1) leds_g[pos + 1] = scaleModuleColor(cslBase, currentProfile.cslBrightness / 2 + 1);
            break;
        }
    }

    cslOffset = (cslOffset + 1) % NUM_LEDS_G;
}

void ldplBreathing() {
    uint8_t beat = beatsin8(5, 30, 255);
    CHSV color = rgb2hsv_approximate(colorTable[SEC_LDPL]);
    fill_solid(leds_e, NUM_LEDS_E, CHSV(color.h, color.s, beat));
}

void ldplPersonality() {
    switch (currentProfile.personality) {
        case HAPPY:
            fadeToBlackBy(leds_e, NUM_LEDS_E, 20);
            for (int i = 0; i < 8; i++) {
                leds_e[beatsin16(i + 7, 0, NUM_LEDS_E - 1)] |= CHSV(gHue + i * 32, 200, 255);
            }
            break;
            
        case GRUMPY:
            fill_solid(leds_e, NUM_LEDS_E, CHSV(0, 255, beatsin8(30, 10, 100)));
            break;
            
        case EXCITED:
            fill_rainbow(leds_e, NUM_LEDS_E, gHue * 3, 10);
            break;
            
        case SLEEPY:
            fill_solid(leds_e, NUM_LEDS_E, CHSV(160, 255, beatsin8(5, 10, 60)));
            break;
            
        default:
            ldplBreathing();
            break;
    }
}

void updateLDPL() {
    switch (currentProfile.ldplMode) {
        case 0: // Breathing
            ldplBreathing();
            break;
            
        case 1: // Rainbow
            fill_rainbow(leds_e, NUM_LEDS_E, gHue, 7);
            break;
            
        case 2: // Off
            fill_solid(leds_e, NUM_LEDS_E, CRGB::Black);
            break;
            
        case 3: // Personality
            ldplPersonality();
            break;
    }
}

// ============================================================================
// Startup Sequence
// ============================================================================
void startupSequence() {
    Serial.println(F("Running startup sequence..."));
    
    FastLED.clear();
    CRGB* strips[] = {leds_a, leds_b, leds_c, leds_d, leds_e, leds_f, leds_g};
    int counts[] = {NUM_LEDS_A, NUM_LEDS_B, NUM_LEDS_C, NUM_LEDS_D, NUM_LEDS_E, NUM_LEDS_F, NUM_LEDS_G};
    
    // Rainbow wave
    for (int hue = 0; hue < 255; hue += 64) {
        esp_task_wdt_reset();  // Feed watchdog during long animation
        for (int i = 0; i < TOTAL_LEDS; i++) {
            int current = 0;
            for (int s = 0; s < 7; s++) {
                if (i >= current && i < current + counts[s]) {
                    strips[s][i - current] = CHSV(hue, 255, 255);
                }
                current += counts[s];
            }
            FastLED.show();
            
            for (int s = 0; s < 7; s++) {
                fadeToBlackBy(strips[s], counts[s], 64);
            }
            delay(STARTUP_LED_DELAY);
        }
    }
    
    esp_task_wdt_reset();  // Feed watchdog before flash sequence
    
    // Flash all white
    for (int i = 0; i < 3; i++) {
        for (int s = 0; s < 7; s++) {
            fill_solid(strips[s], counts[s], CRGB::White);
        }
        FastLED.show();
        delay(STARTUP_FLASH_DELAY);
        
        FastLED.clear();
        FastLED.show();
        delay(STARTUP_FLASH_DELAY);
    }
    
    applyProfile();
    FastLED.show();
    Serial.println(F("Startup sequence complete!"));
}

// ============================================================================
// Setup Function
// ============================================================================
void setup() {
    // 1. Pre-drive all 7 LED data pins LOW immediately so no strip floats
    // before RMT takes ownership.
    static const int kLedPins[] = {
        DATA_PIN_A, DATA_PIN_B, DATA_PIN_C, DATA_PIN_D,
        DATA_PIN_E, DATA_PIN_F, DATA_PIN_G
    };
    esp32s3RmtPreinitPins(kLedPins, sizeof(kLedPins) / sizeof(kLedPins[0]));

    Serial.begin(SERIAL_BAUD);

    // 2. Register all 7 strips using the time-multiplexed native RMT5 driver
    // (one TX channel shared across all strips, internal SRAM TX buffer,
    // bounded timeout). Uses GRB directly — the old GBR workaround existed
    // only because FastLED's I2S driver.h hardcoded #define COLOR_ORDER_RBG.
    static Esp32S3RmtController<DATA_PIN_A, GRB> ctrlA;
    static Esp32S3RmtController<DATA_PIN_B, GRB> ctrlB;
    static Esp32S3RmtController<DATA_PIN_C, GRB> ctrlC;
    static Esp32S3RmtController<DATA_PIN_D, GRB> ctrlD;
    static Esp32S3RmtController<DATA_PIN_E, GRB> ctrlE;
    static Esp32S3RmtController<DATA_PIN_F, GRB> ctrlF;
    static Esp32S3RmtController<DATA_PIN_G, GRB> ctrlG;
    FastLED.addLeds(&ctrlA, leds_a, NUM_LEDS_A);
    FastLED.addLeds(&ctrlB, leds_b, NUM_LEDS_B);
    FastLED.addLeds(&ctrlC, leds_c, NUM_LEDS_C);
    FastLED.addLeds(&ctrlD, leds_d, NUM_LEDS_D);
    FastLED.addLeds(&ctrlE, leds_e, NUM_LEDS_E);
    FastLED.addLeds(&ctrlF, leds_f, NUM_LEDS_F);
    FastLED.addLeds(&ctrlG, leds_g, NUM_LEDS_G);
    set_max_power_in_volts_and_milliamps(5, 4000);
    FastLED.clear();
    FastLED.show();

    delay(100);

    gBootResetReason = esp_reset_reason();
    Serial.println(F("\n============================================"));
    Serial.print(F("RGB DPL Controller v"));
    Serial.println(VERSION);
    Serial.print(F("Reset reason: "));
    Serial.println(resetReasonString(gBootResetReason));
    Serial.println(F("============================================"));

    // Configure voltage monitor thresholds
    GREEN_VCC = DEFAULT_LIMIT_GREEN;
    YELLOW_VCC = DEFAULT_LIMIT_YELLOW;
    RED_VCC = DEFAULT_LIMIT_RED;
    Serial.println(F("Voltage monitor defaults: 12V / 100k-10k"));
    
    // Initialize/reconfigure watchdog timer (Arduino-ESP32 3.x pre-inits TWDT at 5 s)
    Serial.println(F("Enabling watchdog timer..."));
    #if ESP_ARDUINO_VERSION >= ESP_ARDUINO_VERSION_VAL(3, 0, 0)
    esp_task_wdt_config_t wdt_config = {
        .timeout_ms = WDT_TIMEOUT * 1000,
        .idle_core_mask = (1 << portNUM_PROCESSORS) - 1,
        .trigger_panic = true
    };
    esp_err_t wdtErr = esp_task_wdt_init(&wdt_config);
    if (wdtErr == ESP_ERR_INVALID_STATE) {
        wdtErr = esp_task_wdt_reconfigure(&wdt_config);
    }
    if (wdtErr != ESP_OK) {
        Serial.printf("WARNING: TWDT config returned %d\n", wdtErr);
    }
    esp_err_t addErr = esp_task_wdt_add(NULL);
    if (addErr != ESP_OK && addErr != ESP_ERR_INVALID_STATE) {
        Serial.printf("WARNING: TWDT add returned %d\n", addErr);
    }
    #else
    esp_task_wdt_init(WDT_TIMEOUT, true);
    esp_task_wdt_add(NULL);
    #endif
    
    // Initialize EEPROM (continue with RAM defaults if unavailable — never hang)
    Serial.println(F("Initializing EEPROM..."));
    eepromReady = EEPROM.begin(EEPROM_SIZE);
    if (!eepromReady) {
        Serial.println(F("ERROR: EEPROM initialization failed! Running with RAM defaults."));
    }
    
    // Configure GPIO
    pinMode(LEFT_DOOR_PIN, INPUT_PULLUP);
    pinMode(RIGHT_DOOR_PIN, INPUT_PULLUP);
    
    // Initialize I2C (no mutex needed with critical sections)
    Serial.println(F("Initializing I2C..."));
    Wire.begin(0x20);
    Wire.onReceive(i2cReceiveEvent);
    
    // Load configuration
    Serial.println(F("Loading configuration..."));
    Serial.flush();
    if (eepromReady) {
        if (!loadSystemConfig()) {
            Serial.println(F("WARNING: System config load failed"));
        }
    } else {
        sysConfig.defaultProfile = 0;
        sysConfig.bootCount = 0;
        sysConfig.voltageR1 = DEFAULT_VOLTAGE_R1;
        sysConfig.voltageR2 = DEFAULT_VOLTAGE_R2;
        sysConfig.limitRed = DEFAULT_LIMIT_RED;
        sysConfig.limitYellow = DEFAULT_LIMIT_YELLOW;
        sysConfig.limitGreen = DEFAULT_LIMIT_GREEN;
        sysConfig.limitCharge = DEFAULT_LIMIT_CHARGE;
        sysConfig.monitorVccEnabled = false;
        sysConfig.wcbEnabled = false;
        sysConfig.wcbOct2 = 0;
        sysConfig.wcbOct3 = 0;
        sysConfig.wcbPassword[0] = '\0';
        sysConfig.wcbQuantity = 0;
        sysConfig.wcbDeviceID = 0;
    }
    
    Serial.print(F("Boot count: "));
    Serial.println(sysConfig.bootCount);
    
    if (eepromReady && sysConfig.defaultProfile > 0 && sysConfig.defaultProfile <= 5) {
        Serial.print(F("Loading default profile "));
        Serial.println(sysConfig.defaultProfile);
        if (!loadProfile(sysConfig.defaultProfile - 1)) {
            Serial.println(F("WARNING: Profile load failed, using defaults"));
            initDefaultProfile();
        }
    } else {
        Serial.println(F("No default profile, using defaults"));
        initDefaultProfile();
    }

    currentProfile.voltageMonitorEnabled = sysConfig.monitorVccEnabled;

    // Create WCB RX queue before starting WCB_Client so early callbacks never drop
    wcbRxQueue = xQueueCreate(WCB_RX_QUEUE_DEPTH, sizeof(WcbRxItem));

    // Initialize WCB networking (if configured)
    if (sysConfig.wcbEnabled) {
        Serial.println(F("Starting WCB client..."));
        Serial.flush();
        wcbClient = new WCB_Client(sysConfig.wcbOct2, sysConfig.wcbOct3, sysConfig.wcbPassword,
                                   sysConfig.wcbQuantity, sysConfig.wcbDeviceID, onWcbCommand);
        if (wcbClient->begin()) {
            wcbClient->setIdentity("RGB-DPL", VERSION);
            if (sysConfig.wcbDeviceID != WCB_SPECIAL_ID) {
                wcbClient->enableSpecialPeer();
            }
            Serial.println(F("WCB client online"));
        } else {
            Serial.println(F("ERROR: WCB client failed to start"));
        }
    }

    // Initialize CapabilitiesAPI (CAPI)
    static const capabilities::BoardDescription capiDesc = {
        CAPI_BOARD_ID,
        CAPI_BOARD_NAME,
        CAPI_BOARD_TYPE,
        VERSION BUILD_FIRMWARE_SUFFIX,
        BUILD_FIRMWARE_DATE,
        CAPI_DESCRIPTION,
        0,
        CAPI_COMMAND_PREFIXES,
    };
    static capabilities::Board boardInstance(capiDesc, nullptr, &dplCommands,
                                             static_cast<uint16_t>(esp_random() & 0xFFFF));
    boardInstance.setSystemHandler(&dplSystem);
    boardInstance.setLightHandler(&dplLights);
    boardInstance.setTelemHandler(&dplTelem);
    boardInstance.setParamHandler(&dplParams);
    boardInstance.setCommandPrefixFlags(CAPI_COMMAND_PREFIX_FLAGS);
    static capabilities::BoardLink linkInstance(boardInstance, capiSink);
    capiBoard = &boardInstance;
    capiLink = &linkInstance;

    // Boot dark — no self-test flash. Panels stay off until a command is
    // received (see blackoutCBI/blackoutLDPL/blackoutRest and the wake check
    // in processSerialCommand).
    FastLED.clear();
    FastLED.show();
    wasAllDark = true;
    lastLedShowMs = millis();

    // System ready
    Serial.println(F("\n============================================"));
    Serial.println(F("System ready (display off). Type HELP for commands."));
    Serial.println(F("============================================\n"));
    
    // Print health info
    Serial.print(F("Free heap: "));
    Serial.print(ESP.getFreeHeap());
    Serial.println(F(" bytes"));
}

// ============================================================================
// Main Loop
// ============================================================================
void loop() {
    // Feed watchdog
    esp_task_wdt_reset();

    // Drive WCB heartbeats/offline-detection and CAPI replies every iteration
    if (wcbClient) wcbClient->update();
    if (capiLink) capiLink->poll();

    // Deferred reboot requested via CAPI SYS,REBOOT (lets OK reply flush first)
    if (pendingReboot && static_cast<int32_t>(millis() - rebootAtMs) >= 0) {
        Serial.flush();
        delay(20);
        ESP.restart();
    }

    // Drain WCB RX queue (CAPI frames bypass CLI dispatch and never wake panels)
    if (wcbRxQueue != nullptr) {
        WcbRxItem item;
        while (xQueueReceive(wcbRxQueue, &item, 0) == pdTRUE) {
            if (isCapiLine(item.command)) {
                if (capiLink) capiLink->handle(item.command, item.senderID);
            } else {
                Serial.printf("[WCB] Command from WCB%d: %s\n", item.senderID, item.command);
                processSerialCommand(item.command);
            }
        }
    }

    // === Serial Input Handling ===
    if (Serial.available() > 0) {
        isWaitingForCommand = true;
        lastSerialActivityTime = millis();
        
        while (Serial.available() > 0) {
            char inChar = Serial.read();
            
            if (inChar == '\n' || inChar == '\r') {
                if (serialBufferPos > 0) {
                    serialBuffer[serialBufferPos] = '\0';
                    if (isCapiLine(serialBuffer)) {
                        if (capiLink) capiLink->handle(serialBuffer, kCapiSerialOrigin);
                    } else {
                        processSerialCommand(serialBuffer);
                    }
                }
                serialBufferPos = 0;
                memset(serialBuffer, 0, sizeof(serialBuffer));
                isWaitingForCommand = false;
            }
            else if (inChar >= 32 && inChar < 127) {
                if (serialBufferPos < SERIAL_BUFFER_SIZE - 1) {
                    serialBuffer[serialBufferPos++] = inChar;
                } else {
                    // Buffer full - discard command
                    Serial.println(F("ERROR: Command too long"));
                    serialBufferPos = 0;
                    memset(serialBuffer, 0, sizeof(serialBuffer));
                    isWaitingForCommand = false;
                }
            }
        }
    }
    
    // Overflow-safe timeout check
    if (isWaitingForCommand) {
        uint32_t elapsed = millis() - lastSerialActivityTime;
        if (elapsed > SERIAL_TIMEOUT_MS) {
            isWaitingForCommand = false;
            serialBufferPos = 0;
            memset(serialBuffer, 0, sizeof(serialBuffer));
            Serial.println(F("ERROR: Command timeout"));
        }
    }
    
    // === Main Animation Logic ===
    if (!isWaitingForCommand) {
        // Process I2C commands (with critical section protection)
        bool localI2CCommandReady = false;
        portENTER_CRITICAL(&i2cMux);
        if (i2cCommandReady) {
            localI2CCommandReady = true;
            i2cCommandReady = false;
        }
        portEXIT_CRITICAL(&i2cMux);
        
        if (localI2CCommandReady) {
            processI2CCommand();
        }

        // Config mode takes priority
        if (configMode) {
            handleConfigMode();
            return;
        }

        // Sequence mode auto-cycling
        if (currentProfile.sequenceMode && sequenceTimer.ready()) {
            currentProfile.cbiMode = (currentProfile.cbiMode + 1) % 7;
            currentProfile.ldplMode = (currentProfile.ldplMode + 1) % 4;
            currentProfile.cslMode = (currentProfile.cslMode % 7) + 1;
        }

        // Determine if all panels are currently dark
        bool leftDoorActive = !blackoutRest && (digitalRead(LEFT_DOOR_PIN) == LOW);
        bool cbiActive = !blackoutCBI && (digitalRead(RIGHT_DOOR_PIN) == LOW);
        bool ldplActive = !blackoutLDPL;
        bool cslActive = !blackoutCSL;
        bool allDark = !leftDoorActive && !cbiActive && !ldplActive && !cslActive;

        uint32_t nowMs = millis();
        bool shouldShow = false;
        if (allDark) {
            if (!wasAllDark || (nowMs - lastLedShowMs) >= LED_DARK_REFRESH_MS) {
                shouldShow = true;
            }
        } else {
            if (wasAllDark || (nowMs - lastLedShowMs) >= LED_FRAME_INTERVAL_MS) {
                shouldShow = true;
            }
        }

        if (shouldShow) {
            // Calculate speed multipliers from personality
            int8_t persParams[4];
            memcpy_P(persParams, PERSONALITY_PARAMS[currentProfile.personality], sizeof(persParams));
            float globalSpeedMult = (persParams[0] / 10.0f) * (currentProfile.animSpeed / 5.0f);
            float cbiSpeedMult = (persParams[0] / 10.0f) * (currentProfile.cbiSpeed / 5.0f);
            if (globalSpeedMult < 0.05f) globalSpeedMult = 0.05f;
            if (cbiSpeedMult < 0.05f) cbiSpeedMult = 0.05f;
            
            // Update timer intervals
            topBlockTimer.setInterval(TOPBLOCK_BASE_INTERVAL / globalSpeedMult);
            blueTimer.setInterval(BLUE_BASE_INTERVAL / globalSpeedMult);
            bargraphTimer.setInterval(BARGRAPH_BASE_INTERVAL / globalSpeedMult);
            bottomTimer.setInterval(BOTTOM_BASE_INTERVAL / globalSpeedMult);
            redTimer.setInterval(RED_BASE_INTERVAL / globalSpeedMult);
            
            uint32_t cbiInterval = (currentProfile.cbiMode == 1) ? 
                                   (CBI_ESB_INTERVAL / cbiSpeedMult) : 
                                   (CBI_BASE_INTERVAL / cbiSpeedMult);
            cbiTimer.setInterval(cbiInterval);
            cslTimer.setInterval(map(currentProfile.cslSpeed, 1, 10, 240, 20));
            
            // === Left Door Panels ===
            if (leftDoorActive) {
                if (topBlockTimer.ready()) updateTopBlocks();
                if (blueTimer.ready()) updateBlueLEDs();
                if (bargraphTimer.ready()) updateBargraph();
                if (bottomTimer.ready()) updateBottomLEDs();
                if (redTimer.ready()) updateRedLEDs();
                updateVuMeter();
            } else {
                fill_solid(leds_a, NUM_LEDS_A, CRGB::Black);
                fill_solid(leds_b, NUM_LEDS_B, CRGB::Black);
                fill_solid(leds_c, NUM_LEDS_C, CRGB::Black);
                fill_solid(leds_d, NUM_LEDS_D, CRGB::Black);
            }
            
            // === Right Door Panel (CBI) ===
            if (cbiActive) {
                if (cbiTimer.ready()) {
                    updateCBILEDs();
                }
            } else {
                fill_solid(leds_f, NUM_LEDS_F, CRGB::Black);
            }

            // === LDPL and CSL (always active) ===
            if (ldplActive) {
                updateLDPL();
            } else {
                fill_solid(leds_e, NUM_LEDS_E, CRGB::Black);
            }
            if (cslActive) {
                if (cslTimer.ready()) {
                    updateCSL();
                }
            } else {
                fill_solid(leds_g, NUM_LEDS_G, CRGB::Black);
            }
            
            // Update LEDs
            FastLED.show();
            wasAllDark = allDark;
            lastLedShowMs = nowMs;
        }
        
        // Global hue increment
        EVERY_N_MILLISECONDS(20) {
            gHue++;
            lHue++;
        }
    }
}
