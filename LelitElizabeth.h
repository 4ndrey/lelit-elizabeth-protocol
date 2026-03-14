#pragma once
#include <Arduino.h>

// ─────────────────────────────────────────────────────────────────────────────
//  Lelit Elizabeth V3 – UART protocol library
//
//  Bus: 9600 bps 8N1, INVERTED signalling.
//  LCC is master. Message exchange: LCC sends 0x80 (5 bytes),
//  Control Board replies with 0x81 (18 bytes).
// ─────────────────────────────────────────────────────────────────────────────

// ── Packet sizes ──────────────────────────────────────────────────────────────
static constexpr uint8_t  LELIT_LCC_MSG_LEN   = 5;   // 0x80  LCC → Board
static constexpr uint8_t  LELIT_BOARD_MSG_LEN = 18;  // 0x81  Board → LCC
static constexpr uint8_t  LELIT_MSG_ID_LCC    = 0x80;
static constexpr uint8_t  LELIT_MSG_ID_BOARD  = 0x81;

// ── Steam boiler Water-level threshold (below = boiler full) ───────────────────────────────
static constexpr uint16_t LELIT_WL_FULL_THRESHOLD = 128;

// ── SR1 bitmasks (jj byte in 0x80) ───────────────────────────────────────────
static constexpr uint8_t SR1_LED_TOP  = 1 << 0; // CN6_1  top LED
static constexpr uint8_t SR1_LED_BOT  = 1 << 1; // CN6_3  bottom LED
static constexpr uint8_t SR1_LED_MID  = 1 << 2; // CN6_5  middle LED
static constexpr uint8_t SR1_CB_RELAY = 1 << 3; // CN9    brew-boiler SSR
static constexpr uint8_t SR1_SOL_C    = 1 << 4; // FA8    coffee solenoid
static constexpr uint8_t SR1_SOL_I    = 1 << 5; // FA10   inlet solenoid (preinfusion)

// ── SR2 bitmasks (ii byte in 0x80) ───────────────────────────────────────────
static constexpr uint8_t SR2_MANO     = 1 << 0; // CN5    manometer light
static constexpr uint8_t SR2_SB_RELAY = 1 << 1; // CN7    steam-boiler SSR
static constexpr uint8_t SR2_PUMP     = 1 << 4; // FA7    pump
static constexpr uint8_t SR2_SOL_W    = 1 << 5; // FA9    water solenoid

// ── Status byte bitmasks (uu byte in 0x81) ───────────────────────────────────
static constexpr uint8_t STATUS_BTN_TOP    = 0x08; // Button 1 (top)
static constexpr uint8_t STATUS_BTN_MID    = 0x10; // Button 2 (middle)
static constexpr uint8_t STATUS_BTN_BOT    = 0x20; // Button W (bottom)
static constexpr uint8_t STATUS_TANK_EMPTY = 0x40; // Water tank empty


// ─────────────────────────────────────────────────────────────────────────────
//  LccMsg – what the LCC sends to the Control Board (0x80, 5 bytes)
//  80 ii jj bb zz
//    ii = SR2, jj = SR1, bb = front buttons, zz = checksum mod 128
// ─────────────────────────────────────────────────────────────────────────────
struct LccMsg {
    // SR2 outputs
    bool pump       = false; // FA7   pump relay
    bool sbRelay    = false; // CN7   steam-boiler SSR
    bool solWater   = false; // FA9   water solenoid
    bool manoLight  = false; // CN5   manometer light

    // SR1 outputs
    bool cbRelay    = false; // CN9   brew-boiler SSR
    bool solCoffee  = false; // FA8   coffee solenoid
    bool solInlet   = false; // FA10  inlet solenoid (preinfusion)
    bool ledTop     = false; // CN6_1
    bool ledMid     = false; // CN6_5
    bool ledBot     = false; // CN6_3

    // Front-panel buttons
    bool btnMinus   = false;
    bool btnPlus    = false;

    // Encode to 5-byte wire format. Returns false if buf is null.
    bool encode(uint8_t buf[LELIT_LCC_MSG_LEN]) const;

    // Decode from 5-byte wire format. Returns false on bad checksum / wrong id.
    bool decode(const uint8_t buf[LELIT_LCC_MSG_LEN]);
};


// ─────────────────────────────────────────────────────────────────────────────
//  BoardMsg – what the Control Board sends to the LCC (0x81, 18 bytes)
//  81 uu cc cc cc ss ss ss CC CC CC SS SS SS tt tt tt zz
//    uu = status, cc/CC = CB temp lo/hi, ss/SS = SB temp lo/hi
//    tt = service-boiler water level, zz = checksum mod 128
// ─────────────────────────────────────────────────────────────────────────────
struct BoardMsg {
    // Buttons / status (read-only from the board's perspective)
    bool btnTop       = false; // Button 1 pressed
    bool btnMid       = false; // Button 2 pressed
    bool btnBot       = false; // Button W pressed
    bool tankEmpty    = false; // Water tank empty flag

    // Temperatures in degrees Celsius (NAN if conversion failed)
    float cbTemp      = NAN;   // Coffee/brew boiler
    float sbTemp      = NAN;   // Service/steam boiler

    // Raw ADC values (uint16, or 0xFFFF if unavailable)
    uint16_t cbAdcLo  = 0xFFFF;
    uint16_t cbAdcHi  = 0xFFFF;
    uint16_t sbAdcLo  = 0xFFFF;
    uint16_t sbAdcHi  = 0xFFFF;

    // Service-boiler water level (CN1).
    // Normal (full) ≈ 128; drops to ~600 when service boiler is empty.
    uint16_t waterLevel = 0xFFFF;
    bool     waterLow   = false; // true when waterLevel > LELIT_WL_FULL_THRESHOLD

    // Raw status byte
    uint8_t  statusByte = 0;

    // Decode from 18-byte wire format. Returns false on bad checksum / wrong id.
    bool decode(const uint8_t buf[LELIT_BOARD_MSG_LEN]);
};


// ─────────────────────────────────────────────────────────────────────────────
//  LelitBus – wraps a HardwareSerial and handles the message loop.
//
//  Wiring (man-in-the-middle between Control Board and LCC):
//    Serial RX ← Control Board TX  (0x81 messages)
//    Serial TX → LCC RX             (forwarded / modified 0x81 messages)
//
//  Usage:
//    LelitBus bus(Serial2);
//    bus.begin(16 /*rx*/, 17 /*tx*/);
//
//    void loop() {
//        bool updated = bus.update();
//        if (updated) {
//            const BoardMsg& m = bus.boardMsg();
//            // read m.cbTemp, m.btnTop, ...
//            // optionally patch a byte before forwarding:
//            // bus.patchByte(1, m.statusByte | STATUS_BTN_TOP);
//            bus.forward();
//        }
//    }
// ─────────────────────────────────────────────────────────────────────────────
class LelitBus {
public:
    explicit LelitBus(HardwareSerial& serial) : _serial(serial) {}

    // Init UART at 9600 bps, inverted signalling.
    void begin(int8_t rxPin = -1, int8_t txPin = -1);

    // Call in loop(). Returns true when a fresh BoardMsg is available.
    bool update();

    // Last successfully parsed BoardMsg.
    const BoardMsg& boardMsg() const { return _board; }

    // Encode a LccMsg and write it onto the bus as a 0x80 packet.
    // Use this when the ESP32 acts as LCC master (no real LCC on the bus).
    // Returns false if encoding fails.
    bool sendLcc(const LccMsg& msg);

    // Send the safe 0x80 packet (all outputs off): 80 00 00 00 00.
    // Call once at startup when acting as LCC master to put the board
    // into a known idle state before sending real commands.
    void initLcc();

    // Patch one byte in the buffered 0x81 packet and recompute its checksum.
    // Call this after update() returns true and before forward().
    // idx must be in [1, LELIT_BOARD_MSG_LEN-2]  (0 = id byte, last = checksum).
    void patchByte(uint8_t idx, uint8_t val);

    // Forward the current (possibly patched) 0x81 buffer to the LCC.
    // Call once per update() cycle, after any patchByte() calls.
    void forward();

private:
    HardwareSerial& _serial;
    BoardMsg        _board;
    uint8_t         _buf[LELIT_BOARD_MSG_LEN];
    uint8_t         _pos    = 0;
    bool            _newMsg = false;
};


// ─────────────────────────────────────────────────────────────────────────────
//  Utility functions  (Lelit:: namespace)
// ─────────────────────────────────────────────────────────────────────────────
namespace Lelit {

// Decode 3-byte "weird number" to uint16. Returns 0xFFFF on unknown encoding.
uint16_t decodeWeird(uint8_t b0, uint8_t b1, uint8_t b2);

// ADC value → temperature °C (low-gain ADC, polynomial fit)
float adcToTempLo(uint16_t adc);

// ADC value → temperature °C (high-gain ADC, polynomial fit)
float adcToTempHi(uint16_t adc);

// Choose best temperature from lo/hi ADC pair.
// Returns high-gain if valid, falls back to low-gain, NAN if both invalid.
float bestTemp(uint16_t adcLo, uint16_t adcHi);

// CheckSum8 Modulo 128 over len bytes.
uint8_t checksum(const uint8_t* buf, uint8_t len);

} // namespace Lelit
