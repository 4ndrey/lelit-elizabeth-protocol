#include "LelitElizabeth.h"
#include <math.h>

// ─────────────────────────────────────────────────────────────────────────────
//  LccMsg
// ─────────────────────────────────────────────────────────────────────────────

bool LccMsg::encode(uint8_t buf[LELIT_LCC_MSG_LEN]) const {
    if (!buf) return false;

    uint8_t sr2 = 0;
    if (manoLight) sr2 |= SR2_MANO;
    if (sbRelay)   sr2 |= SR2_SB_RELAY;
    if (pump)      sr2 |= SR2_PUMP;
    if (solWater)  sr2 |= SR2_SOL_W;

    uint8_t sr1 = 0;
    if (ledTop)    sr1 |= SR1_LED_TOP;
    if (ledBot)    sr1 |= SR1_LED_BOT;
    if (ledMid)    sr1 |= SR1_LED_MID;
    if (cbRelay)   sr1 |= SR1_CB_RELAY;
    if (solCoffee) sr1 |= SR1_SOL_C;
    if (solInlet)  sr1 |= SR1_SOL_I;

    uint8_t bb = 0;
    if (btnMinus) bb |= 0x08;
    if (btnPlus)  bb |= 0x04;

    buf[0] = LELIT_MSG_ID_LCC;
    buf[1] = sr2;
    buf[2] = sr1;
    buf[3] = bb;
    buf[4] = Lelit::checksum(buf, 4);
    return true;
}

bool LccMsg::decode(const uint8_t buf[LELIT_LCC_MSG_LEN]) {
    if (!buf || buf[0] != LELIT_MSG_ID_LCC) return false;
    if (Lelit::checksum(buf, 4) != buf[4])  return false;

    uint8_t sr2 = buf[1];
    uint8_t sr1 = buf[2];
    uint8_t bb  = buf[3];

    pump       = sr2 & SR2_PUMP;
    sbRelay    = sr2 & SR2_SB_RELAY;
    solWater   = sr2 & SR2_SOL_W;
    manoLight  = sr2 & SR2_MANO;

    cbRelay    = sr1 & SR1_CB_RELAY;
    solCoffee  = sr1 & SR1_SOL_C;
    solInlet   = sr1 & SR1_SOL_I;
    ledTop     = sr1 & SR1_LED_TOP;
    ledMid     = sr1 & SR1_LED_MID;
    ledBot     = sr1 & SR1_LED_BOT;

    btnMinus   = bb & 0x08;
    btnPlus    = bb & 0x04;
    return true;
}


// ─────────────────────────────────────────────────────────────────────────────
//  BoardMsg
// ─────────────────────────────────────────────────────────────────────────────

bool BoardMsg::decode(const uint8_t buf[LELIT_BOARD_MSG_LEN]) {
    if (!buf || buf[0] != LELIT_MSG_ID_BOARD)     return false;
    if (Lelit::checksum(buf, 17) != buf[17])       return false;

    statusByte = buf[1];
    btnTop     = statusByte & STATUS_BTN_TOP;
    btnMid     = statusByte & STATUS_BTN_MID;
    btnBot     = statusByte & STATUS_BTN_BOT;
    tankEmpty  = statusByte & STATUS_TANK_EMPTY;

    // bytes 2-4:   CB low-gain
    // bytes 5-7:   SB low-gain
    // bytes 8-10:  CB high-gain
    // bytes 11-13: SB high-gain
    // bytes 14-16: SB water level
    cbAdcLo  = Lelit::decodeWeird(buf[2],  buf[3],  buf[4]);
    sbAdcLo  = Lelit::decodeWeird(buf[5],  buf[6],  buf[7]);
    cbAdcHi  = Lelit::decodeWeird(buf[8],  buf[9],  buf[10]);
    sbAdcHi  = Lelit::decodeWeird(buf[11], buf[12], buf[13]);
    waterLevel = Lelit::decodeWeird(buf[14], buf[15], buf[16]);

    cbTemp   = Lelit::bestTemp(cbAdcLo, cbAdcHi);
    sbTemp   = Lelit::bestTemp(sbAdcLo, sbAdcHi);

    waterLow = (waterLevel != 0xFFFF) && (waterLevel > LELIT_WL_FULL_THRESHOLD);
    return true;
}

// ─────────────────────────────────────────────────────────────────────────────
//  LelitBus
// ─────────────────────────────────────────────────────────────────────────────

void LelitBus::begin(int8_t rxPin, int8_t txPin) {
    _serial.begin(9600, SERIAL_8N1, rxPin, txPin, /*invert=*/true);
    _pos     = 0;
    _newMsg  = false;
}

bool LelitBus::update() {
    _newMsg = false;

    while (_serial.available()) {
        uint8_t b = (uint8_t)_serial.read();

        // Sync: wait for the 0x81 start byte
        if (_pos == 0 && b != LELIT_MSG_ID_BOARD) continue;

        _buf[_pos++] = b;

        if (_pos == LELIT_BOARD_MSG_LEN) {
            _pos = 0;
            if (_board.decode(_buf)) {
                _newMsg = true;
            }
        }
    }

    return _newMsg;
}

bool LelitBus::sendLcc(const LccMsg& msg) {
    uint8_t buf[LELIT_LCC_MSG_LEN];
    if (!msg.encode(buf)) return false;
    _serial.write(buf, LELIT_LCC_MSG_LEN);
    return true;
}

void LelitBus::patchByte(uint8_t idx, uint8_t val) {
    if (idx == 0 || idx >= LELIT_BOARD_MSG_LEN - 1) return; // protect id and checksum bytes
    _buf[idx]                    = val;
    _buf[LELIT_BOARD_MSG_LEN - 1] = Lelit::checksum(_buf, LELIT_BOARD_MSG_LEN - 1);
}

void LelitBus::forward() {
    _serial.write(_buf, LELIT_BOARD_MSG_LEN);
}

void LelitBus::initLcc() {
    // Send the "safe" 0x80 packet: all outputs off, no buttons.
    const uint8_t safe[LELIT_LCC_MSG_LEN] = {
        LELIT_MSG_ID_LCC, 0x00, 0x00, 0x00, 0x00
    };
    _serial.write(safe, LELIT_LCC_MSG_LEN);
}


// ─────────────────────────────────────────────────────────────────────────────
//  Utility namespace
// ─────────────────────────────────────────────────────────────────────────────
namespace Lelit {

uint8_t checksum(const uint8_t* buf, uint8_t len) {
    uint16_t sum = 0;
    for (uint8_t i = 0; i < len; i++) sum += buf[i];
    return sum % 128;
}

uint16_t decodeWeird(uint8_t b0, uint8_t b1, uint8_t b2) {
    if (b2 == 0x7F) return (uint16_t)((b1 | 0x80) + ((uint16_t)b0 << 8));
    if (b2 == 0x00) return (uint16_t)( b1         + ((uint16_t)b0 << 8));
    return 0xFFFF; // unknown encoding
}

float adcToTempLo(uint16_t adc) {
    double x = adc;
    return (float)(-1.99514e-7*x*x*x + 7.66659e-5*x*x + 0.546325171*x - 17.22637553);
}

float adcToTempHi(uint16_t adc) {
    double x = adc;
    return (float)(2.80075e-7*x*x*x - 0.000371374*x*x + 0.272450858*x - 4.737333399);
}

float bestTemp(uint16_t adcLo, uint16_t adcHi) {
    if (adcHi != 0xFFFF) return adcToTempHi(adcHi);
    if (adcLo != 0xFFFF) return adcToTempLo(adcLo);
    return NAN;
}

} // namespace Lelit
