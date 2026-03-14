## LelitElizabeth
Arduino/ESP32 library for the **Lelit Elizabeth V3** internal UART protocol.

# lelit-elizabeth-protocol
Protocol fork of [lelit-bianca-protocol](https://github.com/magnusnordlander/lelit-bianca-protocol) adapted for the Lelit Elizabeth V3.

## Architecture
The Lelit Elizabeth has a split controller architecture. One part, the control board, does power management, controls relays, and ADC, and the other part, the LCC, drives the display and buttons, and acts as a PID controller. These two parts communicate via a bus, which is the main focus of this project.

The bus is 6 wires with the following purpose:

* Pinout (red wire is pin 6):
  * Pin 1: 12V for OLED (Measured 12.6V) // suitable as power supply for ESP32
  * Pin 2: TX (to Control board, 3V3)
  * Pin 3: RX (from Control board, 5V)
  * Pin 4: GND
  * Pin 5: 3V3 for OLED (Measured 3.1V)
  * Pin 6: 3V3 for MCU(Measured 3.1V)

The TX and RX pins is a UART running at 9600 bps 8N1 with inverted signalling. The LCC acts as the bus master. It sends a message to the control board, and the control board replies.

## Mapping of the Control Board connectors:

```
CN1 = Service Water level
CN2 = Tank level
CN3 = Service temp
CN4 = Brew temp
CN5 = Manometer light
CN6_1 = Top button LED (1)
CN6_3 = Bottom button LED (Water)
CN6_5 = Middle button LED (2)
CN7 = Service SSR
CN9 = Brew SSR

FA7 = Pump
FA8 = Solenoid Coffee
FA9 = Solenoid Water
FA10 = Solenoid Inlet (Preinfusion)
```

## LCC to Control Board messages

```
80:11:17:00:28
80 ii jj bb zz

ii = shift register 2
jj = shift register 1
bb = front buttons, 0x08 if the minus button is pressed, 0x04 if the plus button is pressed, and 0x0B if both.
zz = checksum, CheckSum8 Modulo 128
```

### The shift registers

In the control board there are two shift registers, which are unlabled on the PCB, but which I call Shift Register 1 and Shift Register 2. 
They are both STPIC6C595's, and SER_OUT of SR1 is connected to SER_IN of SR2. SR1 gets its data from the control board MCU (a STM8S003F3P6).

Here's bitmask values for what the different bits in the shift registers do:

```
typedef enum : uint8_t {
    LCC_SHIFT_REGISTER_1_CN6_1 = 1 << 0,
    LCC_SHIFT_REGISTER_1_CN6_3 = 1 << 1,
    LCC_SHIFT_REGISTER_1_CN6_5 = 1 << 2,
    LCC_SHIFT_REGISTER_1_CN9_BREW_BOILER_RELAY = 1 << 3,
    LCC_SHIFT_REGISTER_1_FA8_SOLENOID_COFFEE = 1 << 4,
    LCC_SHIFT_REGISTER_1_FA10_SOLENOID_INLET = 1 << 5,
    LCC_SHIFT_REGISTER_1_CN10_DISABLE_OLED_12V = 1 << 6, // Maybe. They are connected to some kind of transistor that would presumably cut power to 12V on CN10 if used, but this has not been tested yet
    LCC_SHIFT_REGISTER_1_CN10_DISABLE_OLED_3V3 = 1 << 7, // Maybe. They are connected to some kind of transistor that would presumably cut power to 3V3 OLED on CN10 if used, but this has not been tested yet
} LccShiftRegister1Flags;

typedef enum : uint8_t {
    LCC_SHIFT_REGISTER_2_CN5_MANOMETER_LIGHT = 1 << 0,
    LCC_SHIFT_REGISTER_2_CN7_SERVICE_BOILER_RELAY = 1 << 1,
    LCC_SHIFT_REGISTER_2_FA7_PUMP_RELAY = 1 << 4,
    LCC_SHIFT_REGISTER_2_FA9_SOLENOID_WATER = 1 << 5,
} LccShiftRegister2Flags;
```

When the control board starts up, it starts up in a safe state, i.e. all relays off and all solenoids closed: `80 00 00 00 00`
However, **it does not reset to a safe state if it stops receiving messages from the LCC**. If the LCC is about to stop sending messages, it is therefore *highly* advisable to first send LCC packets to set the control board to a safe state.

## Control board to LCC messages

```
81:00:00:5D:7F:00:79:7F:02:5D:7F:03:2B:00:02:05:7F:67
81 uu cc cc cc ss ss ss CC CC CC SS SS SS tt tt tt zz

u = status byte: 0x08 = Top Button (1) is pressed, 0x10 = Middle button (2) is pressed, 0x20 = Bottom button (water) is pressed, 0x40 = empty water tank
c = coffee boiler temperature, low gain
C = coffee boiler temperature, high gain
s = service boiler temperature, low gain
S = service boiler temperature, high gain
t = service boiler water level, normal value is around 128, once the level drops it goes to around 600 pretty quick.
z = checksum, CheckSum8 Modulo 128
```

### Protocol overview

| ID   | Direction   | Length | Description |
|------|-------------|--------|-------------|
| 0x80 | LCC → Board | 5 B    | Actuator commands + button state |
| 0x81 | Board → LCC | 18 B   | Temperatures, water level, button leds |

Wire format:

    0x80:  80 ii jj bb zz
             ii = SR2 bitmask, jj = SR1 bitmask, bb = front buttons
             zz = CheckSum8 Mod128 over bytes 0-3

    0x81:  81 uu cc cc cc ss ss ss CC CC CC SS SS SS tt tt tt zz
             uu = status/buttons, cc/CC = CB temp lo/hi ADC (3-byte each)
             ss/SS = SB temp lo/hi ADC, tt = service-boiler water level
             zz = CheckSum8 Mod128 over bytes 0-16

### Wiring (man-in-the-middle mode)

    Control Board TX  ->  ESP32 RX (GPIO16)
    ESP32 TX (GPIO17) ->  LCC RX

### Quick start

    #include <LelitElizabeth.h>

    LelitBus lelit(Serial2);

    void setup() {
        lelit.begin(16 /*rx*/, 17 /*tx*/);
    }

    void loop() {
        bool updated = lelit.update();
        if (updated) {
            const BoardMsg& m = lelit.boardMsg();
            Serial.printf("CB: %.1fC  SB: %.1fC  WL: %d\n",
                          m.cbTemp, m.sbTemp, m.waterLevel);

            // Optionally patch any byte before forwarding:
            if (someCondition)
                lelit.patchByte(1, m.statusByte | STATUS_BTN_TOP);

            lelit.forward();  // send (possibly patched) packet to LCC
        }
    }

### Acting as LCC master (no real LCC on bus)

    // Send safe idle packet first (all outputs off):
    lelit.initLcc();

    LccMsg cmd;
    cmd.pump      = true;
    cmd.cbRelay   = true;
    cmd.solCoffee = true;
    cmd.ledTop    = true;

    lelit.sendLcc(cmd);   // encodes to  80 ii jj bb zz  and writes to serial

### API reference

#### LelitBus

| Method                    | Description |
|---------------------------|-------------|
| begin(rxPin, txPin)       | Start UART at 9600 bps, inverted |
| update() -> bool          | Call in loop(). Returns true when a new BoardMsg arrived. Does NOT forward automatically. |
| boardMsg() -> BoardMsg&   | Last decoded 0x81 message |
| patchByte(idx, val)       | Overwrite byte idx in the buffered 0x81 packet and recompute checksum. Call after update(), before forward(). |
| forward()                 | Write the current (possibly patched) 0x81 buffer to the LCC. Call once per cycle. |
| sendLcc(LccMsg&) -> bool  | Encode and transmit a 0x80 packet (master mode) |
| initLcc()                 | Transmit the safe idle packet `80 00 00 00 00` (all outputs off). Call once at startup when acting as LCC master. |

#### LccMsg fields (0x80)

| Field        | Connector | Description |
|--------------|-----------|-------------|
| pump         | FA7       | Pump relay |
| sbRelay      | CN7       | Steam-boiler SSR |
| solWater     | FA9       | Water fill solenoid |
| manoLight    | CN5       | Manometer light |
| cbRelay      | CN9       | Brew-boiler SSR |
| solCoffee    | FA8       | Coffee / 3-way solenoid |
| solInlet     | FA10      | Inlet solenoid (preinfusion bypass) |
| ledTop/Mid/Bot | CN6     | Front-panel LEDs |
| btnMinus/Plus | —        | Front-panel button state |

SR1/SR2 bitmask constants: SR1_CB_RELAY, SR1_SOL_C, SR1_SOL_I, SR1_LED_TOP/MID/BOT,
SR2_PUMP, SR2_SB_RELAY, SR2_SOL_W, SR2_MANO.

#### BoardMsg fields (0x81)

| Field          | Type     | Description |
|----------------|----------|-------------|
| cbTemp         | float    | Brew-boiler temperature C (NAN if unavailable) |
| sbTemp         | float    | Steam-boiler temperature C (NAN if unavailable) |
| cbAdcLo/Hi     | uint16_t | Raw ADC values (0xFFFF = unavailable) |
| sbAdcLo/Hi     | uint16_t | Raw ADC values |
| waterLevel     | uint16_t | Service-boiler level (full ~128, empty ~600+) |
| waterLow       | bool     | true when waterLevel > LELIT_WL_FULL_THRESHOLD (128) |
| btnTop/Mid/Bot | bool     | Front-panel buttons |
| tankEmpty      | bool     | Water tank empty flag |
| statusByte     | uint8_t  | Raw status byte |

Status bitmask constants: STATUS_BTN_TOP (0x08), STATUS_BTN_MID (0x10),
STATUS_BTN_BOT (0x20), STATUS_TANK_EMPTY (0x40).

#### Lelit:: utility namespace

| Function                          | Description |
|-----------------------------------|-------------|
| decodeWeird(b0,b1,b2) -> uint16_t | Decode 3-byte ADC encoding used in 0x81 |
| adcToTempLo(adc) -> float         | Low-gain ADC to degrees C (cubic polynomial) |
| adcToTempHi(adc) -> float         | High-gain ADC to degrees C (cubic polynomial) |
| bestTemp(adcLo, adcHi) -> float   | Prefer high-gain; fall back to low-gain; NAN if both invalid |
| checksum(buf, len) -> uint8_t     | CheckSum8 Mod128 |
