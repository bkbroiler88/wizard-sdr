// ============================================================================
//  ESP32-S3 arbitrary-frequency CW carrier.
//
//  This is the thing the classic ESP32 can never do. On classic, libphy's
//  commit path inside wifiscwout() re-latches the WiFi channel's cached
//  frequency, so every PLL poke gets overridden -- the chip is permanently
//  stuck on the WiFi 5 MHz raster (see the signalhound-classic-tx-re notes).
//  On S3 the RF PLL's sigma-delta word is reachable through the analog
//  regi2c bus, so the carrier can be placed anywhere in the band.
//
//  Register sequence and the tune/key ritual are transcribed from
//    jochenhammes/esp32-sdr-trx   (firmware/src/radio.c, src/lo_plan.h,
//                                  src/board.h, protocol/transmit.h)
//  which is licensed 0BSD. Credit to Jochen Hammes; the reverse-engineering
//  write-up is in that repo's docs/research/TX-RESEARCH.md.
//
//  Scope here is deliberately CW only -- a steady keyed carrier, which is
//  what Signalhound's Transmit screen and Morse keyer need. The upstream
//  project also does FM/SSB by polar modulation (40 kHz pairs of PLL-word
//  delta + gain code, with host-side analytic-signal computation); that is a
//  much larger job and is not attempted here.
//
//  LEGAL: 2320-2450 MHz is the US 13 cm amateur allocation. Transmitting
//  here requires an amateur licence. The call-sign gate in main.cpp applies.
// ============================================================================
#ifdef SIGNALHOUND_S3

#include <Arduino.h>
#include <stdint.h>

extern "C" {
// libphy.a (S3) -- all verified present via nm on
//   framework-arduinoespressif32/tools/sdk/esp32s3/ld/libphy.a
void txcal_debuge_mode(void);
void txcal_work_mode(void);
void start_tx_tone_step(int a, int i, int g, int b, int q, int h);
// esp32s3.rom.ld: rom_i2c_writeReg = 0x40005d60, rom_i2c_readReg present.
// (The IDF wrapper esp_rom_regi2c_* is NOT exported in the Arduino build,
//  so we call the ROM entry points directly -- host id 1, as upstream does.)
void    rom_i2c_writeReg(int block, int host_id, int reg, int data);
uint8_t rom_i2c_readReg(int block, int host_id, int reg);
}

// --- analog (regi2c) blocks + registers, from upstream board.h / lo_plan.h
static constexpr int      I2C_RFPLL        = 0x62;
static constexpr int      I2C_SDM          = 0x63;
static constexpr int      CKGEN_BLOCK      = 0x65;
static constexpr int      CKGEN_REG        = 0;
static constexpr uint8_t  CKGEN_5_6_BIT    = 0x10;
static constexpr uint32_t RFPLL_OWNER_REG  = 0x6000E0C4u;  // bit 25 = sw control
static constexpr uint32_t TX_FRONTEND_REG  = 0x60006040u;  // bits 17:10 gain

// 13 cm amateur band limits, from upstream transmit.h. Kept as a hard clamp.
static constexpr uint32_t TX_MIN_HZ        = 2320000000u;
static constexpr uint32_t TX_MAX_HZ        = 2450000000u;
// Smooth, monotonic gain branch: 64 = strongest, 127 = weakest.
// ~0.28 dB per code across ~17.9 dB. g >= 128 is a flat plateau ~20 dB
// higher with almost no slope -- unusable, so we never go there.
static constexpr uint8_t  TX_GAIN_STRONGEST = 64;
static constexpr uint8_t  TX_GAIN_WEAKEST   = 127;

// PLL is 30 MHz * (32 + W/65536) in normal mode -> ~457.8 Hz per word step.
static constexpr uint32_t PLL_STEP_HZ      = 30000000u;
static constexpr uint32_t PLL_MIN_HZ       = 2210000000u;
static constexpr uint32_t PLL_MAX_HZ       = 2790000000u;

static volatile uint32_t* const kRfpllOwner = (volatile uint32_t*)RFPLL_OWNER_REG;
static volatile uint32_t* const kTxFrontend = (volatile uint32_t*)TX_FRONTEND_REG;

static bool     g_txOn    = false;
static uint32_t g_txHz    = 0;        // nominal requested
static uint32_t g_txActHz = 0;        // what the word actually lands on
static uint8_t  g_txGain  = TX_GAIN_WEAKEST;

// --- analog register helpers ------------------------------------------------
static inline uint8_t aRead(int block, int reg) {
    return rom_i2c_readReg(block, 1, reg);
}
static inline void aWrite(int block, int reg, uint8_t v) {
    rom_i2c_writeReg(block, 1, reg, v);
}
static inline void aBits(int block, int reg, uint8_t mask, uint8_t v) {
    uint8_t old = aRead(block, reg);
    aWrite(block, reg, (uint8_t)((old & ~mask) | (v & mask)));
}

static inline void pllCap(unsigned cap) {
    aWrite(I2C_RFPLL, 1, (uint8_t)cap);
    aBits (I2C_RFPLL, 2, 0x10, (uint8_t)((cap >> 8) << 4));
}
static inline void pllManualCap(bool manual) {
    aBits(I2C_RFPLL, 11, 0x40, manual ? 0x40 : 0);
}

// Gain field is (-g) & 0xFF in bits 17:10; read-modify-write, settles ~3us.
static inline void txSetGain(uint8_t g) {
    *kTxFrontend = (*kTxFrontend & ~(0xFFu << 10)) | ((((0u - (uint32_t)g)) & 0xFFu) << 10);
}

// --- LO planning (upstream lo_plan.h, normal mode only) ---------------------
// We stay in normal mode: the 5/6 path exists to reach below 2210 MHz, which
// is outside the 13 cm allocation we clamp to anyway.
static bool planLo(uint32_t hz, uint32_t* wordOut, uint32_t* actualOut) {
    if (hz < PLL_MIN_HZ || hz > PLL_MAX_HZ) return false;
    uint64_t scaled = ((uint64_t)hz * 65536u + PLL_STEP_HZ / 2u) / PLL_STEP_HZ;
    if (scaled < 32ull * 65536ull) return false;
    *wordOut   = (uint32_t)(scaled - 32ull * 65536ull);
    *actualOut = (uint32_t)(((uint64_t)PLL_STEP_HZ * scaled + 32768u) / 65536u);
    return true;
}

// --- tune_pll: program the SDM word, wait for PLL self-calibration, then
// scan all 512 VCO capacitor codes and pin the cap to the middle of the
// longest locked run. Transcribed from upstream radio.c:tune_pll().
// Costs ~10 ms (512 codes x 20 us), and the key sequence runs it twice.
static bool tunePll(uint32_t hz, uint32_t* actualOut) {
    uint32_t word, actual;
    if (!planLo(hz, &word, &actual)) return false;

    aBits(CKGEN_BLOCK, CKGEN_REG, CKGEN_5_6_BIT, 0);   // normal (not 5/6) LO
    *kRfpllOwner |= (1u << 25);                        // software owns RFPLL
    pllManualCap(false);

    // Sigma-delta word, bracketed by 0x07 / 0x17 on register 0.
    aWrite(I2C_SDM, 0, 0x07);
    aWrite(I2C_SDM, 3, (uint8_t)(word >> 16));
    aWrite(I2C_SDM, 4, (uint8_t)(word >> 8));
    aWrite(I2C_SDM, 5, (uint8_t)(word));
    aWrite(I2C_SDM, 0, 0x17);

    // Restart calibration and wait for it to report done (reg 7 bit 1).
    aBits(I2C_RFPLL, 0, 0x40, 0x40);
    aBits(I2C_RFPLL, 0, 0x20, 0x00);
    aBits(I2C_RFPLL, 0, 0x20, 0x20);
    aBits(I2C_RFPLL, 0, 0x40, 0x00);
    bool calibrated = false;
    for (unsigned poll = 0; poll < 100 && !calibrated; poll++) {
        delayMicroseconds(20);
        calibrated = (aRead(I2C_RFPLL, 7) & 2) != 0;
    }
    if (!calibrated) { Serial.println("[tx-s3] PLL cal timeout"); return false; }
    delayMicroseconds(5);

    uint8_t savedLow  = aRead(I2C_RFPLL, 1);
    uint8_t savedHigh = aRead(I2C_RFPLL, 2);
    uint8_t savedMode = aRead(I2C_RFPLL, 11);
    pllManualCap(true);
    unsigned runStart = 0, runLen = 0, bestStart = 0, bestLen = 0;
    for (unsigned cap = 0; cap < 512; cap++) {
        pllCap(cap);
        delayMicroseconds(20);
        bool locked = ((aRead(I2C_RFPLL, 12) >> 2) & 3) == 0;
        if (!locked) { runLen = 0; continue; }
        if (runLen++ == 0) runStart = cap;
        if (runLen > bestLen) { bestStart = runStart; bestLen = runLen; }
    }
    aWrite(I2C_RFPLL, 1, savedLow);
    aBits (I2C_RFPLL, 2, 0x10, savedHigh);
    aBits (I2C_RFPLL, 11, 0x40, savedMode);
    if (!bestLen) { Serial.println("[tx-s3] no PLL lock window"); return false; }

    pllCap(bestStart + (bestLen - 1) / 2);
    pllManualCap(true);
    if (actualOut) *actualOut = actual;
    return true;
}

// ---------------------------------------------------------------------------
// Public API
// ---------------------------------------------------------------------------

// Key a CW carrier at `hz` with gain code `gain` (64 strongest .. 127
// weakest). Clamped to the 13 cm amateur band. Returns false and transmits
// nothing on any failure -- never silently half-keys.
//
// NOTE: upstream releases its receiver first and documents "no receive during
// transmit". Signalhound's S3 RX parks the radio in promiscuous WiFi, so the
// caller must stop acquiring before keying; cwTask already serialises TX
// against RX through the radio arbiter mutex.
bool txS3CarrierOn(uint32_t hz, uint8_t gain) {
    if (hz < TX_MIN_HZ || hz > TX_MAX_HZ) {
        Serial.printf("[tx-s3] %lu Hz outside 13cm band (%lu..%lu)\n",
                      (unsigned long)hz, (unsigned long)TX_MIN_HZ,
                      (unsigned long)TX_MAX_HZ);
        return false;
    }
    if (gain < TX_GAIN_STRONGEST) gain = TX_GAIN_STRONGEST;
    if (gain > TX_GAIN_WEAKEST)   gain = TX_GAIN_WEAKEST;

    uint32_t actual = 0;
    if (!tunePll(hz, &actual)) return false;
    // The PHY's own transmit test mode; it may move the PLL, so tune again.
    txcal_debuge_mode();
    if (!tunePll(hz, &actual)) { txcal_work_mode(); return false; }

    txSetGain(gain);
    start_tx_tone_step(1, 0, (int)gain, 0, 0, 0);

    g_txOn    = true;
    g_txHz    = hz;
    g_txActHz = actual;
    g_txGain  = gain;
    // Carrier lands at the crystal error, not the nominal value -- upstream
    // measured +5.3 ppm on their board. Treat `actual` as nominal-only until
    // measured against a reference here.
    Serial.printf("[tx-s3] CW ON  req=%lu actual=%lu (nominal) gain=%u\n",
                  (unsigned long)hz, (unsigned long)actual, (unsigned)gain);
    return true;
}

void txS3CarrierOff() {
    if (!g_txOn) return;
    start_tx_tone_step(0, 0, 0, 0, 0, 0);
    txcal_work_mode();
    g_txOn = false;
    Serial.println("[tx-s3] CW OFF");
}

bool     txS3IsOn()     { return g_txOn; }
uint32_t txS3Hz()       { return g_txHz; }
uint32_t txS3ActualHz() { return g_txActHz; }
uint8_t  txS3Gain()     { return g_txGain; }
uint32_t txS3MinHz()    { return TX_MIN_HZ; }
uint32_t txS3MaxHz()    { return TX_MAX_HZ; }

#endif  // SIGNALHOUND_S3
