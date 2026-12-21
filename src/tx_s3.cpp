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
#include <math.h>
#include <esp_heap_caps.h>
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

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

// ============================================================================
//  PHASE 1: arbitrary-I/Q TX via the DAC playback engine ("dactrig").
//
//  This is the thing even the S3's CW path above cannot do: play an arbitrary
//  complex-baseband waveform out of SRAM, up-converted by the LO -- true 2-D
//  I/Q, not a steered single tone. It reuses the exact same dump engine the
//  RX path already drives (src/esp_sdr.cpp S3 branch), in the other direction:
//  RX = adctrig (ctrl 0x60033D5C, trig reg 0x60033D60), TX = dactrig (trig reg
//  0x60033D64). Same bank (0x3FCD0000), same SRAM-owner arbitration.
//
//  Mechanism reverse-engineered and measured by Jochen Hammes (DA2JH),
//  esp32-sdr-trx branch research/iq-tx, docs/research/{IQ-TX-PHASE-A,DESIGN-IQ-TX,
//  REGISTER-MAP}.md (0BSD), cross-checked against jonathanmuller/NoModem's
//  components/esp_sdr (AGPL -- mechanism only, no source copied). Reproduced on
//  two boards and two receivers upstream.
//
//  THE RECIPE (all measured):
//   * Bank 2 = 0x3FCD0000, 32-bit words, I in bits 9:0, Q in bits 19:10, SIGNED
//     10-bit. Keep peak amplitude <= ~200 of 511 (linear; clips hard above 250).
//   * Bring the TX chain up exactly as txS3CarrierOn does (tune_pll +
//     txcal_debuge_mode + start_tx_tone_step keys a radiating carrier).
//   * Hand bank 2 to the engine: SRAM owner (0x600C101C) low nibble := 4.
//   * *** THE DAY-ONE GOTCHA ***: clear bit 18 of 0x60006040 (the PHY
//     tone-generator enable). While it is SET, the LO-feedthrough carrier
//     dominates and the DAC samples never reach the antenna -- this is exactly
//     the "runs at register level but doesn't radiate" symptom some RE reports
//     hit. Clearing it drops the carrier and the playback reaches the air.
//   * Widen the TX baseband filter: analog block 0x67 regs 12 & 13 := 0
//     (default 0x23) -> flat +-35 MHz.
//   * Trigger (per IQ-TX-PHASE-A): 0x60033D64 = (n-1) | (rate<<15), then
//     |= (1<<31) [RUN]; poll bit 18 (DONE); clear. rate bit (bit 15) SET = 80
//     Msps, CLEAR = 40 Msps. Bit 19 held blocks the start. Bank-3 grant crashes.
//   * Output level is set by PBUS (5,1)/(5,3), NOT the gain code (Phase 2);
//     here we ride the keyed default, which measured +40..+70 dB over noise.
//
//  HARD CEILING (Jochen E1/E2, measured): you cannot refill a bank while the
//  engine reads it (HW corrupts 4-12% of words, CPU and GDMA both). So this is
//  Design A only: one fixed buffer <= 16384 words (204.8us @ 80 Msps / 409.6us
//  @ 40 Msps), re-triggered for a periodic signal or fired as a burst. No
//  gap-free streaming.
//
//  LEGAL: same 13 cm (2320-2450 MHz) amateur clamp + call-sign gate as the CW
//  path. Every emitted line (wanted at LO+off, image at LO-off ~30 dB down)
//  must stay in band; the CLI checks LO +- |off| before keying.
// ============================================================================

static constexpr uint32_t S3_BANK2_LO   = 0x3FCD0000u;        // DAC playback bank
static constexpr uint32_t S3_BANK2_HI   = 0x3FCE0000u;        // exclusive (64 KiB)
static volatile uint32_t* const kDacTrig   = (volatile uint32_t*)0x60033D64u;
static volatile uint32_t* const kSramOwner = (volatile uint32_t*)0x600C101Cu;
static volatile uint32_t* const kToneGen   = (volatile uint32_t*)0x60006040u;  // bit18
static volatile uint32_t* const kBank2     = (volatile uint32_t*)S3_BANK2_LO;
static constexpr int      IQ_FILT_BLOCK = 0x67;   // analog block, regs 12/13 = TX LPF
static constexpr unsigned IQ_MAX_WORDS  = 16384u; // one buffer

static bool     g_iqOn        = false;
static uint32_t g_iqSavedOwner= 0;
static uint32_t g_iqLoHz      = 0;
static int      g_iqOffHz     = 0;
static bool     g_iq80Msps    = true;             // true = 80 Msps (rate bit set)

static inline uint32_t iqWord(int i, int q) {
    return ((uint32_t)i & 0x3ffu) | (((uint32_t)q & 0x3ffu) << 10);
}

// ---------------------------------------------------------------------------
// SRAM fence (probe-and-hold). The DAC bank at 0x3FCD0000 is also the RX
// capture ring; under Arduino it is NOT carved out of the heap (no IDF
// SOC_RESERVE_MEMORY_REGION), so malloc can hand it out and the dump engine
// then overwrites live memory (the open intermittent-reset bug) -- and our
// fills would clobber whatever lives there. Fix without a linker script:
// allocate internal-SRAM chunks at boot, KEEP the ones overlapping the bank
// (so malloc can never reuse those bytes), free the rest. Best-effort + logged;
// never blocks boot. Call ONCE, early in setup(), before heavy allocations.
// Fixes both the RX reset bug and the TX fill safety in one shot.
// ---------------------------------------------------------------------------
void txS3ReserveDumpBank() {
    constexpr size_t CHUNK = 2048;            // 2 KiB granularity (32 slots / bank)
    constexpr int    SLOTS = (int)((S3_BANK2_HI - S3_BANK2_LO) / CHUNK);  // 32
    constexpr int    MAX_PROBE = 160;         // <= 320 KiB probed, then give up
    void* probe[MAX_PROBE];
    int   nprobe = 0;
    uint32_t coverMask = 0;                   // bit s set => slot s held
    const uint32_t fullMask = (SLOTS >= 32) ? 0xFFFFFFFFu : ((1u << SLOTS) - 1u);

    while (nprobe < MAX_PROBE && coverMask != fullMask) {
        void* p = heap_caps_malloc(CHUNK, MALLOC_CAP_INTERNAL | MALLOC_CAP_8BIT);
        if (!p) break;
        probe[nprobe++] = p;
        uintptr_t a = (uintptr_t)p, b = a + CHUNK;
        if (b > S3_BANK2_LO && a < S3_BANK2_HI) {
            uintptr_t lo = a < S3_BANK2_LO ? S3_BANK2_LO : a;
            uintptr_t hi = b > S3_BANK2_HI ? S3_BANK2_HI : b;
            for (uintptr_t x = lo; x < hi; x += CHUNK)
                coverMask |= (1u << ((x - S3_BANK2_LO) / CHUNK));
        }
    }
    // Free every probe chunk that does NOT overlap the bank; keep (never free)
    // the overlapping ones so the region stays reserved for the dump engine.
    int held = 0;
    for (int i = 0; i < nprobe; i++) {
        uintptr_t a = (uintptr_t)probe[i], b = a + CHUNK;
        if (b > S3_BANK2_LO && a < S3_BANK2_HI) held++;
        else free(probe[i]);
    }
    int coveredKiB = 0;
    for (int s = 0; s < SLOTS; s++) if (coverMask & (1u << s)) coveredKiB += CHUNK / 1024;
    Serial.printf("[tx-s3-iq] dump-bank fence: held %d chunks, covered %d/%d KiB "
                  "of 0x%08lx%s\n", held, coveredKiB, (int)(SLOTS * CHUNK / 1024),
                  (unsigned long)S3_BANK2_LO,
                  coverMask == fullMask ? " (FULL)" : " (partial)");
}

// Bring the TX chain up and open a DAC playback session. gain is the keyed
// carrier gain code (64 strongest .. 127 weakest); the engine output level is
// the keyed default regardless. Leaves bank 2 owned by the CPU so the caller
// can fill it; txS3IqFire() hands it to the engine. Returns false (and emits
// nothing) on any failure.
bool txS3IqBegin(uint32_t loHz, uint8_t gain, bool rate80) {
    if (g_iqOn) return true;
    if (loHz < TX_MIN_HZ || loHz > TX_MAX_HZ) {
        Serial.printf("[tx-s3-iq] LO %lu outside 13cm band\n", (unsigned long)loHz);
        return false;
    }
    if (gain < TX_GAIN_STRONGEST) gain = TX_GAIN_STRONGEST;
    if (gain > TX_GAIN_WEAKEST)   gain = TX_GAIN_WEAKEST;

    uint32_t actual = 0;
    if (!tunePll(loHz, &actual)) return false;
    txcal_debuge_mode();                       // without it start_tx_tone_step is silent
    if (!tunePll(loHz, &actual)) { txcal_work_mode(); return false; }

    txSetGain(gain);
    start_tx_tone_step(1, 0, (int)gain, 0, 0, 0);   // key the chain (radiating)

    g_iqSavedOwner = *kSramOwner;                   // CPU still owns bank 2 here
    // THE GOTCHA: drop the PHY tone generator so DAC samples reach the antenna.
    *kToneGen = *kToneGen & ~(1u << 18);
    // Widen the TX baseband low-pass (regs 12/13 of analog block 0x67, def 0x23).
    aWrite(IQ_FILT_BLOCK, 12, 0);
    aWrite(IQ_FILT_BLOCK, 13, 0);

    g_iqOn     = true;
    g_iqLoHz   = loHz;
    g_iq80Msps = rate80;
    Serial.printf("[tx-s3-iq] BEGIN LO=%lu (actual %lu) rate=%s gain=%u\n",
                  (unsigned long)loHz, (unsigned long)actual,
                  rate80 ? "80Msps" : "40Msps", (unsigned)gain);
    return true;
}

// Fill bank 2 with `n` words of a complex tone at `offHz` relative to the LO
// (positive => upper sideband). Amplitude A clamped to the linear range (<=200).
// Must be called while the CPU owns the bank (i.e. after Begin, before Fire).
// Rounds n down to a whole number of tone periods for a clean re-triggered line.
unsigned txS3IqFillTone(int offHz, int A, unsigned n) {
    if (!g_iqOn) return 0;
    if (A > 200) A = 200;
    if (A < 1)   A = 1;
    if (n > IQ_MAX_WORDS) n = IQ_MAX_WORDS;
    if (n < 2)   n = 2;
    const double rateHz = g_iq80Msps ? 80000000.0 : 40000000.0;
    if (offHz != 0) {
        double period = rateHz / (double)(offHz < 0 ? -offHz : offHz);
        if (period >= 2.0 && period <= (double)n) {
            unsigned periods = (unsigned)((double)n / period);
            unsigned nn = (unsigned)((double)periods * period + 0.5);
            if (nn >= 2 && nn <= n) n = nn;
        }
    }
    const double w = 2.0 * M_PI * (double)offHz / rateHz;
    for (unsigned k = 0; k < n; k++) {
        int i = (int)lround((double)A * cos(w * (double)k));
        int q = (int)lround((double)A * sin(w * (double)k));
        kBank2[k] = iqWord(i, q);
    }
    g_iqOffHz = offHz;
    return n;
}

// Fire the n-word buffer once. Hands bank 2 to the engine (owner nibble := 4),
// raises RUN, polls DONE (bit 18). The buffer is NOT refilled, so this may be
// called repeatedly to re-trigger the same static waveform (Design A).
static bool iqFireOnce(unsigned n) {
    if (n < 1 || n > IQ_MAX_WORDS) return false;
    *kSramOwner = (g_iqSavedOwner & ~15u) | 4u;        // bank 2 -> engine
    const uint32_t rateBit = g_iq80Msps ? (1u << 15) : 0u;
    const uint32_t base    = (uint32_t)(n - 1) | rateBit;   // run=0, trig(bit19)=0
    *kDacTrig = base;
    *kDacTrig = base | (1u << 31);                     // RUN -> playback starts
    uint32_t t0 = micros();
    while (!(*kDacTrig & (1u << 18)) && (micros() - t0) < 20000u) { /* poll DONE */ }
    bool done = (*kDacTrig & (1u << 18)) != 0;
    *kDacTrig = 0;                                     // clear for next trigger
    return done;
}

// Re-trigger the filled buffer continuously for dwellMs, yielding periodically
// so the loop-task watchdog is fed. Reports fire/fail counts.
void txS3IqTrain(unsigned n, uint32_t dwellMs) {
    if (!g_iqOn) return;
    uint32_t t0 = millis();
    uint32_t fires = 0, fails = 0;
    while ((millis() - t0) < dwellMs) {
        if (iqFireOnce(n)) fires++; else fails++;
        if ((fires & 0x3f) == 0) vTaskDelay(1);        // ~1 ms yield / 64 buffers
    }
    Serial.printf("[tx-s3-iq] train n=%u fires=%lu fails=%lu over %lu ms\n",
                  n, (unsigned long)fires, (unsigned long)fails,
                  (unsigned long)dwellMs);
}

// Stop playback, unkey the carrier, hand the bank back, restore the TX filter.
void txS3IqEnd() {
    if (!g_iqOn) return;
    *kDacTrig   = 0;                           // engine off
    *kSramOwner = g_iqSavedOwner;              // hand bank 2 back
    start_tx_tone_step(0, 0, 0, 0, 0, 0);      // unkey carrier
    txcal_work_mode();
    aWrite(IQ_FILT_BLOCK, 12, 0x23);           // restore default TX LPF
    aWrite(IQ_FILT_BLOCK, 13, 0x23);
    g_iqOn = false;
    Serial.println("[tx-s3-iq] END");
}

bool     txS3IqIsOn()   { return g_iqOn; }
uint32_t txS3IqLoHz()   { return g_iqLoHz; }
int      txS3IqOffHz()  { return g_iqOffHz; }

// One-call convenience for the CLI: band-check (incl. both sidebands), key,
// fill a complex tone, re-trigger for dwellMs, tear down. RX must already be
// paused by the caller (g_rfProbePause). Returns false and emits nothing on a
// band violation or bring-up failure.
bool txS3IqToneBurst(uint32_t loHz, int offHz, int ampl, uint32_t dwellMs,
                     bool rate80) {
    uint32_t aoff = (uint32_t)(offHz < 0 ? -offHz : offHz);
    if ((uint64_t)loHz + aoff > TX_MAX_HZ ||
        (int64_t)loHz - (int64_t)aoff < (int64_t)TX_MIN_HZ) {
        Serial.printf("[tx-s3-iq] line LO+-%lu leaves 13cm band (%lu..%lu)\n",
                      (unsigned long)aoff, (unsigned long)TX_MIN_HZ,
                      (unsigned long)TX_MAX_HZ);
        return false;
    }
    if (!txS3IqBegin(loHz, 70, rate80)) return false;    // gain 70 = Jochen's test level
    unsigned n = txS3IqFillTone(offHz, ampl, IQ_MAX_WORDS);
    if (n == 0) { txS3IqEnd(); return false; }
    double rateHz = rate80 ? 80e6 : 40e6;
    Serial.printf("[tx-s3-iq] expect line at LO%+d kHz (= %.3f MHz), image %+d kHz\n",
                  offHz / 1000, (loHz + offHz) / 1e6, -offHz / 1000);
    txS3IqTrain(n, dwellMs);
    txS3IqEnd();
    return true;
}

// ---------------------------------------------------------------------------
// NON-RADIATING self-test ("dry run"). Proves the datapath is viable WITHOUT
// keying the PA -- no carrier, no emission, no call-sign/band gate needed:
//   1. Fill bank 2 with a complex tone (buffer generator + packing).
//   2. Read it back bit-exact (SRAM fence holds + bank addressing correct).
//   3. Fire the dactrig engine with the TX front-end kept DOWN -- no
//      tune_pll-for-TX, no start_tx_tone_step, no bit-18 clear, no PA. The
//      dump engine clocks bank 2 into an un-powered modulator, so the trigger
//      register (0x60033D64) and its DONE bit are exercised with nothing
//      amplified to the antenna. This is the only path piece that is genuinely
//      new vs the already-working RX engine.
// The only link this canNOT prove is "the samples reach the antenna", which
// requires actually keying the PA = radiation = a licence. Returns true if the
// readback matched AND the engine reported DONE.
// ---------------------------------------------------------------------------
bool txS3IqDryRun(int offHz, int A, unsigned n) {
    if (A > 200) A = 200;
    if (A < 1)   A = 1;
    if (n > IQ_MAX_WORDS) n = IQ_MAX_WORDS;
    if (n < 2)   n = 2;
    const double rateHz = 80000000.0;               // 80 Msps math (irrelevant dry)
    if (offHz != 0) {
        double period = rateHz / (double)(offHz < 0 ? -offHz : offHz);
        if (period >= 2.0 && period <= (double)n) {
            unsigned periods = (unsigned)((double)n / period);
            unsigned nn = (unsigned)((double)periods * period + 0.5);
            if (nn >= 2 && nn <= n) n = nn;
        }
    }
    const double w = 2.0 * M_PI * (double)offHz / rateHz;

    // (1) fill (CPU owns the bank at rest)
    uint32_t savedOwner = *kSramOwner;
    for (unsigned k = 0; k < n; k++) {
        int i = (int)lround((double)A * cos(w * (double)k));
        int q = (int)lround((double)A * sin(w * (double)k));
        kBank2[k] = iqWord(i, q);
    }
    // (2) read back + verify bit-exact against the same computation
    unsigned bad = 0, firstBad = 0;
    for (unsigned k = 0; k < n; k++) {
        int i = (int)lround((double)A * cos(w * (double)k));
        int q = (int)lround((double)A * sin(w * (double)k));
        if (kBank2[k] != iqWord(i, q)) { if (!bad) firstBad = k; bad++; }
    }
    Serial.printf("[tx-s3-iq] DRY fill/readback: %u/%u words OK%s\n",
                  n - bad, n, bad ? "" : " (bit-exact)");
    if (bad)
        Serial.printf("[tx-s3-iq]   %u mismatches, first at word %u "
                      "(= dump-bank fence gap?)\n", bad, firstBad);

    // (3) fire dactrig with the PA DOWN -- engine + trigger reg only, no emission
    *kSramOwner = (savedOwner & ~15u) | 4u;          // bank 2 -> engine
    const uint32_t base = (uint32_t)(n - 1) | (1u << 15);   // 80 Msps, run=0
    *kDacTrig = base;
    *kDacTrig = base | (1u << 31);                    // RUN
    uint32_t t0 = micros();
    while (!(*kDacTrig & (1u << 18)) && (micros() - t0) < 20000u) { /* poll DONE */ }
    bool     done = (*kDacTrig & (1u << 18)) != 0;
    uint32_t us   = micros() - t0;
    *kDacTrig   = 0;
    *kSramOwner = savedOwner;                         // hand bank back
    Serial.printf("[tx-s3-iq] DRY dactrig: DONE=%s in %lu us (PA down, no emission)\n",
                  done ? "yes" : "NO", (unsigned long)us);
    return (bad == 0) && done;
}

// ============================================================================
//  PHASE 3: GFSK / nRF Enhanced ShockBurst (ESB) waveform generator.
//
//  Builds a real ESB frame and GFSK-modulates it into I/Q samples in bank 2 --
//  the waveform a real nRF24/nRF52 would emit. This is the thing the whole S3
//  pivot started from: the device synthesising an ESB packet as arbitrary I/Q.
//
//  ESB frame (on-air, MSB-first):
//    preamble(1B: 0xAA if addr MSB=1 else 0x55) | address(3..5B) |
//    PCF(9 bits: len[6] pid[2] no_ack[1]) | payload(0..32B) | CRC(1 or 2B)
//  CRC is over address+PCF+payload (not the preamble): CRC-16/CCITT poly 0x1021
//  init 0xFFFF (2B), or poly 0x07 init 0xFF (1B), computed bitwise MSB-first.
//  No whitening (ESB, unlike BLE, does not whiten).
//
//  GFSK: NRZ symbols (bit 1 -> +dev, bit 0 -> -dev) through a Gaussian FIR
//  (BT~0.5, unity DC gain) -> instantaneous frequency -> integrated phase ->
//  constant-envelope I/Q. 1 Mbps / dev 160 kHz by default (nRF 1M).
//
//  VERIFIED NON-RADIATING: after filling bank 2 we read the samples back and
//  (a) check the envelope is constant (proves true phase-only GFSK) and
//  (b) FM-demodulate (phase difference at each bit centre) and compare the
//  recovered bits to the source -- a full encode->SRAM->decode round-trip with
//  the real 10-bit quantisation. No carrier, no emission, no licence needed.
// ============================================================================

static inline int iqSext10(uint32_t v) {
    v &= 0x3ffu;
    return (v & 0x200u) ? (int)(v | 0xfffffc00u) : (int)v;
}

// Assemble the ESB bit sequence (MSB-first) into bits[] (one 0/1 per entry).
// Returns total bit count, or -1 if it would exceed maxBits. *crcOut gets the
// computed CRC for cross-checking.
static int esbBuildBits(uint8_t* bits, int maxBits,
                        const uint8_t* addr, int addrLen,
                        const uint8_t* payload, int payLen,
                        int pid, int noAck, int crcLen, uint16_t* crcOut) {
    int cap = 8 + addrLen * 8 + 9 + payLen * 8 + crcLen * 8;
    if (cap > maxBits) return -1;
    int n = 0;
    uint8_t pre = (addr[0] & 0x80) ? 0xAA : 0x55;
    for (int i = 7; i >= 0; i--) bits[n++] = (pre >> i) & 1;
    int crcStart = n;                                  // CRC covers from here
    for (int b = 0; b < addrLen; b++)
        for (int i = 7; i >= 0; i--) bits[n++] = (addr[b] >> i) & 1;
    int pcf = ((payLen & 0x3f) << 3) | ((pid & 3) << 1) | (noAck & 1);  // 9 bits
    for (int i = 8; i >= 0; i--) bits[n++] = (pcf >> i) & 1;
    for (int b = 0; b < payLen; b++)
        for (int i = 7; i >= 0; i--) bits[n++] = (payload[b] >> i) & 1;
    int crcEnd = n;                                    // ... to end of payload
    uint16_t crc;
    if (crcLen == 1) {
        crc = 0xFF; const uint16_t poly = 0x07;
        for (int k = crcStart; k < crcEnd; k++) {
            uint16_t msb = (crc >> 7) & 1; crc = (crc << 1) & 0xFF;
            if (msb ^ bits[k]) crc ^= poly;
        }
        for (int i = 7; i >= 0; i--) bits[n++] = (crc >> i) & 1;
    } else {
        crc = 0xFFFF; const uint16_t poly = 0x1021;
        for (int k = crcStart; k < crcEnd; k++) {
            uint16_t msb = (crc >> 15) & 1; crc = (crc << 1) & 0xFFFF;
            if (msb ^ bits[k]) crc ^= poly;
        }
        for (int i = 15; i >= 0; i--) bits[n++] = (crc >> i) & 1;
    }
    *crcOut = crc;
    return n;
}

// GFSK-modulate the bit sequence into bank 2. Returns the sample count written,
// or -1 if it would overflow the 16384-word bank.
static int gfskToBank2(const uint8_t* bits, int nbits, int sps,
                       double devHz, double rateHz, int A) {
    int L = 3 * sps; if ((L & 1) == 0) L++;             // odd, centred kernel
    static float h[256];
    if (L > (int)(sizeof(h) / sizeof(h[0]))) return -1;
    int cc = L / 2;
    double sigma = 0.265 * (double)sps;                 // BT ~ 0.5
    double hsum = 0;
    for (int i = 0; i < L; i++) { double x = (i - cc) / sigma; h[i] = (float)exp(-0.5 * x * x); hsum += h[i]; }
    for (int i = 0; i < L; i++) h[i] /= (float)hsum;    // unity DC gain
    int total = nbits * sps + L;
    if (total > (int)IQ_MAX_WORDS) return -1;
    double phase = 0.0, kf = 2.0 * M_PI * devHz / rateHz;
    int span = nbits * sps;
    for (int n = 0; n < total; n++) {
        double f = 0.0;
        for (int j = 0; j < L; j++) {
            int m = n + j - cc;
            int sym = (m >= 0 && m < span) ? (bits[m / sps] ? 1 : -1) : 0;
            f += (double)h[j] * (double)sym;
        }
        phase += kf * f;
        int I = (int)lround((double)A * cos(phase));
        int Q = (int)lround((double)A * sin(phase));
        kBank2[n] = iqWord(I, Q);
    }
    return total;
}

// Read bank 2 back and verify: constant envelope + bit round-trip via phase-diff
// demod at each bit centre. Returns matched bit count; *envBad = samples whose
// magnitude left A +-20.
static int gfskVerify(const uint8_t* bits, int nbits, int sps, int total, int A, int* envBad) {
    int match = 0;
    for (int k = 0; k < nbits; k++) {
        int n = k * sps + sps / 2;
        if (n < 1 || n >= total) continue;
        uint32_t w0 = kBank2[n - 1], w1 = kBank2[n];
        double ph0 = atan2((double)iqSext10(w0 >> 10), (double)iqSext10(w0));
        double ph1 = atan2((double)iqSext10(w1 >> 10), (double)iqSext10(w1));
        double d = ph1 - ph0;
        while (d >  M_PI) d -= 2 * M_PI;
        while (d < -M_PI) d += 2 * M_PI;
        if ((d > 0 ? 1 : 0) == (bits[k] ? 1 : 0)) match++;
    }
    int bad = 0, lo = (A - 20) * (A - 20), hi = (A + 20) * (A + 20);
    for (int n = 0; n < total; n++) {
        uint32_t w = kBank2[n];
        int I = iqSext10(w), Q = iqSext10(w >> 10);
        int mag2 = I * I + Q * Q;
        if (mag2 < lo || mag2 > hi) bad++;
    }
    *envBad = bad;
    return match;
}

// Shared ESB plan + fill used by BOTH the non-radiating generator and the
// keyable transmitter. The source bits live in a file-static so the verify
// pass can read them back. ESB stays at 40 Msps (bank-length headroom); 1 Mbps
// -> 40 samples/bit, 2 Mbps -> 20. 250 kbps would need 160 sps (overflows the
// bank and the DAC has no slower clock here), so only 1M/2M are supported.
static uint8_t g_esbBits[512];
struct EsbPlan { int nbits, sps, total, A; uint16_t crc; };

static bool esbFill(EsbPlan* pl, const uint8_t* addr, int addrLen,
                    const uint8_t* payload, int payLen,
                    int pid, int noAck, int crcLen, int bitrateKbps, int A) {
    uint16_t crc = 0;
    int nbits = esbBuildBits(g_esbBits, (int)sizeof(g_esbBits), addr, addrLen,
                             payload, payLen, pid, noAck, crcLen, &crc);
    if (nbits < 0) return false;
    const double rateHz = 40000000.0;
    int sps = (int)(rateHz / ((double)bitrateKbps * 1000.0));
    if (sps < 4) return false;
    double dev = (bitrateKbps >= 2000) ? 320000.0 : 160000.0;
    int total = gfskToBank2(g_esbBits, nbits, sps, dev, rateHz, A);
    if (total < 0) return false;
    pl->nbits = nbits; pl->sps = sps; pl->total = total; pl->A = A; pl->crc = crc;
    return true;
}

// NON-RADIATING: build + fill + self-verify (read-back demod + envelope). addr
// NULL => default E7E7E7E7E7. bitrateKbps 1000 or 2000. No call-sign gate.
bool txS3EsbGenerate(const uint8_t* payload, int payLen, int bitrateKbps,
                     const uint8_t* addr, int addrLen) {
    if (payLen < 0) payLen = 0; if (payLen > 32) payLen = 32;
    static const uint8_t defAddr[5] = {0xE7, 0xE7, 0xE7, 0xE7, 0xE7};
    if (!addr || addrLen < 3 || addrLen > 5) { addr = defAddr; addrLen = 5; }
    if (bitrateKbps != 2000) bitrateKbps = 1000;

    EsbPlan pl;
    uint32_t savedOwner = *kSramOwner;
    if (!esbFill(&pl, addr, addrLen, payload, payLen, 0, 0, 2, bitrateKbps, 180)) {
        Serial.println("[esb] frame/samples too big (shorter payload or 2 Mbps)");
        return false;
    }
    Serial.printf("[esb] frame: preamble=0x%02X addr=", (addr[0] & 0x80) ? 0xAA : 0x55);
    for (int i = 0; i < addrLen; i++) Serial.printf("%02X", addr[i]);
    Serial.printf(" payload=%dB crc16=0x%04X -> %d bits\n", payLen, pl.crc, pl.nbits);

    int envBad = 0;
    int match = gfskVerify(g_esbBits, pl.nbits, pl.sps, pl.total, pl.A, &envBad);
    *kSramOwner = savedOwner;
    Serial.printf("[esb] GFSK %d kbps dev %dkHz BT0.5: %d samples @40Msps = %.1f us; "
                  "demod roundtrip %d/%d bits; envelope out-of-tol %d/%d\n",
                  bitrateKbps, bitrateKbps >= 2000 ? 320 : 160, pl.total,
                  pl.total / 40.0, match, pl.nbits, envBad, pl.total);
    return (match >= pl.nbits - 1) && (envBad == 0);   // tolerate 1 edge bit
}

// KEYABLE: band-clamp (ESB sits at the LO), bring the TX chain up, fill the ESB
// packet, fire it `repeats` times, tear down. The call-sign gate is enforced by
// the CLI. EMITS RF -- requires a licence. addr NULL => default. 40 Msps path.
bool txS3EsbTransmit(uint32_t loHz, const uint8_t* payload, int payLen,
                     int bitrateKbps, const uint8_t* addr, int addrLen, int repeats) {
    if (payLen < 0) payLen = 0; if (payLen > 32) payLen = 32;
    static const uint8_t defAddr[5] = {0xE7, 0xE7, 0xE7, 0xE7, 0xE7};
    if (!addr || addrLen < 3 || addrLen > 5) { addr = defAddr; addrLen = 5; }
    if (bitrateKbps != 2000) bitrateKbps = 1000;
    if (repeats < 1) repeats = 1; if (repeats > 1000) repeats = 1000;
    if ((uint64_t)loHz + 1000000u > TX_MAX_HZ ||
        (int64_t)loHz - 1000000 < (int64_t)TX_MIN_HZ) {
        Serial.printf("[esb-tx] LO %lu +-1MHz leaves 13cm band (%lu..%lu)\n",
                      (unsigned long)loHz, (unsigned long)TX_MIN_HZ,
                      (unsigned long)TX_MAX_HZ);
        return false;
    }
    if (!txS3IqBegin(loHz, 70, /*rate80=*/false)) return false;   // 40 Msps for ESB
    EsbPlan pl;
    if (!esbFill(&pl, addr, addrLen, payload, payLen, 0, 0, 2, bitrateKbps, 180)) {
        txS3IqEnd(); return false;
    }
    Serial.printf("[esb-tx] LO=%lu %dkbps %d samples (%.1f us) crc=0x%04X x%d\n",
                  (unsigned long)loHz, bitrateKbps, pl.total, pl.total / 40.0,
                  pl.crc, repeats);
    for (int r = 0; r < repeats; r++) {
        iqFireOnce(pl.total);
        if ((r & 0x1f) == 0x1f) vTaskDelay(1);         // yield ~every 32 packets
    }
    txS3IqEnd();
    return true;
}

// ---------------------------------------------------------------------------
// PHASE 2 groundwork: replay an interleaved cs8 (int8 I,Q) buffer into bank 2.
// cs8 is +-127, written straight into the 10-bit field (peak 127 < 200 linear).
// The SD *source* is pending S3 SDMMC bring-up (SD is disabled on this panel --
// pins 18/19/23 collide with touch RST + USB); this is the reusable conversion.
// ---------------------------------------------------------------------------
int cs8FillBank2(const int8_t* buf, int nSamples) {
    if (nSamples < 1) return -1;
    if (nSamples > (int)IQ_MAX_WORDS) nSamples = IQ_MAX_WORDS;
    for (int k = 0; k < nSamples; k++)
        kBank2[k] = iqWord(buf[2 * k], buf[2 * k + 1]);
    return nSamples;
}

// NON-RADIATING self-test of the cs8 replay path: synthesise a cs8 tone in RAM,
// convert into bank 2, read back and verify bit-exact.
bool txS3Cs8SelfTest() {
    const int N = 2048;
    static int8_t buf[2 * 2048];
    for (int k = 0; k < N; k++) {
        double ph = 2.0 * M_PI * (double)k / 32.0;     // 1/32-cycle complex tone
        buf[2 * k]     = (int8_t)lround(100.0 * cos(ph));
        buf[2 * k + 1] = (int8_t)lround(100.0 * sin(ph));
    }
    uint32_t savedOwner = *kSramOwner;
    int n = cs8FillBank2(buf, N);
    int bad = 0;
    for (int k = 0; k < n; k++)
        if (kBank2[k] != iqWord(buf[2 * k], buf[2 * k + 1])) bad++;
    *kSramOwner = savedOwner;
    Serial.printf("[cs8] replay self-test: %d/%d samples OK%s (SD source pending "
                  "S3 SDMMC)\n", n - bad, n, bad ? "" : " (bit-exact)");
    return bad == 0;
}

#endif  // SIGNALHOUND_S3
