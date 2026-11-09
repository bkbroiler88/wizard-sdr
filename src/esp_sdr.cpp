// ============================================================================
//  ESP-SDR debug-path RX driver -- Signalhound port
//
//  Register sequence lifted verbatim from
//    esp-sdr-main/main/targets/esp32/receiver.c
//  with the ESP-SDR team's documentation preserved as comments.
//
//  Phase 2.0 slice: just Wi-Fi init + prepare_rx() + read gain_max. No capture.
//
//  S3 PORT: ROM symbols rom_pbus_* etc are classic-ESP32-only. On S3 the
//  entire file compiles away to the stubs at the bottom; rfTask falls back
//  to synthetic frames.
// ============================================================================
#ifndef SIGNALHOUND_S3

#include "esp_sdr.h"
#include <Arduino.h>

extern "C" {
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "nvs_flash.h"
#include "soc/soc.h"
#include "soc/dport_reg.h"
#include "soc/dport_access.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
}

#include <string.h>

// ------- Undocumented register addresses (from receiver.c) -------------------
static constexpr uint32_t RX_GAIN     = 0x3ff5c02cu;    // AGC + manual gain
static constexpr uint32_t DUMP_CTRL   = 0x60033d90u;    // (used in Phase 2.1)
static constexpr uint32_t DUMP_STATUS = 0x60033d94u;    // (used in Phase 2.1)
static constexpr uint32_t DUMP_BYTES  = 0x60033dc4u;    // (used in Phase 2.1)
// ADC force-on around the dump. Without it, PHY gating intermittently leaks
// the inactive converter's fixed value into the samples (stuck/constant I/Q).
// From esp-sdr targets/esp32/receiver.c commit 0df9857 ("Fix for intermittent
// fixed I/Q values", #22). Bits 9+8 = force-enable + ADC-on.
static constexpr uint32_t ADC_CTRL     = 0x3ff460a0u;
static constexpr uint32_t ADC_ON_FORCE = (1u << 9) | (1u << 8);

// ------- Undocumented ROM symbols (resolved by Arduino-ESP32's rom.ld) -------
// These live in the ESP32 bootROM. The ESP-SDR team identified them via
// LLM-assisted reverse engineering of ESP-IDF's librftest.a. The symbol
// addresses are baked into rom.ld, which Arduino-ESP32 inherits from IDF.
extern "C" {
    void      rom_pbus_workmode(void);
    void      rom_pbus_xpd_rx_on(int);
    void      rom_pbus_xpd_rx_off(void);
    void      rom_pbus_xpd_tx_off(void);
    void      rom_pbus_xpd_tx_on(int);
    void      rom_set_rxclk_en(int);
    void      rom_set_txclk_en(int);
    void      rom_rfpll_set_freq(unsigned);
    // Signatures are guesses by analogy -- ESP-SDR uses `stop_tx_tone(1)` on
    // other chips. Trying the simplest int-arg form here.
    void      rom_start_tx_tone(int, int, int);
    void      rom_stop_tx_tone(int);
    // Cleaner continuous-TX API found in libphy.a (phy_chip_v7.o).
    // Signatures from Xtensa disassembly: cfg takes one byte-arg, en/dis
    // are void(void).
    void      tx_cont_cfg(unsigned enable);
    void      tx_cont_en(void);
    void      tx_cont_dis(void);

    // --- Espressif cert_test / rftest API (from librftest.a in lib/rftest). ---
    // Signatures from esp_phy_cert_test.h in the public IDF.
    void      esp_phy_rftest_init(void);
    void      esp_phy_rftest_config(uint8_t conf);
    void      esp_phy_tx_contin_en(bool contin_en);
    void      esp_phy_test_start_stop(uint8_t value);
    void      esp_phy_wifi_tx_tone(uint32_t start, uint32_t chan, uint32_t backoff);
    void      esp_wifi_power_domain_on(void);
    void      esp_wifi_power_domain_off(void);

    // librftest.a has undefined refs to BT tone helpers that live in
    // libbttestmode.a (which Arduino doesn't ship). We only call the Wi-Fi
    // tone path, so these never execute at runtime -- weak stubs satisfy
    // the linker and would just do nothing if invoked.
    void      bt_tx_tone(int, int) __attribute__((weak));
    void      bt_tx_tone(int, int) {}
    void      fcc_bt_force_tx_tone(void) __attribute__((weak));
    void      fcc_bt_force_tx_tone(void) {}
}

static bool    g_ready     = false;
static uint8_t g_gainMax   = 0;
static uint8_t g_currentCh = 6;         // kept in sync with esp_wifi_set_channel
static bool    g_agcOn     = true;      // mirrors RX_GAIN bit 23 (clear = AGC)
static uint8_t g_manGain   = 0;         // current manual gain value

// prepare_rx() verbatim from receiver.c:77-83, minus the LO plan call
// (which belongs in tune_rx and is a Phase 2.1 concern).
static void prepare_rx() {
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
}

// Guarded ESP_ERROR_CHECK equivalent -- logs failure and returns false
// instead of aborting, so a bad init can be visible on the UI.
static bool okOrLog(const char* what, esp_err_t err) {
    if (err == ESP_OK) return true;
    Serial.printf("[sdr] %s FAILED rc=%d (%s)\n", what, (int)err, esp_err_to_name(err));
    return false;
}

bool espSdrBegin() {
    Serial.println("[sdr] espSdrBegin: starting");

    // --- NVS: ESP-IDF needs this; Arduino-ESP32 usually init'd it already
    //    but calling again is safe (returns ESP_OK fast-path). On a brand-new
    //    partition we may get NO_FREE_PAGES / NEW_VERSION — erase and retry.
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        Serial.println("[sdr] NVS reinit: erase + retry");
        nvs_flash_erase();
        e = nvs_flash_init();
    }
    if (!okOrLog("nvs_flash_init", e)) return false;

    // --- Default event loop (idempotent — Arduino may have created it)
    e = esp_event_loop_create_default();
    if (e == ESP_ERR_INVALID_STATE) {
        Serial.println("[sdr] event loop already exists (ok)");
    } else if (!okOrLog("esp_event_loop_create_default", e)) {
        return false;
    }

    // --- Wi-Fi stack init in NULL mode + promiscuous (parks radio in RX)
    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (!okOrLog("esp_wifi_init",            esp_wifi_init(&cfg))) return false;
    if (!okOrLog("esp_wifi_set_storage",     esp_wifi_set_storage(WIFI_STORAGE_RAM))) return false;
    if (!okOrLog("esp_wifi_set_mode(NULL)",  esp_wifi_set_mode(WIFI_MODE_NULL))) return false;
    if (!okOrLog("esp_wifi_start",           esp_wifi_start())) return false;
    if (!okOrLog("esp_wifi_set_ps(NONE)",    esp_wifi_set_ps(WIFI_PS_NONE))) return false;
    if (!okOrLog("esp_wifi_set_promiscuous", esp_wifi_set_promiscuous(true))) return false;
    // Tune to WiFi ch 6 (2437 MHz) — center of ISM, more likely to catch
    // live traffic than ch 1 which is often avoided.
    if (!okOrLog("esp_wifi_set_channel(6)",  esp_wifi_set_channel(6, WIFI_SECOND_CHAN_NONE))) return false;
    g_currentCh = 6;

    // --- ROM sequence: power up receive path
    prepare_rx();

    // --- Read gain_max from RX_GAIN register. If this reads 0 or 0xFF the
    //     register layout changed or the chip isn't initialized the way we
    //     think. Expected: a small positive integer (e.g. 72–127).
    g_gainMax = (uint8_t)((REG_READ(RX_GAIN) >> 8) & 127);
    Serial.printf("[sdr] RX_GAIN raw=0x%08lx gain_max=%u\n",
                  (unsigned long)REG_READ(RX_GAIN), g_gainMax);

    // Hardware AGC is the default (bit 23 of RX_GAIN clear means AGC on)
    REG_CLR_BIT(RX_GAIN, (1u << 23));
    g_agcOn   = true;
    g_manGain = g_gainMax;    // sensible default if the UI switches to MAN

    g_ready = true;
    Serial.println("[sdr] espSdrBegin: READY");
    return true;
}

uint8_t espSdrGainMax() { return g_gainMax; }
bool    espSdrReady()   { return g_ready; }
bool    espSdrAgc()     { return g_agcOn; }
uint8_t espSdrGain()    { return g_manGain; }

// AGC: bit 23 of RX_GAIN. CLEAR = AGC on (hardware default), SET = manual.
bool espSdrSetAgc(bool on) {
    if (!g_ready) { Serial.println("[sdr] setAgc: not ready"); return false; }
    if (on) {
        REG_CLR_BIT(RX_GAIN, (1u << 23));
    } else {
        REG_SET_BIT(RX_GAIN, (1u << 23));
        // When switching to manual, make sure the gain field reflects the
        // last manual value (don't leave the chip at zero).
        uint32_t v = REG_READ(RX_GAIN) & ~0x7fu;
        REG_WRITE(RX_GAIN, v | (uint32_t)(g_manGain & 0x7f));
    }
    g_agcOn = on;
    Serial.printf("[sdr] AGC %s\n", on ? "ON" : "OFF (manual)");
    return true;
}

// Repeated raw 802.11 TX for durationMs. Our normal RX setup is
// WIFI_MODE_NULL + promiscuous, which has no running TX interface -- the
// 80211_tx call needs STA (or AP) to be the mode. Switch to STA for the
// burst, restore NULL + promiscuous + ROM-level RX after.
uint32_t espSdrTxBurst(const uint8_t* frame, size_t frameLen,
                        uint32_t durationMs, uint32_t intervalUs,
                        uint8_t channel, volatile bool* keepRunning) {
    if (!g_ready || !frame || frameLen < 24 || durationMs == 0) {
        Serial.printf("[sdr] txBurst: bad args ready=%d frame=%p len=%u ms=%lu\n",
                      g_ready, frame, (unsigned)frameLen, (unsigned long)durationMs);
        return 0;
    }
    if (channel < 1 || channel > 14) channel = g_currentCh;
    if (intervalUs > 100000) intervalUs = 100000;    // 100 ms cap
    const uint8_t savedCh = g_currentCh;
    Serial.printf("[sdr] txBurst: start len=%u durMs=%lu intvlUs=%lu ch=%u\n",
                  (unsigned)frameLen, (unsigned long)durationMs,
                  (unsigned long)intervalUs, (unsigned)channel);

    // --- Enter TX mode (STA has a running TX interface; NULL does not) ----
    esp_wifi_set_promiscuous(false);
    esp_err_t e = esp_wifi_set_mode(WIFI_MODE_STA);
    if (e != ESP_OK) {
        Serial.printf("[sdr] txBurst: set_mode(STA) failed rc=%d\n", (int)e);
    }
    esp_wifi_start();
    esp_wifi_set_channel(channel, WIFI_SECOND_CHAN_NONE);

    // --- Fire ---
    // Yield every ~32 frames so IDLE on Core-0 can run and the task
    // watchdog gets fed. Without this, 2s+ busy loops crash the chip.
    const uint32_t t0 = (uint32_t)(esp_timer_get_time() / 1000);
    uint32_t count = 0, failFirst = 0, yieldCtr = 0;
    while ((uint32_t)(esp_timer_get_time() / 1000) - t0 < durationMs) {
        if (keepRunning && !*keepRunning) break;
        esp_err_t t = esp_wifi_80211_tx(WIFI_IF_STA, frame, frameLen, false);
        if (t == ESP_OK) count++;
        else if (count == 0 && failFirst == 0) failFirst = (uint32_t)t;
        if (intervalUs) esp_rom_delay_us(intervalUs);
        if (++yieldCtr >= 256) {
            yieldCtr = 0;
            vTaskDelay(1);     // ~1 ms yield per 256 frames → ~98.5% duty
        }
    }

    // --- Restore RX ---
    esp_wifi_set_mode(WIFI_MODE_NULL);
    esp_wifi_start();
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(savedCh, WIFI_SECOND_CHAN_NONE);
    prepare_rx();

    if (count == 0) {
        Serial.printf("[sdr] txBurst: 0 frames sent; first-call rc=0x%lx (%s)\n",
                      (unsigned long)failFirst,
                      failFirst ? esp_err_to_name((esp_err_t)failFirst) : "none");
    } else {
        Serial.printf("[sdr] txBurst: sent %lu frames in %lums ch=%u\n",
                      (unsigned long)count, (unsigned long)durationMs,
                      (unsigned)channel);
    }
    return count;
}

// Experimental CW tone via ROM rftest symbols. Enables TX pbus/clock,
// kicks `rom_start_tx_tone`, holds, stops, restores RX. Bounded at 5s to
// keep from frying the chip or antenna if the stop call hangs.
uint32_t espSdrCwTone(uint8_t channel, uint32_t durationMs) {
    if (!g_ready || channel < 1 || channel > 14 || durationMs == 0) {
        Serial.printf("[sdr] cwTone: bad args ready=%d ch=%u ms=%lu\n",
                      g_ready, channel, (unsigned long)durationMs);
        return 0;
    }
    if (durationMs > 5000) durationMs = 5000;
    const uint8_t savedCh = g_currentCh;
    Serial.printf("[sdr] cwTone: start ch=%u ms=%lu\n",
                  (unsigned)channel, (unsigned long)durationMs);

    // CW TONE EXPERIMENT -- parked.
    //
    // We tried the "clean" path (esp_phy_wifi_tx_tone via librftest.a from
    // esp-phy-lib). That archive compiles against a dedicated RF-test
    // firmware that has FillTxPacket / Plcp0AddrGet / RFChannelSel / dozens
    // of flash and SPI helpers; dropping it into an Arduino build leaves
    // 50+ undefined refs. The link is doable only inside a full ESP-IDF
    // cert_test build.
    //
    // Fallback: just the libphy tx_cont_* path (also tried earlier -- didn't
    // drive the PA either, because without rftest_init's state setup the
    // continuous-TX config has nothing to work with).
    //
    // Keeping this function callable so the UI/CLI don't break, but it just
    // logs. For actual CW you need the ESP-IDF migration path -- notes
    // in commit message.
    (void)channel;
    (void)durationMs;
    Serial.println("[sdr] cwTone: NOT IMPLEMENTED (see comment, needs IDF+cert_test)");

    // Restore RX exactly like boot does.
    esp_wifi_set_mode(WIFI_MODE_NULL);
    esp_wifi_start();
    esp_wifi_set_promiscuous(true);
    esp_wifi_set_channel(savedCh, WIFI_SECOND_CHAN_NONE);
    prepare_rx();

    Serial.printf("[sdr] cwTone: stopped\n");
    return 1;
}

// Manual gain: low 7 bits of RX_GAIN. Writing has no effect until AGC is off.
bool espSdrSetGain(uint8_t gain) {
    if (!g_ready) { Serial.println("[sdr] setGain: not ready"); return false; }
    if (g_gainMax && gain > g_gainMax) gain = g_gainMax;
    g_manGain = gain;
    uint32_t v = REG_READ(RX_GAIN) & ~0x7fu;
    REG_WRITE(RX_GAIN, v | (uint32_t)(gain & 0x7f));
    return true;
}

// WiFi channel centers: ch 1 = 2412 MHz, each next channel +5 MHz,
// except ch 14 (2484 MHz, Japan-only — included for completeness).
uint32_t espSdrFreqMHz() {
    if (g_currentCh < 1 || g_currentCh > 14) return 0;
    return (g_currentCh == 14) ? 2484u : (2407u + 5u * (uint32_t)g_currentCh);
}

bool espSdrSetChannel(uint8_t ch) {
    if (!g_ready) { Serial.println("[sdr] setChannel: not ready"); return false; }
    if (ch < 1 || ch > 14) {
        Serial.printf("[sdr] setChannel: bad ch=%u\n", (unsigned)ch);
        return false;
    }
    esp_err_t e = esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE);
    if (e != ESP_OK) {
        Serial.printf("[sdr] setChannel ch=%u FAILED rc=%d (%s)\n",
                      (unsigned)ch, (int)e, esp_err_to_name(e));
        return false;
    }
    // Re-assert the RX path. esp_wifi_set_channel may toggle calibration
    // and knock the ROM-level RX enable clear; cheap to redo.
    prepare_rx();
    g_currentCh = ch;
    Serial.printf("[sdr] retuned to ch %u (%lu MHz)\n",
                  (unsigned)ch, (unsigned long)espSdrFreqMHz());
    return true;
}

// =============================================================================
// Phase 2.1: snapshot capture
//
// Ported verbatim from esp-sdr-main/main/targets/esp32/receiver.c:87-125.
// Hardware writes to a FIXED SRAM bank at 0x3ffe8000 whenever DUMP_MODE=3
// is selected; we have no choice over the destination. In the original IDF
// project this region is carved out of heap via SOC_RESERVE_MEMORY_REGION.
// Here (Arduino) it isn't — if the heap handed any of that 64 KB to anyone,
// we clobber it. One capture should still succeed because the hardware
// writes complete before anything else can read, and we copy the result out
// right away; sustained use will need the heap reservation (see Phase 2.2).
// =============================================================================

static constexpr unsigned CAPACITY    = 16384u;
static constexpr unsigned MAX_SAMPLES = CAPACITY - 4;
static constexpr uint32_t SENTINEL    = 0xa55aa55au;
static uint32_t* const    g_samples   = (uint32_t*)0x3ffe8000u;

bool espSdrAcquireBurst(uint32_t* out, size_t n, uint8_t clockIdx, uint32_t* elapsedUs) {
    if (!g_ready) { Serial.println("[sdr] acquire: not ready"); return false; }
    // Minimum raised from the reference's hardcoded 256 so we can run a
    // 128-point FFT when the UI requests it.
    if (n < 64 || n > MAX_SAMPLES || clockIdx > 2 || !out) {
        Serial.printf("[sdr] acquire: bad args n=%u clk=%u\n", (unsigned)n, (unsigned)clockIdx);
        return false;
    }

    // Phase 2.2 note: the ESP-SDR original primes the entire 64 KB SRAM bank
    // with a SENTINEL pattern here, then verifies that only `n` words got
    // overwritten by the hardware. That's a diagnostic for short writes, NOT
    // required for operation -- and in Arduino (no SOC_RESERVE) that 64 KB
    // write hits heap memory the Wi-Fi stack is actively using, causing
    // boot-loops at 60 Hz capture rate. We only need the `n` words the
    // hardware will overwrite, and we memcpy them out immediately after.
    REG_WRITE(DUMP_CTRL, 0);

    // --- Force the ADC on for the duration of the dump. RX clock forcing
    //     alone does not keep it on; PHY gating otherwise inserts short runs
    //     of the inactive converter's fixed value. Read-modify-write so a
    //     concurrent PHY update to other bits survives; restore after.
    //     (esp-sdr commit 0df9857.)
    uint32_t adcOn = DPORT_REG_READ(ADC_CTRL) & ADC_ON_FORCE;
    DPORT_REG_WRITE(ADC_CTRL, DPORT_REG_READ(ADC_CTRL) | ADC_ON_FORCE);
    esp_rom_delay_us(2);

    // --- Switch SRAM bank 2 into MAC dump mode 3 (full 64 KB aperture).
    //     Preserve the previous owner + byte-select so Wi-Fi doesn't choke
    //     after we hand them back.
    uint32_t ownerSave = DPORT_REG_READ(DPORT_IRAM_DRAM_AHB_SEL_REG);
    uint32_t byteSave  = REG_READ(DUMP_BYTES);
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG,
        (ownerSave & ~DPORT_MAC_DUMP_MODE_M) | (3u << DPORT_MAC_DUMP_MODE_S));
    REG_WRITE(DUMP_BYTES, 0x03020100u);         // Four distinct byte lanes

    // --- Program CTRL: count | source=0 | clock bits. BIT(31) = enable.
    //     clockIdx 0 -> 16 MS/s (BIT 16 set); 1 -> 80 MS/s (both clear);
    //     clockIdx 2 -> 40 MS/s (BIT 15 set).
    uint32_t ctrl = (uint32_t)n
                  | (0u << 20)
                  | (((uint32_t)clockIdx == 0 ? 1u : 0u) << 16)
                  | (((uint32_t)clockIdx == 2 ? 1u : 0u) << 15);
    REG_WRITE(DUMP_CTRL, ctrl | BIT(31));

    // --- Kick the capture (BIT 19 is a one-shot trigger).
    int64_t t0 = esp_timer_get_time();
    REG_SET_BIT(DUMP_CTRL, BIT(19));
    REG_CLR_BIT(DUMP_CTRL, BIT(19));

    // --- Spin on done bit (BIT 18). 20 ms upper bound; at 16 MS/s a
    //     256-sample capture completes in <20 us.
    while (!(REG_READ(DUMP_CTRL) & BIT(18)) && esp_timer_get_time() - t0 < 20000) {}
    uint32_t result = REG_READ(DUMP_CTRL);
    uint32_t status = REG_READ(DUMP_STATUS);
    uint32_t elapsed = (uint32_t)(esp_timer_get_time() - t0);

    // --- Tear down: disable DUMP, hand SRAM mode + byte-lane back to Wi-Fi.
    REG_WRITE(DUMP_CTRL, 0);
    esp_rom_delay_us(10);
    DPORT_REG_WRITE(DPORT_IRAM_DRAM_AHB_SEL_REG, ownerSave);
    REG_WRITE(DUMP_BYTES, byteSave);
    // Restore only the ADC force bits (9+8) to their saved state; leave any
    // bits the PHY touched meanwhile alone. (esp-sdr commit 0df9857.)
    DPORT_REG_WRITE(ADC_CTRL, (DPORT_REG_READ(ADC_CTRL) & ~ADC_ON_FORCE) | adcOn);

    if (!(result & BIT(18)) || (status & 0x7fffu) != n) {
        Serial.printf("[sdr] acquire TIMEOUT result=0x%08lx status=0x%08lx elapsed=%luus\n",
                      (unsigned long)result, (unsigned long)status, (unsigned long)elapsed);
        return false;
    }

    // --- Copy out to the caller's buffer immediately.
    memcpy(out, g_samples, n * sizeof(uint32_t));
    if (elapsedUs) *elapsedUs = elapsed;
    return true;
}

#else  // ==================== SIGNALHOUND_S3 ====================
// ESP32-S3 debug-path RX driver.
//
// Register sequence transcribed from esp-sdr's
//   main/targets/esp32s3/receiver.c  ->  prepare_rx() + capture()
// the same way the classic path above was lifted from targets/esp32.
// We take only the register ritual, not esp-sdr's 25-header framework
// (burst_serial / rx_tuning / rx_lo / ring_capture / ...), and we skip its
// SIMD assembly + esp-dsp FFT entirely -- Signalhound runs its own FFT on
// the UI side, so none of that is needed and none of it would survive
// PlatformIO ignoring esp-sdr's IDF linker.lf fragment.
//
// Differences from the classic ESP32 path that matter:
//   * DUMP control register is 0x60033d5c (on classic, 0x60033d90 was CTRL;
//     here 0x60033d90 is the four-lane pack/AGC config instead).
//   * There is a separate SRAM *owner* register at 0x600c101c. Its low
//     nibble must be set to 4 to hand the bank to the dump engine, and
//     restored afterwards or Wi-Fi chokes.
//   * The capture ring lives at 0x3fcd0000 (classic: 0x3ffe8000).
//   * Sentinel pattern is 0xa5a0055a (classic: 0xa55aa55a).
// Unchanged: BIT(31) enable, BIT(19) one-shot trigger, BIT(18) done, and
// the 20-bit packed sample format (10-bit I in 0..9, 10-bit Q in 10..19).
#include "esp_sdr.h"
#include <Arduino.h>
#include <string.h>

extern "C" {
#include "esp_wifi.h"
#include "esp_event.h"
#include "esp_timer.h"
#include "esp_rom_sys.h"
#include "nvs_flash.h"
#include "soc/soc.h"
// ROM symbols, all verified present in
// framework-arduinoespressif32/tools/sdk/esp32s3/ld/esp32s3.rom.ld:
//   rom_pbus_workmode 0x40005e2c   rom_pbus_xpd_rx_on  0x40005e44
//   rom_pbus_xpd_tx_off 0x40005e50 rom_set_rxclk_en    0x40005f10
//   rom_pbus_set_rxgain 0x40005e20
void rom_pbus_workmode(void);
void rom_pbus_xpd_tx_off(void);
void rom_pbus_xpd_rx_on(int);
void rom_set_rxclk_en(int);
void rom_pbus_set_rxgain(int);
}

// --- S3 register map (from receiver.c) --------------------------------------
static constexpr uint32_t S3_DUMP_CTRL  = 0x60033d5cu;   // enable/trigger/done
static constexpr uint32_t S3_DUMP_PACK  = 0x60033d90u;   // byte-lane + AGC cfg
static constexpr uint32_t S3_SRAM_OWNER = 0x600c101cu;   // bank arbitration
static constexpr uint32_t S3_SENTINEL   = 0xa5a0055au;
static uint32_t* const    S3_IQ_BUFFER  = (uint32_t*)0x3fcd0000u;

// 64 KB aperture / 4 bytes per word. Matches the classic path's bound.
static constexpr unsigned S3_CAPACITY    = 16384u;
static constexpr unsigned S3_MAX_SAMPLES = S3_CAPACITY - 4;

static bool     g_s3Ready   = false;
static bool     g_s3RxPrep  = false;
static uint8_t  g_s3Chan    = 1;
static bool     g_s3AgcOn   = true;
static uint8_t  g_s3Gain    = 0;

static bool s3OkOrLog(const char* what, esp_err_t e) {
    if (e == ESP_OK) return true;
    Serial.printf("[sdr-s3] %s failed: %d\n", what, (int)e);
    return false;
}

// receiver.c prepare_rx(), default rx_prep==3 branch. Its s3_tune() /
// gain_apply() / rx_lo_select() come from esp-sdr's own tuning framework;
// we substitute esp_wifi_set_channel (what the classic port does too) and
// leave the LO on the channel the Wi-Fi stack picked.
static void s3PrepareRx() {
    if (g_s3RxPrep) return;
    rom_pbus_workmode();
    rom_pbus_xpd_tx_off();
    rom_pbus_xpd_rx_on(1);
    rom_set_rxclk_en(1);
    esp_rom_delay_us(3000);          // receiver.c settles 3 ms before capture
    g_s3RxPrep = true;
}

bool espSdrBegin() {
    Serial.println("[sdr-s3] espSdrBegin: starting");
    esp_err_t e = nvs_flash_init();
    if (e == ESP_ERR_NVS_NO_FREE_PAGES || e == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        e = nvs_flash_init();
    }
    if (!s3OkOrLog("nvs_flash_init", e)) return false;

    e = esp_event_loop_create_default();
    if (e != ESP_OK && e != ESP_ERR_INVALID_STATE) {
        s3OkOrLog("esp_event_loop_create_default", e);
        return false;
    }

    wifi_init_config_t cfg = WIFI_INIT_CONFIG_DEFAULT();
    if (!s3OkOrLog("esp_wifi_init",            esp_wifi_init(&cfg)))                    return false;
    if (!s3OkOrLog("esp_wifi_set_storage",     esp_wifi_set_storage(WIFI_STORAGE_RAM)))  return false;
    if (!s3OkOrLog("esp_wifi_set_mode(NULL)",  esp_wifi_set_mode(WIFI_MODE_NULL)))       return false;
    if (!s3OkOrLog("esp_wifi_start",           esp_wifi_start()))                        return false;
    if (!s3OkOrLog("esp_wifi_set_ps(NONE)",    esp_wifi_set_ps(WIFI_PS_NONE)))           return false;
    if (!s3OkOrLog("esp_wifi_set_promiscuous", esp_wifi_set_promiscuous(true)))          return false;
    if (!s3OkOrLog("esp_wifi_set_channel",
                   esp_wifi_set_channel(g_s3Chan, WIFI_SECOND_CHAN_NONE)))               return false;

    s3PrepareRx();
    g_s3Ready = true;
    Serial.printf("[sdr-s3] READY (ch %u, ring 0x%08lx)\n",
                  (unsigned)g_s3Chan, (unsigned long)(uintptr_t)S3_IQ_BUFFER);
    return true;
}

// The S3's gain ceiling is not exposed through a documented register the way
// classic's RX_GAIN(0x3ff5c02c) bits 8..14 are; esp-sdr reads it through its
// own burst_gain framework. Report the classic ceiling so the UI has a sane
// range, and treat it as unverified until measured on hardware.
uint8_t espSdrGainMax() { return 72; }
bool    espSdrReady()   { return g_s3Ready; }

bool espSdrAcquireBurst(uint32_t* out, size_t n, uint8_t clockIdx, uint32_t* elapsedUs) {
    if (!g_s3Ready) return false;
    if (n < 64 || n > S3_MAX_SAMPLES || clockIdx > 2 || !out) {
        Serial.printf("[sdr-s3] acquire: bad args n=%u clk=%u\n",
                      (unsigned)n, (unsigned)clockIdx);
        return false;
    }
    s3PrepareRx();

    // Prime only the n words the hardware will overwrite. receiver.c primes
    // the whole aperture as a short-write diagnostic, but under Arduino that
    // region is not carved out of heap (no SOC_RESERVE_MEMORY_REGION), so a
    // full 64 KB write would stomp memory Wi-Fi is using -- same reasoning as
    // the classic path above.
    for (unsigned j = 0; j < n; j++) S3_IQ_BUFFER[j] = S3_SENTINEL;

    uint32_t owner = REG_READ(S3_SRAM_OWNER);
    int64_t  t0    = esp_timer_get_time();

    REG_WRITE(S3_DUMP_CTRL, 0);
    // Four distinct byte lanes + AGC field, rx_pack=0 / rx_agc=0:
    //   0 | 1<<6 | 2<<12 | 3<<18  ==  0x000c2040
    REG_WRITE(S3_DUMP_PACK, 0u | (1u << 6) | (2u << 12) | (3u << 18));
    REG_WRITE(S3_SRAM_OWNER, (owner & ~15u) | 4u);

    // Rate bits per receiver.c: bit15 halves 80 -> 40 MS/s, bit16 selects the
    // 16 MS/s hardware path, neither = native 80 MS/s. Mapped onto the same
    // clockIdx the classic path uses (0 = 16, 1 = 80, 2 = 40).
    uint32_t rateBits = (clockIdx == 0) ? (1u << 16)
                      : (clockIdx == 2) ? (1u << 15)
                                        : 0u;
    uint32_t ctrl = 0x80000000u | rateBits | (uint32_t)n;

    REG_WRITE(S3_DUMP_CTRL, ctrl);
    REG_WRITE(S3_DUMP_CTRL, ctrl | (1u << 19));   // one-shot trigger
    REG_WRITE(S3_DUMP_CTRL, ctrl);

    while (!(REG_READ(S3_DUMP_CTRL) & (1u << 18))
           && esp_timer_get_time() - t0 < 20000) {}
    bool     done    = (REG_READ(S3_DUMP_CTRL) & (1u << 18)) != 0;
    uint32_t elapsed = (uint32_t)(esp_timer_get_time() - t0);

    REG_WRITE(S3_DUMP_CTRL, 0);
    REG_WRITE(S3_SRAM_OWNER, owner);              // hand the bank back

    if (!done) {
        Serial.printf("[sdr-s3] acquire TIMEOUT elapsed=%luus\n",
                      (unsigned long)elapsed);
        return false;
    }
    // S3 has no equivalent of classic's DUMP_STATUS word count, so the
    // sentinel sweep is how receiver.c detects a short write.
    for (unsigned j = 0; j < n; j++) {
        if (S3_IQ_BUFFER[j] == S3_SENTINEL) {
            Serial.printf("[sdr-s3] acquire SHORT at word %u\n", j);
            return false;
        }
    }

    memcpy(out, S3_IQ_BUFFER, n * sizeof(uint32_t));
    if (elapsedUs) *elapsedUs = elapsed;
    return true;
}

bool espSdrSetChannel(uint8_t ch) {
    if (ch < 1 || ch > 14) return false;
    if (!s3OkOrLog("esp_wifi_set_channel",
                   esp_wifi_set_channel(ch, WIFI_SECOND_CHAN_NONE))) return false;
    g_s3Chan   = ch;
    g_s3RxPrep = false;      // re-run the pbus/clock ritual after a retune
    s3PrepareRx();
    return true;
}

uint32_t espSdrFreqMHz() {
    return (g_s3Chan == 14) ? 2484u : (2407u + (uint32_t)g_s3Chan * 5u);
}

// --- Gain: manual path only, via ROM. AGC-vs-manual arbitration on S3 goes
// through esp-sdr's burst_gain framework which we did not port, so AGC here
// just records intent and leaves the chip in its default (AGC on) state.
bool espSdrSetAgc(bool on) {
    g_s3AgcOn = on;
    if (!on) rom_pbus_set_rxgain((int)g_s3Gain);
    return true;
}
bool espSdrSetGain(uint8_t gain) {
    if (gain > 72) return false;
    g_s3Gain  = gain;
    g_s3AgcOn = false;
    rom_pbus_set_rxgain((int)gain);
    return true;
}
bool    espSdrAgc()  { return g_s3AgcOn; }
uint8_t espSdrGain() { return g_s3Gain; }

// --- TX: Phase 2b. Classic's cert_test blobs are ESP32-only; the S3 route is
// Jochen's polar-mod technique (start_tx_tone_step + force_tx_gain + direct
// SDM I2C writes). Not implemented -- these must keep returning 0 rather than
// pretend, so the UI reports honestly that S3 cannot transmit yet.
uint32_t espSdrTxBurst(const uint8_t*, size_t, uint32_t, uint32_t, uint8_t,
                       volatile bool*) { return 0; }
uint32_t espSdrCwTone(uint8_t, uint32_t) { return 0; }
#endif  // SIGNALHOUND_S3
