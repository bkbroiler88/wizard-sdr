// Classic ESP32 ROM symbol stubs for the S3 port.
//
// main.cpp has CLI commands and TX routines that call directly into classic
// ESP32 ROM symbols (rom_pbus_*, ram_*, rom_rfpll_set_freq, etc.) which only
// exist in esp32.rom.ld on the classic. On S3 those symbols are absent and
// the linker fails; this file provides no-op stubs so the UI/CLI compiles.
//
// None of these actually transmit anything on S3. A real S3 TX path is a
// separate R&D job (Jochen's polar-mod SDR-TX technique via start_tx_tone_step
// + force_tx_gain + SDM I2C writes).
#ifdef SIGNALHOUND_S3

#include <stdint.h>

extern "C" {
// Non-ROM linker symbols that main.cpp references from the cert_test blobs.
void esp_phy_wifi_tx_tone(int, int, int) {}
void esp_phy_bt_tx_tone(int, int, int) {}
void wifiscwout(int, int, int) {}
void btscwout(int, int, int) {}
void bt_tx_tone(int, int, int) {}
int  rftest_init(void) { return 0; }
void test_start_stop(int) {}
void phy_wifitx_low_power(void) {}
void i2c_rftx_init(int) {}
void i2c_rftx_init_bt(int) {}
void force_txrxoff(void) {}
void set_tx_dig_gain(int) {}
void ram_tx_pwr_backoff(int) {}
void tx_cont_cfg(int, int, int, int, int, int) {}
void tx_cont_en(void) {}
void tx_cont_dis(void) {}

// Classic-ESP32 ROM symbols from rom.ld. All absent on S3.
void rom_pbus_workmode(void) {}
void rom_pbus_xpd_tx_off(void) {}
void rom_pbus_xpd_rx_on(int) {}
void rom_pbus_rx_dco(void) {}
void rom_set_rxclk_en(int) {}
void rom_set_txclk_en(int) {}
void rom_start_tx_tone(int, int, int) {}
void rom_stop_tx_tone(void) {}
void rom_rfpll_set_freq(int, int) {}
void ram_pbus_xpd_tx_on(int, int) {}
void ram_pbus_xpd_rx_on(int) {}
void ram_rfpll_set_freq(int, int, int) {}
void ram_start_tx_tone(int, int, int) {}
void ram_start_tx_tone_step(int, int, int, int) {}
void chip_v7_set_chan_nomac(int, int) {}
int  __real_RFChannelSel(int, int) { return 0; }
// More cert_test entry points main.cpp calls directly.
void tx_pwctrl_cal(int) {}
void set_chan_dig_gain(int) {}
int  esp_phy_rftest_init(void) { return 0; }
int  esp_phy_rftest_config(int) { return 0; }
int  esp_phy_test_start_stop(int) { return 0; }
void esp_phy_wifi_tx(int, int, int, int, int) {}
void esp_phy_tx_contin_en(int) {}
void esp_phy_cbw40m_en(int) {}
void bt_chan_change(int) {}
}

#endif // SIGNALHOUND_S3
