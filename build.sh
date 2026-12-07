#!/usr/bin/env bash
set -e
mkdir -p workspace && cd workspace
git clone --recursive https://github.com
mkdir -p esp32-euicc/third_party
git clone --recursive https://github.com esp32-euicc/third_party/onomondo-uicc
cd esp32-euicc

cat << 'EOF' > partitions.csv
# Name, Type, SubType, Offset, Size, Flags
nvs, data, nvs, 0x9000, 0x6000,
phy_init, data, phy, 0xf000, 0x1000,
factory, app, factory, 0x10000, 0x240000,
euicc, data, nvs, 0x250000, 0x100000,
uicc_fs, data, spiffs, 0x350000, 0x0B0000,
EOF

cat << 'EOF' >> firmware/sdkconfig.defaults
CONFIG_PARTITION_TABLE_CUSTOM=y
CONFIG_PARTITION_TABLE_CUSTOM_FILENAME="partitions.csv"
CONFIG_SPIFFS_MAX_PARTITIONS=2
CONFIG_SPIFFS_OBJ_NAME_LEN=64
CONFIG_TINYUSB_ENABLED=y
CONFIG_BT_ENABLED=y
CONFIG_BT_NIMBLE_ENABLED=y
EOF

mkdir -p firmware/c_src
cat << 'EOF' > firmware/c_src/uicc_bridge.h
#ifndef UICC_BRIDGE_H
#define UICC_BRIDGE_H
#include <stdint.h>
#include <stddef.h>
#ifdef __cplusplus
extern "C" {
#endif
void uicc_bridge_init(void);
void uicc_bridge_reset(void);
size_t uicc_bridge_get_atr(uint8_t *atr_buf, size_t max_len);
size_t uicc_bridge_transceive(const uint8_t *cmd, size_t cmd_len, uint8_t *resp, size_t max_resp);
int uicc_bridge_write_file(const char *rel_path, const uint8_t *data, size_t len);
int uicc_bridge_format_storage(void);
#ifdef __cplusplus
}
#endif
#endif
EOF

cat << 'EOF' > firmware/c_src/uicc_port.c
#include "uicc_bridge.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include "esp_spiffs.h"
#include "esp_log.h"
#include "onomondo/softsim/softsim.h"
#include "onomondo/softsim/context.h"

static const char *TAG = "UICC_PORT";
static struct ss_context *g_ss_ctx = NULL;
const char *ss_storage_path = "/uicc";
static const uint8_t ONOMONDO_ATR[] = {
    0x3B,0x9F,0x96,0x80,0x1F,0x87,0x80,0x31,0xE0,0x73,0xFE,
    0x21,0x1B,0x67,0x4A,0x4C,0x75,0x30,0x34,0x05,0x4B,0xA9
};

void uicc_bridge_init(void) {
    esp_vfs_spiffs_conf_t conf = {
        .base_path = "/uicc", .partition_label = "uicc_fs",
        .max_files = 16, .format_if_mount_failed = true
    };
    if (esp_vfs_spiffs_register(&conf) != ESP_OK) { ESP_LOGE(TAG, "Mount failed"); return; }
    if (!g_ss_ctx) g_ss_ctx = ss_new_ctx();
    if (g_ss_ctx) ss_reset(g_ss_ctx);
}
void uicc_bridge_reset(void) { if (g_ss_ctx) ss_reset(g_ss_ctx); }
size_t uicc_bridge_get_atr(uint8_t *b, size_t m) {
    if (m < sizeof(ONOMONDO_ATR)) return 0;
    memcpy(b, ONOMONDO_ATR, sizeof(ONOMONDO_ATR));
    return sizeof(ONOMONDO_ATR);
}
size_t uicc_bridge_transceive(const uint8_t *c, size_t cl, uint8_t *r, size_t mr) {
    if (!g_ss_ctx || !c || cl < 4) { if (mr >= 2) { r[0]=0x6F; r[1]=0x00; return 2; } return 0; }
    uint8_t *out = NULL;
    size_t ol = ss_application_apdu_transceive(g_ss_ctx, &out, c, cl);
    if (out && ol > 0 && ol <= mr) { memcpy(r, out, ol); free(out); return ol; }
    if (out) free(out);
    if (mr >= 2) { r[0]=0x67; r[1]=0x00; return 2; }
    return 0;
}
int uicc_bridge_write_file(const char *p, const uint8_t *d, size_t l) {
    char fp[128]; snprintf(fp, sizeof(fp), "/uicc/%s", p);
    FILE *f = fopen(fp, "wb"); if (!f) return -1;
    size_t w = fwrite(d, 1, l, f); fclose(f); return (w == l) ? 0 : -1;
}
int uicc_bridge_format_storage(void) {
    if (esp_spiffs_format("uicc_fs") == ESP_OK) { uicc_bridge_reset(); return 0; }
    return -1;
}
EOF
mkdir -p firmware/src/idf
cat << 'EOF' > firmware/src/idf/dual_sim.rs
use std::ffi::CString;
use std::sync::atomic::{AtomicBool, AtomicU8, Ordering};
use esp_idf_svc::hal::delay::FreeRtos;
use esp_idf_svc::hal::gpio::{Gpio0, PinDriver, Pull};
use esp_idf_svc::nvs::{EspNvs, NvsDefault};

pub static ACTIVE_MODE: AtomicU8 = AtomicU8::new(0);
pub static CARD_RESET_PENDING: AtomicBool = AtomicBool::new(false);

extern "C" {
    fn uicc_bridge_init();
    fn uicc_bridge_reset();
    fn uicc_bridge_get_atr(atr_buf: *mut u8, max_len: usize) -> usize;
    fn uicc_bridge_transceive(cmd: *const u8, cmd_len: usize, resp: *mut u8, max_resp: usize) -> usize;
    fn uicc_bridge_write_file(rel_path: *const core::ffi::c_char, data: *const u8, len: usize) -> i32;
    fn uicc_bridge_format_storage() -> i32;
}

pub fn init_onomondo_uicc(saved_mode: u8) { unsafe { uicc_bridge_init(); } set_mode(saved_mode); }
pub fn current_mode() -> u8 { ACTIVE_MODE.load(Ordering::SeqCst) }
pub fn set_mode(mode: u8) {
    let n = if mode == 0 { 0 } else { 1 };
    ACTIVE_MODE.store(n, Ordering::SeqCst);
    if n == 1 { unsafe { uicc_bridge_reset(); } }
    CARD_RESET_PENDING.store(true, Ordering::SeqCst);
}
pub fn toggle_mode() -> u8 { let n = if current_mode() == 0 { 1 } else { 0 }; set_mode(n); n }
pub fn get_onomondo_atr() -> Vec<u8> {
    let mut b = vec![0u8; 32];
    let l = unsafe { uicc_bridge_get_atr(b.as_mut_ptr(), b.len()) };
    b.truncate(l); b
}
pub fn try_handle_mgmt_apdu(cmd: &[u8]) -> Option<Vec<u8>> {
    if cmd.len() < 4 || cmd[0] != 0xFF { return None; }
    match cmd[1] {
        0x01 => { set_mode(cmd.get(2).copied().unwrap_or(0)); Some(vec![0x90, 0x00]) }
        0x02 => {
            if cmd.len() < 7 { return Some(vec![0x67, 0x00]); }
            let lc = cmd[4] as usize;
            if cmd.len() < 5 + lc || lc < 2 { return Some(vec![0x67, 0x00]); }
            let p = &cmd[5..5 + lc]; let pl = p[0] as usize;
            if p.len() < 1 + pl { return Some(vec![0x67, 0x00]); }
            let Ok(ps) = core::str::from_utf8(&p[1..1 + pl]) else { return Some(vec![0x6A, 0x80]); };
            let Ok(cp) = CString::new(ps) else { return Some(vec![0x6A, 0x80]); };
            let rc = unsafe { uicc_bridge_write_file(cp.as_ptr(), p[1 + pl..].as_ptr(), p.len() - 1 - pl) };
            Some(if rc == 0 { vec![0x90, 0x00] } else { vec![0x6F, 0x00] })
        }
        0x03 => Some(if unsafe { uicc_bridge_format_storage() } == 0 { vec![0x90, 0x00] } else { vec![0x6F, 0x00] }),
        0x04 => Some(vec![current_mode(), 0x90, 0x00]),
        _ => Some(vec![0x6D, 0x00]),
    }
}
pub fn transceive_onomondo(cmd: &[u8]) -> Vec<u8> {
    let mut r = vec![0u8; 260];
    let l = unsafe { uicc_bridge_transceive(cmd.as_ptr(), cmd.len(), r.as_mut_ptr(), r.len()) };
    r.truncate(l); r
}
pub fn spawn_boot_button_watcher(gpio0: Gpio0, mut nvs: EspNvs<NvsDefault>) {
    let mut btn = PinDriver::input(gpio0).unwrap();
    btn.set_pull(Pull::Up).unwrap();
    std::thread::Builder::new().name("btn".into()).stack_size(4096).spawn(move || loop {
        if btn.is_low() {
            FreeRtos::delay_ms(50);
            if btn.is_low() {
                let m = toggle_mode(); let _ = nvs.set_u8("dual_mode", m);
                while btn.is_low() { FreeRtos::delay_ms(20); }
            }
        }
        FreeRtos::delay_ms(25);
    }).unwrap();
}
EOF

python3 - << 'EOF'
import os
s = "firmware/src"
im = f"{s}/idf/mod.rs"
c = open(im).read()
if "dual_sim" not in c: open(im, "w").write("pub mod dual_sim;\n" + c)

mr = f"{s}/main.rs"
mc = open(mr).read()
hi = '\nlet nvs_d = esp_idf_svc::nvs::EspNvs::new(nvs_default_partition.clone(), "dual_cfg", true).unwrap();\ncrate::idf::dual_sim::init_onomondo_uicc(nvs_d.get_u8("dual_mode").unwrap_or(None).unwrap_or(0));\ncrate::idf::dual_sim::spawn_boot_button_watcher(peripherals.pins.gpio0, nvs_d);\n'
if "init_onomondo_uicc" not in mc:
    assert "let peripherals = Peripherals::take()?;" in mc
    open(mr, "w").write(mc.replace("let peripherals = Peripherals::take()?;", "let peripherals = Peripherals::take()?;" + hi, 1))

cr = f"{s}/card.rs"
cc = open(cr).read()
ah = '\nif let Some(r) = crate::idf::dual_sim::try_handle_mgmt_apdu(apdu) { return r; }\nif crate::idf::dual_sim::current_mode() == 1 { return crate::idf::dual_sim::transceive_onomondo(apdu); }\n'
for sig in ["pub fn process_apdu(&mut self, apdu: &[u8]) -> Vec<u8> {", "fn process_apdu(&mut self, apdu: &[u8]) -> Vec<u8> {"]:
    if sig in cc and "try_handle_mgmt_apdu" not in cc:
        cc = cc.replace(sig, sig + ah, 1)
ath = '\nif crate::idf::dual_sim::current_mode() == 1 { return crate::idf::dual_sim::get_onomondo_atr(); }\n'
for sig in ["pub fn atr(&self) -> Vec<u8> {", "fn atr(&self) -> Vec<u8> {"]:
    if sig in cc and "get_onomondo_atr" not in cc:
        cc = cc.replace(sig, sig + ath, 1)
open(cr, "w").write(cc)
EOF

cd firmware
grep -q 'cc = ' Cargo.toml || echo 'cc = "1.0"' >> Cargo.toml
cat << 'EOF' > build.rs
use std::{fs, path::Path};
fn walk(d: &Path, b: &mut cc::Build) {
    if let Ok(es) = fs::read_dir(d) {
        for e in es.flatten() {
            let p = e.path();
            if p.is_dir() { walk(&p, b); }
            else if p.extension().and_then(|s| s.to_str()) == Some("c") && p.file_name().and_then(|s| s.to_str()) != Some("main.c") { b.file(&p); }
        }
    }
}
fn main() {
    embuild::espidf::sysenv::output();
    let mut b = cc::Build::new();
    b.include("c_src").include("../third_party/onomondo-uicc/include").include("../third_party/onomondo-uicc/src/softsim")
     .define("CONFIG_USE_SYSTEM_HEAP", Some("1")).flag_if_supported("-Wno-unused-parameter")
     .flag_if_supported("-Wno-sign-compare").flag_if_supported("-Wno-missing-field-initializers").file("c_src/uicc_port.c");
    walk(Path::new("../third_party/onomondo-uicc/src/softsim"), &mut b);
    b.compile("onomondo_uicc");
}
EOF

chmod +x ../env.sh && ../env.sh cargo build --release
[ -f "./mkimage.sh" ] && chmod +x ./mkimage.sh && ./mkimage.sh
cd "$GITHUB_WORKSPACE" && mkdir -p out_bins
SG=$(find ~/esp-idf-v6.1 -name "spiffsgen.py" | head -n 1)
[ -n "$SG" ] && python3 "$SG" 0xB0000 workspace/esp32-euicc/third_party/onomondo-uicc/files out_bins/uicc_fs.bin
find workspace/esp32-euicc -maxdepth 4 -name "*.bin" -exec cp {} out_bins/ \;
