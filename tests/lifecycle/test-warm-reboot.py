#!/usr/bin/env python3
"""Host ASan/UBSan tests for MT7922 warm-reboot shutdown, PCIe FLR, DRV_OWN, and PATCH_SEM recovery."""
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[2]
mwx_src = (root / "SimpleMtkWlan/hal_mwx/MtkMwx.cpp").read_text()
v2_src = (root / "AirportMtkWlan/AirportItlwmV2.cpp").read_text()
wrap_src = (root / "AirportMtkWlan/IOPCIEDeviceWrapper.cpp").read_text()


def extract_fn(src: str, sig: str) -> str:
    idx = src.index(sig)
    start = src.index("{", idx)
    depth = 0
    for i in range(start, len(src)):
        if src[i] == "{":
            depth += 1
        elif src[i] == "}":
            depth -= 1
            if depth == 0:
                return src[idx : i + 1]
    raise RuntimeError(f"Unmatched braces for {sig}")


fn_d0 = extract_fn(mwx_src, "static bool\nmwx_pci_ensure_d0(IOPCIDevice *dev)")
fn_flr = extract_fn(mwx_src, "int\nmwx_pci_flr(struct mwx_softc *sc, IOPCIDevice *dev)")
fn_wfsys = extract_fn(mwx_src, "int\nmwx_wfsys_reset(struct mwx_softc *sc)")
fn_drv_own = extract_fn(mwx_src, "int\nmwx_ensure_drv_own(struct mwx_softc *sc, const char *ctx)")
fn_patch_sem = extract_fn(mwx_src, "int\nmwx_mcu_patch_sem_ctrl(struct mwx_softc *sc, int semget)")
fn_shutdown_hw = extract_fn(mwx_src, "static IOReturn\nmwx_shutdown_hw_gated(OSObject *, void *arg, void *arg1, void *, void *)")
fn_sys_shutdown = extract_fn(mwx_src, "void\nMtkMwx::systemShutdown(bool isRestart)")

# Static invariants on AirportItlwmV2.cpp and IOPCIEDeviceWrapper.cpp
assert "void AirportItlwm::systemWillShutdown(IOOptionBits specifier)" in v2_src
assert "hal->systemShutdown(isRestart);" in v2_src
assert "pciNub->enablePCIPowerManagement(kPCIPMCSPowerStateD0);" in v2_src
assert "super::systemWillShutdown(specifier);" in v2_src
assert "pciNub->configWrite8(0x41, 0);" not in v2_src
assert "if (__atomic_load_n(&fSystemShuttingDown, __ATOMIC_ACQUIRE))" in v2_src
assert "void IOPCIEDeviceWrapper::\nsystemWillShutdown(IOOptionBits specifier)" in wrap_src
assert "super::systemWillShutdown(specifier);" in wrap_src
# Ensure RX STBC is never enabled on HW_BSSID_1
assert "HW_BSSID_1" not in v2_src

harness = r"""
#include <cassert>
#include <cerrno>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

typedef uint8_t UInt8;
typedef uint16_t UInt16;
typedef uint32_t UInt32;
typedef int IOReturn;
class OSObject {};
#define kIOReturnSuccess 0
#define kIOPCIConfigVendorID 0x00
#define kIOPCIConfigCommand 0x04
#define kIOPCIPowerManagementCapability 0x01
#define kIOPCICapabilityIDPCIExpress 0x10
#define kIOPCICapabilityIDMSI 0x05

#define MT_CONN_ON_LPCTL 0x7c060010
#define PCIE_LPCR_HOST_OWN_SYNC (1U << 2)
#define MT_CONN_ON_MISC 0x7c0600f0
#define MT_TOP_MISC2_FW_N9_RDY 0x3U
#define MT_WFSYS_SW_RST_B 0x18000140
#define WFSYS_SW_RST_B (1U << 0)
#define WFSYS_SW_INIT_DONE (1U << 4)
#define MT_WFDMA0_HOST_INT_STA 0xd4200
#define MT_WFDMA0_HOST_INT_ENA 0xd4204
#define MT_PCIE_MAC_INT_ENABLE 0x10188
#define MT_MCU2HOST_SW_INT_ENA 0xd41f4
#define MCU_CMD_PATCH_SEM_CONTROL 0x00000010U
#define IFF_RUNNING 0x40
#define DEVNAME(sc) "mwx0"
#define DPRINTF(...) ((void)0)
#define MWX_DEV_LOG(...) ((void)0)
#define MWX_LOG(...) ((void)0)
#define htole32(x) (x)
#define OSSynchronizeIO() ((void)0)

struct IOPCIDevice {
    UInt8 pm_cap = 0xf8;
    UInt8 pcie_cap = 0x80;
    UInt8 msi_cap = 0xe0;
    UInt16 vendor = 0x14c3;
    UInt16 cmd = 0x0006;
    UInt16 pmcsr = 0x0000;
    UInt32 devcap = (1U << 28);
    UInt16 devctl = 0x0000;
    UInt16 devsts = 0x0000;
    int pre_flr_pending_polls = 0;
    int post_flr_crs_polls = 0;
    bool flr_dead = false;
    bool restore_wipes_msi = false;

    UInt16 msi_ctrl = 0x0081; // enabled + 64-bit
    UInt32 msi_addr_lo = 0xfee00000U;
    UInt32 msi_addr_hi = 0x00000000U;
    UInt16 msi_data = 0x4021U;

    bool saved = false;
    bool restored = false;
    bool bus_master = true;
    bool mem_en = true;
    std::vector<std::string> ops;

    bool findPCICapability(UInt32 id, UInt8 *off) {
        if (id == kIOPCIPowerManagementCapability && pm_cap) { *off = pm_cap; return true; }
        if (id == kIOPCICapabilityIDPCIExpress && pcie_cap) { *off = pcie_cap; return true; }
        if (id == kIOPCICapabilityIDMSI && msi_cap) { *off = msi_cap; return true; }
        return false;
    }
    UInt16 configRead16(UInt8 off) {
        if (off == kIOPCIConfigVendorID) {
            if (flr_dead) return 0xffffU;
            if (post_flr_crs_polls > 0) { post_flr_crs_polls--; return 0xffffU; }
            return vendor;
        }
        if (off == kIOPCIConfigCommand) return cmd;
        if (off == pm_cap + 4) return pmcsr;
        if (off == pcie_cap + 8) return devctl;
        if (off == pcie_cap + 10) {
            if (pre_flr_pending_polls > 0) { pre_flr_pending_polls--; return (1U << 5); }
            return devsts;
        }
        if (off == msi_cap + 2) return msi_ctrl;
        if (off == msi_cap + 12) return msi_data;
        if (off == msi_cap + 8) return msi_data;
        return 0;
    }
    UInt32 configRead32(UInt8 off) {
        if (off == pcie_cap + 4) return devcap;
        if (off == msi_cap + 4) return msi_addr_lo;
        if (off == msi_cap + 8) return msi_addr_hi;
        return 0;
    }
    void configWrite16(UInt8 off, UInt16 val) {
        if (off == pm_cap + 4) {
            pmcsr = val & ~0x8000U;
            ops.push_back("pmcsr_write");
        } else if (off == pcie_cap + 8) {
            if (val & (1U << 15)) {
                assert(!bus_master && "PCIe 6.6.2: BusMaster must be disabled before FLR");
                ops.push_back("flr_trigger");
            }
            devctl = val & ~(1U << 15);
        } else if (off == msi_cap + 2) {
            msi_ctrl = val;
            ops.push_back("msi_ctrl_restore");
        } else if (off == msi_cap + 12 || off == msi_cap + 8) {
            msi_data = val;
        }
    }
    void configWrite32(UInt8 off, UInt32 val) {
        if (off == msi_cap + 4) msi_addr_lo = val;
        if (off == msi_cap + 8) msi_addr_hi = val;
    }
    void saveDeviceState() { saved = true; ops.push_back("save"); }
    void restoreDeviceState() {
        restored = true;
        ops.push_back("restore");
        if (restore_wipes_msi) {
            msi_ctrl = 0x0080; // enable bit cleared
            msi_addr_lo = 0;
        }
    }
    void setBusMasterEnable(bool en) {
        bus_master = en;
        if (en) cmd |= 4; else cmd &= ~4;
        ops.push_back(en ? "bme_on" : "bme_off");
    }
    void setMemoryEnable(bool en) {
        mem_en = en;
        if (en) cmd |= 2; else cmd &= ~2;
        ops.push_back(en ? "mem_on" : "mem_off");
    }
};

struct IOWorkLoop {
    using Action = IOReturn (*)(OSObject *, void *, void *, void *, void *);
    bool ran_gated = false;
    IOReturn runAction(Action fn, OSObject *owner, void *a0, void *a1) {
        ran_gated = true;
        return fn(owner, a0, a1, nullptr, nullptr);
    }
};

struct pci_intr_handle_impl : public OSObject {
    IOWorkLoop *workloop = nullptr;
};
typedef pci_intr_handle_impl *pci_intr_handle_t;

struct ifnet { int if_flags = 0; };
struct ieee80211com { ifnet ic_if; };
struct mwx_softc {
    ieee80211com sc_ic;
    IOPCIDevice *sc_tag = nullptr;
    void *sc_ih = nullptr;
    void *sc_nswq = (void *)1;
    int sc_memh = 1;
    bool sc_detaching = false;
    bool sc_shutting_down = false;
    int8_t sc_fw_loaded = 1;
    volatile int8_t sc_suspended = 0;
    volatile int8_t sc_sys_suspended = 0;
    void *sc_amsdu_to = nullptr, *sc_reset_to = nullptr, *sc_dma_to = nullptr, *sc_intr_to = nullptr;
    int sc_fullreset_task = 0, sc_syspm_task = 0, sc_reset_task = 0, sc_newstate_task = 0;
    int sc_bgscan_done_task = 0, sc_setkey_task = 0, sc_edca_task = 0, sc_ba_task = 0, sc_scan_task = 0;
};

static std::vector<std::string> g_events;
static uint32_t g_lpctl = 0;
static uint32_t g_misc = 0;
static uint32_t g_wfsys = WFSYS_SW_RST_B | WFSYS_SW_INIT_DONE;
static int g_fw_pmctrl_rv = 0, g_drv_pmctrl_rv = 0, g_wfsys_poll_rv = 0;
static int g_patch_sem_wait_rv = 0;
static uint32_t g_patch_sem_val = 2;
static bool g_last_reset_on_timeout = true;
static void *systq = (void *)2;

static void IOSleep(int) {}
static void delay(int) {}
static void mwx_barrier(mwx_softc *) {}
static void mwx_pci_disable_aspm(mwx_softc *, IOPCIDevice *) { g_events.push_back("disable_aspm"); }
static uint32_t mwx_read(mwx_softc *, uint32_t reg) {
    if (reg == MT_CONN_ON_LPCTL) return g_lpctl;
    if (reg == MT_CONN_ON_MISC) return g_misc;
    if (reg == MT_WFSYS_SW_RST_B) return g_wfsys;
    return 0;
}
static void mwx_write(mwx_softc *, uint32_t reg, uint32_t val) {
    if (reg == MT_WFDMA0_HOST_INT_ENA && val == 0) g_events.push_back("mask_host_int");
    if (reg == MT_PCIE_MAC_INT_ENABLE && val == 0) g_events.push_back("mask_pcie_int");
    if (reg == MT_MCU2HOST_SW_INT_ENA && val == 0) g_events.push_back("mask_sw_int");
    if (reg == MT_WFDMA0_HOST_INT_STA && val == ~0U) g_events.push_back("clr_int_sta");
}
static void mwx_clear(mwx_softc *, uint32_t reg, uint32_t bits) {
    if (reg == MT_WFSYS_SW_RST_B) { g_wfsys &= ~bits; g_events.push_back("wfsys_assert"); }
}
static void mwx_set(mwx_softc *, uint32_t reg, uint32_t bits) {
    if (reg == MT_WFSYS_SW_RST_B) { g_wfsys |= bits; g_events.push_back("wfsys_deassert"); }
}
static int mwx_poll(mwx_softc *, uint32_t reg, uint32_t, uint32_t, int) {
    if (reg == MT_WFSYS_SW_RST_B) return g_wfsys_poll_rv;
    return 0;
}
static int mwx_mcu_fw_pmctrl(mwx_softc *) { g_events.push_back("fw_pmctrl"); return g_fw_pmctrl_rv; }
static int mwx_mcu_drv_pmctrl(mwx_softc *) { g_events.push_back("drv_pmctrl"); return g_drv_pmctrl_rv; }
static int mwx_dma_disable(mwx_softc *, int force) {
    assert(force == 1);
    g_events.push_back("dma_disable_force");
    return 0;
}
static void mwx_stop(ifnet *) { g_events.push_back("mwx_stop"); }
static void mwx_amsdu_purge(mwx_softc *) { g_events.push_back("amsdu_purge"); }
static void timeout_del(void **) {}
static void task_del(void *, int *) {}
static void taskq_quiesce(void *q) { g_events.push_back(q == systq ? "quiesce_systq" : "quiesce_nswq"); }
static int mwx_mcu_send_msg(mwx_softc *, uint32_t, void *, size_t, int *seq) { *seq = 3; return 0; }
static int mwx_mcu_wait_resp_int(mwx_softc *, uint32_t, int, uint32_t *val, bool resetOnTimeout = true) {
    g_last_reset_on_timeout = resetOnTimeout;
    if (g_patch_sem_wait_rv != 0) return g_patch_sem_wait_rv;
    if (val) *val = g_patch_sem_val;
    return 0;
}

class MtkMwx {
public:
    mwx_softc *com = nullptr;
    bool taskQueueOwned = true;
    void systemShutdown(bool isRestart);
};
"""

post = r"""
static int idx_of(const std::vector<std::string> &v, const std::string &s) {
    for (size_t i = 0; i < v.size(); ++i)
        if (v[i] == s) return (int)i;
    return -1;
}

int main() {
    // 1. mwx_pci_flr: BusMaster disabled & TransactionsPending drained before FLR, CRS polled, MSI restored
    {
        mwx_softc sc{};
        IOPCIDevice dev{};
        dev.pre_flr_pending_polls = 2;
        dev.post_flr_crs_polls = 3;
        dev.restore_wipes_msi = true;
        int rv = mwx_pci_flr(&sc, &dev);
        assert(rv == 0);
        assert(dev.saved && dev.restored);
        assert(dev.bus_master && dev.mem_en);
        assert(idx_of(dev.ops, "bme_off") < idx_of(dev.ops, "flr_trigger"));
        assert(idx_of(dev.ops, "flr_trigger") < idx_of(dev.ops, "restore"));
        assert((dev.msi_ctrl & 0x0001U) == 0x0001U && dev.msi_addr_lo == 0xfee00000U);
        assert(idx_of(dev.ops, "msi_ctrl_restore") > idx_of(dev.ops, "restore"));
    }

    // 2. mwx_pci_flr: dead device (vendor stays 0xffff) returns EIO without calling restoreDeviceState
    {
        mwx_softc sc{};
        IOPCIDevice dev{};
        dev.flr_dead = true;
        int rv = mwx_pci_flr(&sc, &dev);
        assert(rv == EIO);
        assert(!dev.restored);
    }

    // 3. mwx_ensure_drv_own on clean ROM attach (lpctl=0, FW_N9_RDY=0): no fw_pmctrl bounce!
    {
        mwx_softc sc{};
        g_events.clear();
        g_lpctl = 0;
        g_misc = 0;
        assert(mwx_ensure_drv_own(&sc, "attach") == 0);
        assert(idx_of(g_events, "fw_pmctrl") == -1);
    }

    // 4. mwx_ensure_drv_own on warm reboot with resident firmware (lpctl=0, FW_N9_RDY=3): cycles pmctrl
    {
        mwx_softc sc{};
        g_events.clear();
        g_lpctl = 0;
        g_misc = MT_TOP_MISC2_FW_N9_RDY;
        assert(mwx_ensure_drv_own(&sc, "attach") == 0);
        assert(idx_of(g_events, "fw_pmctrl") >= 0);
        assert(idx_of(g_events, "drv_pmctrl") > idx_of(g_events, "fw_pmctrl"));
    }

    // 5. mwx_ensure_drv_own on dead MMIO (0xffffffff): skips directly to PCIe FLR
    {
        mwx_softc sc{};
        IOPCIDevice dev{};
        sc.sc_tag = &dev;
        g_events.clear();
        g_lpctl = UINT32_MAX;
        g_drv_pmctrl_rv = 0;
        assert(mwx_ensure_drv_own(&sc, "attach") == 0);
        assert(idx_of(dev.ops, "flr_trigger") >= 0);
        assert(idx_of(g_events, "wfsys_assert") == -1);
    }

    // 6. mwx_mcu_patch_sem_ctrl uses resetOnTimeout=false and returns -1 on PATCH_IS_DL, ETIMEDOUT on timeout
    {
        mwx_softc sc{};
        g_patch_sem_wait_rv = 0;
        g_patch_sem_val = 1; // PATCH_IS_DL
        assert(mwx_mcu_patch_sem_ctrl(&sc, 1) == -1);
        assert(!g_last_reset_on_timeout);

        g_patch_sem_wait_rv = ETIMEDOUT;
        assert(mwx_mcu_patch_sem_ctrl(&sc, 1) == ETIMEDOUT);
        assert(!g_last_reset_on_timeout);
    }

    // 7. MtkMwx::systemShutdown: quiesces tasks outside workloop, disables DMA, resets WFSYS, NEVER calls fw_pmctrl
    {
        mwx_softc sc{};
        IOPCIDevice dev{};
        IOWorkLoop wl{};
        pci_intr_handle_impl ih{};
        ih.workloop = &wl;
        sc.sc_tag = &dev;
        sc.sc_ih = &ih;
        sc.sc_fw_loaded = 1;
        g_lpctl = 0;
        g_wfsys_poll_rv = 0;
        g_events.clear();

        MtkMwx hal{};
        hal.com = &sc;
        hal.systemShutdown(true);

        assert(sc.sc_shutting_down && sc.sc_detaching);
        assert(sc.sc_suspended == 1 && sc.sc_sys_suspended == 1 && sc.sc_fw_loaded == 0);
        assert(wl.ran_gated);
        assert(idx_of(g_events, "quiesce_nswq") >= 0);
        assert(idx_of(g_events, "quiesce_nswq") < idx_of(g_events, "dma_disable_force"));
        assert(idx_of(g_events, "mask_host_int") < idx_of(g_events, "dma_disable_force"));
        assert(idx_of(g_events, "dma_disable_force") < idx_of(g_events, "wfsys_assert"));
        assert(idx_of(g_events, "wfsys_deassert") < idx_of(g_events, "clr_int_sta"));
        assert(idx_of(g_events, "fw_pmctrl") == -1);

        // Idempotent on second call
        g_events.clear();
        hal.systemShutdown(true);
        assert(g_events.empty());
    }

    // 8. MtkMwx::systemShutdown falls back to PCIe FLR on restart if WFSYS reset times out
    {
        mwx_softc sc{};
        IOPCIDevice dev{};
        sc.sc_tag = &dev;
        g_lpctl = 0;
        g_wfsys_poll_rv = ETIMEDOUT;
        g_events.clear();
        MtkMwx hal{};
        hal.com = &sc;
        hal.systemShutdown(true);
        assert(idx_of(dev.ops, "flr_trigger") >= 0);
        g_wfsys_poll_rv = 0;
    }

    puts("PASS: MT7922 warm-reboot shutdown, spec-compliant PCIe FLR, DRV_OWN, and PATCH_SEM invariants.");
    return 0;
}
"""

with tempfile.TemporaryDirectory(prefix="mtk-warm-reboot-") as td:
    cpp = Path(td) / "warm_reboot.cpp"
    exe = Path(td) / "warm_reboot"
    cpp.write_text(
        harness + "\n" +
        fn_d0 + "\n" +
        fn_flr + "\n" +
        fn_wfsys + "\n" +
        fn_drv_own + "\n" +
        fn_patch_sem + "\n" +
        fn_shutdown_hw + "\n" +
        fn_sys_shutdown + "\n" +
        post
    )
    subprocess.run(
        ["clang++", "-std=c++14", "-fsanitize=address,undefined", "-g", str(cpp), "-o", str(exe)],
        check=True,
    )
    r = subprocess.run([str(exe)], capture_output=True, text=True, check=True)
    print(r.stdout, end="")
