/*
 * QcomUsb.c - Qualcomm SM8550 USB-C Companion (DWC3 + eUSB2/QMP USB3 PHY + Parade PS5169 @0x28).
 *
 * Strictly matches sm8550-xiaomi-sheng.dts & mainline Linux:
 *   - DWC3 @ 0x0A600000 / QSCRATCH @ 0x0A6F8800 (cooperates cleanly with Windows urssynopsys.sys + usbxhci.sys)
 *   - SNPS eUSB2 HS PHY @ 0x088E3000 + QMP USB3-DP Combo PHY @ 0x088E8000 (cold-boot fallback + orientation switch)
 *   - Parade PS5169 USB 3.2 Gen 2 retimer/mux @ 0x28 on i2c0 (QUP1 SE0 @ 0x00A80000)
 *   - GPIO 7 (PS5169 enable, active-high), GPIO 11 (USB-C CC orientation)
 *   - Background orientation monitor thread (event-driven bursts, 0 Hz in standby, clean STOP/REMOVE teardown)
 *   - Proper WDM IRP_MJ_POWER (PoStartNextPowerIrp + PoCallDriver) for Modern Standby S0ix
 *   - Write-through telemetry to C:\Users\Public\winsheng_usb.log
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"
#include "sm8550_geni.h"
#include "winsheng_klog.h"
#include "QcomUsbRecoveryPolicy.h"

__declspec(dllimport) NTSTATUS NTAPI KeWaitForMultipleObjects(
    ULONG Count, PVOID Object[], ULONG WaitType, ULONG WaitReason,
    char WaitMode, BOOLEAN Alertable, PLARGE_INTEGER Timeout, PVOID WaitBlockArray);

/* GUID_LOW_POWER_EPOCH = {81cd32e0-7833-44f3-8737-7081f38d1f70} */
static const uint8_t kUsbGuidLowPowerEpoch[16] = {
    0xE0, 0x32, 0xCD, 0x81, 0x33, 0x78, 0xF3, 0x44,
    0x87, 0x37, 0x70, 0x81, 0xF3, 0x8D, 0x1F, 0x70
};

/* GUID_CONSOLE_DISPLAY_STATE = {6fe69556-704a-47a0-8f24-c28d936fda47} */
static const uint8_t kUsbGuidConsoleDisplayState[16] = {
    0x56, 0x95, 0xE6, 0x6F, 0x4A, 0x70, 0xA0, 0x47,
    0x8F, 0x24, 0xC2, 0x8D, 0x93, 0x6F, 0xDA, 0x47
};

#define PA_TCSR_CLKREF          0x01FD5000ULL
#define PA_EUSB2_PHY            0x088E3000ULL
#define PA_QMP_USB3_PHY         0x088E8000ULL
#define PA_QSCRATCH_PAGE        0x0A6F8000ULL
#define PA_DISP_CC              0x0AF00000ULL
#define SZ_DISP_CC              0x00010000U
#define DISP_CC_MDSS_CORE_GDSCR 0x00008004U
#define DISP_CC_MDSS_AHB_CBCR   0x00008020U
#define DISP_CC_DPTX0_LINK_CBCR 0x00008040U
#define DISP_CC_DPTX0_PIX0_CBCR 0x00008050U
#define DP_ALTMODE_MAGIC        0x5AU
#define DP_ALTMODE_REQ_RESYNC   0x5A525359U
#define PA_SPMI_CORE            0x0C400000ULL
#define PA_SPMI_CNFG            0x0C42D000ULL
#define PA_SPMI_OBSRVR          0x0C440000ULL
#define PA_SPMI_CHNLS           0x0C500000ULL

#define DWC3_GSNPSID            0xC120U
#define GCC_QUP1_S0_BIT         (1U << 22)
#define GCC_QUP1_S0_CBCR        0x18004U
#define USB_RPMH_TCS_INDEX      2U
#define USB_RPMH_TCS_STRIDE     672U

typedef struct _USB_QMP_REG {
    uint16_t off;
    uint8_t  val;
    uint8_t  lanes;
} USB_QMP_REG;

typedef struct {
    uint8_t sts, ctl, en, val;
    BOOLEAN valid;
} USB_RPTR;

typedef struct _USB_EXT {
    PDEVICE_OBJECT lower_dev;
    volatile void *gcc_va;
    volatile void *tlmm_va;
    volatile void *dwc3_va;
    volatile void *i2c0_va;
    volatile void *qmp_va;
    volatile void *dispcc_va;
    PCALLBACK_OBJECT dp_alt_cb_obj;
    PVOID          dp_alt_cb_reg;
    PCALLBACK_OBJECT usb_ev_cb_obj;
    PVOID          usb_ev_cb_reg;
    PCALLBACK_OBJECT batt_cb_obj;
    PVOID          batt_cb_reg;
    PVOID          disp_reg;
    PVOID          lpe_reg;
    volatile LONG  dp_altmode_active;
    volatile LONGLONG dp_exit_qpc;
    volatile ULONG pending_events;
    USB_HS_POLICY hs;
    volatile void *observer_page;
    volatile void *channel;
    ULONG observer_offset;
    volatile void *tcsr, *phy, *qs;
    USB_RPTR rptr, before_rptr, after_rptr;
    USB_PORTS ports, before, after;
    USB_HS_REASON reason;
    ULONG eusb2_rec;
    uint64_t followup_ms;
    BOOLEAN pulse_done, ports_valid;
    KEVENT thread_done;
    volatile LONG  display_off;
    volatile LONG  low_power_epoch;
    volatile LONG  dp_defer_pending;
    volatile ULONG last_batt_usb_online;
    volatile ULONG wake_events;
    LONGLONG       qpc_freq;
    ULONG          dp_defer_cnt;
    KEVENT         stop_event;
    KEVENT         orient_event;
    PVOID          thread_obj;
    volatile LONG  stop_flag;
    ULONG          snps_id;
    ULONG          usb_mstr_cbcr;
    ULONG          pipe_cbcr;
    ULONG          ori_flips;
    UCHAR          orient;
    UCHAR          ps5169_cfg;
    UCHAR          ps5169_mode;
    BOOLEAN        ps5169_ok;
    BOOLEAN        ps_deferred;
    BOOLEAN        fallback_ran;
    BOOLEAN        started;
} USB_EXT;

static WINSHENG_KLOG g_UsbLog;
static const WCHAR   g_UsbLogPath[] = L"\\??\\C:\\Users\\Public\\winsheng_usb.log";

static const USB_QMP_REG g_usb_serdes[] = {
    {0x000U,0xC0U,3},{0x004U,0x01U,3},{0x010U,0x02U,3},{0x014U,0x16U,3},
    {0x018U,0x36U,3},{0x01CU,0x04U,3},{0x020U,0x16U,3},{0x024U,0x41U,3},
    {0x028U,0x41U,3},{0x02CU,0x00U,3},{0x030U,0x55U,3},{0x034U,0x75U,3},
    {0x038U,0x01U,3},{0x03CU,0x01U,3},{0x048U,0x25U,3},{0x04CU,0x02U,3},
    {0x050U,0x5CU,3},{0x054U,0x0FU,3},{0x058U,0x5CU,3},{0x05CU,0x0FU,3},
    {0x060U,0xC0U,3},{0x064U,0x01U,3},{0x070U,0x02U,3},{0x074U,0x16U,3},
    {0x078U,0x36U,3},{0x080U,0x08U,3},{0x084U,0x1AU,3},{0x088U,0x41U,3},
    {0x08CU,0x00U,3},{0x090U,0x55U,3},{0x094U,0x75U,3},{0x098U,0x01U,3},
    {0x0A8U,0x25U,3},{0x0ACU,0x02U,3},{0x0BCU,0x0AU,3},{0x0C0U,0x01U,3},
    {0x0CCU,0x62U,3},{0x0D0U,0x02U,3},{0x0E8U,0x0CU,3},{0x110U,0x1AU,3},
    {0x124U,0x14U,3},{0x140U,0x04U,3},{0x170U,0x20U,3},{0x174U,0x16U,3},
    {0x1A4U,0xB6U,3},{0x1A8U,0x4BU,3},{0x1ACU,0x37U,3},{0x1B4U,0x0CU,3},
};
static const USB_QMP_REG g_usb_tx[] = {
    {0x034U,0x00U,3},{0x038U,0x00U,3},{0x03CU,0x1FU,3},{0x040U,0x09U,3},
    {0x084U,0xF5U,3},{0x08CU,0x3FU,3},{0x090U,0x3FU,3},{0x094U,0x5FU,3},
    {0x0A4U,0x12U,3},{0x0E4U,0x21U,1},{0x0E4U,0x05U,2},
};
static const USB_QMP_REG g_usb_rx[] = {
    {0x008U,0x0AU,3},{0x014U,0x06U,3},{0x030U,0x2FU,3},{0x034U,0x7FU,3},
    {0x03CU,0xFFU,3},{0x040U,0x0FU,3},{0x044U,0x99U,3},{0x04CU,0x08U,3},
    {0x050U,0x08U,3},{0x054U,0x00U,3},{0x058U,0x0AU,3},{0x060U,0xA0U,3},
    {0x0D4U,0x54U,3},{0x0D8U,0x0FU,3},{0x0DCU,0x13U,3},{0x0ECU,0x0FU,3},
    {0x0F0U,0x4AU,3},{0x0F4U,0x0AU,3},{0x0F8U,0x07U,3},{0x0FCU,0x00U,3},
    {0x110U,0x47U,3},{0x11CU,0x04U,3},{0x124U,0x0EU,3},{0x170U,0xDCU,3},
    {0x174U,0x5CU,3},{0x178U,0x9CU,3},{0x17CU,0x1DU,3},{0x180U,0x09U,3},
    {0x1A0U,0x04U,3},{0x1A4U,0x38U,3},{0x1A8U,0x0CU,3},{0x1B0U,0x10U,3},
    {0x1E4U,0x14U,3},{0x1F8U,0x08U,3},
    {0x15CU,0x3FU,1},{0x160U,0xBFU,1},{0x164U,0xFFU,1},{0x168U,0xDFU,1},{0x16CU,0xEDU,1},
    {0x15CU,0xBFU,2},{0x160U,0xBFU,2},{0x164U,0xBFU,2},{0x168U,0xDFU,2},{0x16CU,0xFDU,2},
};
static const USB_QMP_REG g_usb_pcs[] = {
    {0x0C4U,0xC4U,3},{0x0C8U,0x89U,3},{0x0CCU,0x20U,3},{0x0D8U,0x13U,3},
    {0x0DCU,0x21U,3},{0x188U,0x99U,3},{0x190U,0xE7U,3},{0x194U,0x03U,3},
    {0x1B0U,0x0AU,3},{0x1C0U,0x88U,3},{0x1C4U,0x13U,3},{0x1D0U,0x0CU,3},
    {0x1DCU,0x4BU,3},{0x1ECU,0x10U,3},
};
static const USB_QMP_REG g_usb_pcs_usb[] = {
    {0x018U,0xF8U,3},{0x03CU,0x07U,3},{0x040U,0x40U,3},{0x044U,0x00U,3},{0x000U,0x68U,3},
};

static void usb_delay_us(uint32_t us) {
    LARGE_INTEGER li;
    li.QuadPart = -10LL * (LONGLONG)us;
    KeDelayExecutionThread(KernelMode, FALSE, &li);
}

static void usb_delay_ms(uint32_t ms) { usb_delay_us(ms * 1000U); }

static BOOLEAN usb_active(USB_EXT *ext) {
    return !__atomic_load_n(&ext->stop_flag, __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&ext->display_off, __ATOMIC_ACQUIRE) &&
           !__atomic_load_n(&ext->low_power_epoch, __ATOMIC_ACQUIRE);
}

static uint64_t usb_now_ms(USB_EXT *ext) {
    uint64_t ticks = (uint64_t)KeQueryPerformanceCounter(NULL).QuadPart;
    uint64_t freq = (uint64_t)ext->qpc_freq;
    return (ticks / freq) * 1000ULL + (ticks % freq) * 1000ULL / freq;
}

static void usb_kick_burst(USB_EXT *ext, ULONG events) {
    if (!ext || __atomic_load_n(&ext->stop_flag, __ATOMIC_ACQUIRE)) return;
    __atomic_fetch_or(&ext->pending_events, events, __ATOMIC_RELEASE);
    __atomic_fetch_add(&ext->wake_events, 1U, __ATOMIC_RELAXED);
    KeSetEvent(&ext->orient_event, 0, FALSE);
}

static VOID NTAPI UsbDpAltModeCallback(PVOID Context, PVOID Arg1, PVOID Arg2) {
    USB_EXT *ext = (USB_EXT *)Context;
    ULONG packed = (ULONG)(ULONG_PTR)Arg1;
    (void)Arg2;
    if (!ext || ((packed >> 24) & 0xFFU) != DP_ALTMODE_MAGIC) return;
    ULONG mux = (packed >> 6) & 0x0FU;
    ULONG pin = (packed >> 10) & 0x3FU;
    LONG active = (mux >= 2U && pin != 0U) ? 1L : 0L;
    /* Publish the teardown guard before clearing active, so the worker
     * cannot observe an unguarded interval at unplug. */
    if (!active && __atomic_load_n(&ext->dp_altmode_active, __ATOMIC_ACQUIRE)) {
        LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
        __atomic_store_n(&ext->dp_exit_qpc, now.QuadPart, __ATOMIC_RELEASE);
    }
    LONG prev = __atomic_exchange_n(&ext->dp_altmode_active, active, __ATOMIC_ACQ_REL);
    if (prev != active) {
        usb_kick_burst(ext, USB_DP_CHANGE);
    }
}

static VOID NTAPI UsbEventCallback(PVOID Context, PVOID Arg1, PVOID Arg2) {
    USB_EXT *ext = (USB_EXT *)Context;
    (void)Arg1; (void)Arg2;
    if (!ext) return;
    usb_kick_burst(ext, USB_HS_ATTACH);
}

static VOID NTAPI UsbBattmgrCallback(PVOID Context, PVOID Arg1, PVOID Arg2) {
    USB_EXT *ext = (USB_EXT *)Context;
    const uint32_t *snap = (const uint32_t *)Arg1;
    (void)Arg2;
    if (!ext || !snap) return;
    /* WINSHENG_BATTMGR_SNAPSHOT: Magic=0x53424D31 at dword 0, UsbOnline at byte offset 80 (dword 20).
     * Wake only on UsbOnline transition so periodic 5s telemetry never wakes UsbOrientThread! */
    if (snap[0] == 0x53424D31U) {
        ULONG usb_on = snap[20] ? 1U : 0U;
        ULONG prev = __atomic_exchange_n(&ext->last_batt_usb_online, usb_on, __ATOMIC_ACQ_REL);
        if (prev != 0xFFFFFFFFU && prev != usb_on) {
            usb_kick_burst(ext, USB_HS_ATTACH);
        }
    }
}

static NTSTATUS NTAPI UsbDisplayStateCb(const void *SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context) {
    USB_EXT *ext = (USB_EXT *)Context;
    (void)SettingGuid;
    if (!ext || !Value || ValueLength < sizeof(ULONG)) return STATUS_SUCCESS;
    ULONG st = *(const ULONG *)Value;
    LONG off = (st == 0U) ? 1L : 0L;
    LONG prev = __atomic_exchange_n(&ext->display_off, off, __ATOMIC_ACQ_REL);
    if (prev != off) {
        if (off) KeSetEvent(&ext->orient_event, 0, FALSE);
        else usb_kick_burst(ext, USB_HS_WAKE);
    }
    return STATUS_SUCCESS;
}

static NTSTATUS NTAPI UsbLowPowerEpochCb(const void *SettingGuid, PVOID Value, ULONG ValueLength, PVOID Context) {
    USB_EXT *ext = (USB_EXT *)Context;
    (void)SettingGuid;
    if (!ext || !Value || ValueLength < sizeof(ULONG)) return STATUS_SUCCESS;
    ULONG st = *(const ULONG *)Value;
    LONG lpe = (st != 0U) ? 1L : 0L;
    LONG prev = __atomic_exchange_n(&ext->low_power_epoch, lpe, __ATOMIC_ACQ_REL);
    if (prev != lpe) {
        if (lpe) KeSetEvent(&ext->orient_event, 0, FALSE);
        else usb_kick_burst(ext, USB_HS_WAKE);
    }
    return STATUS_SUCCESS;
}

/*
 * Strict SM8550 QMP USB3-DP Combo PHY & PS5169 coexistence gate:
 * NEVER assert GCC_USB3_DP_PHY_PRIM_BCR (0x50000), touch QMP COMBO PHY (0x088E8000),
 * or race QUP1 SE0 I2C (PS5169 @0x28) while DisplayPort Alt-Mode is active or tearing down!
 * Asserting GCC 0x50000 while DISP_CC DPTX0 LINK/PIXEL0 clocks are parented to DP0 PHY PLL
 * deadlocks the SM8550 MDSS/NoC fabric and triggers an immediate hardware SoC reset.
 */
static BOOLEAN usb_is_dp_phy_busy(USB_EXT *ext) {
    if (!ext || !ext->gcc_va || !ext->dispcc_va || !ext->qmp_va || !ext->dp_alt_cb_reg) return TRUE;
    if (__atomic_load_n(&ext->dp_altmode_active, __ATOMIC_ACQUIRE) != 0L) {
        return TRUE;
    }
    LONGLONG exit_qpc = __atomic_load_n(&ext->dp_exit_qpc, __ATOMIC_ACQUIRE);
    if (exit_qpc > 0 && ext->qpc_freq > 0) {
        LARGE_INTEGER now = KeQueryPerformanceCounter(NULL);
        LONGLONG grace_ticks = (ext->qpc_freq * 250LL) / 1000LL; /* 250 ms post-unplug teardown guard */
        if (now.QuadPart >= exit_qpc && (now.QuadPart - exit_qpc) < grace_ticks) {
            return TRUE;
        }
    }
    /* Hardware ownership check: QPHY_V3_DP_COM_PHY_MODE_CTRL bit 1 (QMP_DP_COM_DP_MODE) */
    if (ext->gcc_va && ext->qmp_va) {
        ULONG gdscr = mmio_read32(ext->gcc_va, 0x50018U);
        ULONG comAux = mmio_read32(ext->gcc_va, 0x39064U);
        if ((gdscr & (1U << 31)) != 0U && (comAux & (1U << 31)) == 0U) {
            ULONG phyMode = mmio_read32(ext->qmp_va, 0x0000U);
            if ((phyMode & 0x02U) != 0U) {
                return TRUE;
            }
        }
    }
    /* Clock-tree check: DISP_CC DPTX0 LINK or PIXEL0 branch still live (CLK_OFF == 0) */
    if (ext->dispcc_va) {
        ULONG gdscr = mmio_read32(ext->dispcc_va, DISP_CC_MDSS_CORE_GDSCR);
        ULONG ahb   = mmio_read32(ext->dispcc_va, DISP_CC_MDSS_AHB_CBCR);
        if ((gdscr & 0x80000007U) == 0x80000000U && (ahb & 0x80000001U) == 0x00000001U) {
            ULONG linkCbcr = mmio_read32(ext->dispcc_va, DISP_CC_DPTX0_LINK_CBCR);
            ULONG pix0Cbcr = mmio_read32(ext->dispcc_va, DISP_CC_DPTX0_PIX0_CBCR);
            if ((linkCbcr & 0x80000001U) == 0x00000001U ||
                (pix0Cbcr & 0x80000001U) == 0x00000001U) {
                return TRUE;
            }
        }
    }
    return FALSE;
}

static void usb_rmw32(volatile void *base, uint32_t off, uint32_t mask, uint32_t val) {
    uint32_t r = (mmio_read32(base, off) & ~mask) | (val & mask);
    mmio_write32(base, off, r);
    (void)mmio_read32(base, off);
}

static uint16_t usb_le16(const uint8_t *p) { return (uint16_t)(p[0] | ((uint16_t)p[1] << 8)); }
static uint32_t usb_le32(const uint8_t *p) { return (uint32_t)usb_le16(p) | ((uint32_t)usb_le16(p + 2) << 16); }

static uint32_t usb_cmd_db_find(const uint8_t *db, size_t bytes, const char *name) {
    if (bytes < 144 || usb_le32(db + 4) != 0x0c0330dbU) return 0;
    uint8_t id[8] = {0};
    for (int i = 0; i < 8 && name[i]; i++) id[i] = (uint8_t)name[i];
    for (int s = 0; s < 8; s++) {
        const uint8_t *sl = db + 8 + 16 * s;
        if (!usb_le16(sl)) break;
        size_t heads = 144U + usb_le16(sl + 2);
        size_t count = usb_le16(sl + 6);
        if (heads + count * 24 > bytes) return 0;
        for (size_t e = 0; e < count; e++) {
            const uint8_t *en = db + heads + 24 * e;
            int eq = 1;
            for (int k = 0; k < 8; k++) if (en[k] != id[k]) { eq = 0; break; }
            if (eq) return usb_le32(en + 16);
        }
    }
    return 0;
}

static void usb_rpmh_send_tcs2(volatile void *rsc, uint32_t drv_major, uint32_t addr, uint32_t val) {
    uint32_t tcs_base = 0x0D00U + USB_RPMH_TCS_INDEX * USB_RPMH_TCS_STRIDE;
    uint32_t irq_bit  = (1U << USB_RPMH_TCS_INDEX);
    uint32_t wait     = tcs_base + ((drv_major >= 3U) ? 0x20U : 0x10U);
    uint32_t ctrl     = tcs_base + ((drv_major >= 3U) ? 0x24U : 0x14U);
    uint32_t cmden    = tcs_base + ((drv_major >= 3U) ? 0x2CU : 0x1CU);
    uint32_t msgid    = tcs_base + ((drv_major >= 3U) ? 0x34U : 0x30U);
    uint32_t caddr    = tcs_base + ((drv_major >= 3U) ? 0x38U : 0x34U);
    uint32_t cdata    = tcs_base + ((drv_major >= 3U) ? 0x3CU : 0x38U);

    mmio_write32(rsc, ctrl, 0U);
    mmio_write32(rsc, 0x0D08U, irq_bit);
    mmio_write32(rsc, msgid, 8U | (1U << 8) | (1U << 16));
    mmio_write32(rsc, caddr, addr);
    mmio_write32(rsc, cdata, val);
    mmio_write32(rsc, wait, 1U);
    mmio_write32(rsc, cmden, 1U);
    mmio_write32(rsc, ctrl, 1U << 16);
    mmio_write32(rsc, ctrl, (1U << 16) | (1U << 24));
    usb_delay_ms(2);
    mmio_write32(rsc, 0x0D08U, irq_bit);
    mmio_write32(rsc, ctrl, 0U);
    mmio_write32(rsc, cmden, 0U);
}

static void usb_vote_rails_fallback(void) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)SM8550_PA_CMD_DB;
    volatile void *cdb = MmMapIoSpace(pa, 0x20000U, MmNonCached);
    pa.QuadPart = (LONGLONG)SM8550_PA_APPS_RSC;
    volatile void *rsc = MmMapIoSpace(pa, 0x3000U, MmNonCached);
    if (cdb && rsc) {
        static uint8_t copy[0x20000U];
        for (uint32_t o = 0; o < sizeof(copy); o += 4U) {
            uint32_t w = mmio_read32(cdb, o);
            copy[o+0] = (uint8_t)(w & 0xFFU);
            copy[o+1] = (uint8_t)((w >> 8) & 0xFFU);
            copy[o+2] = (uint8_t)((w >> 16) & 0xFFU);
            copy[o+3] = (uint8_t)((w >> 24) & 0xFFU);
        }
        uint32_t drv_major = (mmio_read32(rsc, 0U) >> 16) & 0xFFU;
        mmio_write32(rsc, 0x0D00U, mmio_read32(rsc, 0x0D00U) | (1U << USB_RPMH_TCS_INDEX));
        static const struct { const char *name; uint32_t mv; } rails[5] = {
            { "ldoe1", 880U }, { "ldoe3", 1200U }, { "ldof3", 912U },
            { "ldob15", 1800U }, { "ldob5", 3104U }
        };
        for (uint32_t i = 0; i < 5U; i++) {
            uint32_t a = usb_cmd_db_find(copy, sizeof(copy), rails[i].name);
            if (a) {
                usb_rpmh_send_tcs2(rsc, drv_major, a + 8U, 7U);
                usb_rpmh_send_tcs2(rsc, drv_major, a,      rails[i].mv);
                usb_rpmh_send_tcs2(rsc, drv_major, a + 4U, 1U);
            }
        }
        usb_delay_ms(5);
    }
    if (rsc) MmUnmapIoSpace((PVOID)rsc, 0x3000U);
    if (cdb) MmUnmapIoSpace((PVOID)cdb, 0x20000U);
}

static BOOLEAN usb_qmp_program(USB_EXT *ext, BOOLEAN reverse, BOOLEAN glitchless_mux) {
    volatile void *gcc = ext->gcc_va, *qmp = ext->qmp_va;
    if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) return FALSE;

    if (glitchless_mux) {
        /* Keep DWC3 PIPE clock alive on BI_TCXO during live orientation flip */
        usb_rmw32(gcc, 0x3906CU, 3U, 2U);
        usb_delay_us(50);
    }

    if ((mmio_read32(gcc, 0x50018U) & (1U << 31)) == 0U) {
        usb_rmw32(gcc, 0x50018U, 1U, 0U);
        for (int t = 0; t < 500; t++) {
            if (!usb_active(ext) || __atomic_load_n(&ext->dp_altmode_active, __ATOMIC_ACQUIRE)) return FALSE;
            if (mmio_read32(gcc, 0x50018U) & (1U << 31)) break;
            usb_delay_us(20);
        }
    }
    if (!usb_active(ext) || usb_is_dp_phy_busy(ext) ||
        !(mmio_read32(gcc, 0x50018U) & (1U << 31))) return FALSE;
    mmio_write32(gcc, 0x50000U, 1U);
    mmio_write32(gcc, 0x50008U, 1U);
    usb_delay_us(150);
    mmio_write32(gcc, 0x50008U, 0U);
    mmio_write32(gcc, 0x50004U, 0U);
    mmio_write32(gcc, 0x50000U, 0U);
    usb_delay_us(150);

    if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) return FALSE;
    usb_rmw32(gcc, 0x39060U, 1U, 1U);
    usb_rmw32(gcc, 0x39064U, 1U, 1U);
    if (!glitchless_mux) {
        usb_rmw32(gcc, 0x3906CU, 3U, 0U);
    }
    usb_rmw32(gcc, 0x39068U, 1U, 1U);

    usb_rmw32(qmp, 0x0008U, 1U, 1U);
    usb_rmw32(qmp, 0x001CU, 0x0FU, 0x0FU);
    mmio_write32(qmp, 0x0010U, 0x02U | (reverse ? 0x01U : 0U));
    mmio_write32(qmp, 0x0000U, 0x01U);
    usb_rmw32(qmp, 0x001CU, 0x0CU, 0x00U);
    usb_rmw32(qmp, 0x000CU, 0x03U, 0x00U);
    usb_rmw32(qmp, 0x0004U, 0x01U, 0x00U);
    usb_rmw32(qmp, 0x1C40U, 0x01U, 0x01U);

    for (size_t i = 0; i < sizeof(g_usb_serdes)/sizeof(g_usb_serdes[0]); i++)
        mmio_write32(qmp, 0x1000U + g_usb_serdes[i].off, g_usb_serdes[i].val);
    for (size_t i = 0; i < sizeof(g_usb_tx)/sizeof(g_usb_tx[0]); i++) {
        if (g_usb_tx[i].lanes & 1U) mmio_write32(qmp, 0x1200U + g_usb_tx[i].off, g_usb_tx[i].val);
        if (g_usb_tx[i].lanes & 2U) mmio_write32(qmp, 0x1600U + g_usb_tx[i].off, g_usb_tx[i].val);
    }
    for (size_t i = 0; i < sizeof(g_usb_rx)/sizeof(g_usb_rx[0]); i++) {
        if (g_usb_rx[i].lanes & 1U) mmio_write32(qmp, 0x1400U + g_usb_rx[i].off, g_usb_rx[i].val);
        if (g_usb_rx[i].lanes & 2U) mmio_write32(qmp, 0x1800U + g_usb_rx[i].off, g_usb_rx[i].val);
    }
    for (size_t i = 0; i < sizeof(g_usb_pcs)/sizeof(g_usb_pcs[0]); i++)
        mmio_write32(qmp, 0x1C00U + g_usb_pcs[i].off, g_usb_pcs[i].val);
    for (size_t i = 0; i < sizeof(g_usb_pcs_usb)/sizeof(g_usb_pcs_usb[0]); i++)
        mmio_write32(qmp, 0x1F00U + g_usb_pcs_usb[i].off, g_usb_pcs_usb[i].val);

    usb_rmw32(qmp, 0x1C00U, 0x01U, 0x00U);
    usb_rmw32(qmp, 0x1C44U, 0x03U, 0x03U);

    BOOLEAN ok = FALSE;
    for (int t = 0; t < 100; t++) {
        if (!usb_active(ext) || __atomic_load_n(&ext->dp_altmode_active, __ATOMIC_ACQUIRE)) return FALSE;
        if ((mmio_read32(qmp, 0x1C14U) & (1U << 6)) == 0U) { ok = TRUE; break; }
        usb_delay_us(200);
    }
    if (glitchless_mux && ok) {
        usb_rmw32(gcc, 0x3906CU, 3U, 0U);
    }
    return ok;
}

/* Shared cold and live HS sequence. All mappings are acquired before reset. */
static void usb_eusb2_phy_program(USB_EXT *ext) {
    volatile void *phy = ext->phy;
    mmio_write32(ext->gcc_va, 0x12000U, 1U);
    usb_delay_us(150);
    mmio_write32(ext->gcc_va, 0x12000U, 0U);
    usb_delay_us(100);
    if (!usb_active(ext)) return;
    usb_rmw32(phy, 0x94U, (1U << 1), (1U << 1));
    usb_rmw32(phy, 0x50U, (1U << 1), (1U << 1));
    usb_rmw32(phy, 0x54U, (1U << 0) | (1U << 3), (1U << 0) | (1U << 3));
    usb_rmw32(phy, 0x130U, (1U << 2), (1U << 2));
    usb_rmw32(phy, 0x98U, (1U << 6), 0U);
    usb_rmw32(phy, 0xB8U, (1U << 0), (1U << 0));
    usb_rmw32(phy, 0x54U, (7U << 4), (4U << 4)); /* FSEL_38_4_MHZ_VAL = 0x4 */
    usb_rmw32(phy, 0x5CU, 0xFFU, 0xC8U);          /* DIV_7_0_38_4_MHZ_VAL = 0xC8 */
    usb_rmw32(phy, 0x60U, 0x0FU, 0x00U);          /* DIV_11_8_38_4_MHZ_VAL = 0x0 */
    usb_rmw32(phy, 0x60U, 0xF0U, 0x00U);          /* PLL_REF_DIV = 0x0 */
    usb_rmw32(phy, 0x58U, 0xFEU, 0x00U);
    usb_rmw32(phy, 0x68U, 0xFCU, (0x8U << 2));
    usb_rmw32(phy, 0x68U, 0x03U, 0x01U);
    usb_rmw32(phy, 0x6CU, 0x1FU, 0x10U);
    usb_rmw32(phy, 0x70U, 0x07U, 0x00U);
    usb_rmw32(phy, 0x6CU, 0xC0U, (0x1U << 6));
    usb_rmw32(phy, 0x64U, (1U << 4), (1U << 4));
    usb_rmw32(phy, 0x7CU, 0x07U, 0x00U);
    usb_rmw32(phy, 0x7CU, (3U << 5), (2U << 5));
    usb_rmw32(phy, 0x7CU, (3U << 3), (1U << 3));
    usb_rmw32(phy, 0x78U, (7U << 3), (3U << 3));
    usb_rmw32(phy, 0x78U, (3U << 6), 0x00U);
    usb_rmw32(phy, 0x64U, (1U << 3) | (1U << 2), (1U << 3) | (1U << 2));
    usb_rmw32(phy, 0x3CU, (1U << 0), (1U << 0));
    usb_rmw32(phy, 0x54U, (1U << 1), (1U << 1));
    usb_rmw32(phy, 0x54U, (1U << 2), 0U);
    usb_rmw32(phy, 0x50U, (1U << 1), 0U);
    usb_rmw32(phy, 0x64U, (1U << 3), 0U);
    usb_rmw32(phy, 0x94U, (1U << 1), 0U);
}

static void ps5169_full_configure(USB_EXT *ext, BOOLEAN reverse) {
    volatile void *i2c = ext->i2c0_va;
    static const uint8_t cfg_seq[][2] = {
        {0x9D,0x80}, {0xFF,10}, {0x9D,0x00}, {0x40,0x80},
        {0xA0,0x02}, {0x8D,0x01}, {0x90,0x01},
        {0x51,0x87}, {0x50,0x20}, {0x54,0x11}, {0x5D,0x66}, {0x52,0x50},
        {0x55,0x00}, {0x56,0x00}, {0x57,0x00}, {0x58,0x00}, {0x59,0x00},
        {0x5A,0x00}, {0x5B,0x00}, {0x5E,0x06}, {0x5F,0x00}, {0x60,0x00},
        {0x61,0x03}, {0x65,0x40}, {0x66,0x00}, {0x67,0x03}, {0x75,0x0C},
        {0x77,0x00}, {0x78,0x7C}
    };
    for (size_t i = 0; i < sizeof(cfg_seq)/sizeof(cfg_seq[0]); i++) {
        if (cfg_seq[i][0] == 0xFFU) { usb_delay_ms(cfg_seq[i][1]); continue; }
        if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) return;
        uint8_t buf[2] = { cfg_seq[i][0], cfg_seq[i][1] };
        (void)geni_i2c_write(i2c, SHENG_I2C_PS5169_ADDR, buf, 2U);
    }
    if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) return;
    uint8_t mode_cmd[2] = { 0x40U, reverse ? 0xD0U : 0xC0U };
    (void)geni_i2c_write(i2c, SHENG_I2C_PS5169_ADDR, mode_cmd, 2U);
}

static volatile void *usb_map_page(uint64_t addr) {
    PHYSICAL_ADDRESS pa;
    pa.QuadPart = (LONGLONG)addr;
    return MmMapIoSpace(pa, 0x1000U, MmNonCached);
}

static void usb_unmap_page(volatile void **page) {
    if (*page) MmUnmapIoSpace((PVOID)*page, 0x1000U);
    *page = NULL;
}

static void usb_map_repeater(USB_EXT *ext) {
    /* SPMI PMIC arbiter v7 bus 0, EE 0. The APID map occupies the third
     * core page. Only use the APPS-owned entry for PM8550B PPID 0x7fd. */
    volatile void *core = usb_map_page(PA_SPMI_CORE);
    volatile void *map = usb_map_page(PA_SPMI_CORE + 0x2000U);
    volatile void *owners = usb_map_page(PA_SPMI_CNFG);
    if (core && map && owners && (mmio_read32(core, 0) >> 28) == 7U) {
        uint32_t count = mmio_read32(core, 4U) & 0x7ffU;
        for (uint32_t i = 0; count <= 1024U && i < count; ++i) {
            if (((mmio_read32(map, 4U * i) >> 8) & 0xfffU) != 0x7fdU ||
                (mmio_read32(owners, 4U * i) & 7U) != 0U) continue;
            /* Linux pmic_arb_offset_v7: observer = EE*0x8000 + APID*0x20,
             * channel = APID*0x1000. RDATA0 ends inside this same page. */
            uint32_t offset = i * 0x20U;
            ext->observer_page = usb_map_page(PA_SPMI_OBSRVR + (offset & ~0xfffU));
            ext->observer_offset = offset & 0xfffU;
            ext->channel = usb_map_page(PA_SPMI_CHNLS + i * 0x1000U);
            break;
        }
    }
    usb_unmap_page(&owners);
    usb_unmap_page(&map);
    usb_unmap_page(&core);
}

static BOOLEAN usb_spmi_done(volatile void *base, uint32_t offset) {
    for (unsigned i = 0; i < 1000U; ++i) {
        uint32_t st = mmio_read32(base, offset + 0x08U);
        if (st & 1U) return (st & 0x0eU) == 0U;
        KeStallExecutionProcessor(2);
    }
    return FALSE;
}

static BOOLEAN usb_spmi_obs_rd8(USB_EXT *ext, uint8_t reg, uint8_t *value) {
    volatile void *obs = ext->observer_page;
    uint32_t off = ext->observer_offset;
    if (!obs || !usb_active(ext)) return FALSE;
    mmio_write32(obs, off, (1U << 27) | ((uint32_t)reg << 4)); /* EXT_READL, 1 byte */
    if (!usb_spmi_done(obs, off)) return FALSE;
    *value = (uint8_t)mmio_read32(obs, off + 0x18U);
    return TRUE;
}

static BOOLEAN usb_spmi_chn_wr8(volatile void *chn, uint8_t reg, uint8_t val) {
    mmio_write32(chn, 0x10U, val);
    mmio_write32(chn, 0U, (uint32_t)reg << 4); /* EXT_WRITEL */
    return usb_spmi_done(chn, 0U);
}

static void usb_read_repeater(USB_EXT *ext) {
    USB_RPTR r = {0};
    r.valid = usb_spmi_obs_rd8(ext, 0x08U, &r.sts) &&
              usb_spmi_obs_rd8(ext, 0x46U, &r.ctl) &&
              usb_spmi_obs_rd8(ext, 0xe8U, &r.en) &&
              usb_spmi_obs_rd8(ext, 0xedU, &r.val);
    ext->rptr = r;
}

static BOOLEAN usb_rptr_host(USB_RPTR r) {
    return r.valid && (r.sts & 0x80U) && r.ctl == 0x80U && r.en == 0x40U && r.val == 0x40U;
}

static BOOLEAN usb_init_eusb2_repeater_host(USB_EXT *ext, BOOLEAN cycle) {
    volatile void *chn = ext->channel;
    if (!chn || !ext->observer_page || !usb_active(ext)) return FALSE;
    if (cycle) {
        if (!usb_spmi_chn_wr8(chn, 0x46U, 0U)) return FALSE;
        KeStallExecutionProcessor(50);
    }
    /* Always release a disable even if STOP arrived during the delay. */
    if (!usb_spmi_chn_wr8(chn, 0x46U, 0x80U) || !usb_active(ext) ||
        !usb_spmi_chn_wr8(chn, 0x51U, 0x08U) || !usb_active(ext) ||
        !usb_spmi_chn_wr8(chn, 0x54U, 0x03U) || !usb_active(ext) ||
        !usb_spmi_chn_wr8(chn, 0x57U, 0x05U)) return FALSE;
    for (unsigned i = 0; i < 20U; ++i) {
        uint8_t sts;
        KeStallExecutionProcessor(50);
        if (!usb_spmi_obs_rd8(ext, 0x08U, &sts)) return FALSE;
        if (sts & 0x80U)
            return usb_active(ext) && usb_spmi_chn_wr8(chn, 0xe8U, 0x40U) &&
                   usb_active(ext) && usb_spmi_chn_wr8(chn, 0xedU, 0x40U);
    }
    return FALSE;
}

static BOOLEAN usb_dwc_ready(USB_EXT *ext) {
    if (!usb_active(ext) || !ext->gcc_va || !ext->dwc3_va) return FALSE;
    ext->usb_mstr_cbcr = mmio_read32(ext->gcc_va, SM8550_GCC_USB30_PRIM_MSTR_CBCR);
    if (ext->usb_mstr_cbcr & (1U << 31)) return FALSE;
    ULONG id = mmio_read32(ext->dwc3_va, DWC3_GSNPSID);
    __atomic_store_n(&ext->snps_id, id, __ATOMIC_RELEASE);
    return (id >> 16) == 0x3331U || (id >> 16) == 0x5533U || (id >> 16) == 0x3332U;
}

static BOOLEAN usb_sample_ports(USB_EXT *ext) {
    volatile void *dwc = ext->dwc3_va;
    ext->ports_valid = FALSE;
    if (!usb_dwc_ready(ext) ||
        !usb_xhci_layout_valid(mmio_read32(dwc, 0), mmio_read32(dwc, 4U))) return FALSE;
    /* Operational base = CAPLENGTH. Port registers start at OP+0x400. */
    USB_PORTS p;
    p.cmd = mmio_read32(dwc, 0x20U);
    p.sts = mmio_read32(dwc, 0x24U);
    p.p0 = mmio_read32(dwc, 0x420U);
    p.p1 = mmio_read32(dwc, 0x430U);
    ext->ports = p;
    ext->ports_valid = p.cmd != 0xffffffffU && p.sts != 0xffffffffU &&
                       p.p0 != 0xffffffffU && p.p1 != 0xffffffffU;
    return ext->ports_valid;
}

static BOOLEAN usb_host_mode(USB_EXT *ext) {
    uint32_t ctl = mmio_read32(ext->dwc3_va, 0xc110U);
    if (ctl & (1U << 11)) return FALSE;
    uint32_t role = (ctl >> 12) & 3U;
    return role == 1U || (role == 3U && (mmio_read32(ext->dwc3_va, 0xc118U) & 3U) == 1U);
}

/* Event replay only updates fields which actually lost their settings. */
static void usb_ensure_bits(volatile void *base, uint32_t off, uint32_t mask, uint32_t value) {
    uint32_t old = mmio_read32(base, off);
    if ((old & mask) == value || old == 0xffffffffU) return;
    mmio_write32(base, off, (old & ~mask) | value);
    (void)mmio_read32(base, off);
}

static BOOLEAN usb_apply_quirks(USB_EXT *ext) {
    if (!usb_dwc_ready(ext) || !usb_host_mode(ext) ||
        ((mmio_read32(ext->dwc3_va, 0xC200U) | mmio_read32(ext->dwc3_va, 0xC2C0U)) & (1U << 31))) return FALSE;
    if (ext->qs) usb_ensure_bits(ext->qs, 0x810U, (1U << 20) | (1U << 28), 0U);
    usb_ensure_bits(ext->dwc3_va, 0xC200U, (1U << 6) | (1U << 8), 0U);
    usb_ensure_bits(ext->dwc3_va, 0xC2C0U, (1U << 17) | (1U << 27), 0U);
    usb_ensure_bits(ext->dwc3_va, 0xC11CU, (3U << 16), (3U << 16));
    usb_ensure_bits(ext->dwc3_va, 0xD024U, (1U << 10), (1U << 10));
    return TRUE;
}

static BOOLEAN usb_hs_safe(USB_EXT *ext, USB_HS_REASON reason) {
    if (!usb_sample_ports(ext) || !usb_host_mode(ext) ||
        (mmio_read32(ext->dwc3_va, 0xc200U) & (1U << 31))) return FALSE;
    USB_PORTS p = ext->ports;
    if (reason != USB_HS_NO_PED && (p.p0 & USB_PORT_CCS)) return FALSE;
    if (reason == USB_HS_COLD && usb_hs_cold_port(p)) return TRUE;
    return usb_hs_port_safe(p);
}

/* No PIPE, QMP, PS5169, core reset, or PORTSC writes here. In particular,
 * leave PP and all RW1C changes to usbxhci.sys, including any resulting CSC. */
static void usb_recover_hs(USB_EXT *ext, USB_HS_REASON reason) {
    uint64_t now = usb_now_ms(ext);
    if (!usb_active(ext) || now < ext->hs.next_allowed ||
        ext->hs.attempts >= USB_HS_MAX_ATTEMPTS) return;
    /* Include failed preflight/readback in the budget, so even a dead
     * observer cannot turn into a transaction on each 20 ms poll. */
    usb_hs_charge(&ext->hs, now);
    if (!ext->phy || !ext->tcsr || !ext->qs || !ext->channel) return;
    usb_read_repeater(ext);
    if (!ext->rptr.valid || (reason == USB_HS_REPEATER && usb_rptr_host(ext->rptr)) ||
        !usb_hs_safe(ext, reason) ||
        (reason == USB_HS_NO_PED && !(ext->ports.p0 & USB_PORT_CCS))) return;

    if (!usb_active(ext)) return;
    ++ext->eusb2_rec;
    ext->reason = reason;
    ext->before = ext->ports;
    ext->before_rptr = ext->rptr;
    ext->pulse_done = FALSE;
    usb_rmw32(ext->tcsr, 0x118U, 1U, 1U);
    BOOLEAN cycle = reason != USB_HS_COLD || !usb_rptr_host(ext->rptr);
    BOOLEAN ok = usb_init_eusb2_repeater_host(ext, cycle);
    usb_read_repeater(ext);
    if (ok && usb_rptr_host(ext->rptr) && usb_hs_safe(ext, reason)) {
        usb_eusb2_phy_program(ext);
        usb_delay_ms(2);
        if (usb_hs_safe(ext, reason)) {
            usb_rmw32(ext->dwc3_va, 0xC200U, 1U << 31, 1U << 31);
            usb_delay_ms(20);
            /* Pair every assertion even if STOP arrives during the pulse. */
            usb_rmw32(ext->dwc3_va, 0xC200U, 1U << 31, 0U);
            usb_apply_quirks(ext);
            ext->pulse_done = TRUE;
        }
    }
    usb_read_repeater(ext);
    ext->after_rptr = ext->rptr;
    ext->followup_ms = usb_now_ms(ext) + USB_HS_GRACE_MS;
    if (ext->hs.burst_until <= ext->followup_ms)
        ext->hs.burst_until = ext->followup_ms + USB_HS_GRACE_MS;
    if (usb_sample_ports(ext)) ext->after = ext->ports;
    else ext->after = (USB_PORTS){0};
}

static void usb_cold_fallback_bringup(USB_EXT *ext, BOOLEAN reverse) {
    usb_vote_rails_fallback();
    if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) return;
    if (ext->tcsr) usb_rmw32(ext->tcsr, 0x108U, 1U, 1U);
    /* Never reset a connected HS link just because PIPE is stopped. */
    if (usb_hs_safe(ext, USB_HS_COLD)) usb_recover_hs(ext, USB_HS_COLD);
    if (!usb_qmp_program(ext, reverse, FALSE) || !usb_active(ext) || usb_is_dp_phy_busy(ext)) return;
    if (ext->qs) usb_rmw32(ext->qs, 0x808U, (1U << 0) | (1U << 3) | (1U << 8), 0U);
    if (usb_dwc_ready(ext) && usb_host_mode(ext)) {
        usb_rmw32(ext->dwc3_va, 0xC2C0U, 1U << 31, 1U << 31);
        usb_delay_ms(50);
        usb_rmw32(ext->dwc3_va, 0xC2C0U, 1U << 31, 0U);
        usb_apply_quirks(ext);
    }
    ext->fallback_ran = TRUE;
}

static void usb_setup_ps5169(USB_EXT *ext) {
    /* Configure i2c0 (QUP1 SE0: GPIO 28 SDA, GPIO 29 SCL, func=1 qup1_se0, pull-up) */
    if (ext->tlmm_va) {
        sm8550_gpio_cfg(ext->tlmm_va, 28U, 1U, 0U, TLMM_PULL_UP, FALSE);
        sm8550_gpio_cfg(ext->tlmm_va, 29U, 1U, 0U, TLMM_PULL_UP, FALSE);
        sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_PS5169_RESET, 0U, 0U, TLMM_PULL_NONE, TRUE);
        sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_PS5169_RESET, TRUE);
        usb_delay_ms(20);
    }

    if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) return;
    static const uint32_t qup1_s0_halts[5] = {
        SM8550_GCC_QUP1_M_AHB_CBCR, SM8550_GCC_QUP1_S_AHB_CBCR,
        SM8550_GCC_QUP1_CORE_CBCR, SM8550_GCC_QUP1_CORE2X_CBCR,
        GCC_QUP1_S0_CBCR
    };
    uint32_t vbits = SM8550_GCC_QUP1_CORE_2X_BIT | SM8550_GCC_QUP1_CORE_BIT |
                     SM8550_GCC_QUP1_M_AHB_BIT | SM8550_GCC_QUP1_S_AHB_BIT |
                     GCC_QUP1_S0_BIT;
    if (geni_vote_clocks(ext->gcc_va, SM8550_GCC_VOTE_1, vbits, qup1_s0_halts, 5U)) {
        if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) return;
        PHYSICAL_ADDRESS i2c_pa; i2c_pa.QuadPart = (LONGLONG)SM8550_PA_QUP1_SE0_PS5169;
        ext->i2c0_va = MmMapIoSpace(i2c_pa, SM8550_QUP_SE_STRIDE, MmNonCached);
        if (ext->i2c0_va) {
            uint32_t fw_rev = mmio_read32(ext->i2c0_va, GENI_FW_REVISION);
            uint32_t proto = (fw_rev >> 8) & 0xFFU;
            if (proto == GENI_PROTO_I2C) {
                geni_setup_fifo_packing(ext->i2c0_va);
                geni_setup_i2c_100khz(ext->i2c0_va);
                for (ULONG attempt = 0; attempt < 3U && !ext->ps5169_ok; attempt++) {
                    if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) return;
                    uint8_t reg_mode = 0x40U, val = 0U;
                    if (NT_SUCCESS(geni_i2c_write_read(ext->i2c0_va, SHENG_I2C_PS5169_ADDR, &reg_mode, 1U, &val, 1U))) {
                        ext->ps5169_mode = val;
                        ext->ps5169_ok = TRUE;
                        break;
                    }
                    usb_delay_ms(25);
                }
                if (ext->ps5169_ok && usb_active(ext) && !usb_is_dp_phy_busy(ext)) {
                    uint8_t reg_cfg = 0x8DU, val = 0U;
                    if (NT_SUCCESS(geni_i2c_write_read(ext->i2c0_va, SHENG_I2C_PS5169_ADDR, &reg_cfg, 1U, &val, 1U))) {
                        ext->ps5169_cfg = val;
                    }
                    if (!usb_is_dp_phy_busy(ext)) {
                        uint8_t want_mode = (ext->orient != 0U) ? 0xD0U : 0xC0U;
                        if (ext->ps5169_cfg != 0x01U) {
                            ps5169_full_configure(ext, ext->orient != 0U);
                        } else if (ext->ps5169_mode != want_mode) {
                            uint8_t mode_cmd[2] = { 0x40U, want_mode };
                            (void)geni_i2c_write(ext->i2c0_va, SHENG_I2C_PS5169_ADDR, mode_cmd, 2U);
                        }
                    }
                    if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) return;
                    /* Read back final mode & cfg */
                    uint8_t r40 = 0x40U, r8d = 0x8DU;
                    (void)geni_i2c_write_read(ext->i2c0_va, SHENG_I2C_PS5169_ADDR, &r40, 1U, &ext->ps5169_mode, 1U);
                    if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) return;
                    (void)geni_i2c_write_read(ext->i2c0_va, SHENG_I2C_PS5169_ADDR, &r8d, 1U, &ext->ps5169_cfg, 1U);
                }
            }
        }
    }
}

static void usb_log_snapshot(USB_PORTS p, USB_RPTR r) {
    klog_str(&g_UsbLog, " cmd="); klog_hex32(&g_UsbLog, p.cmd);
    klog_str(&g_UsbLog, " sts="); klog_hex32(&g_UsbLog, p.sts);
    klog_str(&g_UsbLog, " p0="); klog_hex32(&g_UsbLog, p.p0);
    klog_str(&g_UsbLog, " p1="); klog_hex32(&g_UsbLog, p.p1);
    klog_str(&g_UsbLog, " RPTR_VALID="); klog_u32(&g_UsbLog, r.valid);
    klog_str(&g_UsbLog, " RPTR_STS=0x"); klog_hex8(&g_UsbLog, r.sts);
    klog_str(&g_UsbLog, " RPTR_CTL=0x"); klog_hex8(&g_UsbLog, r.ctl);
    klog_str(&g_UsbLog, " RPTR_E8=0x"); klog_hex8(&g_UsbLog, r.en);
    klog_str(&g_UsbLog, " RPTR_ED=0x"); klog_hex8(&g_UsbLog, r.val);
    klog_nl(&g_UsbLog);
}

static void usb_flush_log(USB_EXT *ext) {
    klog_reset(&g_UsbLog);
    klog_str(&g_UsbLog, "=== WinQcomUsb v2.2.7.0 (DWC3 + eUSB2 Repeater + QMP USB3 + Parade PS5169 @0x28 + S0ix 0Hz Orient) ===\r\n");
    klog_str(&g_UsbLog, "USB30_MSTR_CBCR="); klog_hex32(&g_UsbLog, ext->usb_mstr_cbcr);
    klog_str(&g_UsbLog, " PIPE_CBCR="); klog_hex32(&g_UsbLog, ext->pipe_cbcr);
    klog_str(&g_UsbLog, " DWC3_GSNPSID="); klog_hex32(&g_UsbLog, __atomic_load_n(&ext->snps_id, __ATOMIC_ACQUIRE));
    klog_str(&g_UsbLog, " FALLBACK="); klog_u32(&g_UsbLog, ext->fallback_ran ? 1U : 0U);
    klog_str(&g_UsbLog, " RPTR_HOST="); klog_u32(&g_UsbLog, usb_rptr_host(ext->rptr));
    klog_nl(&g_UsbLog);
    klog_str(&g_UsbLog, "PS5169_OK="); klog_u32(&g_UsbLog, ext->ps5169_ok ? 1U : 0U);
    klog_str(&g_UsbLog, " mode_0x40=0x"); klog_hex8(&g_UsbLog, ext->ps5169_mode);
    klog_str(&g_UsbLog, " cfg_0x8D=0x"); klog_hex8(&g_UsbLog, ext->ps5169_cfg);
    if (ext->tlmm_va && usb_active(ext)) {
        klog_str(&g_UsbLog, " gpio7_en="); klog_u32(&g_UsbLog, sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_PS5169_RESET) ? 1U : 0U);
        klog_str(&g_UsbLog, " gpio11_ori="); klog_u32(&g_UsbLog, ext->orient);
    }
    klog_str(&g_UsbLog, " ori_flips="); klog_u32(&g_UsbLog, ext->ori_flips);
    klog_str(&g_UsbLog, " dp_defer="); klog_u32(&g_UsbLog, ext->dp_defer_cnt);
    klog_str(&g_UsbLog, " wakes="); klog_u32(&g_UsbLog, __atomic_load_n(&ext->wake_events, __ATOMIC_RELAXED));
    klog_str(&g_UsbLog, " disp_off="); klog_u32(&g_UsbLog, __atomic_load_n(&ext->display_off, __ATOMIC_RELAXED) ? 1U : 0U);
    klog_str(&g_UsbLog, " ports_valid="); klog_u32(&g_UsbLog, ext->ports_valid);
    usb_log_snapshot(ext->ports, ext->rptr);
    klog_str(&g_UsbLog, "eusb2_rec="); klog_u32(&g_UsbLog, ext->eusb2_rec);
    klog_str(&g_UsbLog, " reason=");
    klog_str(&g_UsbLog, ext->reason == USB_HS_NO_PED ? "no_ped" :
                        ext->reason == USB_HS_REPEATER ? "repeater" :
                        ext->reason == USB_HS_COLD ? "cold" : "none");
    klog_str(&g_UsbLog, " pulse_done="); klog_u32(&g_UsbLog, ext->pulse_done);
    klog_nl(&g_UsbLog);
    if (ext->eusb2_rec) {
        klog_str(&g_UsbLog, "before"); usb_log_snapshot(ext->before, ext->before_rptr);
        klog_str(&g_UsbLog, "after"); usb_log_snapshot(ext->after, ext->after_rptr);
    }
    klog_flush(&g_UsbLog, g_UsbLogPath);
}

/* Run before the orientation fast path. Retain pending verification while the
 * master clock or host is still coming back. No idle or standby HS polling. */
static void usb_service_hs(USB_EXT *ext, uint64_t now) {
    USB_HS_POLICY *s = &ext->hs;
    if (now >= s->burst_until || !usb_active(ext)) return;
    if (!usb_sample_ports(ext) || !usb_host_mode(ext)) {
        s->candidate = USB_HS_NONE;
        s->disconnected = 0;
        return;
    }
    BOOLEAN log = FALSE;
    if (ext->followup_ms && now >= ext->followup_ms) {
        /* Show the later enumeration result alongside the immediate samples. */
        ext->followup_ms = 0;
        log = TRUE;
    }
    if (s->pending && usb_xhci_ready(ext->ports) && usb_apply_quirks(ext)) {
        usb_read_repeater(ext);
        s->pending = 0;
        log = TRUE;
    }
    USB_HS_REASON reason = usb_hs_sample(s, now, ext->ports,
                                        ext->rptr.valid && !usb_rptr_host(ext->rptr));
    if (reason && !s->pending && !__atomic_load_n(&ext->pending_events, __ATOMIC_ACQUIRE)) {
        usb_recover_hs(ext, reason);
        log = TRUE;
    }
    if (log && ext->started && usb_active(ext)) usb_flush_log(ext);
}

static VOID NTAPI UsbOrientThread(PVOID Context) {
    USB_EXT *ext = (USB_EXT *)Context;
    PVOID wait_objs[2] = { &ext->stop_event, &ext->orient_event };
    while (!__atomic_load_n(&ext->stop_flag, __ATOMIC_ACQUIRE)) {
        uint32_t wms = qcomusb_orient_wait_ms(
            __atomic_load_n(&ext->display_off, __ATOMIC_ACQUIRE),
            __atomic_load_n(&ext->low_power_epoch, __ATOMIC_ACQUIRE),
            usb_now_ms(ext), ext->hs.burst_until,
            __atomic_load_n(&ext->dp_defer_pending, __ATOMIC_ACQUIRE));
        LARGE_INTEGER wait_li;
        PLARGE_INTEGER pto = NULL;
        if (wms != QCOMUSB_WAIT_INFINITE) {
            wait_li.QuadPart = -10000LL * (LONGLONG)wms;
            pto = &wait_li;
        }
        (void)KeWaitForMultipleObjects(2U, wait_objs, 1U /* WaitAny */, Executive, KernelMode, FALSE, pto, NULL);
        if (!usb_active(ext)) continue;
        uint64_t now = usb_now_ms(ext);
        ULONG events = __atomic_exchange_n(&ext->pending_events, 0, __ATOMIC_ACQ_REL);
        if (events) usb_hs_event(&ext->hs, now, events);
        usb_service_hs(ext, now);
        if (!usb_active(ext) || !ext->tlmm_va) continue;
        if (ext->ps_deferred && ext->gcc_va && now < ext->hs.burst_until &&
            !usb_is_dp_phy_busy(ext)) {
            ext->ps_deferred = FALSE;
            usb_setup_ps5169(ext);
            if (!usb_active(ext)) continue;
        }

        UCHAR cur = sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_PS5169_ORIENT) ? 1U : 0U;
        if (cur == ext->orient) {
            __atomic_store_n(&ext->dp_defer_pending, 0, __ATOMIC_RELEASE);
            continue;
        }

        /* 15 ms debounce before switching SuperSpeed lanes (total latency ~35 ms -> zero USB2 jump) */
        LARGE_INTEGER wait15ms;
        wait15ms.QuadPart = -150000LL;
        KeWaitForSingleObject(&ext->stop_event, Executive, KernelMode, FALSE, &wait15ms);
        if (!usb_active(ext)) continue;

        UCHAR confirm = sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_PS5169_ORIENT) ? 1U : 0U;
        if (confirm != cur || confirm == ext->orient) continue;

        if (!__atomic_load_n(&ext->dp_defer_pending, __ATOMIC_ACQUIRE))
            usb_hs_event(&ext->hs, usb_now_ms(ext), USB_HS_ORIENT);

        /* Never reset QMP Combo PHY (GCC 0x50000) or touch PS5169 while DP Alt-Mode owns the PHY
         * or is still draining INTF_0 + parking DISP_CC DPTX0 clocks on hot-unplug! */
        if (usb_is_dp_phy_busy(ext)) {
            ext->dp_defer_cnt++;
            __atomic_store_n(&ext->dp_defer_pending, 1, __ATOMIC_RELEASE);
            continue;
        }
        /* Extra 50 ms settle check so DP unplug callback / teardown cannot race right behind GPIO 11 */
        {
            LARGE_INTEGER wait50ms;
            wait50ms.QuadPart = -500000LL;
            KeWaitForSingleObject(&ext->stop_event, Executive, KernelMode, FALSE, &wait50ms);
            if (!usb_active(ext)) continue;
        }
        if (usb_is_dp_phy_busy(ext)) {
            ext->dp_defer_cnt++;
            __atomic_store_n(&ext->dp_defer_pending, 1, __ATOMIC_RELEASE);
            continue;
        }
        confirm = sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_PS5169_ORIENT) ? 1U : 0U;
        if (confirm == ext->orient) {
            __atomic_store_n(&ext->dp_defer_pending, 0, __ATOMIC_RELEASE);
            continue;
        }
        __atomic_store_n(&ext->dp_defer_pending, 0, __ATOMIC_RELEASE);

        BOOLEAN rev = (confirm != 0U);
        if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) continue;
        if (ext->i2c0_va && ext->ps5169_ok) {
            uint8_t mode_cmd[2] = { 0x40U, rev ? 0xD0U : 0xC0U };
            if (NT_SUCCESS(geni_i2c_write(ext->i2c0_va, SHENG_I2C_PS5169_ADDR, mode_cmd, 2U))) {
                ext->ps5169_mode = mode_cmd[1];
            }
        }
        if (ext->gcc_va && ext->qmp_va) {
            (void)usb_qmp_program(ext, rev, TRUE);
            if (!usb_active(ext) || usb_is_dp_phy_busy(ext)) continue;
            ext->pipe_cbcr = mmio_read32(ext->gcc_va, 0x39068U);
        }
        /* Re-sync DWC3 PIPE3 interface & kick xHCI USB3 port (PORTSC1 WPR) only when attaching/unlinked */
        if (usb_dwc_ready(ext) && usb_host_mode(ext) && !usb_is_dp_phy_busy(ext)) {
            usb_rmw32(ext->dwc3_va, 0xC2C0U, (1U << 31), (1U << 31)); /* GUSB3PIPECTL.PHYSOFTRST = 1 */
            usb_delay_ms(5);
            usb_rmw32(ext->dwc3_va, 0xC2C0U, (1U << 31), 0U);         /* GUSB3PIPECTL.PHYSOFTRST = 0 */
            usb_apply_quirks(ext);
            usb_delay_ms(5);
            if (!usb_sample_ports(ext) || usb_is_dp_phy_busy(ext)) continue;
            uint32_t p0 = ext->ports.p0;
            uint32_t p1 = ext->ports.p1;
            if ((p1 & (1U << 9)) == 0U) {
                mmio_write32(ext->dwc3_va, 0x430U, (p1 & ~0x00FE0002U) | (1U << 9));
                usb_delay_ms(10);
                if (!usb_sample_ports(ext) || usb_is_dp_phy_busy(ext)) continue;
                p1 = ext->ports.p1;
            }
            /* Only fire WPR if SS port is not already enabled and a device is attaching (avoid spurious WPR on unplug) */
            if ((p1 & 3U) != 3U && (rev || (p0 & 1U) || (p1 & 1U))) {
                mmio_write32(ext->dwc3_va, 0x430U, (p1 & ~0x00FE0002U) | (1U << 9) | (1U << 31));
                usb_delay_ms(100);
            }
            (void)usb_sample_ports(ext);
        }
        ext->orient = confirm;
        ext->ori_flips++;
        if (usb_active(ext)) usb_flush_log(ext);
    }
    KeSetEvent(&ext->thread_done, 0, FALSE);
    PsTerminateSystemThread(STATUS_SUCCESS);
}

static void usb_cleanup_hw(USB_EXT *ext) {
    __atomic_store_n(&ext->stop_flag, 1, __ATOMIC_RELEASE);
    if (ext->started) {
        KeSetEvent(&ext->stop_event, 0, FALSE);
    }
    if (ext->thread_obj) {
        KeWaitForSingleObject(ext->thread_obj, Executive, KernelMode, FALSE, NULL);
        ObDereferenceObject(ext->thread_obj);
        ext->thread_obj = NULL;
    }
    if (ext->disp_reg) {
        PoUnregisterPowerSettingCallback(ext->disp_reg);
        ext->disp_reg = NULL;
    }
    if (ext->lpe_reg) {
        PoUnregisterPowerSettingCallback(ext->lpe_reg);
        ext->lpe_reg = NULL;
    }
    if (ext->dp_alt_cb_reg) {
        ExUnregisterCallback(ext->dp_alt_cb_reg);
        ext->dp_alt_cb_reg = NULL;
    }
    if (ext->dp_alt_cb_obj) {
        ObDereferenceObject(ext->dp_alt_cb_obj);
        ext->dp_alt_cb_obj = NULL;
    }
    if (ext->usb_ev_cb_reg) {
        ExUnregisterCallback(ext->usb_ev_cb_reg);
        ext->usb_ev_cb_reg = NULL;
    }
    if (ext->usb_ev_cb_obj) {
        ObDereferenceObject(ext->usb_ev_cb_obj);
        ext->usb_ev_cb_obj = NULL;
    }
    if (ext->batt_cb_reg) {
        ExUnregisterCallback(ext->batt_cb_reg);
        ext->batt_cb_reg = NULL;
    }
    if (ext->batt_cb_obj) {
        ObDereferenceObject(ext->batt_cb_obj);
        ext->batt_cb_obj = NULL;
    }
    ext->started = FALSE;
    usb_unmap_page(&ext->observer_page);
    usb_unmap_page(&ext->channel);
    usb_unmap_page(&ext->qs);
    usb_unmap_page(&ext->phy);
    usb_unmap_page(&ext->tcsr);
    if (ext->dispcc_va) { MmUnmapIoSpace((PVOID)ext->dispcc_va, SZ_DISP_CC); ext->dispcc_va = NULL; }
    if (ext->qmp_va)  { MmUnmapIoSpace((PVOID)ext->qmp_va, 0x3000U); ext->qmp_va = NULL; }
    if (ext->i2c0_va) { MmUnmapIoSpace((PVOID)ext->i2c0_va, SM8550_QUP_SE_STRIDE); ext->i2c0_va = NULL; }
    if (ext->dwc3_va) { MmUnmapIoSpace((PVOID)ext->dwc3_va, 0x10000U); ext->dwc3_va = NULL; }
    if (ext->tlmm_va) { MmUnmapIoSpace((PVOID)ext->tlmm_va, SM8550_SZ_TLMM); ext->tlmm_va = NULL; }
    if (ext->gcc_va)  { MmUnmapIoSpace((PVOID)ext->gcc_va, 0x70000U); ext->gcc_va = NULL; }
}

static NTSTATUS UsbPower(PDEVICE_OBJECT Dev, PIRP Irp) {
    USB_EXT *ext = (USB_EXT *)Dev->DeviceExtension;
    PoStartNextPowerIrp(Irp);
    IoSkipCurrentIrpStackLocation(Irp);
    return PoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS UsbSysCtrl(PDEVICE_OBJECT Dev, PIRP Irp) {
    USB_EXT *ext = (USB_EXT *)Dev->DeviceExtension;
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS UsbPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    USB_EXT *ext = (USB_EXT *)Dev->DeviceExtension;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    UCHAR minor = sl->MinorFunction;

    if (minor == IRP_MN_START_DEVICE) {
        NTSTATUS st = STATUS_INSUFFICIENT_RESOURCES;
        if (IoForwardIrpSynchronously(ext->lower_dev, Irp)) {
            st = Irp->IoStatus.Status;
            if (NT_SUCCESS(st) && !ext->started) {
                PHYSICAL_ADDRESS gcc_pa; gcc_pa.QuadPart = (LONGLONG)SM8550_PA_GCC;
                PHYSICAL_ADDRESS tlmm_pa; tlmm_pa.QuadPart = (LONGLONG)SM8550_PA_TLMM;
                PHYSICAL_ADDRESS qmp_pa; qmp_pa.QuadPart = (LONGLONG)PA_QMP_USB3_PHY;
                PHYSICAL_ADDRESS dispcc_pa; dispcc_pa.QuadPart = (LONGLONG)PA_DISP_CC;
                LARGE_INTEGER qFreq;
                (void)KeQueryPerformanceCounter(&qFreq);
                ext->qpc_freq = qFreq.QuadPart;
                ext->gcc_va = MmMapIoSpace(gcc_pa, 0x70000U, MmNonCached);
                ext->tlmm_va = MmMapIoSpace(tlmm_pa, SM8550_SZ_TLMM, MmNonCached);
                ext->qmp_va = MmMapIoSpace(qmp_pa, 0x3000U, MmNonCached);
                ext->dispcc_va = MmMapIoSpace(dispcc_pa, SZ_DISP_CC, MmNonCached);

                if (ext->qpc_freq <= 0) {
                    usb_cleanup_hw(ext);
                    st = STATUS_DEVICE_NOT_READY;
                    goto complete_start;
                }
                ext->pending_events = 0;
                ext->hs.pending = 0;
                ext->followup_ms = 0;
                ext->dp_altmode_active = 0;
                ext->dp_exit_qpc = 0;
                ext->fallback_ran = ext->ps5169_ok = ext->ports_valid = FALSE;
                ext->ps5169_cfg = ext->ps5169_mode = 0;
                ext->rptr = (USB_RPTR){0};
                ext->ports = (USB_PORTS){0};
                KeInitializeEvent(&ext->thread_done, NotificationEvent, FALSE);
                KeInitializeEvent(&ext->stop_event, NotificationEvent, FALSE);
                KeInitializeEvent(&ext->orient_event, SynchronizationEvent, FALSE);
                __atomic_store_n(&ext->stop_flag, 0, __ATOMIC_RELEASE);
                __atomic_store_n(&ext->display_off, 0, __ATOMIC_RELEASE);
                __atomic_store_n(&ext->low_power_epoch, 0, __ATOMIC_RELEASE);
                __atomic_store_n(&ext->dp_defer_pending, 0, __ATOMIC_RELEASE);
                __atomic_store_n(&ext->last_batt_usb_online, 0xFFFFFFFFU, __ATOMIC_RELEASE);
                usb_hs_event(&ext->hs, usb_now_ms(ext), USB_HS_START);

                /* Without both power notifications a timed worker cannot safely
                 * distinguish a live controller from a sleeping one. */
                st = PoRegisterPowerSettingCallback(Dev, kUsbGuidConsoleDisplayState,
                                                    UsbDisplayStateCb, ext, &ext->disp_reg);
                if (NT_SUCCESS(st))
                    st = PoRegisterPowerSettingCallback(Dev, kUsbGuidLowPowerEpoch,
                                                        UsbLowPowerEpochCb, ext, &ext->lpe_reg);
                if (!NT_SUCCESS(st)) {
                    usb_cleanup_hw(ext);
                    goto complete_start;
                }

                /* Subscribe to shared DP Alt-Mode callback & request initial state resync */
                {
                    UNICODE_STRING cbName, reqName;
                    OBJECT_ATTRIBUTES oa;
                    PCALLBACK_OBJECT reqObj = NULL;
                    RtlInitUnicodeString(&cbName, L"\\Callback\\WinShengDpAltMode");
                    InitializeObjectAttributes(&oa, &cbName, OBJ_CASE_INSENSITIVE, NULL, NULL);
                    if (NT_SUCCESS(ExCreateCallback(&ext->dp_alt_cb_obj, &oa, TRUE, TRUE)) && ext->dp_alt_cb_obj) {
                        ext->dp_alt_cb_reg = ExRegisterCallback(ext->dp_alt_cb_obj, UsbDpAltModeCallback, ext);
                    }
                    RtlInitUnicodeString(&reqName, L"\\Callback\\WinShengDpAltModeReq");
                    InitializeObjectAttributes(&oa, &reqName, OBJ_CASE_INSENSITIVE, NULL, NULL);
                    if (NT_SUCCESS(ExCreateCallback(&reqObj, &oa, TRUE, TRUE)) && reqObj) {
                        ExNotifyCallback(reqObj, (PVOID)(ULONG_PTR)DP_ALTMODE_REQ_RESYNC, NULL);
                        ObDereferenceObject(reqObj);
                    }
                }

                if (ext->tlmm_va) {
                    ext->orient = sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_PS5169_ORIENT) ? 1U : 0U;
                }

                if (ext->gcc_va) {
                    ext->usb_mstr_cbcr = mmio_read32(ext->gcc_va, SM8550_GCC_USB30_PRIM_MSTR_CBCR);
                    ext->pipe_cbcr = mmio_read32(ext->gcc_va, 0x39068U);
                    PHYSICAL_ADDRESS pa;
                    pa.QuadPart = (LONGLONG)SM8550_PA_USB0_DWC3;
                    ext->dwc3_va = MmMapIoSpace(pa, 0x10000U, MmNonCached);
                    ext->qs = usb_map_page(PA_QSCRATCH_PAGE);
                    ext->tcsr = usb_map_page(PA_TCSR_CLKREF);
                    ext->phy = usb_map_page(PA_EUSB2_PHY);
                    usb_map_repeater(ext);
                    usb_service_hs(ext, usb_now_ms(ext));
                    if (ext->ports_valid && usb_hs_cold_port(ext->ports) &&
                        ext->rptr.valid && !usb_rptr_host(ext->rptr))
                        usb_recover_hs(ext, USB_HS_COLD);

                    /* Only the old-firmware USB3 fallback needs the combo PHY.
                     * HS failures on a live PIPE follow the same worker policy as wake. */
                    if (usb_active(ext) && !usb_is_dp_phy_busy(ext) && ((ext->pipe_cbcr & (1U << 31)) ||
                        (mmio_read32(ext->gcc_va, 0x50000U) & 1U))) {
                        usb_cold_fallback_bringup(ext, ext->orient != 0U);
                        ext->pipe_cbcr = mmio_read32(ext->gcc_va, 0x39068U);
                    }
                    if (ext->tlmm_va) {
                        ext->ps_deferred = !usb_active(ext) || usb_is_dp_phy_busy(ext);
                        if (!ext->ps_deferred) usb_setup_ps5169(ext);
                    }
                }

                /* Subscribe to QcomAudio USB-C / Battmgr events & Display/Standby power callbacks */
                {
                    UNICODE_STRING evName, bmName;
                    OBJECT_ATTRIBUTES oa;
                    RtlInitUnicodeString(&evName, L"\\Callback\\WinShengUsbEvent");
                    InitializeObjectAttributes(&oa, &evName, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
                    if (NT_SUCCESS(ExCreateCallback(&ext->usb_ev_cb_obj, &oa, TRUE, TRUE)) && ext->usb_ev_cb_obj) {
                        ext->usb_ev_cb_reg = ExRegisterCallback(ext->usb_ev_cb_obj, UsbEventCallback, ext);
                    }
                    RtlInitUnicodeString(&bmName, L"\\Callback\\WinShengBattmgr");
                    InitializeObjectAttributes(&oa, &bmName, OBJ_CASE_INSENSITIVE | OBJ_PERMANENT, NULL, NULL);
                    if (NT_SUCCESS(ExCreateCallback(&ext->batt_cb_obj, &oa, TRUE, TRUE)) && ext->batt_cb_obj) {
                        ext->batt_cb_reg = ExRegisterCallback(ext->batt_cb_obj, UsbBattmgrCallback, ext);
                    }
                }
                /* START may have spent time waiting for rails and the retimer.
                 * Start a fresh observation interval without rearming retries. */
                ext->hs.candidate = USB_HS_NONE;
                ext->hs.disconnected = 0;
                usb_hs_extend_burst(&ext->hs, usb_now_ms(ext));
                ext->started = TRUE;
                /* Finish START logging before handing all hardware and log writes
                 * to the sole worker. A failed thread reference must still drain. */
                if (usb_active(ext)) {
                    (void)usb_sample_ports(ext);
                    usb_flush_log(ext);
                }
                KeSetEvent(&ext->orient_event, 0, FALSE);
                HANDLE hTh = NULL;
                st = PsCreateSystemThread(&hTh, SYNCHRONIZE, NULL, NULL, NULL, UsbOrientThread, ext);
                if (NT_SUCCESS(st)) {
                    st = ObReferenceObjectByHandle(hTh, SYNCHRONIZE, NULL, KernelMode,
                                                   &ext->thread_obj, NULL);
                    if (!NT_SUCCESS(st)) {
                        __atomic_store_n(&ext->stop_flag, 1, __ATOMIC_RELEASE);
                        KeSetEvent(&ext->stop_event, 0, FALSE);
                        KeWaitForSingleObject(&ext->thread_done, Executive, KernelMode, FALSE, NULL);
                        ext->thread_obj = NULL;
                    }
                    ZwClose(hTh);
                }
                if (!NT_SUCCESS(st)) usb_cleanup_hw(ext);
            }
        }
complete_start:
        Irp->IoStatus.Status = st;
        Irp->IoStatus.Information = 0;
        IoCompleteRequest(Irp, IO_NO_INCREMENT);
        return st;
    }
    if (minor == IRP_MN_REMOVE_DEVICE) {
        usb_cleanup_hw(ext);
        PDEVICE_OBJECT lower = ext->lower_dev;
        Irp->IoStatus.Status = STATUS_SUCCESS;
        IoSkipCurrentIrpStackLocation(Irp);
        NTSTATUS st = IoCallDriver(lower, Irp);
        IoDetachDevice(lower);
        IoDeleteDevice(Dev);
        return st;
    }
    if (minor == IRP_MN_STOP_DEVICE || minor == IRP_MN_SURPRISE_REMOVAL) {
        usb_cleanup_hw(ext);
        Irp->IoStatus.Status = STATUS_SUCCESS;
    }
    IoSkipCurrentIrpStackLocation(Irp);
    return IoCallDriver(ext->lower_dev, Irp);
}

static NTSTATUS UsbDispatch(PDEVICE_OBJECT Dev, PIRP Irp) {
    USB_EXT *ext = (USB_EXT *)Dev->DeviceExtension;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    ULONG_PTR info = 0;
    if (sl->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
        sl->Parameters.DeviceIoControl.OutputBufferLength >= sizeof(ULONG) &&
        Irp->AssociatedIrp.SystemBuffer) {
        *(ULONG *)Irp->AssociatedIrp.SystemBuffer = __atomic_load_n(&ext->snps_id, __ATOMIC_ACQUIRE);
        info = sizeof(ULONG);
    }
    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}

static NTSTATUS UsbAddDevice(PDRIVER_OBJECT DriverObject, PDEVICE_OBJECT Pdo) {
    PDEVICE_OBJECT fdo = NULL;
    NTSTATUS st = IoCreateDevice(DriverObject, sizeof(USB_EXT), NULL, FILE_DEVICE_UNKNOWN, FILE_DEVICE_SECURE_OPEN, FALSE, &fdo);
    if (!NT_SUCCESS(st)) return st;
    USB_EXT *ext = (USB_EXT *)fdo->DeviceExtension;
    for (size_t i = 0; i < sizeof(*ext); i++) ((uint8_t *)ext)[i] = 0;
    ext->lower_dev = IoAttachDeviceToDeviceStack(fdo, Pdo);
    if (!ext->lower_dev) { IoDeleteDevice(fdo); return STATUS_UNSUCCESSFUL; }
    fdo->Flags |= DO_POWER_PAGABLE;
    fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static VOID UsbUnload(PDRIVER_OBJECT DriverObject) { (void)DriverObject; }

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = UsbUnload;
    DriverObject->DriverExtension->AddDevice = UsbAddDevice;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = UsbDispatch;
    DriverObject->MajorFunction[IRP_MJ_POWER] = UsbPower;
    DriverObject->MajorFunction[IRP_MJ_SYSTEM_CONTROL] = UsbSysCtrl;
    DriverObject->MajorFunction[IRP_MJ_PNP] = UsbPnp;
    return STATUS_SUCCESS;
}
