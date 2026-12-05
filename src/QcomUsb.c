/*
 * WinQcomUsb.c - Qualcomm SM8550 USB-C Companion (DWC3 + Parade PS5169 DP Mux @0x28).
 * Coordinates cleanly with DSDT_MTP.URS0 (Windows in-box urssynopsys.sys + usbxhci.sys)
 * without claiming 0x0A600000 or reading unclocked registers.
 *
 * Strictly matches sm8550-xiaomi-sheng.dts:
 *   - DWC3 GSNPSID @ 0x0A60C120 (clock-gated on GCC_USB30_PRIM_MSTR_CBCR 0x39018)
 *   - Parade PS5169 @ 0x28 on i2c0 (QUP1 SE0 @ 0x00A80000, GCC_QUPV3_WRAP1_S0 bit 22, CBCR 0x18004)
 *   - GPIO 7 (PS5169 reset, active-low), GPIO 11 (orientation)
 *   - Proper WDM IRP_MJ_POWER (PoStartNextPowerIrp + PoCallDriver) for Modern Standby S0ix
 *   - Write-through telemetry to C:\Users\Public\winsheng_usb.log
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"
#include "sm8550_geni.h"
#include "winsheng_klog.h"

#define DWC3_GSNPSID            0xC120U
#define GCC_QUP1_S0_BIT         (1U << 22)
#define GCC_QUP1_S0_CBCR        0x18004U

typedef struct _USB_EXT {
    PDEVICE_OBJECT lower_dev;
    volatile void *gcc_va;
    volatile void *tlmm_va;
    volatile void *dwc3_va;
    volatile void *i2c0_va;
    ULONG          snps_id;
    ULONG          usb_mstr_cbcr;
    UCHAR          ps5169_cfg;
    UCHAR          ps5169_mode;
    BOOLEAN        ps5169_ok;
    BOOLEAN        started;
} USB_EXT;

static WINSHENG_KLOG g_UsbLog;
static const WCHAR   g_UsbLogPath[] = L"\\??\\C:\\Users\\Public\\winsheng_usb.log";

static void usb_cleanup_hw(USB_EXT *ext) {
    ext->started = FALSE;
    if (ext->i2c0_va) { MmUnmapIoSpace((PVOID)ext->i2c0_va, SM8550_QUP_SE_STRIDE); ext->i2c0_va = NULL; }
    if (ext->dwc3_va) { MmUnmapIoSpace((PVOID)ext->dwc3_va, 0x10000U); ext->dwc3_va = NULL; }
    if (ext->tlmm_va) { MmUnmapIoSpace((PVOID)ext->tlmm_va, SM8550_SZ_TLMM); ext->tlmm_va = NULL; }
    if (ext->gcc_va)  { MmUnmapIoSpace((PVOID)ext->gcc_va, 0x60000U); ext->gcc_va = NULL; }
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
                ext->gcc_va = MmMapIoSpace(gcc_pa, 0x60000U, MmNonCached);
                ext->tlmm_va = MmMapIoSpace(tlmm_pa, SM8550_SZ_TLMM, MmNonCached);

                if (ext->gcc_va) {
                    ext->usb_mstr_cbcr = mmio_read32(ext->gcc_va, SM8550_GCC_USB30_PRIM_MSTR_CBCR);
                    if (geni_gcc_clock_ready(ext->gcc_va, SM8550_GCC_USB30_PRIM_MSTR_CBCR)) {
                        PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)SM8550_PA_USB0_DWC3;
                        ext->dwc3_va = MmMapIoSpace(pa, 0x10000U, MmNonCached);
                        if (ext->dwc3_va) ext->snps_id = mmio_read32(ext->dwc3_va, DWC3_GSNPSID);
                    }

                    /* Configure i2c0 (QUP1 SE0: GPIO 28 SDA, GPIO 29 SCL, func=1 qup1_se0, pull-up) */
                    if (ext->tlmm_va) {
                        sm8550_gpio_cfg(ext->tlmm_va, 28U, 1U, 0U, TLMM_PULL_UP, FALSE);
                        sm8550_gpio_cfg(ext->tlmm_va, 29U, 1U, 0U, TLMM_PULL_UP, FALSE);
                    }
                    /* Release Parade PS5169 enable (GPIO 7 HIGH, active-high mi,ps5169-enable) before I2C probe */
                    if (ext->tlmm_va) {
                        sm8550_gpio_cfg(ext->tlmm_va, SHENG_GPIO_PS5169_RESET, 0U, 0U, TLMM_PULL_NONE, TRUE);
                        sm8550_gpio_write(ext->tlmm_va, SHENG_GPIO_PS5169_RESET, TRUE);
                        LARGE_INTEGER delay;
                        delay.QuadPart = -250000LL; /* 25 ms at PASSIVE_LEVEL */
                        KeDelayExecutionThread(KernelMode, FALSE, &delay);
                    }

                    /* Vote QUP1 + SE0 clocks and probe Parade PS5169 @ 0x28 on i2c0 (with retry matching Linux ps5169.ko) */
                    static const uint32_t qup1_s0_halts[5] = {
                        SM8550_GCC_QUP1_M_AHB_CBCR, SM8550_GCC_QUP1_S_AHB_CBCR,
                        SM8550_GCC_QUP1_CORE_CBCR, SM8550_GCC_QUP1_CORE2X_CBCR,
                        GCC_QUP1_S0_CBCR
                    };
                    uint32_t vbits = SM8550_GCC_QUP1_CORE_2X_BIT | SM8550_GCC_QUP1_CORE_BIT |
                                     SM8550_GCC_QUP1_M_AHB_BIT | SM8550_GCC_QUP1_S_AHB_BIT |
                                     GCC_QUP1_S0_BIT;
                    if (geni_vote_clocks(ext->gcc_va, SM8550_GCC_VOTE_1, vbits, qup1_s0_halts, 5U)) {
                        PHYSICAL_ADDRESS i2c_pa; i2c_pa.QuadPart = (LONGLONG)SM8550_PA_QUP1_SE0_PS5169;
                        ext->i2c0_va = MmMapIoSpace(i2c_pa, SM8550_QUP_SE_STRIDE, MmNonCached);
                        if (ext->i2c0_va) {
                            uint32_t fw_rev = mmio_read32(ext->i2c0_va, GENI_FW_REVISION);
                            /* Mainline qcom-geni-se.h: FW_REV_PROTOCOL_MSK = GENMASK(15, 8) */
                            uint32_t proto = (fw_rev >> 8) & 0xFFU;
                            if (proto == GENI_PROTO_I2C) {
                                geni_setup_fifo_packing(ext->i2c0_va);
                                geni_setup_i2c_100khz(ext->i2c0_va);
                                for (ULONG attempt = 0; attempt < 3U && !ext->ps5169_ok; attempt++) {
                                    uint8_t reg_mode = 0x40U;
                                    uint8_t val = 0U;
                                    if (NT_SUCCESS(geni_i2c_write_read(ext->i2c0_va, SHENG_I2C_PS5169_ADDR, &reg_mode, 1U, &val, 1U))) {
                                        ext->ps5169_mode = val;
                                        ext->ps5169_ok = TRUE;
                                        break;
                                    }
                                    LARGE_INTEGER retryDelay;
                                    retryDelay.QuadPart = -250000LL; /* 25 ms */
                                    KeDelayExecutionThread(KernelMode, FALSE, &retryDelay);
                                }
                                if (ext->ps5169_ok) {
                                    uint8_t reg_cfg = 0x8DU;
                                    uint8_t val = 0U;
                                    if (NT_SUCCESS(geni_i2c_write_read(ext->i2c0_va, SHENG_I2C_PS5169_ADDR, &reg_cfg, 1U, &val, 1U))) {
                                        ext->ps5169_cfg = val;
                                    }
                                }
                            }
                        }
                    }
                }
                ext->started = TRUE;

                klog_reset(&g_UsbLog);
                klog_str(&g_UsbLog, "=== WinQcomUsb v2.1.1.0 (DWC3 + Parade PS5169 @0x28) ===\r\n");
                klog_str(&g_UsbLog, "USB30_MSTR_CBCR="); klog_hex32(&g_UsbLog, ext->usb_mstr_cbcr);
                klog_str(&g_UsbLog, " DWC3_GSNPSID="); klog_hex32(&g_UsbLog, ext->snps_id);
                klog_nl(&g_UsbLog);
                klog_str(&g_UsbLog, "PS5169_OK="); klog_u32(&g_UsbLog, ext->ps5169_ok ? 1U : 0U);
                klog_str(&g_UsbLog, " mode_0x40=0x"); klog_hex8(&g_UsbLog, ext->ps5169_mode);
                klog_str(&g_UsbLog, " cfg_0x8D=0x"); klog_hex8(&g_UsbLog, ext->ps5169_cfg);
                if (ext->tlmm_va) {
                    klog_str(&g_UsbLog, " gpio7_rst="); klog_u32(&g_UsbLog, sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_PS5169_RESET) ? 1U : 0U);
                    klog_str(&g_UsbLog, " gpio11_ori="); klog_u32(&g_UsbLog, sm8550_gpio_read(ext->tlmm_va, SHENG_GPIO_PS5169_ORIENT) ? 1U : 0U);
                }
                klog_nl(&g_UsbLog);
                klog_flush(&g_UsbLog, g_UsbLogPath);
            }
        }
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
        *(ULONG *)Irp->AssociatedIrp.SystemBuffer = ext->snps_id;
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
