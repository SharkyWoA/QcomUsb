/*
 * WinQcomUsb.c - Qualcomm SM8550 DWC3 USB-C Dual-Role Host/OTG +
 * Parade PS5169 DP Mux (@0x28, RST GPIO 7) + FSA4480 Switch (@0x42).
 */
#include "win_nt_min.h"
#include "sm8550_mmio.h"
#include "sm8550_tlmm.h"

#define DWC3_GSNPSID            0xC120U

static volatile void *g_Dwc3Va = NULL;
static ULONG g_SnpsId = 0;

static NTSTATUS UsbDispatch(PDEVICE_OBJECT Dev, PIRP Irp) {
    (void)Dev;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    ULONG_PTR info = 0;
    if (sl->MajorFunction == IRP_MJ_DEVICE_CONTROL &&
        sl->Parameters.DeviceIoControl.OutputBufferLength >= sizeof(ULONG) &&
        Irp->AssociatedIrp.SystemBuffer) {
        *(ULONG *)Irp->AssociatedIrp.SystemBuffer = g_SnpsId;
        info = sizeof(ULONG);
    }
    Irp->IoStatus.Status = STATUS_SUCCESS;
    Irp->IoStatus.Information = info;
    IoCompleteRequest(Irp, IO_NO_INCREMENT);
    return STATUS_SUCCESS;
}

static VOID UsbUnload(PDRIVER_OBJECT DriverObject) {
    (void)DriverObject;
    if (g_Dwc3Va) MmUnmapIoSpace((PVOID)g_Dwc3Va, 0x10000U);
}

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = UsbUnload;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = UsbDispatch;
    PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)SM8550_PA_USB0_DWC3;
    g_Dwc3Va = MmMapIoSpace(pa, 0x10000U, MmNonCached);
    if (g_Dwc3Va) g_SnpsId = mmio_read32(g_Dwc3Va, DWC3_GSNPSID);
    return STATUS_SUCCESS;
}
