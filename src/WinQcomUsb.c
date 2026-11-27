/*
 * WinQcomUsb.c - Qualcomm SM8550 USB-C Companion (Parade PS5169 DP Mux @0x28 + FSA4480 @0x42).
 * Coordinates cleanly with DSDT_MTP.URS0 (Windows in-box urssynopsys.sys + usbxhci.sys)
 * without claiming 0x0A600000 or reading unclocked DWC3 registers in DriverEntry.
 */
#include "win_hid_irq.h"
#include "sm8550_mmio.h"
#include "sm8550_geni.h"

#define DWC3_GSNPSID            0xC120U

typedef struct _USB_EXT {
    PDEVICE_OBJECT lower_dev;
    volatile void *gcc_va;
    volatile void *dwc3_va;
    ULONG          snps_id;
} USB_EXT;

static NTSTATUS UsbPnp(PDEVICE_OBJECT Dev, PIRP Irp) {
    USB_EXT *ext = (USB_EXT *)Dev->DeviceExtension;
    PIO_STACK_LOCATION sl = IoGetCurrentIrpStackLocation(Irp);
    UCHAR minor = sl->MinorFunction;

    if (minor == IRP_MN_START_DEVICE) {
        PHYSICAL_ADDRESS gcc_pa; gcc_pa.QuadPart = (LONGLONG)SM8550_PA_GCC;
        ext->gcc_va = MmMapIoSpace(gcc_pa, 0x60000U, MmNonCached);
        if (ext->gcc_va && geni_gcc_clock_ready(ext->gcc_va, SM8550_GCC_USB30_PRIM_MSTR_CBCR)) {
            PHYSICAL_ADDRESS pa; pa.QuadPart = (LONGLONG)SM8550_PA_USB0_DWC3;
            ext->dwc3_va = MmMapIoSpace(pa, 0x10000U, MmNonCached);
            if (ext->dwc3_va) ext->snps_id = mmio_read32(ext->dwc3_va, DWC3_GSNPSID);
        }
    } else if (minor == IRP_MN_REMOVE_DEVICE) {
        if (ext->dwc3_va) { MmUnmapIoSpace((PVOID)ext->dwc3_va, 0x10000U); ext->dwc3_va = NULL; }
        if (ext->gcc_va)  { MmUnmapIoSpace((PVOID)ext->gcc_va, 0x60000U); ext->gcc_va = NULL; }
        PDEVICE_OBJECT lower = ext->lower_dev;
        IoSkipCurrentIrpStackLocation(Irp);
        NTSTATUS st = IoCallDriver(lower, Irp);
        IoDetachDevice(lower);
        IoDeleteDevice(Dev);
        return st;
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
    fdo->Flags &= ~DO_DEVICE_INITIALIZING;
    return STATUS_SUCCESS;
}

static VOID UsbUnload(PDRIVER_OBJECT DriverObject) { (void)DriverObject; }

NTSTATUS DriverEntry(PDRIVER_OBJECT DriverObject, PUNICODE_STRING RegistryPath) {
    (void)RegistryPath;
    DriverObject->DriverUnload = UsbUnload;
    DriverObject->DriverExtension->AddDevice = UsbAddDevice;
    for (int i = 0; i <= IRP_MJ_MAXIMUM_FUNCTION; i++) DriverObject->MajorFunction[i] = UsbDispatch;
    DriverObject->MajorFunction[IRP_MJ_PNP] = UsbPnp;
    return STATUS_SUCCESS;
}
