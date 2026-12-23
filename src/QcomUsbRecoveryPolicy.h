#pragma once
#include "QcomUsbOrientPolicy.h"

/* Only the orientation worker owns this state after START. Callback notifications
 * coalesce. A burst extension alone must never replenish the reset budget. */
#define USB_HS_START       1U
#define USB_HS_WAKE        2U
#define USB_HS_ATTACH      4U
#define USB_HS_ORIENT      8U
#define USB_DP_CHANGE     16U

#define USB_HS_GRACE_MS       500ULL
#define USB_HS_COOLDOWN_MS   5000ULL
#define USB_HS_MAX_ATTEMPTS     1U

#define USB_PORT_CCS  (1U << 0)
#define USB_PORT_PED  (1U << 1)
#define USB_PORT_OCA  (1U << 3)
#define USB_PORT_PR   (1U << 4)
#define USB_PORT_PP   (1U << 9)
#define USB_PORT_WPR  (1U << 31)

typedef struct {
    uint32_t cmd, sts, p0, p1;
} USB_PORTS;

typedef enum {
    USB_HS_NONE, USB_HS_NO_PED, USB_HS_REPEATER, USB_HS_COLD
} USB_HS_REASON;

typedef struct {
    uint64_t burst_until, since, next_allowed;
    unsigned attempts, pending;
    USB_HS_REASON candidate;
    int disconnected, rearm;
} USB_HS_POLICY;

static inline int usb_xhci_layout_valid(uint32_t cap, uint32_t hcs1)
{
    /* Sheng has exactly two root ports, HS followed by SS. */
    return (cap & 0xffU) == 0x20U && (hcs1 >> 24) == 2U;
}

static inline int usb_xhci_ready(USB_PORTS p)
{
    /* USBCMD HCRST/LHCRST/CSS/CRS, USBSTS HSE/SSS/RSS/SRE/CNR/HCE */
    return !(p.cmd & 0x382U) && !(p.sts & 0x1f04U);
}

static inline int usb_hs_port_safe(USB_PORTS p)
{
    /* Never compete with host reset, save/restore, halt, CNR, over-current,
     * or any enabled link (including U3/selective suspend and resume). */
    return usb_xhci_ready(p) && (p.cmd & 1U) && !(p.sts & 1U) &&
           (p.p0 & (USB_PORT_PP | USB_PORT_PED | USB_PORT_PR |
                    USB_PORT_WPR | USB_PORT_OCA)) == USB_PORT_PP;
}

/* Only the early, halted host can initialize an unpowered, empty port.
 * Live recovery always requires RUN, port power and a settled controller. */
static inline int usb_hs_cold_port(USB_PORTS p)
{
    return usb_xhci_ready(p) && !(p.cmd & 1U) && (p.sts & 1U) &&
           !(p.p0 & (USB_PORT_CCS | USB_PORT_PED | USB_PORT_PR | USB_PORT_WPR | USB_PORT_OCA));
}

/* The orientation worker may resync PIPE3 only while the SS root port is
 * powered, the host is running, and xHCI sees no live link or reset. */
static inline int usb_pipe_resync_safe(USB_PORTS p)
{
    return usb_xhci_ready(p) && (p.cmd & 1U) && !(p.sts & 1U) &&
           (p.p1 & USB_PORT_PP) &&
           !(p.p1 & (USB_PORT_CCS | USB_PORT_PED | USB_PORT_PR | USB_PORT_WPR | USB_PORT_OCA));
}

static inline void usb_hs_extend_burst(USB_HS_POLICY *s, uint64_t now)
{
    s->burst_until = now + QCOMUSB_BURST_WINDOW_MS;
    /* A new attach may arrive during cooldown. Allow its grace interval
     * to finish without shortening the global cooldown. */
    if (s->next_allowed > now && s->next_allowed + USB_HS_GRACE_MS > s->burst_until)
        s->burst_until = s->next_allowed + USB_HS_GRACE_MS;
}

static inline void usb_hs_event(USB_HS_POLICY *s, uint64_t now, unsigned events)
{
    if ((events & (USB_HS_START | USB_HS_WAKE)) ||
        (s->rearm && (events & (USB_HS_ATTACH | USB_HS_ORIENT)))) {
        s->attempts = 0;
        s->rearm = 0;
    }
    /* Never count an unobserved interval or a previous cable's debounce. */
    if (now >= s->burst_until || (events & ~USB_DP_CHANGE)) {
        s->candidate = USB_HS_NONE;
        s->disconnected = 0;
    }
    usb_hs_extend_burst(s, now);
    s->pending |= events & ~USB_DP_CHANGE;
}

static inline USB_HS_REASON usb_hs_sample(USB_HS_POLICY *s, uint64_t now,
                                          USB_PORTS p, int repeater_bad)
{
    if (now >= s->burst_until || !usb_hs_port_safe(p)) {
        if (now < s->burst_until && usb_xhci_ready(p) &&
            (p.p0 & (USB_PORT_CCS | USB_PORT_PED)) == (USB_PORT_CCS | USB_PORT_PED))
            s->rearm = 1;
        s->candidate = USB_HS_NONE;
        s->disconnected = 0;
        return USB_HS_NONE;
    }

    /* Require a stable disconnect before treating another connect as a
     * new attachment. Ignore transient CCS loss caused by our own reset. */
    if (!(p.p0 & USB_PORT_CCS)) {
        if (!s->disconnected) {
            s->disconnected = 1;
            s->since = now;
            s->candidate = USB_HS_NONE;
        }
        if (now - s->since >= USB_HS_GRACE_MS && !repeater_bad)
            s->rearm = 1;
    } else if (s->disconnected) {
        s->disconnected = 0;
        s->candidate = USB_HS_NONE;
    }

    /* CSC is sticky even for detach. Disabled/RxDetect alone is also
     * insufficient. Require continuous CCS without PED or a verified
     * repeater fault. PR belongs to xHCI and always restarts debounce. */
    /* CCS with PED is an enabled live link, not a no-PED fault. Pulsing eUSB2
     * while xHCI owns a HID endpoint can wedge the controller and reboot. */
    USB_HS_REASON reason = ((p.p0 & USB_PORT_CCS) && !(p.p0 & USB_PORT_PED)) ? USB_HS_NO_PED :
                           ((!((p.p0) & USB_PORT_CCS) && repeater_bad) ?
                            USB_HS_REPEATER : USB_HS_NONE);
    if (reason != s->candidate) {
        s->candidate = reason;
        s->since = now;
    }
    if (!reason || now - s->since < USB_HS_GRACE_MS ||
        now < s->next_allowed || s->attempts >= USB_HS_MAX_ATTEMPTS)
        return USB_HS_NONE;
    return reason;
}

static inline void usb_hs_charge(USB_HS_POLICY *s, uint64_t now)
{
    s->rearm = 0;
    ++s->attempts; /* Failed attempts count too. */
    s->next_allowed = now + USB_HS_COOLDOWN_MS;
    s->candidate = USB_HS_NONE;
    s->disconnected = 0;
}
