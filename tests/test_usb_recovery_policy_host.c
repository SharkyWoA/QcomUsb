#include <assert.h>
#include <stdio.h>
#include "QcomUsbRecoveryPolicy.h"

static const USB_PORTS stuck = {0x2005, 0, USB_PORT_PP | USB_PORT_CCS, 0x002802a0};
static const USB_PORTS empty = {0x2005, 0, USB_PORT_PP | (5U << 5) | (1U << 17), 0};

static void test_guards(void)
{
    assert(usb_xhci_layout_valid(0x01100020, 0x02000010));
    assert(!usb_xhci_layout_valid(0x01100040, 0x02000010));
    assert(!usb_xhci_layout_valid(0x01100020, 0x01000010));
    assert(!usb_xhci_layout_valid(0xffffffff, 0xffffffff));
    assert(usb_hs_port_safe(stuck));
    USB_PORTS orient = stuck;
    orient.p1 = USB_PORT_PP;
    assert(usb_pipe_resync_safe(orient));
    orient.p1 |= USB_PORT_CCS;
    assert(!usb_pipe_resync_safe(orient));
    orient.p1 = USB_PORT_PP | USB_PORT_PED;
    assert(!usb_pipe_resync_safe(orient));
    orient = stuck;
    USB_PORTS p = stuck;
    p.cmd = 0;
    assert(!usb_hs_port_safe(p));
    p.sts = 1;
    assert(!usb_hs_cold_port(p)); /* still connected */
    p.p0 = 0;
    assert(usb_hs_cold_port(p));
    p.sts |= 1U << 11;
    assert(!usb_hs_cold_port(p));
    assert(!usb_hs_cold_port(empty));
    for (unsigned i = 0; i < 32; ++i) {
        p = stuck;
        p.cmd |= 1U << i;
        if ((1U << i) & 0x382U) assert(!usb_hs_port_safe(p));
        p = stuck;
        p.sts |= 1U << i;
        if ((1U << i) & 0x1f05U) assert(!usb_hs_port_safe(p));
        p = stuck;
        p.p0 ^= 1U << i;
        if ((1U << i) & (USB_PORT_PED | USB_PORT_PR | USB_PORT_WPR | USB_PORT_OCA | USB_PORT_PP))
            assert(!usb_hs_port_safe(p));
    }

    for (unsigned pls = 0; pls < 16; ++pls) {
        USB_HS_POLICY s = {0};
        usb_hs_event(&s, 0, USB_HS_WAKE);
        p = stuck;
        p.p0 |= USB_PORT_PED | (pls << 5);
        assert(!usb_hs_sample(&s, 0, p, 1));
        assert(!usb_hs_sample(&s, 1500, p, 1));
        p.p0 &= ~USB_PORT_PED;
        assert(!usb_hs_sample(&s, 1600, p, 0));
        assert(usb_hs_sample(&s, 2100, p, 0) == USB_HS_NO_PED);
    }
}

static void test_enumeration(void)
{
    USB_HS_POLICY s = {0};
    USB_PORTS p = stuck;
    usb_hs_event(&s, 0, USB_HS_START);
    assert(!usb_hs_sample(&s, 0, p, 0));
    p.p0 |= USB_PORT_PR;
    assert(!usb_hs_sample(&s, 100, p, 0));
    p.p0 = stuck.p0 | USB_PORT_PED;
    assert(!usb_hs_sample(&s, 180, p, 0));
    assert(!usb_hs_sample(&s, 800, p, 0));
    assert(!usb_hs_sample(&s, 900, empty, 0));
    assert(!usb_hs_sample(&s, 1500, empty, 0)); /* stale CSC */
    p.p0 = stuck.p0 | USB_PORT_PR;
    assert(!usb_hs_sample(&s, 1550, p, 0));
    assert(!usb_hs_sample(&s, 2200, p, 0));
    assert(!usb_hs_sample(&s, 2300, stuck, 0));
    assert(!usb_hs_sample(&s, 2799, stuck, 0));
    assert(usb_hs_sample(&s, 2800, stuck, 0) == USB_HS_NO_PED);
    assert(!usb_hs_sample(&s, 3000, stuck, 0));
}

static void test_budget(void)
{
    USB_HS_POLICY s = {0};
    usb_hs_event(&s, 0, USB_HS_ATTACH);
    assert(s.pending == USB_HS_ATTACH); /* same orientation */
    assert(!usb_hs_sample(&s, 0, stuck, 0));
    assert(usb_hs_sample(&s, 500, stuck, 0) == USB_HS_NO_PED);
    usb_hs_charge(&s, 500);
    for (unsigned i = 1; i <= 100; ++i) {
        unsigned t = i * 1000;
        usb_hs_event(&s, t, USB_HS_ATTACH | USB_HS_ORIENT | USB_DP_CHANGE);
        assert(!usb_hs_sample(&s, t, stuck, 0));
        assert(!usb_hs_sample(&s, t + 700, stuck, 0));
        assert(s.attempts == 1);
    }
    assert(!usb_hs_sample(&s, 101000, empty, 0));
    assert(!usb_hs_sample(&s, 101500, empty, 0));
    usb_hs_event(&s, 101600, USB_HS_ATTACH);
    assert(!usb_hs_sample(&s, 101600, stuck, 0));
    assert(usb_hs_sample(&s, 102100, stuck, 0) == USB_HS_NO_PED);
    usb_hs_charge(&s, 102100);
    usb_hs_event(&s, 102200, USB_HS_WAKE);
    assert(!usb_hs_sample(&s, 102200, empty, 1));
    assert(!usb_hs_sample(&s, 107099, empty, 1));
    assert(usb_hs_sample(&s, 107100, empty, 1) == USB_HS_REPEATER);
    assert(!usb_hs_sample(&s, 107101, stuck, 1)); /* fresh CCS gets full grace */
    assert(!usb_hs_sample(&s, 107500, stuck, 1));
    usb_hs_event(&s, 300000, USB_HS_ATTACH);
    assert(!usb_hs_sample(&s, 300000, stuck, 0)); /* idle time doesn't count */
    assert(!usb_hs_sample(&s, 300499, stuck, 0));
    assert(usb_hs_sample(&s, 300500, stuck, 0) == USB_HS_NO_PED);
}

int main(void)
{
    test_guards();
    test_enumeration();
    test_budget();
    puts("[PASS] USB HS recovery policy");
    return 0;
}
