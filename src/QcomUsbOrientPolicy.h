#pragma once
/*
 * QcomUsbOrientPolicy.h - Pure C wake/sleep scheduling policy for QcomUsb UsbOrientThread.
 *
 * Eliminates continuous 50 Hz (20 ms) CPU wakeups during Modern Standby / Screen-Off
 * (0 Hz infinite wait) and reduces active idle polling by 96% (50 Hz -> 2 Hz),
 * while preserving <35 ms SuperSpeed orientation flip latency via instant event wakeups
 * from QcomAudio UCSI/Battmgr and DP Alt-Mode callbacks.
 */
#include <stdint.h>

#define QCOMUSB_WAIT_INFINITE       0xFFFFFFFFU
#define QCOMUSB_BURST_POLL_MS       20U
#define QCOMUSB_DP_DEFER_POLL_MS    100U
#define QCOMUSB_IDLE_POLL_MS        500U
#define QCOMUSB_BURST_WINDOW_MS     3000ULL

static inline uint32_t qcomusb_orient_wait_ms(
    int      display_off,
    int      low_power_epoch,
    uint64_t now_ms,
    uint64_t burst_until_ms,
    int      dp_defer_pending)
{
    /* Screen-off or Modern Standby DRIPS: zero timer wakeups (woken instantly by USB/DP callback or Display-ON) */
    if (display_off != 0 || low_power_epoch != 0) {
        return QCOMUSB_WAIT_INFINITE;
    }
    /* Deferred orientation flip waiting for DP Alt-Mode PHY teardown to finish */
    if (dp_defer_pending != 0) {
        return QCOMUSB_DP_DEFER_POLL_MS;
    }
    /* Active 3-second fast window after boot, Display-ON, USB-C attach/detach, or DP Alt-Mode change */
    if (now_ms < burst_until_ms) {
        return QCOMUSB_BURST_POLL_MS;
    }
    /* Steady-state screen-ON fallback (2 Hz vs legacy 50 Hz = 96% fewer wakeups) */
    return QCOMUSB_IDLE_POLL_MS;
}
