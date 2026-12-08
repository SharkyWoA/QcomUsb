#include <assert.h>
#include <stdio.h>
#include "QcomUsbOrientPolicy.h"

int main(void) {
    /* 1. Display OFF or Modern Standby LPE -> 0 Hz infinite wait regardless of burst/defer */
    assert(qcomusb_orient_wait_ms(1, 0, 100ULL, 3100ULL, 0) == QCOMUSB_WAIT_INFINITE);
    assert(qcomusb_orient_wait_ms(0, 1, 100ULL, 3100ULL, 1) == QCOMUSB_WAIT_INFINITE);
    assert(qcomusb_orient_wait_ms(1, 1, 5000ULL, 0ULL, 0)   == QCOMUSB_WAIT_INFINITE);

    /* 2. Display ON + burst window active -> 20 ms fast SuperSpeed flip check */
    assert(qcomusb_orient_wait_ms(0, 0, 0ULL, 3000ULL, 0)    == QCOMUSB_BURST_POLL_MS);
    assert(qcomusb_orient_wait_ms(0, 0, 2999ULL, 3000ULL, 0) == QCOMUSB_BURST_POLL_MS);

    /* 3. Display ON + burst expired -> 500 ms low-wake steady fallback (2 Hz) */
    assert(qcomusb_orient_wait_ms(0, 0, 3000ULL, 3000ULL, 0) == QCOMUSB_IDLE_POLL_MS);
    assert(qcomusb_orient_wait_ms(0, 0, 99999ULL, 3000ULL, 0) == QCOMUSB_IDLE_POLL_MS);

    /* 4. DP Alt-Mode PHY coexistence defer pending -> 100 ms recheck (even past burst) */
    assert(qcomusb_orient_wait_ms(0, 0, 5000ULL, 3000ULL, 1) == QCOMUSB_DP_DEFER_POLL_MS);
    assert(qcomusb_orient_wait_ms(0, 0, 100ULL, 3000ULL, 1)  == QCOMUSB_DP_DEFER_POLL_MS);

    printf("[PASS] test_usb_orient_policy_host: ALL QcomUsb power policy assertions passed!\n");
    return 0;
}
