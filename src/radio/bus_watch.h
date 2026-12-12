// Radio bus watchdog counter deltas (run 54 audit), pure for the
// host tests. The arlink stats counters only ever count up while
// the same chip firmware runs; a counter that goes backwards means
// the stats were re-based under us (driver reload without an upload
// count move the watchdog can see). The old unsigned subtraction
// read that as billions of new bus errors and exited for a reboot
// on the spot - the opposite of the watchdog's own rule that one
// recovered transfer is not a wedge. A backwards counter now
// re-baselines: delta 0, and the caller logs it once.
#pragma once

static inline unsigned long long bus_counter_delta(unsigned long long now,
                                                   unsigned long long before,
                                                   int *rebased) {
    if (now < before) {
        if (rebased) *rebased = 1;
        return 0;
    }
    if (rebased) *rebased = 0;
    return now - before;
}
