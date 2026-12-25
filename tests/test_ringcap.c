#include "check.h"
#include "video/ringcap.h"

// Ring Cap's pure logic (video/ringcap.h): off is today (never pauses,
// nothing stale), a trip pauses and trims at most every 100 ms, the resume
// needs a drained ring and half-cap age, and the chip queue counts only
// past one picture.
void test_ringcap(void) {
    ringcap_state s = {0};
    // Off: no pause however old the head, no stale drop however old.
    CHECK(ringcap_eval(&s, 0, 1000000, 64, 1000000, 1000000) == 0);
    CHECK(!s.paused);
    CHECK(!ringcap_stale(0, 1000000));
    CHECK(ringcap_stale(8, RINGCAP_STALE_US + 1));
    CHECK(!ringcap_stale(8, RINGCAP_STALE_US));

    // At the cap exactly: no trip. Past it: pause and a bitrate trim.
    CHECK(ringcap_eval(&s, 8, 8000, 4, 0, 1000000) == 0);
    CHECK(ringcap_eval(&s, 8, 8001, 4, 0, 1001000) == (RINGCAP_PAUSE | RINGCAP_VENC_DOWN));
    CHECK(s.paused && s.pause_since_us == 1001000);
    // Still backed up: no repeated actions.
    CHECK(ringcap_eval(&s, 8, 20000, 9, 0, 1002000) == 0);
    // Depth down but the head still over half the cap: held.
    CHECK(ringcap_eval(&s, 8, 4001, 1, 0, 1003000) == 0);
    // Depth still over one, age fine: held.
    CHECK(ringcap_eval(&s, 8, 1000, 2, 0, 1004000) == 0);
    // Drained and young: resume.
    CHECK(ringcap_eval(&s, 8, 4000, 1, 0, 1005000) == RINGCAP_RESUME);
    CHECK(!s.paused);
    // A re-trip inside 100 ms pauses without another trim; after it, with.
    CHECK(ringcap_eval(&s, 8, 9000, 4, 0, 1006000) == RINGCAP_PAUSE);
    CHECK(ringcap_eval(&s, 8, 0, 0, 0, 1007000) == RINGCAP_RESUME);
    CHECK(ringcap_eval(&s, 8, 9000, 4, 0, 1101000) == (RINGCAP_PAUSE | RINGCAP_VENC_DOWN));
    // Turned off mid-pause: resumes, then off is inert again.
    CHECK(ringcap_eval(&s, 0, 9000, 4, 0, 1102000) == RINGCAP_RESUME);
    CHECK(ringcap_eval(&s, 0, 9000, 4, 0, 1103000) == 0);

    // Verdict helpers (run 44): allowance is one picture at
    // target (25 Mbps/60 fps = 52083 B), eff age is the sum
    // the cap judges, unknowns read 0.
    CHECK(ringcap_allowance_bytes(25000, 60) == 52083);
    CHECK(ringcap_allowance_bytes(0, 60) == 0);
    CHECK(ringcap_allowance_bytes(25000, 0) == 0);
    CHECK(ringcap_eff_age_us(3000, 2000) == 5000);
    CHECK(ringcap_eff_age_us(-1, 2000) == 2000);
    CHECK(ringcap_eff_age_us(0, 0) == 0);
    // Chip age past the allowance: 2 pictures queued at
    // 25 Mbps/60 is one picture of excess = 16.7 ms.
    CHECK(ringcap_chip_age_us(2 * 52083, 25000, 60) > 16000 &&
          ringcap_chip_age_us(2 * 52083, 25000, 60) < 17500);
    CHECK(ringcap_chip_age_us(52083, 25000, 60) == 0);

    // An empty ring can still trip on the chip term alone, and the chip
    // term holds the resume the same way.
    ringcap_state c = {0};
    CHECK(ringcap_eval(&c, 4, -1, 0, 4001, 2000000) == (RINGCAP_PAUSE | RINGCAP_VENC_DOWN));
    CHECK(ringcap_eval(&c, 4, -1, 0, 2001, 2001000) == 0);
    CHECK(ringcap_eval(&c, 4, -1, 0, 2000, 2002000) == RINGCAP_RESUME);
    // Head and chip ages add.
    CHECK(ringcap_eval(&c, 8, 5000, 3, 3001, 2003000) == RINGCAP_PAUSE);

    // Chip age: one picture at the target rate is free, the excess is
    // charged at that rate. 12000 kbps at 60 fps: a picture is 25000 B,
    // and 12000 more bytes are 8 ms.
    CHECK(ringcap_chip_age_us(0, 12000, 60) == 0);
    CHECK(ringcap_chip_age_us(25000, 12000, 60) == 0);
    CHECK(ringcap_chip_age_us(37000, 12000, 60) == 8000);
    CHECK(ringcap_chip_age_us(100000, 0, 60) == 0);    // unknown target
    CHECK(ringcap_chip_age_us(100000, 12000, 0) == 0);
    CHECK(ringcap_chip_age_us(-1, 12000, 60) == 0);    // no sample

    // The rate's own steps: as counted while pictures come, 100 ms apart
    // while the input is paused and the passes are the resume's 2 ms looks.
    ringcap_pace p = { 0 };
    CHECK(ringcap_step(&p, 0, 5) && ringcap_step(&p, 0, 5));
    CHECK(!ringcap_step(&p, 1, 5 + RINGCAP_STEP_US - 1));
    CHECK(ringcap_step(&p, 1, 5 + RINGCAP_STEP_US));
    // Two that ask in one pass (the own backlog and a relay's): one step.
    int steps = 0;
    p.last_us = 0;
    for (uint64_t t = 1000000; t < 1280000; t += 2000)
        steps += ringcap_step(&p, 1, t) + ringcap_step(&p, 1, t);
    CHECK(steps == 3);          // at once, 100 and 200 ms on: x0.51, not the floor
}
