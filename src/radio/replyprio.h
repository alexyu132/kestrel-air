// The real-time priority the radio's replies are read at (KA_REPLY_PRIO), kept
// between the two things either side of it. Pure, for the host tests; client.c
// applies it.
#pragma once

#define REPLY_PRIO     45
#define REPLY_PRIO_MIN 31   // above the send thread, which waits on it (30, video/video.c)
#define REPLY_PRIO_MAX 49   // below the kernel's SDIO threads, which feed it (50)

// 0: none, the connecting thread's own. Anything else is brought in between, a
// negative one too: a mistake is no way to ask for none (client.c says what it
// was taken as).
static inline int reply_prio(int asked) {
    if (asked == 0) return 0;
    return asked < REPLY_PRIO_MIN ? REPLY_PRIO_MIN : asked > REPLY_PRIO_MAX ? REPLY_PRIO_MAX : asked;
}
