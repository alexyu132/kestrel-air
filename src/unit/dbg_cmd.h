// The air unit's debug commands (UDP 4486, run 56): the pure
// classification core of board.c's dbg_thread, host-pinned. The port is
// unauthenticated (stock's subset: status, set bitrate, ask for
// pairing), so every handled command is logged with its source, and
// unknown commands - one printf per packet before - are counted and
// logged only on the first and every hundredth, so a flood of them
// cannot fill the log. Behaviour is otherwise identical.
#ifndef DBG_CMD_H
#define DBG_CMD_H

enum dbg_cmd {
    DBG_CMD_STATUS,    // 0x82: log mcs/throughput/connected/relay
    DBG_CMD_BITRATE,   // 0x85: set encoder bitrate (needs 2 payload bytes)
    DBG_CMD_PAIR,      // 0x86: ask for pairing
    DBG_CMD_UNKNOWN
};

static inline enum dbg_cmd dbg_cmd_classify(unsigned char b) {
    switch (b) {
    case 0x82: return DBG_CMD_STATUS;
    case 0x85: return DBG_CMD_BITRATE;
    case 0x86: return DBG_CMD_PAIR;
    default:   return DBG_CMD_UNKNOWN;
    }
}

// Unknown-command log cadence: count is the running total including
// this packet. Log the first, then every hundredth (with the total),
// so the flood is visible without one line per packet.
static inline int dbg_unknown_should_log(unsigned long count) {
    return count == 1 || count % 100 == 0;
}

#endif
