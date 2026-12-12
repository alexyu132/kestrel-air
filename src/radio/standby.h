// Standby / thermal power decision (run 49): the pure core of
// r_standby_thread, so the reason a transition happened is named in the
// log and the table is host-pinned. Behaviour identical to the inline
// version it replaced; only the naming is new.
#ifndef STANDBY_H
#define STANDBY_H

// action: 1 apply normal power, 0 go to low power, -1 nothing to do.
struct standby_decision { int action; const char *reason; };

// flying: armed/flying. hot: thermal back-off latched. standby_mode:
// sys_standby_mode (1 parks while idle). want/cur: asked/applied power
// (mW encoding, cur == low_dbm while parked). low_power: parked now.
// pathb/cur_pathb: second TX path asked/applied. cap/cur_cap: thermal
// TX cap dBm applied (-1 none).
static inline struct standby_decision standby_decide(
        int flying, int hot, int standby_mode, int want, int cur, int low_dbm,
        int low_power, int pathb, int cur_pathb, int cap, int cur_cap) {
    if (flying) {
        if (low_power) return (struct standby_decision){ 1, "flying" };
        if (want != cur) return (struct standby_decision){ 1, "power change" };
        if (pathb != cur_pathb) return (struct standby_decision){ 1, "second path change (bench)" };
        if (cap != cur_cap) return (struct standby_decision){ 1, cap >= 0 ? "thermal cap on" : "thermal cap off" };
        return (struct standby_decision){ -1, "steady" };
    }
    if (!hot && standby_mode == 0) {
        if (low_power) return (struct standby_decision){ 1, "standby mode off" };
        if (want != cur) return (struct standby_decision){ 1, "power change" };
        if (cap != cur_cap) return (struct standby_decision){ 1, "thermal cap off" };
        return (struct standby_decision){ -1, "steady" };
    }
    if (cur == low_dbm && low_power) return (struct standby_decision){ -1, "parked" };
    // Hot on the bench parks whatever sys_standby_mode says - the log must
    // not read as Auto Standby doing it (or as OFF being ignored for free).
    return (struct standby_decision){ 0, hot ? "thermal back-off (bench, standby setting overridden)"
                                             : "auto standby (idle)" };
}

#endif
