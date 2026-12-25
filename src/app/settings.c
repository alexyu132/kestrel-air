#include "app/settings.h"
#include "unit/model.h"

#include <stdio.h>
#include <stdlib.h>
#include <string.h>

// Every KA_* setting, where it is read and what its default is.
static const struct { const char *name, *def, *what; } known[] = {
    { "KA_CONFIG", "/factory/fpv_config.json", "application settings file" },
    { "KA_PEER_CONFIG", "/factory/user_cfg.json", "paired receiver settings file" },
    { "KA_CAMERA_TUNING", "required on AR9311", "source AE tuning file" },
    { "KA_WB_RED", "required on AR9311", "initial ISP red gain (Q8)" },
    { "KA_WB_BLUE", "required on AR9311", "initial ISP blue gain (Q8)" },
    { "KA_WB_ORDER", "required on AR9311", "ISP statistics Bayer order" },
    { "KA_BOARD_TYPE", BOARD_TYPE_FILE, "stock's board type: 482 Lite, 472 Lite+; set by air/start.sh (unit/model.c)" },
    { "KA_FOCUS_QP",   "6",            "Focus Mode on the P1: the outer quarters' QP over the centre's, 1-25 (backends/ar9311/encoder.c)" },
    { "KA_IR",         "on",           "intra refresh; 0: periodic keyframes. P1 Air: on/off only, band/sweep fixed by size+strips (backends/ar9311/encoder.c); Lite: CTU columns (4) or rows (2) per picture (video/encoder.c)" },
    { "KA_IR_MODE",    "1",            "Lite only: intra refresh by rows (0) or columns (1); the P1 picks columns in strips, rows whole" },
    { "KA_IR_QP",      "32",           "Lite only: intra refresh's request_i_qp; no P1 equivalent" },
    { "KA_GOP",        "one sweep",    "Lite only: GOP length, one sweep with intra refresh (17 at 1080p), else 25; P1 GOP is 0 with intra refresh, else the frame rate" },
    { "KA_VBV_MS",     "50",           "P1 Air: the encoder's rate-control buffer, ms (backends/ar9311/encoder.c)" },
    { "KA_CU_RC",      "1",            "P1 Air: rate control by blocks, 0 by pictures" },
    { "KA_SLICE_COUNT", "by size",     "slices a picture (2 above 60 fps, 4 at 60 and below); rows each from the height (video/slices.c)" },
    { "KA_LATINFO",    "1",            "0: leave the header bytes that are ours as the stock app sends them" },
    { "KA_FRAMECLOCK", "1",            "P1 Air, 0: the radio clock off its frame off (radio/frameclock.c, backends/ar9311/platform.c)" },
    { "KA_FRAMECLOCK_TRACE", "",       "a file: each frame-interrupt read of the frame clock, its round trip and offset (radio/frameclock.c)" },
    { "KA_LD_LINES",   "64 / 128",     "VPSS low delay, lines (128 with intra refresh) (camera/pipeline.c)" },
    { "KA_REPLY_PRIO", "45",           "real-time priority of the thread the radio's replies come through, 31-49; 0: none, as before (radio/client.c)" },
    { "KA_WRITE_BATCH", "1",           "0: a slice over one write waits for each write's reply, as before (radio/client.c)" },
    { "KA_BW40",       "0",            "1: widen the video link to 40 MHz on its own (radio/bandwidth.c)" },
    { "KA_STRATEGY",   "the ground's", "video_strategy, whatever the ground's INIT_CFG says (app/config.c)" },
    { "KA_DUMP",       "off",          "file: the first KA_DUMP_KB KiB sent, as an Annex-B stream (video/video.c)" },
    { "KA_DUMP_KB",    "8192",         "how much KA_DUMP keeps" },
    { "KA_EARLY_STRIP_FRAC", "650",    "Early Strip fraction, per mille, until the ground sets it (backends/ar9311/encoder.c)" },
    { "KA_EARLY_ROW",  "64/90 height", "whole-picture early mark row (backends/ar9311/encoder.c)" },
    { "KA_SENSOR",     "sc231ai",      "the sensor driver the launcher found (backends/ar9311/pipeline.c)" },
    { "KA_READY_FILE", "",             "a file written once camera+radio are up (app/app.c)" },
    { "KA_LOGSTREAM_DIR", "/run/kestrel-air", "bench/test override only: directory holding previous.log/current.log for the log stream; loud in the log when set (ground/logstream.c, C24)" },
};

// Deleted controls' env overrides (run 97 prune): setting one must
// not revive anything - it is named and ignored at start-up, and
// nothing reads it. The standard state runs regardless.
static const char *pruned_env[] = {
    "KA_RDO_SKIP", "KA_LOOP_FILTER_OFF", "KA_STRIP_SHAPE",
    "KA_STRIP_GEOM", "KA_SEARCH_PRUNE", "KA_STRIP_OVERLAP",
    "KA_CHROMA_QP",
};
int settings_pruned_env(const char *name) {
    for (unsigned i = 0; i < sizeof(pruned_env) / sizeof(*pruned_env); i++)
        if (!strcmp(name, pruned_env[i])) return 1;
    return 0;
}
#define NKNOWN ((int)(sizeof(known) / sizeof(known[0])))

const char *env_str(const char *name) {
    const char *v = getenv(name);
    return v && *v ? v : NULL;
}

int env_int(const char *name, int def) {
    const char *v = env_str(name);
    if (!v) return def;
    // Whole value or the default, said once here (run 45): atoi read
    // "4x" as 4 and "x" as 0, so a typo in the start script became a
    // nearby setting (or zero) with nothing in the log.
    char *end = NULL;
    const long n = strtol(v, &end, 10);
    if (!end || *end) {
        static const char *warned;   // once per setting, not per call
        if (warned != name) {
            warned = name;
            printf("settings: %s=%s is not a number - using %d\n", name, v, def);
        }
        return def;
    }
    return (int)n;
}

void settings_log(void) {
    extern char **environ;
    for (char **e = environ; *e; e++) {
        if (strncmp(*e, "KA_", 3)) continue;
        size_t n = strcspn(*e, "=");
        int k = 0;
        while (k < NKNOWN && (strlen(known[k].name) != n || strncmp(*e, known[k].name, n))) k++;
        if (k < NKNOWN) printf("settings: %s (default %s): %s\n", *e, known[k].def, known[k].what);
        else {
            char name[64];
            snprintf(name, sizeof(name), "%.*s", (int)n, *e);
            if (settings_pruned_env(name))
                printf("settings: %s: pruned (run 97) - ignored, the standard state runs\n", *e);
            else
                printf("settings: %.*s: not a setting kestrel-air knows - ignored\n", (int)n, *e);
        }
    }
}
