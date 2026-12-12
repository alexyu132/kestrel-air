// Run 55: config-file migration/persistence guards. A missing file
// gets defaults written; an existing-but-unreadable or corrupt file
// is never overwritten with defaults or a lone new key.
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/stat.h>
#include <unistd.h>

#include "check.h"
#include "app/config.h"
#include "common/json.h"

static void put(const char *path, const char *text) {
    FILE *f = fopen(path, "w");
    if (f) { fputs(text, f); fclose(f); }
}

void test_config(void) {
    char dir[] = "/tmp/kestrel-air-config-XXXXXX";
    CHECK(mkdtemp(dir) != NULL);
    char path[256], peer[256];
    snprintf(path, sizeof(path), "%s/fpv_config.json", dir);
    snprintf(peer, sizeof(peer), "%s/user_cfg.json", dir);
    setenv("KA_CONFIG", path, 1);
    setenv("KA_PEER_CONFIG", peer, 1);

    // Missing: defaults written, -1.
    CHECK(cfg_load() == -1);
    char *doc = json_slurp(path);
    CHECK(doc && strstr(doc, "\"bb_power_mw\": 25"));
    free(doc);

    // Known + unknown + duplicate + non-number: applied, last wins.
    put(path, "{ \"bb_power_mw\": 100, \"bb_power_mw\": 200, "
              "\"newer_stock_key\": 7, \"scenes\": \"x\" }");
    CHECK(cfg_load() == 0);
    CHECK(cfg_get("bb_power_mw", 0) == 200);

    // Not an object: nothing applied, file untouched by the load.
    put(path, "[1,2,3]");
    CHECK(cfg_load() == 0);
    doc = json_slurp(path);
    CHECK(doc && !strcmp(doc, "[1,2,3]"));
    free(doc);

    // A directory where the file should be: unreadable, -2, intact.
    unlink(path);
    CHECK(mkdir(path, 0755) == 0);
    CHECK(cfg_load() == -2);
    struct stat st;
    CHECK(stat(path, &st) == 0 && S_ISDIR(st.st_mode));
    rmdir(path);

    // cfg_json_set keeps other members; corrupt/unreadable refuse.
    put(peer, "{ \"bb_mac_addr_0\": [\"0x01\"], \"keep\": 3 }");
    CHECK(cfg_json_set(peer, "save_candidate_position", "0") == 0);
    doc = json_slurp(peer);
    CHECK(doc && strstr(doc, "\"keep\": 3") && strstr(doc, "save_candidate_position"));
    free(doc);
    put(peer, "not json at all");
    CHECK(cfg_json_set(peer, "bb_mac_addr_0", "[\"0x02\"]") == -1);
    doc = json_slurp(peer);
    CHECK(doc && !strcmp(doc, "not json at all"));
    free(doc);
    unlink(peer);
    CHECK(mkdir(peer, 0755) == 0);
    CHECK(cfg_json_set(peer, "bb_mac_addr_0", "[\"0x02\"]") == -1);
    CHECK(stat(peer, &st) == 0 && S_ISDIR(st.st_mode));
    rmdir(peer);
    // Missing peer file starts an object (first pairing).
    CHECK(cfg_json_set(peer, "bb_mac_addr_0", "[\"0x02\"]") == 0);
    unlink(peer);
    rmdir(dir);
    unsetenv("KA_CONFIG");
    unsetenv("KA_PEER_CONFIG");
}
