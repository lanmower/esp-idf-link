#include <algorithm>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <dirent.h>
#include <string>
#include <sys/stat.h>
#include <unistd.h>

#include "esp_http_server.h"
#include "esp_spiffs.h"

bool witness_mounted = true;
static bool witness_flush_fails = false;
static std::string witness_root;

static std::string witness_path(const char* path) {
    if (strncmp(path, "/spiffs", 7) == 0) return witness_root + (path + 7);
    return path;
}
static FILE* witness_fopen(const char* path, const char* mode) { return fopen(witness_path(path).c_str(), mode); }
static int witness_fclose(FILE* f) {
    const int rc = fclose(f);
    return witness_flush_fails ? EOF : rc;
}
static int witness_remove(const char* path) { return remove(witness_path(path).c_str()); }
static DIR* witness_opendir(const char* path) {
    return witness_mounted ? opendir(witness_path(path).c_str()) : nullptr;
}

#define fopen witness_fopen
#define fclose witness_fclose
#define remove witness_remove
#define opendir witness_opendir
#include "../main/network_midi.cpp"
#undef fopen
#undef fclose
#undef remove
#undef opendir

static int failures = 0;

static void check(const char* name, bool ok) {
    std::printf("%s: %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++failures;
}

static std::string read_clip(const std::string& name) {
    FILE* f = fopen((witness_root + "/loops/" + name).c_str(), "rb");
    if (!f) return "<absent>";
    char buf[256];
    const size_t n = fread(buf, 1, sizeof buf, f);
    fclose(f);
    return std::string(buf, n);
}

int main(int argc, char** argv) {
    if (argc != 2) return 2;
    witness_root = argv[1];
    mkdir((witness_root + "/loops").c_str(), 0700);
    network_midi_init();

    check("POST /upload/a.mid stores the body", witness_dispatch(HTTP_POST, "/upload/a.mid", "clip-a") == 200
          && read_clip("a.mid") == "clip-a");
    check("a query string is not part of the clip name",
          witness_dispatch(HTTP_POST, "/upload/q.mid?x=1", "clip-q") == 200 && read_clip("q.mid") == "clip-q");
    check("a nested name is rejected", witness_dispatch(HTTP_POST, "/upload/x/y.mid", "z") == 400);
    check("a parent name is rejected", witness_dispatch(HTTP_POST, "/upload/..", "z") == 400);
    check("an empty name is rejected", witness_dispatch(HTTP_POST, "/upload/", "z") == 400);
    check("an empty name before a query is rejected", witness_dispatch(HTTP_POST, "/upload/?a", "z") == 400);
    check("an overlong name is rejected",
          witness_dispatch(HTTP_POST, "/upload/" + std::string(600, 'n'), "z") == 400);
    check("a body over free storage is rejected",
          witness_dispatch(HTTP_POST, "/upload/big.mid", std::string(100001, 'b')) == 413);

    witness_flush_fails = true;
    const int flush_status = witness_dispatch(HTTP_POST, "/upload/f.mid", "clip-f");
    witness_flush_fails = false;
    check("a failed flush at close reports 500 and keeps no file",
          flush_status == 500 && read_clip("f.mid") == "<absent>");

    witness_dispatch(HTTP_POST, "/upload/keep.mid.txt", "keep");
    witness_dispatch(HTTP_POST, "/upload/gone.mid", "gone");
    check("POST /clear succeeds", witness_dispatch(HTTP_POST, "/clear", "") == 200);
    check("POST /clear deletes .mid clips", read_clip("gone.mid") == "<absent>" && read_clip("a.mid") == "<absent>");
    check("POST /clear keeps a name that only contains .mid", read_clip("keep.mid.txt") == "keep");

    witness_mounted = false;
    check("unmounted upload answers 503", witness_dispatch(HTTP_POST, "/upload/m.mid", "m") == 503);
    check("unmounted clear answers 503", witness_dispatch(HTTP_POST, "/clear", "") == 503);
    witness_mounted = true;

    check("GET /info answers", witness_dispatch(HTTP_GET, "/info", "") == 200);

    std::printf("NETWORK MIDI WITNESS: %s\n", failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}
