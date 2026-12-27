#include "link_sync.cpp"

#include "bass_engine.h"
#include "input_handler.h"
#include "io_helpers.h"
#include "state_machine.h"

#include <sys/wait.h>

#include <cstdarg>
#include <random>
#include <set>
#include <string>

int64_t  g_sim_now_us = 1000000;
uint16_t g_sim_touch[10] = {1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000, 1000};
int      g_sim_adc[10] = {};
std::vector<SimByte> g_sim_uart;
std::vector<SimTimer*> g_sim_timers;

std::unique_ptr<ableton::Link> g_link;

#include "diag_defs.inc"

int  wifi_timeline_json(char*, unsigned) { return 0; }
bool wifi_is_ap_active() { return false; }
void wifi_log_peer_loss_state() {}

namespace {

constexpr int kPadChannel[NUM_TOUCH_PADS] = {TOUCH_PAD_1, TOUCH_PAD_ARP, TOUCH_PAD_REV, TOUCH_PAD_FILT};

enum Mode { MODE_TRANSPORT, MODE_CHAOS, MODE_FILL_WHILE_STOPPED, MODE_COUNT };

struct Oracle {
    uint32_t seed = 0;
    Mode     mode = MODE_TRANSPORT;
    std::set<std::string> failed;
    size_t   read = 0;
    uint8_t  status = 0;
    std::vector<uint8_t> data;
    std::vector<uint8_t> previousMessage;
    int64_t  lastClockUs = -1;
    int64_t  disturbedUntilUs = 0;
    bool     awaitingDownbeat = false;
    std::multiset<int> sounding;
    uint32_t clocks = 0;
    uint32_t starts = 0;
    uint32_t noteOns = 0;

    void fail(const std::string& what, const char* fmt, ...) __attribute__((format(printf, 3, 4))) {
        if (!failed.insert(what).second) return;
        va_list args;
        va_start(args, fmt);
        std::printf("FAIL seed %u mode %d t=%.4fs %s: ", seed, (int)mode, g_sim_now_us / 1e6, what.c_str());
        std::vprintf(fmt, args);
        std::printf("\n");
        va_end(args);
    }

    static size_t dataLength(uint8_t statusByte) {
        if (statusByte == MIDI_SONG_POSITION_POINTER) return 2;
        const uint8_t kind = statusByte & 0xF0;
        if (kind == 0x80 || kind == 0x90 || kind == 0xA0 || kind == 0xB0 || kind == 0xE0) return 2;
        if (kind == 0xC0 || kind == 0xD0) return 1;
        return 0;
    }

    void clock(int64_t atUs) {
        ++clocks;
        if (lastClockUs >= 0 && atUs - lastClockUs < 2000 && atUs > disturbedUntilUs) {
            fail("duplicate-clock", "two F8 %lld us apart", (long long)(atUs - lastClockUs));
        }
        lastClockUs = atUs;
        if (awaitingDownbeat) {
            awaitingDownbeat = false;
            const double beat = g_link->state.beatAtTime(std::chrono::microseconds(atUs), PHRASE_BEATS);
            const double off = beat - std::round(beat / PHRASE_BEATS) * PHRASE_BEATS;
            if (atUs > disturbedUntilUs && std::fabs(off * 24.0) > 0.4) {
                fail("start-off-downbeat", "first F8 after Start/Continue is %.2f pulses from the phrase boundary",
                     off * 24.0);
            }
        }
    }

    void message(const std::vector<uint8_t>& m) {
        const uint8_t kind = m[0] & 0xF0;
        if (m[0] == MIDI_START || m[0] == MIDI_CONTINUE) {
            ++starts;
            awaitingDownbeat = true;
            if (previousMessage.empty() || previousMessage[0] != MIDI_SONG_POSITION_POINTER) {
                fail("start-without-spp", "previous message status %02x",
                     previousMessage.empty() ? 0 : previousMessage[0]);
            } else {
                const int units = previousMessage[1] | (previousMessage[2] << 7);
                if (units % (64 * 4) > 1) fail("spp-off-boundary", "SPP %d units", units);
            }
        }
        if (m[0] == MIDI_STOP) awaitingDownbeat = false;
        if (kind == 0x90 && m.size() == 3 && m[2] > 0) {
            ++noteOns;
            sounding.insert(m[1]);
            if (sounding.size() > 24) fail("note-pileup", "%zu notes sounding", sounding.size());
        }
        if (kind == 0x80 || (kind == 0x90 && m.size() == 3 && m[2] == 0)) {
            auto it = sounding.find(m[1]);
            if (it != sounding.end()) sounding.erase(it);
        }
        if (m[0] == 0xB0 && m[1] == 123) sounding.clear();
        previousMessage = m;
    }

    void consume() {
        for (; read < g_sim_uart.size(); ++read) {
            const uint8_t byte = g_sim_uart[read].byte;
            if (byte >= 0xF8) {
                if (byte == MIDI_TIMING_CLOCK) clock(g_sim_uart[read].us);
                else message({byte});
                continue;
            }
            if (byte & 0x80) {
                if (status != 0) fail("truncated-message", "status %02x interrupted %02x", byte, status);
                status = byte;
                data.clear();
            } else {
                if (status == 0) { fail("orphan-data", "data %02x", byte); continue; }
                data.push_back(byte);
            }
            if (status != 0 && data.size() == dataLength(status)) {
                std::vector<uint8_t> m{status};
                m.insert(m.end(), data.begin(), data.end());
                status = 0;
                message(m);
            }
        }
    }
};

struct Device {
    bool wasConnected = false;
    bool forceStart = false;
    bool wasPlaying = false;
    int64_t startWaitUs = 0;
    InputEvent input{};
    uint32_t inputTick = 0;

    void boot() {
        init_uart_midi();
        link_sync_send_boot_panic();
        init_adc();
        init_touch_pads();
        setup_buzzer();
        initialize_inputs();
        init_link_timer((TaskHandle_t)1);
        g_link = std::make_unique<ableton::Link>(120.0);
        startWaitUs = g_sim_now_us;
    }

    void wake() {
        link_service_clock(g_sim_now_us);
        midi_bulk_pump();
        if (link_consume_session_reset()) g_link->peers = 0;
        const auto time = g_link->clock().micros();
        const auto state = g_link->captureAppSessionState();
        handle_link_sync(wasConnected, startWaitUs, forceStart, wasPlaying, state, time);
        if (inputTick++ % 8 == 0) {
            update_input_state(input);
        } else {
            input.timestamp_us = g_sim_now_us;
            for (int i = 0; i < NUM_POTS; ++i) input.pot_moved[i] = false;
        }
        process_state_event(input, state, time);
    }
};

struct PadPlan { int64_t downUs; int64_t upUs; };

uint32_t checkPotExtremes() {
    uint32_t failures = 0;
    InputEvent event{};
    int reported = -1;
    auto settle = [&](int raw, int wakes) {
        g_sim_adc[POT_ADC_CHANNEL_1] = raw;
        for (int i = 0; i < wakes; ++i) {
            update_input_state(event);
            if (event.pot_moved[0]) reported = event.pot_value[0];
        }
    };
    init_adc();
    for (int start = 2040; start <= 2072; start += 32) {
        for (int end : {0, MIDI_VALUE_MAX}) {
            settle(start, 40);
            const int target = end == 0 ? 0 : ADC_RAW_MAX;
            for (int raw = start; raw != target; raw += std::clamp(target - raw, -8, 8)) settle(raw, 4);
            settle(target, 40);
            if (reported != end) {
                std::printf("FAIL pot swept slowly to %d reports %d\n", end, reported);
                ++failures;
            }
        }
    }
    return failures;
}

uint32_t checkGestureStart() {
    uint32_t failures = 0;
    Device device;
    device.boot();
    auto state = g_link->captureAppSessionState();
    InputEvent event{};
    auto drain = [&] { for (int i = 0; i < 4000; ++i) midi_bulk_pump(); };
    auto call = [&](unsigned pads) {
        event.timestamp_us = g_sim_now_us;
        for (int i = 0; i < NUM_TOUCH_PADS; ++i) event.pad_held[i] = (pads >> i) & 1u;
        process_state_event(event, state, std::chrono::microseconds(g_sim_now_us));
    };
    auto hold = [&](unsigned pads, int64_t durationUs) {
        for (const int64_t end = g_sim_now_us + durationUs; g_sim_now_us < end;) {
            g_sim_now_us = std::min<int64_t>(end, g_sim_now_us + 2000);
            call(pads);
        }
    };
    auto idle = [&] {
        hold(0, 400000);
        g_bassEngine.stop();
        drain();
        state.forceBeatAtTime(0.0, std::chrono::microseconds(g_sim_now_us), LINK_QUANTUM);
    };
    auto noteCount = [&](size_t from, uint8_t kind) {
        uint32_t count = 0;
        for (size_t i = from; i + 2 < g_sim_uart.size(); ++i) {
            if ((g_sim_uart[i].byte & 0xF0) == kind && (kind != 0x90 || g_sim_uart[i + 2].byte > 0)) ++count;
        }
        return count;
    };
    auto expect = [&](bool ok, const char* what, long detail) {
        if (ok) return;
        std::printf("FAIL gesture: %s (%ld)\n", what, detail);
        ++failures;
    };

    for (int pad = 0; pad < NUM_TOUCH_PADS; ++pad) {
        idle();
        const size_t from = g_sim_uart.size();
        call(1u << pad);
        const bool active = g_bassEngine.isActive();
        drain();
        expect(active, "a single tap does not start the sequencer on the press", pad);
        expect(noteCount(from, 0x90) > 0, "the first note of a single tap is not sent on the press", pad);
    }
    for (long gapUs : {0L, 2000L, 30000L, 60000L, 140000L}) {
        idle();
        const size_t from = g_sim_uart.size();
        if (gapUs > 0) {
            call(1u);
            hold(1u, gapUs - 2000);
            g_sim_now_us += 2000;
        }
        call(3u);
        expect(!g_bassEngine.isActive(), "a two-pad fill leaves the sequencer running, pads apart us", gapUs);
        drain();
        const size_t landed = g_sim_uart.size();
        hold(3u, 1000000);
        hold(0, 1000000);
        drain();
        expect(!g_bassEngine.isActive(), "the sequencer runs after a fill is released, pads apart us", gapUs);
        expect(noteCount(landed, 0x90) == 0, "notes keep sounding after the second pad lands, pads apart us", gapUs);
        expect(noteCount(from, 0x90) == noteCount(from, 0x80), "a retracted start leaves a note on, pads apart us",
               gapUs);
    }
    idle();
    call(1u);
    hold(1u, 500000);
    hold(3u, 200000);
    hold(0, 100000);
    expect(g_bassEngine.isActive(), "a fill added to a sequencer started earlier stops it", 500000);
    return failures;
}

void runSeed(uint32_t seed) {
    std::mt19937 rng(seed);
    auto uniform = [&](int64_t lo, int64_t hi) { return lo + (int64_t)(rng() % (uint64_t)(hi - lo + 1)); };
    auto chance = [&](double p) { return (rng() % 1000000) < p * 1000000; };

    Oracle oracle;
    oracle.seed = seed;
    oracle.mode = static_cast<Mode>(seed % MODE_COUNT);
    Device device;
    g_sim_adc[POT_ADC_CHANNEL_1] = (int)uniform(0, 4095);
    g_sim_adc[POT_ADC_CHANNEL_2] = (int)uniform(0, 4095);
    device.boot();
    ltmpPublishTempo(s_ltmpRequest, s_ltmpGate, (double)uniform(60, 200));

    const int64_t endUs = g_sim_now_us + (oracle.mode == MODE_FILL_WHILE_STOPPED ? 12000000 : 90000000);
    int64_t nextPeerUs = g_sim_now_us + uniform(100000, 6000000);
    int64_t nextEventUs = g_sim_now_us + uniform(10000000, 20000000);
    int64_t nextPadUs = g_sim_now_us + uniform(200000, 2000000);
    PadPlan pads[NUM_TOUCH_PADS] = {};
    int potTarget[2] = {g_sim_adc[POT_ADC_CHANNEL_1], g_sim_adc[POT_ADC_CHANNEL_2]};

    while (g_sim_now_us < endUs) {
        int64_t step = 250 + uniform(0, 30);
        if (oracle.mode == MODE_CHAOS && chance(0.00002)) {
            step = uniform(2000, 120000);
            oracle.disturbedUntilUs = g_sim_now_us + step + 100000;
        }
        g_sim_now_us += step;
        for (SimTimer* t : g_sim_timers) {
            if (t->armed && t->due <= g_sim_now_us) { t->armed = false; t->callback(t->arg); }
        }

        if (oracle.mode != MODE_FILL_WHILE_STOPPED && g_sim_now_us >= nextPeerUs) {
            nextPeerUs = g_sim_now_us + uniform(1000, 12000000);
            g_link->peers = g_link->peers ? (chance(0.5) ? 0 : 2) : 1;
        }
        if (oracle.mode == MODE_CHAOS && g_sim_now_us >= nextEventUs) {
            nextEventUs = g_sim_now_us + uniform(100000, 8000000);
            switch (uniform(0, 3)) {
                case 0: ltmpPublishTempo(s_ltmpRequest, s_ltmpGate, (double)uniform(20, 300)); break;
                case 1: ltmpPublishPhase(s_ltmpRequest, s_ltmpGate, g_sim_now_us - uniform(0, 3000000), 16.0); break;
                case 2: {
                    const auto at = std::chrono::microseconds(g_sim_now_us);
                    g_link->state.forceBeatAtTime(
                        g_link->state.beatAtTime(at, LINK_QUANTUM) + uniform(-4000, 4000) / 1000.0, at, LINK_QUANTUM);
                    break;
                }
                default: link_request_session_reset(); break;
            }
            oracle.disturbedUntilUs = g_sim_now_us + 100000;
        }

        if (g_sim_now_us >= nextPadUs) {
            nextPadUs = g_sim_now_us + uniform(400000, 3000000);
            int count = 1;
            if (oracle.mode == MODE_FILL_WHILE_STOPPED) count = (int)uniform(2, 3);
            else if (oracle.mode == MODE_CHAOS) count = chance(0.05) ? 4 : (int)uniform(1, 3);
            const int first = (int)uniform(0, 3);
            const int64_t length = chance(0.3) ? uniform(30000, 150000) : uniform(150000, 2500000);
            for (int i = 0; i < count; ++i) {
                PadPlan& plan = pads[(first + i) % NUM_TOUCH_PADS];
                plan.downUs = g_sim_now_us + uniform(0, 25000);
                plan.upUs = g_sim_now_us + 25000 + length + uniform(0, 25000);
            }
            if (oracle.mode == MODE_CHAOS && chance(0.3)) nextPadUs = g_sim_now_us + uniform(80000, 300000);
        }
        for (int i = 0; i < NUM_TOUCH_PADS; ++i) {
            const bool down = g_sim_now_us >= pads[i].downUs && g_sim_now_us < pads[i].upUs;
            g_sim_touch[kPadChannel[i]] = down ? 300 : 1000;
        }
        for (int d = 0; d < 2; ++d) {
            if (chance(0.0002)) potTarget[d] = chance(0.3) ? (chance(0.5) ? 0 : 4095) : (int)uniform(0, 4095);
            int& value = g_sim_adc[d == 0 ? POT_ADC_CHANNEL_1 : POT_ADC_CHANNEL_2];
            value += std::clamp(potTarget[d] - value, -6, 6);
        }

        device.wake();
        oracle.consume();
        if (oracle.mode == MODE_FILL_WHILE_STOPPED && g_bassEngine.isActive()) {
            int held = 0;
            for (int i = 0; i < NUM_TOUCH_PADS; ++i) held += device.input.pad_held[i] ? 1 : 0;
            if (held >= 2) oracle.fail("chord-left-running", "%d pads held and the sequencer runs", held);
        }
    }

    if (oracle.mode == MODE_FILL_WHILE_STOPPED) {
        if (g_bassEngine.isActive()) oracle.fail("chord-left-running", "%s", "running after the last chord");
        for (int i = 0; i < 4000; ++i) midi_bulk_pump();
        oracle.consume();
        if (!oracle.sounding.empty()) oracle.fail("fill-stuck-note", "%zu notes left on", oracle.sounding.size());
    }
    g_bassEngine.stop();
    for (int i = 0; i < 4000; ++i) { g_sim_now_us += 250; midi_bulk_pump(); }
    oracle.consume();
    if (!oracle.sounding.empty()) oracle.fail("stuck-note", "%zu notes left sounding", oracle.sounding.size());
    std::printf("STATS %d %u %u %u %zu\n", (int)oracle.mode, oracle.clocks, oracle.starts, oracle.noteOns,
                oracle.failed.size());
    std::fflush(stdout);
}

}

int main(int argc, char** argv) {
    const uint32_t first = argc > 2 ? (uint32_t)std::strtoul(argv[2], nullptr, 10) : 1;
    const uint32_t seeds = argc > 1 ? (uint32_t)std::strtoul(argv[1], nullptr, 10) : 36;
    uint32_t failedSeeds = 0;
    const uint32_t potFailures = checkPotExtremes();
    uint64_t clocks = 0, starts = 0, noteOns = 0;
    std::vector<std::pair<uint32_t, FILE*>> running;
    std::fflush(stdout);
    auto reap = [&](std::pair<uint32_t, FILE*> child) {
        char line[512];
        bool finished = false;
        while (std::fgets(line, sizeof line, child.second)) {
            int mode;
            unsigned c, s, n, f;
            if (std::sscanf(line, "STATS %d %u %u %u %u", &mode, &c, &s, &n, &f) == 5) {
                clocks += c;
                starts += s;
                noteOns += n;
                if (f) ++failedSeeds;
                finished = true;
            } else {
                std::fputs(line, stdout);
            }
        }
        std::fclose(child.second);
        if (!finished) {
            std::printf("FAIL seed %u crashed\n", child.first);
            ++failedSeeds;
        }
    };
    for (uint32_t seed = first; seed < first + seeds; ++seed) {
        std::fflush(stdout);
        int fds[2];
        if (pipe(fds) != 0) return 2;
        const pid_t pid = fork();
        if (pid < 0) return 2;
        if (pid == 0) {
            close(fds[0]);
            dup2(fds[1], 1);
            dup2(fds[1], 2);
            runSeed(seed);
            _exit(0);
        }
        close(fds[1]);
        running.push_back({seed, fdopen(fds[0], "r")});
        if (running.size() >= 4) {
            reap(running.front());
            running.erase(running.begin());
        }
    }
    for (auto& child : running) reap(child);
    while (wait(nullptr) > 0) {}
    const uint32_t gestureFailures = checkGestureStart();
    std::printf("device sim: %u seeds, %u failed, %llu F8, %llu Start/Continue, %llu note-on\n", seeds, failedSeeds,
                (unsigned long long)clocks, (unsigned long long)starts, (unsigned long long)noteOns);
    const bool covered = seeds < MODE_COUNT || (clocks > 0 && starts > 0 && noteOns > 0);
    std::printf("DEVICE SIM WITNESS: %s\n", failedSeeds == 0 && potFailures == 0 && gestureFailures == 0 && covered ? "PASS" : "FAIL");
    return failedSeeds == 0 && potFailures == 0 && gestureFailures == 0 && covered ? 0 : 1;
}
