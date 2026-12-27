#pragma once

#include <cstdint>

template <int N>
struct ApStaTable {
    static constexpr uint32_t kEmpty = 0;

    volatile uint32_t ip[N] = {};
    uint32_t seen[N] = {};
    uint32_t clock = 0;

    void remember(uint32_t addr)
    {
        int slot = -1;
        for (int i = 0; i < N && slot < 0; i++) if (ip[i] == addr) slot = i;
        for (int i = 0; i < N && slot < 0; i++) if (ip[i] == kEmpty) slot = i;
        if (slot < 0) {
            slot = 0;
            for (int i = 1; i < N; i++) if (clock - seen[i] > clock - seen[slot]) slot = i;
        }
        clock = clock + 1;
        seen[slot] = clock;
        ip[slot] = addr;
    }

    void clear()
    {
        for (int i = 0; i < N; i++) ip[i] = kEmpty;
    }
};
