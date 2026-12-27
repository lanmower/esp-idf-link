#include "ap_sta_table.h"

#include <cstdint>
#include <cstdio>

namespace
{
int failures = 0;

void check(const char* name, bool ok)
{
    std::printf("%s: %s\n", ok ? "PASS" : "FAIL", name);
    if (!ok) ++failures;
}

bool holds(const ApStaTable<8>& t, uint32_t addr)
{
    for (int i = 0; i < 8; i++) if (t.ip[i] == addr) return true;
    return false;
}

int copies(const ApStaTable<8>& t, uint32_t addr)
{
    int n = 0;
    for (int i = 0; i < 8; i++) n += t.ip[i] == addr ? 1 : 0;
    return n;
}
}

int main()
{
    ApStaTable<8> table;
    const uint32_t resident = 2;
    table.remember(resident);
    for (uint32_t visitor = 3; visitor < 40; visitor++) {
        table.remember(resident);
        table.remember(visitor);
        check("the newest station is remembered after churn", holds(table, visitor));
    }
    check("the station that keeps talking is never evicted", holds(table, resident) && copies(table, resident) == 1);
    check("the eight most recent stations are the ones kept",
          holds(table, 39) && holds(table, 33) && !holds(table, 32));

    table.clear();
    check("clear empties every slot", !holds(table, resident) && !holds(table, 39));

    ApStaTable<8> wrap;
    wrap.clock = 0xFFFFFFFCu;
    for (uint32_t addr = 1; addr <= 8; addr++) wrap.remember(addr);
    wrap.remember(9);
    check("age comparison survives the use counter wrapping", holds(wrap, 9) && !holds(wrap, 1) && holds(wrap, 2));

    std::printf("WIFI LIFECYCLE WITNESS: %s\n", failures == 0 ? "PASS" : "FAIL");
    return failures == 0 ? 0 : 1;
}
