#include <cstdlib>
#include <cstring>
#include <vector>

#include "kernel/arena.h"
#include "kernel/opcount.h"

namespace ls {
namespace kern {

int g_phase = PH_NONE;
OpCount g_ops[PH_COUNT];

void opcount_reset()
{
    for (auto &o : g_ops) o = OpCount();
}

const char *phase_name(int p)
{
    static const char *names[PH_COUNT] = {"none", "pose_only", "ba_linearize", "ba_schur", "ba_solve", "ba_backsub", "ba_eval", "ba_imu",
                                          "klt_pyr", "klt_track", "feat_detect", "feat_desc"};
    return (p >= 0 && p < PH_COUNT) ? names[p] : "?";
}

Arena &global_arena(size_t min_capacity)
{
    static thread_local std::vector<unsigned char> mem;
    static thread_local Arena a;
    if (mem.size() < min_capacity || mem.empty()) {
        size_t cap = mem.empty() ? (size_t(4) << 20) : mem.size();
        while (cap < min_capacity) cap *= 2;
        mem.assign(cap, 0);
        const size_t peak = a.peak;
        a.init(mem.data(), cap);
        a.peak = peak;
    }
    return a;
}

}  // namespace kern
}  // namespace ls
