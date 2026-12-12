// M7 bump allocator for the kernel work buffers (dev_plan 1.2: no dynamic allocation in the
// hot path). The caller owns the block; its size is the run-time budget, `peak` the high-water
// mark (reported per BA / pose-only call as arena peak). Copied from vio_test
// core/include/vio/arena.h + core/src/arena.cpp (commit 7c6288e, own code), as a C++ struct.
#ifndef LIGHT_SLAM_KERNEL_ARENA_H
#define LIGHT_SLAM_KERNEL_ARENA_H

#include <cstddef>
#include <cstdint>

namespace ls {
namespace kern {

struct Arena {
    unsigned char *base = nullptr;
    size_t capacity = 0, used = 0, peak = 0;

    void init(void *mem, size_t cap)
    {
        base = static_cast<unsigned char *>(mem);
        capacity = cap, used = 0, peak = 0;
    }
    // nullptr when the budget is exhausted; align must be a power of two
    void *alloc(size_t bytes, size_t align = 64)
    {
        const uintptr_t p = reinterpret_cast<uintptr_t>(base) + used;
        const uintptr_t q = (p + align - 1) & ~(static_cast<uintptr_t>(align) - 1);
        const size_t need = static_cast<size_t>(q - p) + bytes;
        if (used + need > capacity) return nullptr;
        used += need;
        if (used > peak) peak = used;
        return reinterpret_cast<void *>(q);
    }
    template <class T>
    T *array(size_t n)
    {
        return static_cast<T *>(alloc(sizeof(T) * (n ? n : 1), 64));
    }
    size_t mark() const { return used; }
    void release(size_t m) { used = m; }
    void reset_peak() { peak = used; }
};

// process-wide arena for the kernels (single-threaded run_seq); grown only outside the hot
// path (between solves) when a problem does not fit, and the growth is reported
Arena &global_arena(size_t min_capacity = 0);

}  // namespace kern
}  // namespace ls
#endif
