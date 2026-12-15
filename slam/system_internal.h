// Helpers shared by the System implementation files (system*.cpp); not part of the public API
#pragma once

#include <chrono>

namespace ls {

inline double ms_since(std::chrono::steady_clock::time_point t0)
{
    return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - t0).count();
}

}  // namespace ls
