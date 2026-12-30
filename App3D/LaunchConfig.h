#pragma once
#include <cstdint>
#include <string>

struct LaunchConfig
{
    bool norender = false;
    bool ecores = false;
    bool smtEnabled = false;
    uint64_t runStepCount = 0; // Only for headless.
    std::string benchmarkName; // Only for headless.
};

LaunchConfig parseCmd(int argc, char* argv[]);
