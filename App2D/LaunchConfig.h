#pragma once
#include <cstdint>
#include <string>

struct LaunchConfig
{
    bool norender = false;

    // Threading.
    uint32_t threads = -1;
    bool ecores = false;
    bool smtEnabled = false;

    // Headless.
    uint64_t runStepCount = 0;
    std::string benchmarkName;
};

LaunchConfig parseCmd(int argc, char* argv[]);
