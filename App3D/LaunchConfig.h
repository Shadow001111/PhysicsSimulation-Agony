#pragma once
#include <cstdint>

struct LaunchConfig
{
    bool norender = false;
    bool ecores = false;
    bool smtEnabled = false;
    uint64_t runStepCount = 0; // Only for headless.
};

LaunchConfig parseCmd(int argc, char* argv[]);
