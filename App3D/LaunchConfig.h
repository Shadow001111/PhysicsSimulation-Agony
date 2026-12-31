#pragma once
#include <cstdint>
#include <string>

enum class LaunchMode : uint8_t
{
    Windowed,
    Headless,
    Game
};

struct LaunchConfig
{
    LaunchMode mode = LaunchMode::Windowed;
    bool ecores = false;
    bool smtEnabled = false;
    uint64_t runStepCount = 0; // Only for headless.
    std::string benchmarkName; // Only for headless.
};

LaunchConfig parseCmd(int argc, char* argv[]);
