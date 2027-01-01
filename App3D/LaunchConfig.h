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

    // Threading.
    uint32_t threads = -1;
    bool ecores = false;
    bool smtEnabled = false;

    // Headless.
    uint64_t runStepCount = 0;
    std::string benchmarkName;
};

LaunchConfig parseCmd(int argc, char* argv[]);
