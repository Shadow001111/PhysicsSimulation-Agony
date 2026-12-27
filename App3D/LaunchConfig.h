#pragma once

struct LaunchConfig
{
    bool renderEnabled = true;
    bool ecoresEnabled = false;
    bool smtEnabled = false;
    size_t runStepCount = 0; // Only for headless.
};

LaunchConfig parseCmd(int argc, char* argv[]);
