#pragma once

struct LaunchConfig
{
    bool renderEnabled = true; // TODO: Implement.
    bool ecoresEnabled = false;
};

LaunchConfig parseCmd(int argc, char* argv[]);
