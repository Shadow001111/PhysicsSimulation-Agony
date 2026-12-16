#pragma once

struct LaunchConfig
{
    bool renderEnabled = true;
    bool ecoresEnabled = false;
    bool smtEnabled = false;
};

LaunchConfig parseCmd(int argc, char* argv[]);
