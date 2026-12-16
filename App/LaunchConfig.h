#pragma once

struct LaunchConfig
{
    // TODO: Implement. Will not create window or any opengl object for that. No GUI.
    // No input.
    // Must disable old render values in Simulation.
    // Will run without any delay, since there are no frames. Update simulation using 'step' button functionality, step by step.
    // Must still be killable when closing console.
    bool renderEnabled = true;

    bool ecoresEnabled = false;

    // TODO: SMT thing, for allowing hyper-threading or etc. Or set physical/logical.
};

LaunchConfig parseCmd(int argc, char* argv[]);
