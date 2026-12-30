#pragma once

#include "LaunchConfig.h"

// Runs the picked benchmark, or steps the simulation as fast as possible.
// Without a step count it runs until the process is killed.
void runHeadless(const LaunchConfig& launchConfig);
