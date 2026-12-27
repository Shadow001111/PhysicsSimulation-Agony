#pragma once

#include "LaunchConfig.h"

// Steps the simulation as fast as possible until the process is killed.
[[noreturn]] void runHeadless(const LaunchConfig& launchConfig);
