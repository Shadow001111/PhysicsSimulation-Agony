#include "LaunchConfig.h"

#include "Common/CmdParser.h"

#include <iostream>

LaunchConfig parseCmd(int argc, char* argv[])
{
    LaunchConfig config{};
    if (argc <= 1) return config;
    std::span<char*> args{ argv + 1, size_t(argc) - 1ull };

    PS_AGONY_COMMON::CmdParser parser;
    std::string modeName;

    parser.addString("--mode", modeName);

    parser.addU32("--threads", config.threads);
    parser.addFlag("--ecores", config.ecores);
    parser.addFlag("--smt", config.smtEnabled);

    parser.addU64("--steps", config.runStepCount);
    parser.addString("--benchmark", config.benchmarkName);

    parser.parse(args);

    if (modeName == "headless")
    {
        config.mode = LaunchMode::Headless;
    }
    else if (modeName == "game")
    {
        config.mode = LaunchMode::Game;
    }
    else if (!modeName.empty() && modeName != "windowed")
    {
        std::cerr << "[main]: Unknown mode '" << modeName << "', using windowed.\n";
    }
    return config;
}
