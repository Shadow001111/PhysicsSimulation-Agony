#include "LaunchConfig.h"

#include "Common/CmdParser.h"

LaunchConfig parseCmd(int argc, char* argv[])
{
    LaunchConfig config{};
    if (argc <= 1) return config;
    std::span<char*> args{ argv + 1, size_t(argc) - 1ull };

    PS_AGONY_COMMON::CmdParser parser;

    parser.addFlag("--norender", config.norender);

    parser.addU32("--threads", config.threads);
    parser.addFlag("--ecores", config.ecores);
    parser.addFlag("--smt", config.smtEnabled);

    parser.addU64("--steps", config.runStepCount);
    parser.addString("--benchmark", config.benchmarkName);

    parser.parse(args);
    return config;
}