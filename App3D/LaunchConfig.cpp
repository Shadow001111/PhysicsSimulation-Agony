#include "LaunchConfig.h"

#include <charconv>
#include <iostream>
#include <string_view>

bool parseSizeT(std::string_view text, std::size_t& out)
{
    if (text.empty() || text.front() == '-')
    {
        return false;
    }

    std::size_t value = 0;
    const auto result = std::from_chars(text.data(), text.data() + text.size(), value);
    if (result.ec != std::errc{} || result.ptr != text.data() + text.size())
    {
        return false;
    }

    out = value;
    return true;
}

bool takeValue(int argc, char* argv[], int& index, std::string_view flag, std::string_view& out)
{
    if (index + 1 >= argc)
    {
        std::cerr << "Error: missing value for '" << flag << "'\n";
        return false;
    }

    out = argv[++index];
    return true;
}

LaunchConfig parseCmd(int argc, char* argv[])
{
    LaunchConfig config{};

    for (int index = 1; index < argc; index++)
    {
        std::string_view arg = argv[index];

        if (arg == "--norender")
        {
            config.renderEnabled = false;
        }
        else if (arg == "--ecores")
        {
            config.ecoresEnabled = true;
        }
        else if (arg == "--smt")
        {
            config.smtEnabled = true;
        }
        else if (arg == "--steps")
        {
            std::string_view raw;
            if (!takeValue(argc, argv, index, arg, raw))
            {
                continue;
            }

            std::size_t stepCount = 0;
            if (!parseSizeT(raw, stepCount))
            {
                std::cerr << "Warning: invalid size_t '" << raw << "' for '" << arg << "'\n";
                continue;
            }

            config.runStepCount = stepCount;
        }
        else
        {
            std::cerr << "Warning: ignoring unknown argument '" << arg << "'\n";
        }
    }

    return config;
}