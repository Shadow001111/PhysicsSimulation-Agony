#include "LaunchConfig.h"

#include <string_view>
#include <iostream>

LaunchConfig parseCmd(int argc, char* argv[])
{
    LaunchConfig config{};

    for (int i = 1; i < argc; i++)
    {
        std::string_view arg = argv[i];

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
        else
        {
            std::cerr << "Warning: ignoring unknown argument '" << arg << "'\n";
        }
    }

    return config;
}