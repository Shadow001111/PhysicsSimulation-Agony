#include "Headless.h"
#include "LaunchConfig.h"
#include "Windowed.h"

int main(int argc, char* argv[])
{
    const LaunchConfig launchCfg = parseCmd(argc, argv);

    if (launchCfg.norender)
    {
        runHeadless(launchCfg);
    }
    else
    {
        return runWindowed(launchCfg);
    }
    return 0;
}
