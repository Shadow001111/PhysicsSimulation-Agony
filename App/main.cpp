#include "Headless.h"
#include "LaunchConfig.h"
#include "Windowed.h"

int main(int argc, char* argv[])
{
    const LaunchConfig launchCfg = parseCmd(argc, argv);

    if (launchCfg.renderEnabled)
    {
        return runWindowed(launchCfg);
    }
    else
    {
        runHeadless(launchCfg);
    }
    return 0;
}
