#include "Headless.h"
#include "LaunchConfig.h"
#include "Windowed.h"

int main(int argc, char* argv[])
{
    const LaunchConfig launchConfig = parseCmd(argc, argv);

    if (launchConfig.renderEnabled)
    {
        return runWindowed(launchConfig);
    }
    else
    {
        runHeadless(launchConfig);
    }
    return 0;
}
