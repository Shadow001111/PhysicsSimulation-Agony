#include "Headless.h"
#include "LaunchConfig.h"
#include "Windowed.h"

int main(int argc, char* argv[])
{
    const LaunchConfig launchConfig = parseCmd(argc, argv);

    if (launchConfig.norender)
    {
        runHeadless(launchConfig);
    }
    else
    {
        return runWindowed(launchConfig);
    }
    return 0;
}
