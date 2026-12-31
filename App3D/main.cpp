#include "Headless.h"
#include "LaunchConfig.h"
#include "Windowed.h"
#include "Game/Game.h"

int main(int argc, char* argv[])
{
    const LaunchConfig launchConfig = parseCmd(argc, argv);

    switch (launchConfig.mode)
    {
    case LaunchMode::Headless:
        runHeadless(launchConfig);
        return 0;

    case LaunchMode::Game:
        return runGame(launchConfig);

    default:
        return runWindowed(launchConfig);
    }
}
