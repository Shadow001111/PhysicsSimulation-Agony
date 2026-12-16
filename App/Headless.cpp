#include "Headless.h"
#include "Scenes.h"
#include "Threading.h"

#include "PS_AGONY2D/Simulation.h"

#include <iostream>

void runHeadless(const LaunchConfig& launchCfg)
{
    createThreadingBackend(launchCfg);

    PS_AGONY2D::Simulation simulation{};
    loadScene(simulation, 0);
    simulation.setPause(true);

    const auto updateInterval = simulation.getSimulationSettings().clockSettings.updateInterval;

    std::cout << "Running headless." << std::endl;

    while (true)
    {
        simulation.requestStep();
        simulation.update(updateInterval, false);
    }
}
