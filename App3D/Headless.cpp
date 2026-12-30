#include "Headless.h"
#include "Scenes.h"
#include "Threading.h"

#include "PS_AGONY3D/Simulation.h"

#include <iostream>

void runHeadless(const LaunchConfig& launchConfig)
{
    createThreadingBackend(launchConfig);

    PS_AGONY3D::Simulation simulation{};
    loadScene(simulation.apis(), PICKED_SCENE);
    simulation.setPause(true);

    const auto updateInterval = simulation.getSimulationSettings().clockSettings.updateInterval;

    if (launchConfig.runStepCount == 0)
    {
        std::cout << "Running headless." << std::endl;
        while (true)
        {
            simulation.requestStep();
            simulation.update(updateInterval, false);
        }
    }
    else
    {
        std::cout << "Running headless (" << launchConfig.runStepCount << " steps)." << std::endl;
        for (size_t step = 0; step < launchConfig.runStepCount; step++)
        {
            simulation.requestStep();
            simulation.update(updateInterval, false);
        }
    }
}
