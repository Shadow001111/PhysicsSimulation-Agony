#include "Headless.h"
#include "Scenes.h"
#include "Threading.h"

#include "PS_AGONY2D/Simulation.h"

#include <iostream>

void runHeadless(const LaunchConfig& launchCfg)
{
    createThreadingBackend(launchCfg);

    PS_AGONY2D::Simulation simulation{};

    if (!launchCfg.benchmarkName.empty())
    {
        if (launchCfg.runStepCount == 0)
        {
            std::cerr << "Benchmarks require '--steps' greater than 0." << std::endl;
            return;
        }

        loadBenchmarkScene(simulation.apis());

        std::cout << "Running benchmark '" << launchCfg.benchmarkName << "' (" << launchCfg.runStepCount << " steps)." << std::endl;
        if (!simulation.runBenchmark(launchCfg.benchmarkName, launchCfg.runStepCount))
        {
            std::cerr << "Unknown benchmark '" << launchCfg.benchmarkName << "'." << std::endl;
        }
        return;
    }

    loadScene(simulation.apis(), PICKED_SCENE);
    simulation.setPause(true);

    const auto updateInterval = simulation.getSimulationSettings().clockSettings.updateInterval;

    if (launchCfg.runStepCount == 0)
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
        std::cout << "Running headless (" << launchCfg.runStepCount << " steps)." << std::endl;
        for (size_t step = 0; step < launchCfg.runStepCount; step++)
        {
            simulation.requestStep();
            simulation.update(updateInterval, false);
        }
    }
}
