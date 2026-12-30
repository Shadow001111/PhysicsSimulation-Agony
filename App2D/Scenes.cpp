#include "Scenes.h"

#include "Scenes/LargeWorld.h"
#include "Scenes/StackedPyramid.h"
#include "Scenes/ConstraintBridges.h"
#include "Scenes/CarRamp.h"
#include "Scenes/Tank.h"
#include "Scenes/CCDPerfTest.h"
#include "Scenes/GranularPatterns.h"
#include "Scenes/NonOverlappingCircles.h"
#include "Scenes/ConstraintHell.h"
#include "Scenes/ProfilingWorld.h"
#include "Scenes/CacheLayoutWorld.h"
#include "Scenes/BenchmarkWorld.h"

void loadBenchmarkScene(PS_AGONY2D::SimulationAPIs simulation)
{
    Ecstasy::Random::Generator randomGenerator{};
    randomGenerator.setSeed(0);

    Scenes::load_BenchmarkWorld(simulation, randomGenerator);
}

void loadScene(PS_AGONY2D::SimulationAPIs simulation, int scene)
{
    Ecstasy::Random::Generator randomGenerator{};
    randomGenerator.setSeed(0);

    if (scene == 0)
    {
        Scenes::load_LargeWorld(simulation, randomGenerator, {}, 2500);
    }
    else if (scene == 1)
    {
        Scenes::load_StackedPyramid(simulation, randomGenerator);
    }
    else if (scene == 2)
    {
        Scenes::load_ConstraintBridges(simulation, randomGenerator);
    }
    else if (scene == 3)
    {
        Scenes::load_CarRamp(simulation, randomGenerator);
    }
    else if (scene == 4)
    {
        Scenes::load_Tank(simulation);
    }
    else if (scene == 5)
    {
        Scenes::load_CCDPerfTest(simulation, randomGenerator, 2500);
    }
    else if (scene == 6)
    {
        Scenes::GranularSceneConfig cfg
        {
            .beadSizes = { 0.1f, 0.2f },

            .containerVertexCount = 3,
            .containerRadius = 30.0f, // Goal maybe 100? Lol. FUk me. Can't even do 30 good.
            .froudeNumber = 1.0e-3f
        };
        auto params = Scenes::computeGranularParams(cfg);
        cfg.dragAcceleration = params.dragAcceleration;
        Scenes::load_GranularPatterns(simulation, randomGenerator, cfg);
    }
    else if (scene == 7)
    {
        Scenes::load_NonOverlappingCircles(simulation, randomGenerator, 128'000);
    }
    else if (scene == 8)
    {
        Scenes::load_ConstraintHell(simulation, randomGenerator);
    }
    else if (scene == 9)
    {
        Scenes::load_ProfilingWorld(simulation, randomGenerator, {});
    }
    else if (scene == 10)
    {
        Scenes::load_CacheLayoutWorld(simulation, randomGenerator, {}, 2500, false);
    }
}