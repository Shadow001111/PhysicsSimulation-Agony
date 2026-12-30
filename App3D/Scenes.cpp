#include "Scenes.h"

#include "Scenes/LargeWorld.h"
#include "Scenes/StackedPyramid.h"
#include "Scenes/FlatPyramid.h"
#include "Scenes/ConstraintBridges.h"
#include "Scenes/CarRamp.h"
#include "Scenes/Tank.h"
#include "Scenes/CircularTrain.h"
#include "Scenes/Gallery.h"
#include "Scenes/Dzhanibekov.h"
#include "Scenes/BenchmarkWorld.h"

void loadBenchmarkScene(PS_AGONY3D::SimulationAPIs simulation)
{
    Ecstasy::Random::Generator randomGenerator{};
    randomGenerator.setSeed(0);

    Scenes::load_BenchmarkWorld(simulation, randomGenerator);
}

void loadScene(PS_AGONY3D::SimulationAPIs simulation, int scene)
{
    Ecstasy::Random::Generator randomGenerator{};
    randomGenerator.setSeed(0);

    if (scene == 0)
    {
        Scenes::load_LargeWorld(simulation, randomGenerator, {}, 2500 / 2);
    }
    else if (scene == 1)
    {
        Scenes::load_StackedPyramid(simulation);
    }
    else if (scene == 2)
    {
        Scenes::load_FlatPyramid(simulation);
    }
    else if (scene == 3)
    {
        Scenes::load_ConstraintBridges(simulation, randomGenerator);
    }
    else if (scene == 4)
    {
        Scenes::load_CarRamp(simulation);
    }
    else if (scene == 5)
    {
        Scenes::load_Tank(simulation);
    }
    else if (scene == 6)
    {
        Scenes::load_CircularTrain(simulation, randomGenerator);
    }
    else if (scene == 7)
    {
        Scenes::load_Gallery(simulation, randomGenerator);
    }
    else if (scene == 8)
    {
        Scenes::load_Dzhanibekov(simulation);
    }
}