#include "Scenes.h"

#include "Scenes/LargeWorld.h"
#include "Scenes/StackedPyramid.h"
#include "Scenes/FlatPyramid.h"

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
}