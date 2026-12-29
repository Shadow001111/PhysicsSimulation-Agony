#include "Scenes.h"

#include "Scenes/LargeWorld.h"
#include "Scenes/ConstraintBridges.h"
#include "Scenes/CCDPerfTest.h"
#include "Scenes/NonOverlappingSpheres.h"
#include "Scenes/ConstraintHell.h"

void loadScene(PS_AGONY3D::SimulationAPIs simulation, int scene)
{
    Ecstasy::Random::Generator randomGenerator{};
    randomGenerator.setSeed(0);

    if (scene == 0)
    {
        Scenes::load_LargeWorld(simulation, randomGenerator, {}, 2 * 2500);
    }
    else if (scene == 1)
    {
        Scenes::load_ConstraintBridges(simulation, randomGenerator);
    }
    else if (scene == 2)
    {
        Scenes::load_CCDPerfTest(simulation, randomGenerator, 2500);
    }
    else if (scene == 3)
    {
        Scenes::load_NonOverlappingSpheres(simulation, randomGenerator, 128'000);
    }
    else if (scene == 4)
    {
        Scenes::load_ConstraintHell(simulation, randomGenerator);
    }
}
