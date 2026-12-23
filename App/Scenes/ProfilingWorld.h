#pragma once
#include "Shared.h"

#include "PS_AGONY2D/Updaters/AccelerationUpdater.h"

#include "Prefabs/Car.h"
#include "Prefabs/Tank.h"

namespace Scenes
{
    namespace detail
    {
        const float pi = static_cast<float>(PS_AGONY2D::Constants::PI);
        const float twoPi = pi * 2.0f;

        // The level runs left to right: silo, hillside, conveyor, chasm bridges, basin, haul road.
        constexpr float worldRightX = 900.0f;
        constexpr float terrainBottomY = -60.0f;
        constexpr float roadSurfaceY = 25.0f;
        constexpr float boundaryWallThickness = 4.0f;
        constexpr float boundaryWallHeight = 250.0f;

        // Hidden static body that every world-pinned joint uses as its anchor.
        constexpr float anchorX = -20.0f;
        constexpr float anchorY = -100.0f;

        constexpr float axleStiffness = 3.0e6f;
        constexpr float axleDamping = 1.0e3f;

        // Dynamic bodies are spawned on a grid, so their bounding radius stays below half the cell size.
        constexpr float debrisCellSize = 0.75f;
        constexpr float debrisMinRadius = 0.2f;
        constexpr float debrisMaxRadius = 0.33f;
        constexpr float gravelMinRadius = 0.15f;
        constexpr float gravelMaxRadius = 0.5f;

        struct ProfilePoint
        {
            float x;
            float y;
        };

        constexpr ProfilePoint terrainProfile[] =
        {
            { 0.0f, 100.0f }, { 30.0f, 100.0f }, { 108.0f, 40.0f }, { 116.0f, 40.0f },
            { 120.0f, 38.0f }, { 144.0f, 38.0f }, { 148.0f, 40.0f },
            { 156.0f, -30.0f }, { 236.0f, -30.0f }, { 244.0f, 40.0f },
            { 256.0f, 40.0f }, { 324.0f, -20.0f }, { 404.0f, -20.0f }, { 448.0f, roadSurfaceY },
            { 664.0f, roadSurfaceY }, { 704.0f, 45.0f }, { 740.0f, 40.0f }, { 780.0f, 0.0f },
            { 804.0f, 0.0f }, { 820.0f, 12.0f }, { 824.0f, -15.0f }, { 840.0f, -15.0f },
            { 844.0f, 12.0f }, { worldRightX, 12.0f }
        };

        constexpr float siloLeftX = 8.0f;
        constexpr float siloRightX = 64.0f;
        constexpr float siloOutletLeftX = 32.0f;
        constexpr float siloOutletRightX = 40.0f;
        constexpr float siloHopperBottomY = 112.0f;
        constexpr float siloOutletEdgeHeight = 3.0f;
        constexpr float siloRimY = 137.0f;
        constexpr float siloWallThickness = 2.0f;
        constexpr float siloWallHeight = 50.0f;
        constexpr int siloBodyCount = 4200;

        constexpr float feederBarLength = 3.2f;
        constexpr float feederBarThickness = 0.5f;
        constexpr float feederBarMass = 15.0f;
        constexpr float feederPivotInsetX = 2.0f;
        constexpr float feederPivotRiseY = 2.0f;
        constexpr float feederSpeed = 2.0f;
        constexpr float feederMaxTorque = 40000.0f;

        constexpr float pegFieldStartX = 44.0f;
        constexpr float pegFieldEndX = 104.0f;
        constexpr float pegSpacing = 1.8f;
        constexpr int pegRowCount = 4;
        constexpr float pegFirstRowHeight = 1.2f;
        constexpr float pegRowSpacing = 1.2f;
        constexpr float pegRadius = 0.25f;

        constexpr int conveyorWheelCount = 12;
        constexpr float conveyorFirstWheelX = 121.0f;
        constexpr float conveyorWheelPitch = 2.0f;
        constexpr float conveyorWheelY = 39.4f;
        constexpr float conveyorWheelRadius = 0.9f;
        constexpr float conveyorWheelMass = 12.0f;
        constexpr float conveyorSurfaceSpeed = 4.0f;
        constexpr float conveyorMaxTorque = 5000.0f;

        constexpr float chasmLeftFaceX = 156.0f;
        constexpr float chasmRightFaceX = 236.0f;
        constexpr float chasmAbutmentWidth = 8.0f;
        constexpr float chasmAbutmentHeight = 70.0f;
        constexpr float chasmAbutmentCenterY = 5.0f;
        constexpr float upperBridgeTopY = 40.0f;
        constexpr float lowerBridgeTopY = 26.0f;

        constexpr int bridgePlankCount = 60;
        constexpr float bridgePlankHeight = 0.5f;
        constexpr float bridgePlankMass = 1.5f;
        constexpr float bridgePlankStep = (chasmRightFaceX - chasmLeftFaceX) / static_cast<float>(bridgePlankCount);
        constexpr float bridgePlankWidth = bridgePlankStep * 0.9f;
        constexpr float bridgeGapRestLength = bridgePlankStep - bridgePlankWidth;
        constexpr float bridgeEndRestLength = bridgeGapRestLength * 0.5f;
        constexpr float bridgeAnchorSpread = bridgePlankHeight * 0.35f;
        constexpr float bridgeStiffness = 2200.0f;
        constexpr float bridgeDamping = 18.0f;

        constexpr int chainPlankIndices[] = { 10, 22, 34, 46 };
        constexpr int chainLinkCount = 7;
        constexpr float chainLinkPitch = 1.4f;
        constexpr float chainLinkGap = 0.05f;
        constexpr float chainLinkWidth = 0.15f;
        constexpr float chainLinkMass = 1.0f;
        constexpr float chainBallRadius = 0.9f;
        constexpr float chainBallMass = 20.0f;
        constexpr float chainStiffness = 1.0e6f;
        constexpr float chainDamping = 5.0e2f;

        constexpr float cargoBallPositionsX[] = { 163.0f, 178.0f, 194.0f, 210.0f, 226.0f };
        constexpr float cargoBallRadius = 1.4f;
        constexpr float cargoBallMass = 30.0f;

        constexpr float basinFillLeftX = 328.0f;
        constexpr float basinFillRightX = 400.0f;
        constexpr float basinFloorY = -20.0f;
        constexpr int basinBodyCount = 1700;

        constexpr float stirrerPositionsX[] = { 344.0f, 364.0f, 384.0f };
        constexpr float stirrerY = 3.0f;
        constexpr float stirrerLength = 10.0f;
        constexpr float stirrerThickness = 0.8f;
        constexpr float stirrerMass = 40.0f;
        constexpr float stirrerSpeed = 0.8f;
        constexpr float stirrerMaxTorque = 200000.0f;

        constexpr float bunkerRegionStartX = 480.0f;
        constexpr float bunkerChamberWidth = 24.0f;
        constexpr float bunkerWallWidth = 4.0f;
        constexpr float bunkerPitch = bunkerChamberWidth + bunkerWallWidth;
        constexpr int bunkerCount = 5;
        constexpr float bunkerRegionEndX = bunkerRegionStartX + bunkerPitch * bunkerCount + bunkerWallWidth;
        constexpr float bunkerFloorY = -10.0f;
        constexpr float bunkerCeilingY = 12.0f;
        constexpr int bunkerBodyCount = 720;
        constexpr int bunkerPyramidRows = 36;
        constexpr float pyramidBoxSize = 0.5f;
        constexpr float pyramidBoxMass = 1.0f;

        struct VehicleSpawn
        {
            float x;
            float scale;
        };

        constexpr VehicleSpawn tankSpawns[] = { { 458.0f, 1.0f }, { 472.0f, 1.25f } };
        constexpr VehicleSpawn carSpawns[] = { { 710.0f, 1.0f }, { 719.0f, 1.0f }, { 731.0f, 1.5f } };
        constexpr float tankSpawnClearance = 0.05f;
        constexpr float carSpawnClearance = 0.3f;

        constexpr float brickWallStartX = 648.0f;
        constexpr int brickColumnCount = 6;
        constexpr int brickRowCount = 18;
        constexpr float brickWidth = 0.6f;
        constexpr float brickHeight = 0.5f;
        constexpr float brickMass = 1.0f;

        constexpr float pendulumPivotX = 636.0f;
        constexpr float pendulumPivotY = 47.0f;
        constexpr float pendulumStartAngle = -1.05f;
        constexpr int pendulumLinkCount = 12;
        constexpr float pendulumLinkPitch = 1.4f;
        constexpr float pendulumLinkGap = 0.06f;
        constexpr float pendulumLinkThickness = 0.3f;
        constexpr float pendulumLinkMass = 8.0f;
        constexpr float pendulumBallRadius = 1.2f;
        constexpr float pendulumBallMass = 150.0f;

        struct GravelRange
        {
            float startX;
            float endX;
            float densityPerMeter;
        };

        // Gravel stays off the chasm and off the vehicle and wall spawn areas.
        constexpr GravelRange gravelRanges[] =
        {
            { 36.0f, 108.0f, 3.0f }, { 256.0f, 324.0f, 6.0f }, { 404.0f, 448.0f, 6.0f },
            { 484.0f, 640.0f, 10.0f }, { 660.0f, 700.0f, 10.0f }, { 748.0f, 896.0f, 10.0f }
        };

        struct WorldContext
        {
            PS_AGONY2D::SimulationAPIs simulation;
            Ecstasy::Random::Generator& randomGenerator;
            PS_AGONY2D::Handle anchor;
            float offsetX;
            float offsetY;
            PS_AGONY2D::MaterialIndex terrainMaterial;
            PS_AGONY2D::MaterialIndex debrisMaterial;
            PS_AGONY2D::MaterialIndex metalMaterial;
            PS_AGONY2D::MaterialIndex gripMaterial;
            PS_AGONY2D::MaterialIndex stackMaterial;
        };

        enum class BridgeType
        {
            Spring,
            Joint
        };

        PS_AGONY2D::Vec2 toWorld(const WorldContext& world, float x, float y)
        {
            return { x + world.offsetX, y + world.offsetY };
        }

        float terrainHeightAt(float x)
        {
            constexpr size_t pointCount = std::size(terrainProfile);
            if (x <= terrainProfile[0].x)
            {
                return terrainProfile[0].y;
            }

            for (size_t pointIndex = 1; pointIndex < pointCount; pointIndex++)
            {
                const ProfilePoint& next = terrainProfile[pointIndex];
                if (x <= next.x)
                {
                    const ProfilePoint& previous = terrainProfile[pointIndex - 1];
                    const float blend = (x - previous.x) / (next.x - previous.x);
                    return previous.y + (next.y - previous.y) * blend;
                }
            }
            return terrainProfile[pointCount - 1].y;
        }

        std::optional<PS_AGONY2D::Handle> addBox(WorldContext& world, float x, float y, float width, float height,
            float rotation, float mass, PS_AGONY2D::MaterialIndex materialIndex)
        {
            auto& objects = world.simulation.objects;
            const auto index = objects.createBox({
                .base.position = toWorld(world, x, y),
                .base.rotation = rotation,
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .size = { width, height }
                });
            if (!index)
            {
                return std::nullopt;
            }
            return objects.getBodyHandle(*index);
        }

        std::optional<PS_AGONY2D::Handle> addCircle(WorldContext& world, float x, float y, float radius,
            float mass, PS_AGONY2D::MaterialIndex materialIndex)
        {
            auto& objects = world.simulation.objects;
            const auto index = objects.createCircle({
                .base.position = toWorld(world, x, y),
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .radius = radius
                });
            if (!index)
            {
                return std::nullopt;
            }
            return objects.getBodyHandle(*index);
        }

        std::optional<PS_AGONY2D::Handle> addCapsule(WorldContext& world, float x, float y, float rotation,
            float length, float radius, float mass, PS_AGONY2D::MaterialIndex materialIndex)
        {
            auto& objects = world.simulation.objects;
            const auto index = objects.createCapsule({
                .base.position = toWorld(world, x, y),
                .base.rotation = rotation,
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .length = length,
                .radius = radius
                });
            if (!index)
            {
                return std::nullopt;
            }
            return objects.getBodyHandle(*index);
        }

        std::optional<PS_AGONY2D::Handle> addPolygon(WorldContext& world, float x, float y, float rotation,
            PS_AGONY2D::Vec2* localVertices, size_t verticesCount, float mass, PS_AGONY2D::MaterialIndex materialIndex)
        {
            auto& objects = world.simulation.objects;
            const auto index = objects.createPolygon({
                .base.position = toWorld(world, x, y),
                .base.rotation = rotation,
                .base.mass = mass,
                .base.materialIndex = materialIndex,
                .localVertices = { localVertices, verticesCount }
                });
            if (!index)
            {
                return std::nullopt;
            }
            return objects.getBodyHandle(*index);
        }

        // The shape fits inside a circle of the given radius. Static shapes get zero mass.
        void addRandomShape(WorldContext& world, float x, float y, float minRadius, float maxRadius, bool isDynamic)
        {
            auto& random = world.randomGenerator;
            const float radius = random.real<float>(minRadius, maxRadius);
            const float rotation = random.real<float>(0.0f, twoPi);
            const float density = isDynamic ? 1.0f : 0.0f;
            const PS_AGONY2D::MaterialIndex materialIndex = isDynamic ? world.debrisMaterial : world.terrainMaterial;

            switch (random.integer<int>(0, 3))
            {
            case 0:
            {
                addCircle(world, x, y, radius, density * pi * radius * radius, materialIndex);
                break;
            }
            case 1:
            {
                const float width = radius * random.real<float>(0.9f, 1.4f);
                const float height = radius * random.real<float>(0.9f, 1.4f);
                addBox(world, x, y, width, height, rotation, density * width * height, materialIndex);
                break;
            }
            case 2:
            {
                constexpr size_t maxVerticesCount = 7;
                const size_t verticesCount = random.integer<size_t>(3, maxVerticesCount);
                auto localVertices = makeConvexPolygon(random, verticesCount, radius);
                addPolygon(world, x, y, rotation, localVertices.data(), verticesCount, density * radius * radius * 2.0f, materialIndex);
                break;
            }
            default:
            {
                const float capRadius = radius * 0.4f;
                const float length = radius;
                const float mass = density * (length * 2.0f + pi * capRadius) * capRadius;
                addCapsule(world, x, y, rotation, length, capRadius, mass, materialIndex);
                break;
            }
            }
        }

        void fillDebrisGrid(WorldContext& world, float leftX, float rightX, float bottomY, int bodyCount)
        {
            const int columnCount = static_cast<int>((rightX - leftX) / debrisCellSize);
            const float startX = leftX + 0.5f * ((rightX - leftX) - static_cast<float>(columnCount) * debrisCellSize);

            for (int bodyIndex = 0; bodyIndex < bodyCount; bodyIndex++)
            {
                const int column = bodyIndex % columnCount;
                const int row = bodyIndex / columnCount;
                const float x = startX + (static_cast<float>(column) + 0.5f) * debrisCellSize;
                const float y = bottomY + (static_cast<float>(row) + 0.5f) * debrisCellSize;
                addRandomShape(world, x, y, debrisMinRadius, debrisMaxRadius, true);
            }
        }

        // Pins a body to the world at the given point and spins it with a motor.
        void pinWithMotor(WorldContext& world, PS_AGONY2D::Handle body, float pivotX, float pivotY,
            float targetSpeed, float maxTorque)
        {
            auto& constraints = world.simulation.constraints;
            constraints.createRevoluteJoint({
                .bodyHandleA = world.anchor,
                .bodyHandleB = body,
                .localAnchorA = { pivotX - anchorX, pivotY - anchorY },
                .localAnchorB = { 0.0f, 0.0f },
                .stiffness = axleStiffness,
                .damping = axleDamping
                });
            constraints.createMotor({
                .bodyHandle = body,
                .targetSpeed = targetSpeed,
                .maxTorque = maxTorque
                });
        }

        void addRotor(WorldContext& world, float pivotX, float pivotY, float length, float thickness,
            float mass, float targetSpeed, float maxTorque)
        {
            const auto bar = addBox(world, pivotX, pivotY, length, thickness, 0.0f, mass, world.metalMaterial);
            if (!bar)
            {
                return;
            }
            pinWithMotor(world, *bar, pivotX, pivotY, targetSpeed, maxTorque);
        }

        // Ground and boundary walls form one concave polygon. A box lid seals the bunker chambers under the haul road.
        void buildTerrain(WorldContext& world)
        {
            constexpr float leftWallX = -boundaryWallThickness;
            constexpr float rightWallX = worldRightX + boundaryWallThickness;
            constexpr float wallTopY = terrainBottomY + boundaryWallHeight;

            std::vector<PS_AGONY2D::Vec2> localVertices =
            {
                { rightWallX, terrainBottomY },
                { leftWallX, terrainBottomY },
                { leftWallX, wallTopY },
                { 0.0f, wallTopY }
            };

            size_t pointIndex = 0;
            for (; pointIndex < std::size(terrainProfile) && terrainProfile[pointIndex].x < bunkerRegionStartX; pointIndex++)
            {
                localVertices.push_back({ terrainProfile[pointIndex].x, terrainProfile[pointIndex].y });
            }

            localVertices.push_back({ bunkerRegionStartX, roadSurfaceY });
            localVertices.push_back({ bunkerRegionStartX, bunkerCeilingY });
            for (int bunkerIndex = 0; bunkerIndex < bunkerCount; bunkerIndex++)
            {
                const float chamberLeftX = bunkerRegionStartX + bunkerWallWidth + bunkerPitch * static_cast<float>(bunkerIndex);
                const float chamberRightX = chamberLeftX + bunkerChamberWidth;

                localVertices.push_back({ chamberLeftX, bunkerCeilingY });
                localVertices.push_back({ chamberLeftX, bunkerFloorY });
                localVertices.push_back({ chamberRightX, bunkerFloorY });
                localVertices.push_back({ chamberRightX, bunkerCeilingY });
            }
            localVertices.push_back({ bunkerRegionEndX, bunkerCeilingY });
            localVertices.push_back({ bunkerRegionEndX, roadSurfaceY });

            for (; pointIndex < std::size(terrainProfile); pointIndex++)
            {
                localVertices.push_back({ terrainProfile[pointIndex].x, terrainProfile[pointIndex].y });
            }

            localVertices.push_back({ worldRightX, wallTopY });
            localVertices.push_back({ rightWallX, wallTopY });

            addPolygon(world, 0.0f, 0.0f, 0.0f, localVertices.data(), localVertices.size(), 0.0f, world.terrainMaterial);

            addBox(world, 0.5f * (bunkerRegionStartX + bunkerRegionEndX), 0.5f * (bunkerCeilingY + roadSurfaceY),
                bunkerRegionEndX - bunkerRegionStartX, roadSurfaceY - bunkerCeilingY, 0.0f, 0.0f, world.terrainMaterial);
        }

        // A hopper on a gantry. Two counter-rotating bars meter the bodies out of the outlet onto the hillside.
        void buildSilo(WorldContext& world)
        {
            const float funnelHeight = siloRimY - siloHopperBottomY;

            PS_AGONY2D::Vec2 leftFunnel[4] =
            {
                { 0.0f, 0.0f },
                { siloOutletLeftX - siloLeftX, 0.0f },
                { siloOutletLeftX - siloLeftX, siloOutletEdgeHeight },
                { 0.0f, funnelHeight }
            };
            addPolygon(world, siloLeftX, siloHopperBottomY, 0.0f, leftFunnel, 4, 0.0f, world.terrainMaterial);

            PS_AGONY2D::Vec2 rightFunnel[4] =
            {
                { 0.0f, 0.0f },
                { siloRightX - siloOutletRightX, 0.0f },
                { siloRightX - siloOutletRightX, funnelHeight },
                { 0.0f, siloOutletEdgeHeight }
            };
            addPolygon(world, siloOutletRightX, siloHopperBottomY, 0.0f, rightFunnel, 4, 0.0f, world.terrainMaterial);

            const float wallCenterY = siloRimY + siloWallHeight * 0.5f;
            addBox(world, siloLeftX - siloWallThickness * 0.5f, wallCenterY, siloWallThickness, siloWallHeight, 0.0f, 0.0f, world.terrainMaterial);
            addBox(world, siloRightX + siloWallThickness * 0.5f, wallCenterY, siloWallThickness, siloWallHeight, 0.0f, 0.0f, world.terrainMaterial);

            const float feederPivotY = siloHopperBottomY + feederPivotRiseY;
            addRotor(world, siloOutletLeftX + feederPivotInsetX, feederPivotY, feederBarLength, feederBarThickness,
                feederBarMass, feederSpeed, feederMaxTorque);
            addRotor(world, siloOutletRightX - feederPivotInsetX, feederPivotY, feederBarLength, feederBarThickness,
                feederBarMass, -feederSpeed, feederMaxTorque);

            fillDebrisGrid(world, siloLeftX, siloRightX, siloRimY + 0.5f, siloBodyCount);
        }

        void buildPegField(WorldContext& world)
        {
            for (float columnX = pegFieldStartX; columnX < pegFieldEndX; columnX += pegSpacing)
            {
                for (int row = 0; row < pegRowCount; row++)
                {
                    const float pegX = columnX + ((row & 1) ? pegSpacing * 0.5f : 0.0f);
                    const float pegY = terrainHeightAt(pegX) + pegFirstRowHeight + pegRowSpacing * static_cast<float>(row);
                    addCircle(world, pegX, pegY, pegRadius, 0.0f, world.terrainMaterial);
                }
            }
        }

        // Wheels sit in a recess so their tops rise just above the surrounding ground.
        void buildConveyor(WorldContext& world)
        {
            constexpr float wheelSpeed = -conveyorSurfaceSpeed / conveyorWheelRadius;

            for (int wheelIndex = 0; wheelIndex < conveyorWheelCount; wheelIndex++)
            {
                const float wheelX = conveyorFirstWheelX + conveyorWheelPitch * static_cast<float>(wheelIndex);
                const auto wheel = addCircle(world, wheelX, conveyorWheelY, conveyorWheelRadius, conveyorWheelMass, world.gripMaterial);
                if (!wheel)
                {
                    return;
                }
                pinWithMotor(world, *wheel, wheelX, conveyorWheelY, wheelSpeed, conveyorMaxTorque);
            }
        }

        std::vector<PS_AGONY2D::Handle> buildBridge(WorldContext& world, PS_AGONY2D::Handle leftAbutment,
            PS_AGONY2D::Handle rightAbutment, float deckTopY, BridgeType bridgeType)
        {
            auto& constraints = world.simulation.constraints;

            const float deckCenterY = deckTopY - bridgePlankHeight * 0.5f;
            const float abutmentAnchorY = deckCenterY - chasmAbutmentCenterY;
            const float halfPlankWidth = bridgePlankWidth * 0.5f;
            const float halfAbutmentWidth = chasmAbutmentWidth * 0.5f;

            auto joinBodies = [&](PS_AGONY2D::Handle bodyA, PS_AGONY2D::Handle bodyB,
                PS_AGONY2D::Vec2 localA, PS_AGONY2D::Vec2 localB, float restLength)
                {
                    if (bridgeType == BridgeType::Joint)
                    {
                        constraints.createRevoluteJoint({
                            .bodyHandleA = bodyA,
                            .bodyHandleB = bodyB,
                            .localAnchorA = localA,
                            .localAnchorB = localB,
                            .stiffness = bridgeStiffness,
                            .damping = bridgeDamping
                            });
                        return;
                    }

                    // Two vertically offset springs resist torsional flipping.
                    for (const float anchorOffset : { bridgeAnchorSpread, -bridgeAnchorSpread })
                    {
                        constraints.createSpring({
                            .bodyHandleA = bodyA,
                            .bodyHandleB = bodyB,
                            .localAnchorA = { localA.x, localA.y + anchorOffset },
                            .localAnchorB = { localB.x, localB.y + anchorOffset },
                            .restLength = restLength,
                            .stiffness = bridgeStiffness,
                            .damping = bridgeDamping
                            });
                    }
                };

            std::vector<PS_AGONY2D::Handle> planks;
            planks.reserve(bridgePlankCount);

            for (int plankIndex = 0; plankIndex < bridgePlankCount; plankIndex++)
            {
                const float plankX = chasmLeftFaceX + bridgePlankStep * (static_cast<float>(plankIndex) + 0.5f);
                const auto plank = addBox(world, plankX, deckCenterY, bridgePlankWidth, bridgePlankHeight,
                    0.0f, bridgePlankMass, world.metalMaterial);
                if (plank)
                {
                    planks.push_back(*plank);
                }
            }

            if (planks.empty())
            {
                return planks;
            }

            joinBodies(leftAbutment, planks.front(), { halfAbutmentWidth, abutmentAnchorY },
                { -halfPlankWidth, 0.0f }, bridgeEndRestLength);

            for (size_t plankIndex = 0; plankIndex + 1 < planks.size(); plankIndex++)
            {
                joinBodies(planks[plankIndex], planks[plankIndex + 1], { halfPlankWidth, 0.0f },
                    { -halfPlankWidth, 0.0f }, bridgeGapRestLength);
            }

            joinBodies(planks.back(), rightAbutment, { halfPlankWidth, 0.0f },
                { -halfAbutmentWidth, abutmentAnchorY }, bridgeEndRestLength);

            return planks;
        }

        // A vertical chain of links ending in a ball, hanging from the bottom of a plank.
        void buildHangingChain(WorldContext& world, PS_AGONY2D::Handle plank, float anchorWorldX, float anchorWorldY)
        {
            auto& constraints = world.simulation.constraints;
            constexpr float halfPitch = chainLinkPitch * 0.5f;

            PS_AGONY2D::Handle previousBody = plank;
            PS_AGONY2D::Vec2 previousAnchor = { 0.0f, -bridgePlankHeight * 0.5f };

            for (int linkIndex = 0; linkIndex < chainLinkCount; linkIndex++)
            {
                const float linkY = anchorWorldY - chainLinkPitch * (static_cast<float>(linkIndex) + 0.5f);
                const auto link = addBox(world, anchorWorldX, linkY, chainLinkWidth, chainLinkPitch - chainLinkGap,
                    0.0f, chainLinkMass, world.metalMaterial);
                if (!link)
                {
                    return;
                }

                constraints.createRevoluteJoint({
                    .bodyHandleA = previousBody,
                    .bodyHandleB = *link,
                    .localAnchorA = previousAnchor,
                    .localAnchorB = { 0.0f, halfPitch },
                    .stiffness = chainStiffness,
                    .damping = chainDamping
                    });

                previousBody = *link;
                previousAnchor = { 0.0f, -halfPitch };
            }

            const float ballY = anchorWorldY - chainLinkPitch * static_cast<float>(chainLinkCount) - chainBallRadius;
            const auto ball = addCircle(world, anchorWorldX, ballY, chainBallRadius, chainBallMass, world.metalMaterial);
            if (!ball)
            {
                return;
            }

            constraints.createRevoluteJoint({
                .bodyHandleA = previousBody,
                .bodyHandleB = *ball,
                .localAnchorA = previousAnchor,
                .localAnchorB = { 0.0f, chainBallRadius },
                .stiffness = chainStiffness,
                .damping = chainDamping
                });
        }

        // Two stacked bridges over the chasm. Chains hang from the upper one and heavy balls rest on the lower one.
        void buildChasm(WorldContext& world)
        {
            const auto leftAbutment = addBox(world, chasmLeftFaceX - chasmAbutmentWidth * 0.5f, chasmAbutmentCenterY,
                chasmAbutmentWidth, chasmAbutmentHeight, 0.0f, 0.0f, world.terrainMaterial);
            const auto rightAbutment = addBox(world, chasmRightFaceX + chasmAbutmentWidth * 0.5f, chasmAbutmentCenterY,
                chasmAbutmentWidth, chasmAbutmentHeight, 0.0f, 0.0f, world.terrainMaterial);
            if (!leftAbutment || !rightAbutment)
            {
                return;
            }

            const std::vector<PS_AGONY2D::Handle> upperPlanks =
                buildBridge(world, *leftAbutment, *rightAbutment, upperBridgeTopY, BridgeType::Joint);
            buildBridge(world, *leftAbutment, *rightAbutment, lowerBridgeTopY, BridgeType::Spring);

            const float chainAnchorY = upperBridgeTopY - bridgePlankHeight;
            for (const int plankIndex : chainPlankIndices)
            {
                if (static_cast<size_t>(plankIndex) >= upperPlanks.size())
                {
                    continue;
                }
                const float plankX = chasmLeftFaceX + bridgePlankStep * (static_cast<float>(plankIndex) + 0.5f);
                buildHangingChain(world, upperPlanks[plankIndex], plankX, chainAnchorY);
            }

            for (const float cargoX : cargoBallPositionsX)
            {
                addCircle(world, cargoX, lowerBridgeTopY + cargoBallRadius + 0.2f, cargoBallRadius, cargoBallMass, world.metalMaterial);
            }
        }

        // A pre-filled pile that settles first, with slow stirrers hanging above it.
        void buildBasin(WorldContext& world)
        {
            fillDebrisGrid(world, basinFillLeftX, basinFillRightX, basinFloorY, basinBodyCount);

            float direction = 1.0f;
            for (const float stirrerX : stirrerPositionsX)
            {
                addRotor(world, stirrerX, stirrerY, stirrerLength, stirrerThickness, stirrerMass,
                    stirrerSpeed * direction, stirrerMaxTorque);
                direction = -direction;
            }
        }

        // Sealed chambers under the road. Their piles settle and sleep undisturbed.
        void buildBunkers(WorldContext& world)
        {
            for (int bunkerIndex = 0; bunkerIndex < bunkerCount; bunkerIndex++)
            {
                const float chamberLeftX = bunkerRegionStartX + bunkerWallWidth + bunkerPitch * static_cast<float>(bunkerIndex);
                const float chamberRightX = chamberLeftX + bunkerChamberWidth;

                if (bunkerIndex + 1 < bunkerCount)
                {
                    fillDebrisGrid(world, chamberLeftX, chamberRightX, bunkerFloorY, bunkerBodyCount);
                    continue;
                }

                const float centerX = 0.5f * (chamberLeftX + chamberRightX);
                for (int row = 0; row < bunkerPyramidRows; row++)
                {
                    const int boxesInRow = bunkerPyramidRows - row;
                    const float startX = centerX - 0.5f * static_cast<float>(boxesInRow - 1) * pyramidBoxSize;
                    const float y = bunkerFloorY + (static_cast<float>(row) + 0.5f) * pyramidBoxSize;

                    for (int column = 0; column < boxesInRow; column++)
                    {
                        const float x = startX + static_cast<float>(column) * pyramidBoxSize;
                        addBox(world, x, y, pyramidBoxSize, pyramidBoxSize, 0.0f, pyramidBoxMass, world.stackMaterial);
                    }
                }
            }
        }

        void buildBrickWall(WorldContext& world)
        {
            for (int row = 0; row < brickRowCount; row++)
            {
                const float rowShift = (row & 1) ? brickWidth * 0.5f : 0.0f;
                const float y = roadSurfaceY + (static_cast<float>(row) + 0.5f) * brickHeight;

                for (int column = 0; column < brickColumnCount; column++)
                {
                    const float x = brickWallStartX + rowShift + (static_cast<float>(column) + 0.5f) * brickWidth;
                    addBox(world, x, y, brickWidth, brickHeight, 0.0f, brickMass, world.stackMaterial);
                }
            }
        }

        // A chain of links released from the side, ending in a heavy ball that swings into the brick wall.
        void buildPendulum(WorldContext& world)
        {
            auto& constraints = world.simulation.constraints;
            constexpr float halfPitch = pendulumLinkPitch * 0.5f;

            const float directionX = std::sin(pendulumStartAngle);
            const float directionY = -std::cos(pendulumStartAngle);
            const float linkRotation = std::atan2(directionY, directionX);

            PS_AGONY2D::Handle previousBody = world.anchor;
            PS_AGONY2D::Vec2 previousAnchor = { pendulumPivotX - anchorX, pendulumPivotY - anchorY };

            for (int linkIndex = 0; linkIndex < pendulumLinkCount; linkIndex++)
            {
                const float distance = pendulumLinkPitch * (static_cast<float>(linkIndex) + 0.5f);
                const auto link = addBox(world, pendulumPivotX + directionX * distance, pendulumPivotY + directionY * distance,
                    pendulumLinkPitch - pendulumLinkGap, pendulumLinkThickness, linkRotation, pendulumLinkMass, world.metalMaterial);
                if (!link)
                {
                    return;
                }

                constraints.createRevoluteJoint({
                    .bodyHandleA = previousBody,
                    .bodyHandleB = *link,
                    .localAnchorA = previousAnchor,
                    .localAnchorB = { -halfPitch, 0.0f },
                    .stiffness = axleStiffness,
                    .damping = axleDamping
                    });

                previousBody = *link;
                previousAnchor = { halfPitch, 0.0f };
            }

            const float ballDistance = pendulumLinkPitch * static_cast<float>(pendulumLinkCount) + pendulumBallRadius;
            const auto ball = addCircle(world, pendulumPivotX + directionX * ballDistance, pendulumPivotY + directionY * ballDistance,
                pendulumBallRadius, pendulumBallMass, world.metalMaterial);
            if (!ball)
            {
                return;
            }

            constraints.createRevoluteJoint({
                .bodyHandleA = previousBody,
                .bodyHandleB = *ball,
                .localAnchorA = previousAnchor,
                .localAnchorB = { -directionX * pendulumBallRadius, -directionY * pendulumBallRadius },
                .stiffness = axleStiffness,
                .damping = axleDamping
                });
        }

        // Tanks start on the flat road, cars start on the gentle downhill before the jump.
        void buildVehicles(WorldContext& world)
        {
            auto& materials = world.simulation.materials;

            auto carMaterial = materials.create(Prefabs::CAR_MATERIAL);
            auto carWheelMaterial = materials.create(Prefabs::CAR_WHEEL_MATERIAL);

            auto tankLinkMaterial = materials.create(Prefabs::TANK_LINK_MATERIAL);
            auto tankHullMaterial = materials.create(Prefabs::TANK_LINK_MATERIAL);
            auto tankWheelMaterial = materials.create(Prefabs::TANK_WHEEL_MATERIAL);

            for (const VehicleSpawn& spawn : tankSpawns)
            {
                const float y = roadSurfaceY + Prefabs::TANK_REST_HEIGHT * spawn.scale + tankSpawnClearance;
                Prefabs::load_Tank(world.simulation, spawn.x + world.offsetX, y + world.offsetY, 0.0f, tankLinkMaterial, tankWheelMaterial, tankHullMaterial, spawn.scale);
            }

            for (const VehicleSpawn& spawn : carSpawns)
            {
                const float slopeAngle = std::atan2(terrainHeightAt(spawn.x + 1.0f) - terrainHeightAt(spawn.x - 1.0f), 2.0f);
                const float y = terrainHeightAt(spawn.x) + Prefabs::CAR_REST_HEIGHT * spawn.scale + carSpawnClearance;
                Prefabs::load_Car(world.simulation, spawn.x + world.offsetX, y + world.offsetY, slopeAngle, carMaterial, carWheelMaterial, spawn.scale);
            }
        }

        void buildGravel(WorldContext& world)
        {
            for (const GravelRange& range : gravelRanges)
            {
                const int pieceCount = static_cast<int>((range.endX - range.startX) * range.densityPerMeter);
                for (int pieceIndex = 0; pieceIndex < pieceCount; pieceIndex++)
                {
                    const float x = world.randomGenerator.real<float>(range.startX, range.endX);
                    const float y = terrainHeightAt(x) + world.randomGenerator.real<float>(-0.1f, 0.15f);
                    addRandomShape(world, x, y, gravelMinRadius, gravelMaxRadius, false);
                }
            }
        }
    }

    void load_ProfilingWorld(
        PS_AGONY2D::SimulationAPIs simulation,
        Ecstasy::Random::Generator& randomGenerator,
        SceneOrientation sceneOrientation
    )
    {
        auto& materials = simulation.materials;
        auto& updaters = simulation.updaters;
        auto& objects = simulation.objects;

        // Gravity.
        updaters.create<PS_AGONY2D::AccelerationUpdater>(PS_AGONY2D::UpdaterPhase::Acceleration, 0, PS_AGONY2D::Vec2(0.0, -9.81));

        const PS_AGONY2D::MaterialIndex terrainMaterial = materials.create({
            .elasticity = 0.2f, .staticFriction = 0.8f, .dynamicFriction = 0.6f });
        const PS_AGONY2D::MaterialIndex debrisMaterial = materials.create({
            .elasticity = 0.2f, .staticFriction = 0.6f, .dynamicFriction = 0.45f });
        const PS_AGONY2D::MaterialIndex metalMaterial = materials.create({
            .elasticity = 0.1f, .staticFriction = 0.7f, .dynamicFriction = 0.5f });
        const PS_AGONY2D::MaterialIndex gripMaterial = materials.create({
            .elasticity = 0.0f, .staticFriction = 1.2f, .dynamicFriction = 1.0f });
        const PS_AGONY2D::MaterialIndex stackMaterial = materials.create({
            .elasticity = 0.1f, .staticFriction = 0.8f, .dynamicFriction = 0.6f });

        const auto anchorIndex = objects.createCircle({
            .base.position = { detail::anchorX + sceneOrientation.offsetX, detail::anchorY + sceneOrientation.offsetY },
            .base.mass = 0,
            .base.materialIndex = terrainMaterial,
            .radius = 0.1f
            });
        if (!anchorIndex)
        {
            return;
        }

        detail::WorldContext world{
            simulation,
            randomGenerator,
            objects.getBodyHandle(*anchorIndex),
            sceneOrientation.offsetX,
            sceneOrientation.offsetY,
            terrainMaterial,
            debrisMaterial,
            metalMaterial,
            gripMaterial,
            stackMaterial
        };

        detail::buildTerrain(world);
        detail::buildSilo(world);
        detail::buildPegField(world);
        detail::buildConveyor(world);
        detail::buildChasm(world);
        detail::buildBasin(world);
        detail::buildBunkers(world);
        detail::buildBrickWall(world);
        detail::buildPendulum(world);
        detail::buildVehicles(world);
        detail::buildGravel(world);
    }
}