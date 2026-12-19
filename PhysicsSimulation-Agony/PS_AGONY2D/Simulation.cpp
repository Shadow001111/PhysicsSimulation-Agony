#include "Simulation.h"
#include "FastCosSin.h"

#include "SimulationImpl/ColliderAABBBuilder.h"
#include "SimulationImpl/LeftOutFunctions.h"

#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>

namespace PS_AGONY2D
{
    Simulation::Simulation() :
        objectManager(materialManager, constraintSystems)
    {
        const auto registerSystem = [this](IConstraintSystem& system) { constraintSystems[size_t(system.getType())] = &system; };
        registerSystem(springConstraintSystem);
        registerSystem(jointConstraintSystem);
        registerSystem(prismaticJointConstraintSystem);
        registerSystem(sliderJointConstraintSystem);
        registerSystem(motorConstraintSystem);
    }

    void Simulation::update(Real deltaTime, bool enableRenderInterpolation)
    {
        TRACY_SCOPE_NC("Simulation update", PS_AGONY2D::Profiling::Color::Wheat);

        if (deltaTime <= 0 && !stepRequested) return;

        // Apply queued modifications before anything reads the data.
        flushCommands();

        // Paused: only keep the spatial structures valid for newly created/destroyed colliders.
        if (paused && !stepRequested)
        {
            refreshSpatialData();
            renderAlpha = 1;
            return;
        }

        // Physics steps.
        clock.setSettings(simulationSettings.clockSettings);
        const uint32_t stepCount = clock.advance(paused ? simulationSettings.clockSettings.updateInterval : deltaTime);
        if (stepCount > 0)
        {
            const Real fixedDeltaTime = clock.getFixedDeltaTime();

            preUpdate(enableRenderInterpolation);
            for (uint32_t i = 0; i < stepCount; i++)
            {
                TRACY_SCOPE_NC("Physics step", PS_AGONY2D::Profiling::Color::Orange);
                physicsStep(fixedDeltaTime);
            }
            postUpdate(enableRenderInterpolation);

            updateDebugData(deltaTime, stepCount);
        }
        else
        {
            refreshSpatialData();
        }

        renderAlpha = clock.getRenderAlpha();

        stepRequested = false;
    }

    MaterialIndex Simulation::createMaterial(const Material& material)
    {
        return materialManager.create(material);
    }

    bool Simulation::destroyMaterial(MaterialIndex materialIndex)
    {
        if (!materialManager.destroy(materialIndex))
            return false;

        wakeCollidersUsingMaterial(materialIndex);

        MaterialIndex* const colliderMaterials = objectManager.colliders.materialIndex.data();
        const size_t colliderCount = objectManager.colliders.getCount();
        for (size_t i = 0; i < colliderCount; i++)
        {
            if (colliderMaterials[i] == materialIndex)
                colliderMaterials[i] = 0;
        }
        return true;
    }

    bool Simulation::setMaterial(MaterialIndex materialIndex, const Material& material)
    {
        if (!materialManager.set(materialIndex, material))
            return false;

        wakeCollidersUsingMaterial(materialIndex);
        return true;
    }

    void Simulation::wakeCollidersUsingMaterial(MaterialIndex materialIndex)
    {
        ObjectManager& om = objectManager;
        const size_t colliderCount = om.colliders.getCount();
        const MaterialIndex* const colliderMaterials = om.colliders.materialIndex.data();
        const ObjectDenseIndex* const ownerPtr = om.colliders.bodyIndex.data();
        const uint32_t* const sleepIdPtr = om.bodies.sleepIslandId.data();
        const IndexRange sleeping = om.bodies.range(BodyGroup::Sleeping);

        staticEditIslandIds.clear();
        for (size_t i = 0; i < colliderCount; i++)
        {
            if (colliderMaterials[i] != materialIndex) continue;

            const ObjectDenseIndex body = ownerPtr[i];
            if (body - sleeping.begin < sleeping.size()) staticEditIslandIds.push_back(sleepIdPtr[body]);
            else om.markColliderEdited(static_cast<ObjectDenseIndex>(i)); // No-op unless static.
        }

        // Duplicates and dead ids are skipped.
        om.wakeSleepIslands(staticEditIslandIds);
    }

    std::optional<CollisionCallbackIndex> Simulation::createCollisionCallback(CollisionCallback function, void* userData)
    {
        return collisionCallbackManager.create(function, userData);
    }

    bool Simulation::destroyCollisionCallback(CollisionCallbackIndex callbackIndex)
    {
        if (!collisionCallbackManager.destroy(callbackIndex))
            return false;

        ColliderSoA& colliders = objectManager.colliders;
        const size_t colliderCount = colliders.getCount();
        for (size_t i = 0; i < colliderCount; i++)
        {
            if (colliders.callbackId[i] == callbackIndex)
            {
                colliders.callbackId[i] = 0;
                colliders.eventThreshold[i] = NO_COLLISION_EVENT_THRESHOLD;
            }
        }
        return true;
    }

    bool Simulation::setColliderCollisionCallback(ObjectDenseIndex colliderIndex, CollisionCallbackIndex callbackIndex, Real impulseThreshold)
    {
        ColliderSoA& colliders = objectManager.colliders;
        if (static_cast<size_t>(colliderIndex) >= colliders.getCount())
            return false;

        if (callbackIndex == 0)
        {
            colliders.callbackId[colliderIndex] = 0;
            colliders.eventThreshold[colliderIndex] = NO_COLLISION_EVENT_THRESHOLD;
            return true;
        }

        if (!collisionCallbackManager.isAlive(callbackIndex) || !(impulseThreshold >= Real(0)))
            return false;

        colliders.callbackId[colliderIndex] = callbackIndex;
        colliders.eventThreshold[colliderIndex] = impulseThreshold;
        return true;
    }

    void Simulation::dispatchCollisionEvents()
    {
        TRACY_SCOPE_N("Dispatch collision events");

        std::span<const CollisionEvent> events = collisionSolver.getCollisionEvents();
        collisionCallbackManager.invoke(events, *this);
    }

    void Simulation::mainBodyHolderRotateAroundPivot(Real deltaRadians)
    {
        if (!mainBodyHolder.isHolding() || deltaRadians == Real(0)) return;

        const Real c = std::cos(deltaRadians);
        const Real s = std::sin(deltaRadians);

        bool anyRotated = false;
        for (Interactivity::BodyHolder::HeldBody& held : mainBodyHolder.heldBodies)
        {
            ObjectDenseIndex bodyIndex = objectManager.bodies.indexOfUnchecked(held.body);
            if (bodyIndex >= objectManager.bodies.getCount()) continue;

            if (objectManager.bodies.invMass[bodyIndex] == Real(0)) continue;

            bodyIndex = objectManager.wakeBody(bodyIndex);

            // Rotate the target anchor offset around the holder (mouse) position.
            const Real ox = held.targetOffset.x;
            const Real oy = held.targetOffset.y;
            held.targetOffset.x = ox * c - oy * s;
            held.targetOffset.y = ox * s + oy * c;

            // Rotate the body's own orientation around its COM so the rigid assembly turns as a whole.
            objectManager.bodies.rotation[bodyIndex] += deltaRadians;
            anyRotated = true;
        }

        if (anyRotated)
        {
            const IndexRange dynamicRange = objectManager.bodies.range(BodyGroup::Dynamic);
            wrapBodyRotations(objectManager.bodies, dynamicRange);
            Integrator::computeRotationCosSin(objectManager.bodies, dynamicRange);
            objectManager.spatialDirty = true;
        }
    }

    void Simulation::collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const
    {
        const uint32_t root = memoryTracking.createNode("Simulation", 0, parentNodeIndex);

        memoryTracking.createNode("Bodies", objectManager.bodies.getMemoryUsage(), root);
        memoryTracking.createNode("Colliders", objectManager.colliders.getMemoryUsage(), root);

        const uint32_t shapes = memoryTracking.createNode("Shapes", 0, root);
        memoryTracking.createNode("Circles", objectManager.circles.getMemoryUsage(), shapes);
        memoryTracking.createNode("Boxes", objectManager.boxes.getMemoryUsage(), shapes);
        memoryTracking.createNode("Polygons", objectManager.polygons.getMemoryUsage(), shapes);
        memoryTracking.createNode("Capsules", objectManager.capsules.getMemoryUsage(), shapes);

        const uint32_t constraints = memoryTracking.createNode("Constraints", 0, root);
        for (int i = 0; i < int(PS_AGONY2D::ConstraintType::COUNT); i++)
        {
            const auto& system = getConstraintSystem(PS_AGONY2D::ConstraintType(i));
            memoryTracking.createNode(
                system.getName(),
                system.getSoAMemoryUsage(),
                constraints
            );
        }

        broadPhaseCollisionDetector.collectMemoryUsage(memoryTracking, root);
        narrowPhaseCollisionDetector.collectMemoryUsage(memoryTracking, root);

        memoryTracking.createNode("Materials", materialManager.getMemoryUsage(), root);

        memoryTracking.createNode("Collision callbacks", collisionCallbackManager.getMemoryUsage(), root);

        const uint32_t solvers = memoryTracking.createNode("Solvers", 0, root);
        memoryTracking.createNode("Collisions", collisionSolver.getMemoryUsage(), solvers);
        for (int i = 0; i < int(PS_AGONY2D::ConstraintType::COUNT); i++)
        {
            const auto& system = getConstraintSystem(PS_AGONY2D::ConstraintType(i));
            memoryTracking.createNode(
                system.getName(),
                system.getSolverMemoryUsage(),
                solvers
            );
        }

        memoryTracking.createNode("Solving planner", SolvingPlanner::threadLocal().getMemoryUsage(), root);

        memoryTracking.createNode("Constraint scheduler", constraintScheduler.getMemoryUsage(), root);

        memoryTracking.createNode("Island manager", islandManager.getMemoryUsage(), root);

        memoryTracking.createNode("CCD", continuousCollisionDetector.getMemoryUsage(), root);

        memoryTracking.createNode("Updater manager", updaterManager.getMemoryUsage(), root);

        const size_t otherBytes =
            getVectorMemoryUsage(broadPhaseColliders) +
            getVectorMemoryUsage(narrowPhaseColliders) +
            objectManager.getSleepMemoryUsage() +
            getVectorMemoryUsage(staticEditIslandIds) +
            getVectorMemoryUsage(staticEditPartners)
            ;
        memoryTracking.createNode("Other", otherBytes, root);
    }

    void Simulation::physicsStep(Real deltaTime)
    {
        // Update timer.
        simulationRunTimer += deltaTime;

        // Reset stuff.
        collisionSolver.resetCollisionData();

        // Enable or disable collision event recording.
        collisionSolver.setCollisionEventRecording(
            simulationSettings.collisionEventsEnabled && collisionCallbackManager.hasCallbacks()
        );

        // Check if any body exist.
        if (objectManager.bodies.getCount() == 0)
        {
            narrowPhaseCollisionDetector.resetCollisionData();
            broadPhaseCollisionDetector.resetCollisionData();
            return;
        }

        if (!simulationSettings.sleepingEnabled) objectManager.wakeAllBodies();
        wakeHeldBodies();
        setDataViewers();

        // Continuous collision: remember the pre-integration pose (after wakes, they reorder bodies).
        const bool continuousCollision = simulationSettings.continuousCollisionEnabled;
        if (continuousCollision)
        {
            continuousCollisionDetector.settings = simulationSettings.ccdSettings;
            continuousCollisionDetector.snapshotPoses(objectManager.bodies, objectManager.colliders);
        }

        integrateAndApplyConstraints(deltaTime);

        // Computing important data.
        const IndexRange dynamicRange = objectManager.bodies.range(BodyGroup::Dynamic);
        wrapBodyRotations(objectManager.bodies, dynamicRange);
        Integrator::computeRotationCosSin(objectManager.bodies, dynamicRange);

        // Full pass only after structural changes (create/destroy/sleep/commands); otherwise dynamic bodies only.
        if (objectManager.spatialDirty) rebuildSpatialData();
        else updateDynamicSpatialData();

        // Fast dynamic vs static: move tunneling bodies back to their time of impact, then refresh their AABBs.
        if (continuousCollision)
        {
            const auto* staticTreePtr = broadPhaseCollisionDetector.getTree(BroadPhaseInternal::BvhTreeType::Static);
            const auto* sleepingTreePtr = broadPhaseCollisionDetector.getTree(BroadPhaseInternal::BvhTreeType::Sleeping);

            bool const anyHit = continuousCollisionDetector.resolve(
                objectManager.bodies, objectManager.colliders,
                objectManager.circles,
                objectManager.boxes,
                objectManager.polygons,
                objectManager.capsules,
                staticTreePtr,
                sleepingTreePtr
            );
            if (anyHit)
            {
                buildColliderAABBs(false);
                broadPhaseCollisionDetector.refitTrees(BroadPhaseInternal::BvhTreeTypeFlag::Dynamic);
            }
        }

        // Invalidate island body collision edges. 'collisionStep' will update it if collisions exist.
        islandBodyCollisionEdges = {};

        // Take a collision step.
        if (objectManager.colliders.getCount() > 1)
        {
            collisionStep();
        }
        else
        {
            narrowPhaseCollisionDetector.resetCollisionData();
        }

        const bool sleepingEnabled = simulationSettings.sleepingEnabled;

        // Build islands.
        if (sleepingEnabled)
        {
            TRACY_SCOPE_N("Build islands");

            islandManager.reset(objectManager.bodies);

            islandManager.step(islandBodyCollisionEdges);
            for (auto* constraintSystem : constraintSystems)
            {
                islandManager.step(constraintSystem->getActiveEdges());
            }

            islandManager.finalize(objectManager.bodies);
        }

        //
        flushCommands();
        if (sleepingEnabled)
        {
            updateSleeping(float(deltaTime));
            sleepContactData();
        }
    }

    void Simulation::setDataViewers()
    {
        broadPhaseCollisionDetector.setDataViewers(
            AABBSoAViewer(objectManager.colliders),
            objectManager.colliders.bodyIndex.data()
        );

        narrowPhaseCollisionDetector.setDataViewers(
            BodySoAViewer(objectManager.bodies),
            ColliderSoAViewer(objectManager.colliders),
            CircleSoAViewer(objectManager.circles),
            BoxSoAViewer(objectManager.boxes),
            PolygonSoAViewer(objectManager.polygons),
            CapsuleSoAViewer(objectManager.capsules)
        );

        collisionSolver.setDataViewers(
            objectManager.bodies,
            ColliderSoAViewer(objectManager.colliders),
            materialManager.getMaterials().data()
        );

        raycaster.setDataViewers(
            ColliderSoAViewer(objectManager.colliders),
            CircleSoAViewer(objectManager.circles),
            BoxSoAViewer(objectManager.boxes),
            PolygonSoAViewer(objectManager.polygons),
            CapsuleSoAViewer(objectManager.capsules)
        );
    }

    void Simulation::integrateAndApplyConstraints(Real deltaTime)
    {
        const IndexRange dynamicRange = objectManager.bodies.range(BodyGroup::Dynamic);

        // Reset acceleration.
        std::fill(
            objectManager.bodies.acceleration.begin() + dynamicRange.begin,
            objectManager.bodies.acceleration.begin() + dynamicRange.end,
            Vec2()
        );

        // Accelerate.
        Integrator::accelerateBodiesGravity(objectManager.bodies, dynamicRange, simulationSettings.integratorSettings);
        updaterManager.run(UpdaterPhase::Acceleration, *this, objectManager.bodies, deltaTime);

        // Integrate and apply constraints.
        if (simulationSettings.integratorSettings.integratorType == Integrator::IntegratorType::SemiImplicit)
        {
            // Integration first phase.
            Integrator::integrateVelocities_SemiImplicit(objectManager.bodies, dynamicRange, deltaTime, simulationSettings.integratorSettings);
            Integrator::dampAngularVelocities(objectManager.bodies, dynamicRange, deltaTime, simulationSettings.integratorSettings);
            updaterManager.run(UpdaterPhase::PostIntegration, *this, objectManager.bodies, deltaTime);

            // Solve constraints.
            applyBodyHolderConstraint(deltaTime, mainBodyHolder);
            constraintScheduler.solve(constraintSystems, deltaTime, objectManager.bodies);

            // Integration second phase.
            Integrator::integrateKinematics_SemiImplicit(objectManager.bodies, dynamicRange, deltaTime, simulationSettings.integratorSettings);
        }
        else if (simulationSettings.integratorSettings.integratorType == Integrator::IntegratorType::VelocityVerlet)
        {
            const Real halfDT = deltaTime * Real(0.5);

            // Integration first phase.
            Integrator::integratePhase1_VelocityVerlet(objectManager.bodies, dynamicRange, deltaTime, simulationSettings.integratorSettings);
            Integrator::dampAngularVelocities(objectManager.bodies, dynamicRange, halfDT, simulationSettings.integratorSettings);
            updaterManager.run(UpdaterPhase::PostIntegration, *this, objectManager.bodies, deltaTime);

            // Solve constraints.
            applyBodyHolderConstraint(deltaTime, mainBodyHolder);
            constraintScheduler.solve(constraintSystems, deltaTime, objectManager.bodies);

            // Integration second phase.
            Integrator::integratePhase2_VelocityVerlet(objectManager.bodies, dynamicRange, deltaTime, simulationSettings.integratorSettings);
            Integrator::dampAngularVelocities(objectManager.bodies, dynamicRange, halfDT, simulationSettings.integratorSettings);
        }
    }

    void Simulation::collisionStep()
    {
        // Broad phase.
        const std::span<const ObjectPair> broad = broadPhaseCollisionDetector.findCollisions(ExecutionPolicy::ForceSingleThreaded);
        if (broad.empty())
        {
            narrowPhaseCollisionDetector.resetCollisionData();
            return;
        }

        // Narrow phase.
        std::span<CollisionData> narrow = narrowPhaseCollisionDetector.findCollisions(broad);
        if (narrow.empty())
        {
            narrowPhaseCollisionDetector.rebuildContactCache();
            return;
        }

        // Wake colliding sleeping bodies before solving.
        {
            TRACY_SCOPE_N("Wake colliding bodies");
            objectManager.wakeIslandsOfContacts(narrow);
        }
        wakeSleepingContactData();
        narrow = narrowPhaseCollisionDetector.getBodyCollisionData();

        // Update span.
        islandBodyCollisionEdges = collisionSolver.fillCollidingBodyPairs(narrow);

        // Collision resolution.
        collisionSolver.solveCollisions(
            narrow,
            simulationSettings.collisionVelocitySolvingIterations,
            simulationSettings.collisionPositionSolvingIterations
        );

        // Updating persistent contact data.
        narrowPhaseCollisionDetector.rebuildContactCache();

        // Collision events.
        dispatchCollisionEvents();
    }

    void Simulation::flushCommands()
    {
        updaterManager.flush();
        objectManager.flushCommands();
        wakeIslandsOfEditedStatics();
        setDataViewers();

        wakeSleepingContactData();
        sleepContactData();
    }

    void Simulation::wakeIslandsOfEditedStatics()
    {
        const std::span<const Handle> edited = objectManager.getEditedStaticColliders();
        if (edited.empty()) return;

        TRACY_SCOPE_N("Wake on static change");

        // TODO: Static colliders created or moved onto sleeping bodies are not detected: no contact exists yet.
        staticEditIslandIds.clear();
        staticEditPartners.clear();
        narrowPhaseCollisionDetector.takeContactsOfColliders(edited, staticEditIslandIds, staticEditPartners);
        objectManager.clearEditedStaticColliders();

        objectManager.wakeSleepIslands(staticEditIslandIds);

        BodySoA& bodies = objectManager.bodies;
        for (const Handle partner : staticEditPartners)
        {
            const ObjectDenseIndex colliderIndex = objectManager.colliders.indexOf(partner);
            if (colliderIndex == Handle::NULL_DENSE_INDEX) continue;

            const ObjectDenseIndex bodyIndex = objectManager.colliders.bodyIndex[colliderIndex];
            if (bodies.inGroup(bodyIndex, BodyGroup::Dynamic)) bodies.sleepingTimer[bodyIndex] = 0.0f;
        }
    }

    void Simulation::updateDebugData(Real deltaTime, uint32_t stepCount)
    {
        constexpr Real DEBUG_DATA_SWITCH_INTERVAL = 0.25;

        debugDataResetTimeAccumulator += deltaTime;
        if (debugDataResetTimeAccumulator > DEBUG_DATA_SWITCH_INTERVAL)
        {
            debugDataSnaphot = runtimeDebugData;

            debugDataResetTimeAccumulator = 0.0;

            runtimeDebugData.updatesHappened = 0;
        }

        runtimeDebugData.updatesHappened += stepCount / DEBUG_DATA_SWITCH_INTERVAL;
        runtimeDebugData.updatesSupposedToHappen = std::floor(Real(1.0) / simulationSettings.clockSettings.updateInterval);

        // Track body penetration.
        {
            Vec2 errors{ 0 };
            if (simulationSettings.trackBodyCollisionSolverConstraintErrors)
            {
                errors = collisionSolver.computeConstraintErrors();
            }
            runtimeDebugData.bodyCollisionSolverVelocityError = errors.x;
            runtimeDebugData.bodyCollisionSolverPositionError = errors.y;
        }
    }

    void Simulation::rebuildSpatialData()
    {
        computeColliderWorldPositions(objectManager.colliders.liveRange());
        computeColliderWorldRotations(objectManager.colliders.liveRange());
        buildColliderAABBs(true);

        // Rebuild/refit trees.

        TreesUpdateParams params{};

        params.types[size_t(BroadPhaseInternal::BvhTreeType::Dynamic)] = TreeUpdate::Rebuild;
        params.types[size_t(BroadPhaseInternal::BvhTreeType::Static)] = TreeUpdate::Refit;
        params.types[size_t(BroadPhaseInternal::BvhTreeType::Sleeping)] = TreeUpdate::Rebuild;

        params.ranges[size_t(BroadPhaseInternal::BvhTreeType::Dynamic)] = objectManager.colliders.range(BodyGroup::Dynamic);
        params.ranges[size_t(BroadPhaseInternal::BvhTreeType::Static)] = objectManager.colliders.range(BodyGroup::Static);
        params.ranges[size_t(BroadPhaseInternal::BvhTreeType::Sleeping)] = objectManager.colliders.range(BodyGroup::Sleeping);

        broadPhaseCollisionDetector.updateTrees(params);

        objectManager.spatialDirty = false;
    }

    void Simulation::updateDynamicSpatialData()
    {
        computeColliderWorldPositions(objectManager.colliders.range(BodyGroup::Dynamic));
        computeColliderWorldRotations(objectManager.colliders.range(BodyGroup::Dynamic));
        buildColliderAABBs(false);

        TreesUpdateParams params{};

        params.types[size_t(BroadPhaseInternal::BvhTreeType::Dynamic)] =
            simulationSettings.adaptiveTreeRefit ? TreeUpdate::RefitAdaptive : TreeUpdate::Rebuild;
        params.adaptiveRebuildRatio = simulationSettings.adpativeTreeRebuildRatio;
        params.types[size_t(BroadPhaseInternal::BvhTreeType::Static)] = TreeUpdate::None;
        params.types[size_t(BroadPhaseInternal::BvhTreeType::Sleeping)] = TreeUpdate::None;

        params.ranges[size_t(BroadPhaseInternal::BvhTreeType::Dynamic)] = objectManager.colliders.range(BodyGroup::Dynamic);
        params.ranges[size_t(BroadPhaseInternal::BvhTreeType::Static)] = objectManager.colliders.range(BodyGroup::Static);
        params.ranges[size_t(BroadPhaseInternal::BvhTreeType::Sleeping)] = objectManager.colliders.range(BodyGroup::Sleeping);

        broadPhaseCollisionDetector.updateTrees(params);
    }

    void Simulation::wakeHeldBodies()
    {
        float* ECSTASY_RESTRICT sleepTimerPtr = objectManager.bodies.sleepingTimer.data();
        for (const Interactivity::BodyHolder::HeldBody& held : mainBodyHolder.heldBodies)
        {
            const ObjectDenseIndex bodyIndex = objectManager.bodies.indexOfUnchecked(held.body);
            if (bodyIndex >= objectManager.bodies.getCount()) continue;

            sleepTimerPtr[bodyIndex] = 0.0f;

            objectManager.wakeBody(bodyIndex);
        }
    }

    void Simulation::wakeSleepingContactData()
    {
        if (!objectManager.hasWokenIslands()) return;
        narrowPhaseCollisionDetector.wakeContactData(objectManager.takeWokenIslandIds());
    }

    void Simulation::sleepContactData()
    {
        if (!objectManager.consumeSleptFlag()) return;
        narrowPhaseCollisionDetector.sleepContactData(objectManager.bodies.range(BodyGroup::Sleeping));
    }

    void Simulation::updateSleeping(float deltaTimeF)
    {
        TRACY_SCOPE_N("Update sleeping");

        objectManager.updateSleeping(
            deltaTimeF,
            simulationSettings.sleepSpeedThreshold,
            simulationSettings.sleepTimeThreshold,
            islandManager,
            mainBodyHolder
        );
    }

    void Simulation::refreshSpatialData()
    {
        if (!objectManager.spatialDirty) return;

        if (objectManager.bodies.getCount() == 0)
        {
            broadPhaseCollisionDetector.resetCollisionData();
            objectManager.spatialDirty = false;
            return;
        }

        broadPhaseCollisionDetector.setDataViewers(
            AABBSoAViewer(objectManager.colliders),
            objectManager.colliders.bodyIndex.data()
        );

        Integrator::computeRotationCosSin(objectManager.bodies, objectManager.bodies.liveRange());
        rebuildSpatialData();
    }

    void Simulation::preUpdate(bool enableRenderInterpolation)
    {
        // Set old positions.
        if (enableRenderInterpolation)
        {
            TRACY_SCOPE_NC("Set old position/rotation/wrap-count", PS_AGONY2D::Profiling::Color::Black);

            // Only dynamic bodies move. Static/sleeping ones keep render-old == current.
            BodySoA& bodies = objectManager.bodies;
            const IndexRange dynamic = bodies.range(BodyGroup::Dynamic);
            const size_t begin = dynamic.begin;
            const size_t count = dynamic.size();

            std::copy_n(bodies.com.data() + begin, count, bodies.renderOldCom.data() + begin);
            std::copy_n(bodies.rotation.data() + begin, count, bodies.renderOldRotation.data() + begin);

            std::fill_n(bodies.renderRotationWrapCount.data() + begin, count, Real(0));
        }
    }

    void Simulation::postUpdate(bool enableRenderInterpolation)
    {
        // TODO: Maybe update anyway for raycasting? Yes, later.
        if (!enableRenderInterpolation) return;

        // Commands flushed after the last step may have changed collider lists/shapes: full rebuild, not a dynamic refit.
        if (objectManager.spatialDirty)
        {
            rebuildSpatialData();
            return;
        }

        // That's for renderer to have actual information.
        computeColliderWorldPositions(objectManager.colliders.range(BodyGroup::Dynamic));
        computeColliderWorldRotations(objectManager.colliders.range(BodyGroup::Dynamic));
        buildColliderAABBs(false);

        broadPhaseCollisionDetector.refitTrees(BroadPhaseInternal::BvhTreeTypeFlag::Dynamic);
    }

    void Simulation::buildColliderAABBs(bool includeStaticAndSleeping)
    {
        TRACY_SCOPE_NC("Build collider AABBs", PS_AGONY2D::Profiling::Color::Green);

        // Ranges are in SHAPE index space.
        const auto shapeRange = [includeStaticAndSleeping](const auto& shapes)
            {
                return includeStaticAndSleeping ? shapes.liveRange() : shapes.range(BodyGroup::Dynamic);
            };
        ObjectManager& om = objectManager;
        buildCircleAABBs(om.colliders, om.circles, shapeRange(om.circles));
        buildBoxAABBs(om.colliders, om.boxes, shapeRange(om.boxes));
        buildPolygonAABBs(om.colliders, om.polygons, shapeRange(om.polygons));
        buildCapsuleAABBs(om.colliders, om.capsules, shapeRange(om.capsules));
    }

    void Simulation::computeColliderWorldPositions(IndexRange colliderRange)
    {
        TRACY_SCOPE_N("Compute collider world positions");

        const Vec2* ECSTASY_RESTRICT comPtr = objectManager.bodies.com.data();
        const Real* ECSTASY_RESTRICT bodyCosPtr = objectManager.bodies.rotationCos.data();
        const Real* ECSTASY_RESTRICT bodySinPtr = objectManager.bodies.rotationSin.data();

        const ObjectDenseIndex* ECSTASY_RESTRICT ownerPtr = objectManager.colliders.bodyIndex.data();
        const Vec2* ECSTASY_RESTRICT comOffsetPtr = objectManager.colliders.comOffset.data();

        Real* ECSTASY_RESTRICT worldPosXPtr = objectManager.colliders.worldPosX.data();
        Real* ECSTASY_RESTRICT worldPosYPtr = objectManager.colliders.worldPosY.data();

        // The offset is body-local and relative to the center of mass, so only the body rotation applies.
        // The collider's own local rotation affects its orientation only.
        for (size_t i = colliderRange.begin; i < colliderRange.end; i++)
        {
            const ObjectDenseIndex body = ownerPtr[i];
            const Vec2 offset = comOffsetPtr[i];

            const Real bCos = bodyCosPtr[body];
            const Real bSin = bodySinPtr[body];

            const Vec2 com = comPtr[body];

            worldPosXPtr[i] = com.x + (offset.x * bCos - offset.y * bSin);
            worldPosYPtr[i] = com.y + (offset.x * bSin + offset.y * bCos);
        }
    }

    void Simulation::computeColliderWorldRotations(IndexRange colliderRange)
    {
        TRACY_SCOPE_N("Compute collider world rotations");

        if (colliderRange.empty()) return;

        // worldRotation = bodyRotation + localRotation.
        {
            const Real* ECSTASY_RESTRICT bodyRotationPtr = objectManager.bodies.rotation.data();
            const ObjectDenseIndex* ECSTASY_RESTRICT ownerPtr = objectManager.colliders.bodyIndex.data();
            const Real* ECSTASY_RESTRICT localRotationPtr = objectManager.colliders.localRotation.data();
            Real* ECSTASY_RESTRICT worldRotationPtr = objectManager.colliders.worldRotation.data();

            for (size_t i = colliderRange.begin; i < colliderRange.end; i++)
            {
                const ObjectDenseIndex body = ownerPtr[i];
                worldRotationPtr[i] = bodyRotationPtr[body] + localRotationPtr[i];
            }
        }

        // Wrap rotations to [0, 2pi) range.
        // TODO: wrapColliderRotations must take (colliders, IndexRange) and wrap that range only.
        wrapColliderRotations(objectManager.colliders, colliderRange);

        // Compute cos/sin.
        FastCosSin::array(
            objectManager.colliders.worldRotation.data() + colliderRange.begin,
            objectManager.colliders.worldRotationCos.data() + colliderRange.begin,
            objectManager.colliders.worldRotationSin.data() + colliderRange.begin,
            colliderRange.size()
        );
    }

    void Simulation::applyBodyHolderConstraint(Real deltaTime, const Interactivity::BodyHolder& holder)
    {
        if (!holder.isHolding()) return;

        // Shared by all held bodies.
        const Vec2 holderPosition = holder.getPosition();
        const Vec2 targetVelocity = holder.getVelocity();

        // PD Controller for target acceleration at the grab point.
        // Scale frequency down dynamically to maintain explicit Euler stability (freq < 0.5 / deltaTime).
        constexpr Real baseFrequency = 30.0;
        const Real maxStableFrequency = Real(0.5) / deltaTime;
        const Real frequency = std::fmin(baseFrequency, maxStableFrequency);

        const Real stiffness = frequency * frequency;
        const Real damping = Real(2.0) * frequency;
        const Real angularDamping = std::pow(Real(0.1), deltaTime);

        for (const Interactivity::BodyHolder::HeldBody& held : holder.heldBodies)
        {
            const ObjectDenseIndex bodyIndex = objectManager.bodies.indexOfUnchecked(held.body);
            if (bodyIndex >= objectManager.bodies.getCount()) continue;

            const Real invMass = objectManager.bodies.invMass[bodyIndex];
            if (invMass == 0.0) continue; // Static objects can't be dragged.

            const Real invInertia = objectManager.bodies.invInertia[bodyIndex];

            const Real cosRot = objectManager.bodies.rotationCos[bodyIndex];
            const Real sinRot = objectManager.bodies.rotationSin[bodyIndex];

            // Grab point relative to the COM (body-local offset is relative to the body origin).
            const Vec2 localCenterOfMass = objectManager.bodies.localCenterOfMass[bodyIndex];
            const Vec2 localR = held.localOffset - localCenterOfMass;

            const Vec2 worldR = Vec2(
                localR.x * cosRot - localR.y * sinRot,
                localR.x * sinRot + localR.y * cosRot
            );

            const Vec2 worldCenterOfMass = objectManager.bodies.com[bodyIndex];
            const Vec2 worldGrabPoint = worldCenterOfMass + worldR;

            // Target position of this body's anchor.
            const Vec2 targetPosition = holderPosition + held.targetOffset;

            // Calculate grab point velocity on the rotating body.
            const Vec2 linearVelocity = objectManager.bodies.velocity[bodyIndex];
            const Real angularVelocity = objectManager.bodies.angularVelocity[bodyIndex];
            const Vec2 grabPointVelocity = Vec2(
                linearVelocity.x - angularVelocity * worldR.y,
                linearVelocity.y + angularVelocity * worldR.x
            );

            const Vec2 positionError = targetPosition - worldGrabPoint;
            const Vec2 velocityError = targetVelocity - grabPointVelocity;
            const Vec2 desiredAccel = (stiffness * positionError) + (damping * velocityError);

            // Compute K matrix.
            const Real k00 = invMass + (worldR.y * worldR.y) * invInertia;
            const Real k11 = invMass + (worldR.x * worldR.x) * invInertia;
            const Real k01 = -worldR.x * worldR.y * invInertia;

            const Real det = k00 * k11 - k01 * k01;
            Vec2 force(0.0);
            if (det > 0.0)
            {
                const Real invDet = 1.0 / det;
                force.x = (k11 * desiredAccel.x - k01 * desiredAccel.y) * invDet;
                force.y = (k00 * desiredAccel.y - k01 * desiredAccel.x) * invDet;
            }

            // Apply linear force.
            objectManager.bodies.velocity[bodyIndex] += force * invMass * deltaTime;

            // Apply torque.
            if (invInertia > 0.0)
            {
                const Real torque = worldR.x * force.y - worldR.y * force.x;
                objectManager.bodies.angularVelocity[bodyIndex] += (torque * invInertia) * deltaTime;
            }

            // Apply strong angular velocity damping.
            objectManager.bodies.angularVelocity[bodyIndex] *= angularDamping;
        }
    }
}