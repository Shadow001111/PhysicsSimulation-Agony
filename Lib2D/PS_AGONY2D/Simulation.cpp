#include "Simulation.h"

#include "SimulationImpl/ColliderAABBBuilder.h"
#include "SimulationImpl/LeftOutFunctions.h"

#include "Sleep/SleepDetector.h"

#include "Common/FastCosSin.h"
#include "Common/IslandBuilder.h"
#include "Common/Profiling/Profiler.h"
#include "Common/LowLevel/ControlStatus.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>
#include <iostream>

namespace PS_AGONY2D
{
	Simulation::Simulation() :
		objectStorage(constraintStorage),
		sleepManager(objectStorage, constraintStorage),
		sceneEditor(materialManager, objectStorage, constraintStorage, sleepManager)
	{}

	void Simulation::update(Real deltaTime, bool enableRenderInterpolation)
	{
		PROFILE_SCOPE_NC("Simulation update", Profiling::Color::Wheat);

		if (deltaTime <= 0 && !stepRequested) return;

		// Disable subnormals.
		ControlStatus::RAII raiiCS = {
			ControlStatus::State
			{
				.ftz = true,
				.daz = true
			}
		};
		// TODO: Remember and return control status of threads.
		//       Or maybe set and return it directly in our functions? Because their thread pool still can do tasks between ours? Yes.
		{
			auto& threadingBackend = Threading::getThreadingBackend();
			uint32_t workerCount = std::min<size_t>(threadingBackend.getThreadCount(), getExecutionPolicies().max());

			threadingBackend.launchPrivate(
				workerCount,
				[](void* context, size_t)
				{
					ControlStatus::setState(
						ControlStatus::State
						{
							.ftz = true,
							.daz = true
						}
					);
				},
				nullptr,
				Threading::WorkerRange{ 0u, workerCount }
			);
		}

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
				PROFILE_SCOPE_NC("Physics step", Profiling::Color::Orange);
				physicsStep(fixedDeltaTime);
			}
			postUpdate(enableRenderInterpolation);

			scratchPool.giveBackAll();
		}
		else
		{
			refreshSpatialData();
		}

		updateDebugData(deltaTime, stepCount);

		renderAlpha = clock.getRenderAlpha();

		stepRequested = false;
	}

	void Simulation::wakeCollidersUsingMaterial(MaterialIndex materialIndex)
	{
		const size_t colliderCount = objectStorage.colliders.getCount();
		const MaterialIndex* const colliderMaterials = objectStorage.colliders.materialIndex.data();
		const DenseIndex* const ownerPtr = objectStorage.colliders.bodyIndex.data();
		const uint32_t* const sleepIdPtr = objectStorage.bodies.sleepIslandId.data();
		const IndexRange sleeping = objectStorage.bodies.range(BodyGroup::Sleeping);

		staticEditIslandIds.clear();
		for (size_t i = 0; i < colliderCount; i++)
		{
			if (colliderMaterials[i] != materialIndex) continue;

			const DenseIndex body = ownerPtr[i];
			if (body - sleeping.begin < sleeping.size()) staticEditIslandIds.push_back(sleepIdPtr[body]);
			else sceneEditor.markColliderEdited(static_cast<DenseIndex>(i)); // No-op unless static.
		}

		// Duplicates and dead ids are skipped.
		sleepManager.wakeSleepIslands(staticEditIslandIds);
	}

	std::optional<CollisionCallbackIndex> Simulation::createCollisionCallback(CollisionCallback function, void* userData)
	{
		return collisionCallbackManager.create(function, userData);
	}

	bool Simulation::destroyCollisionCallback(CollisionCallbackIndex callbackIndex)
	{
		if (!collisionCallbackManager.destroy(callbackIndex))
			return false;

		ColliderSoA& colliders = objectStorage.colliders;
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

	bool Simulation::setColliderCollisionCallback(DenseIndex colliderIndex, CollisionCallbackIndex callbackIndex, Real impulseThreshold)
	{
		ColliderSoA& colliders = objectStorage.colliders;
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
		PROFILE_SCOPE_N("Dispatch collision events");

		std::span<const CollisionEvent> events = collisionSolver.getCollisionEvents();
		auto apis_ = apis();
		collisionCallbackManager.invoke(events, apis_);
	}

	void Simulation::mainBodyHolderRotateAroundPivot(Real deltaRadians)
	{
		if (!mainBodyHolder.isHolding() || deltaRadians == Real(0)) return;

		const Real c = std::cos(deltaRadians);
		const Real s = std::sin(deltaRadians);

		bool anyRotated = false;
		for (Interactivity::BodyHolder::HeldBody& held : mainBodyHolder.heldBodies)
		{
			DenseIndex bodyIndex = objectStorage.bodies.indexOf(held.body);
			if (bodyIndex >= objectStorage.bodies.getCount()) continue;

			if (objectStorage.bodies.invMass[bodyIndex] == Real(0)) continue;

			bodyIndex = sleepManager.wakeBody(bodyIndex);

			// Rotate the target anchor offset around the holder (mouse) position.
			const Real ox = held.targetOffset.x;
			const Real oy = held.targetOffset.y;
			held.targetOffset.x = ox * c - oy * s;
			held.targetOffset.y = ox * s + oy * c;

			// Rotate the body's own orientation around its COM so the rigid assembly turns as a whole.
			objectStorage.bodies.rotation[bodyIndex] += deltaRadians;
			anyRotated = true;
		}

		if (anyRotated)
		{
			const IndexRange dynamicRange = objectStorage.bodies.range(BodyGroup::Dynamic);
			wrapBodyRotations(objectStorage.bodies, dynamicRange);
			computeRotationCosSin(objectStorage.bodies, dynamicRange);
			objectStorage.spatialDirty = true;
		}
	}

	void Simulation::collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const
	{
		const uint32_t root = memoryTracking.createNode("Simulation", 0, parentNodeIndex);

		memoryTracking.createNode("Bodies", objectStorage.bodies.getMemoryUsage(), root);
		memoryTracking.createNode("Colliders", objectStorage.colliders.getMemoryUsage(), root);

		const uint32_t shapes = memoryTracking.createNode("Shapes", 0, root);
		memoryTracking.createNode("Circles", objectStorage.circles.getMemoryUsage(), shapes);
		memoryTracking.createNode("Boxes", objectStorage.boxes.getMemoryUsage(), shapes);
		memoryTracking.createNode("Polygons", objectStorage.polygons.getMemoryUsage(), shapes);
		memoryTracking.createNode("Capsules", objectStorage.capsules.getMemoryUsage(), shapes);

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
		const uint32_t collisionNode = memoryTracking.createNode("Collisions", 0, solvers);
		collisionSolver.collectMemoryUsage(memoryTracking, collisionNode);

		for (int i = 0; i < int(PS_AGONY2D::ConstraintType::COUNT); i++)
		{
			const auto& system = getConstraintSystem(PS_AGONY2D::ConstraintType(i));
			const uint32_t systemNode = memoryTracking.createNode(system.getName(), 0, solvers);
			system.collectSolverMemoryUsage(memoryTracking, systemNode);
		}

		memoryTracking.createNode("Solving planner", SolvingPlanner::threadLocal().getMemoryUsage(), root);

		memoryTracking.createNode("Constraint scheduler", constraintScheduler.getMemoryUsage(), root);

		memoryTracking.createNode("CCD", continuousCollisionDetector.getMemoryUsage(), root);

		memoryTracking.createNode("Updater manager", updaterManager.getMemoryUsage(), root);

		{
			const uint32_t buffersRoot = memoryTracking.createNode("Scratch buffers", 0, root);

			const size_t bufferCount = scratchPool.bufferCount();
			for (size_t i = 0; i < bufferCount; i++)
			{
				const size_t capacity = scratchPool.bufferCapacityBytes(i);

				memoryTracking.createNode("Buffer", capacity, buffersRoot);
			}
		}

		const uint32_t other = memoryTracking.createNode("Other", 0, root);

		sleepManager.collectSleepMemoryUsage(memoryTracking, other);
		memoryTracking.createNode("Static edit island ids", getVectorMemoryUsage(staticEditIslandIds), other);
		memoryTracking.createNode("Static edit partners", getVectorMemoryUsage(staticEditPartners), other);
	}

	void Simulation::getQuietMask(std::vector<uint8_t>& outMask) const
	{
		SleepDetector::getQuietMask(outMask, objectStorage.bodies, simulationSettings.sleepSpeedThreshold);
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
		if (objectStorage.bodies.getCount() == 0)
		{
			narrowPhaseCollisionDetector.resetCollisionData();
			broadPhaseCollisionDetector.resetCollisionData();
			return;
		}

		if (!simulationSettings.sleepingEnabled) sleepManager.wakeAllBodies();
		wakeHeldBodies();
		setDataViewers();

		// Must run while no dense indices are held by the step.
		reorderDynamicObjects();

		// Edits don't update collider poses, and continuous collision reads them before integration.
		if (objectStorage.spatialDirty)
		{
			computeRotationCosSin(objectStorage.bodies, objectStorage.bodies.liveRange());
			computeColliderWorldPositions(objectStorage.colliders.liveRange());
			computeColliderWorldRotations(objectStorage.colliders.liveRange());
		}

		// Continuous collision: remember the pre-integration pose (after wakes, they reorder bodies).
		const bool continuousCollision = simulationSettings.continuousCollisionEnabled;
		if (continuousCollision)
		{
			continuousCollisionDetector.settings = simulationSettings.ccdSettings;
			continuousCollisionDetector.snapshotPoses(objectStorage.bodies, objectStorage.colliders, scratchPool);
		}

		integrateAndApplyConstraints(deltaTime);

		// Computing important data.
		const IndexRange dynamicRange = objectStorage.bodies.range(BodyGroup::Dynamic);
		wrapBodyRotations(objectStorage.bodies, dynamicRange);
		computeRotationCosSin(objectStorage.bodies, dynamicRange);

		// Full pass only after structural changes (create/destroy/sleep/commands); otherwise dynamic bodies only.
		if (objectStorage.spatialDirty) rebuildSpatialData();
		else updateDynamicSpatialData();

		// Fast dynamic vs static: move tunneling bodies back to their time of impact, then refresh their AABBs.
		if (continuousCollision)
		{
			const auto* staticTreePtr = broadPhaseCollisionDetector.getTree(BvhTreeType::Static);
			const auto* sleepingTreePtr = broadPhaseCollisionDetector.getTree(BvhTreeType::Sleeping);

			bool const anyHit = continuousCollisionDetector.resolve(
				scratchPool,
				objectStorage.bodies, objectStorage.colliders,
				objectStorage.circles,
				objectStorage.boxes,
				objectStorage.polygons,
				objectStorage.capsules,
				staticTreePtr,
				sleepingTreePtr
			);
			if (anyHit)
			{
				buildColliderAABBs(false);
				broadPhaseCollisionDetector.refitTrees(BvhTreeTypeFlag::Dynamic);
			}
		}

		// Invalidate island body collision edges. 'collisionStep' will update it if collisions exist.
		islandBodyCollisionEdges = {};

		// Take a collision step.
		if (objectStorage.colliders.getCount() > 1)
		{
			collisionStep();
		}
		else
		{
			narrowPhaseCollisionDetector.resetCollisionData();
		}

		const bool sleepingEnabled = simulationSettings.sleepingEnabled;

		// Build islands.
		uint32_t islandCount;
		if (sleepingEnabled)
		{
			PROFILE_SCOPE_N("Build islands");

			IslandBuilder builder;

			IslandBuilder::BodyContext context{
				objectStorage.bodies.range(BodyGroup::Dynamic),
				objectStorage.bodies.getCount(),
				objectStorage.bodies.islandId.data()
			};

			builder.reset(context, scratchPool);

			builder.step(islandBodyCollisionEdges);
			for (auto* constraintSystem : constraintStorage.getSystems())
			{
				builder.step(constraintSystem->getActiveEdges());
			}

			builder.finalize(context, scratchPool);
			islandCount = builder.getIslandCount();
		}

		//
		flushCommands();
		if (sleepingEnabled)
		{
			sleepManager.updateSleeping(
				scratchPool,
				static_cast<float>(deltaTime),
				simulationSettings.sleepSpeedThreshold,
				simulationSettings.sleepTimeThreshold,
				islandCount,
				mainBodyHolder
			);
			sleepContactData();
		}
	}

	void Simulation::setDataViewers()
	{
		broadPhaseCollisionDetector.setDataViewers(
			AABBSoAViewer(objectStorage.colliders),
			objectStorage.colliders.bodyIndex.data()
		);

		narrowPhaseCollisionDetector.setDataViewers(
			BodySoAViewer(objectStorage.bodies),
			ColliderSoAViewer(objectStorage.colliders),
			CircleSoAViewer(objectStorage.circles),
			BoxSoAViewer(objectStorage.boxes),
			PolygonSoAViewer(objectStorage.polygons),
			CapsuleSoAViewer(objectStorage.capsules)
		);

		collisionSolver.setDataViewers(
			objectStorage.bodies,
			ColliderSoAViewer(objectStorage.colliders),
			materialManager.getMaterials().data()
		);

		raycaster.setDataViewers(
			ColliderSoAViewer(objectStorage.colliders),
			CircleSoAViewer(objectStorage.circles),
			BoxSoAViewer(objectStorage.boxes),
			PolygonSoAViewer(objectStorage.polygons),
			CapsuleSoAViewer(objectStorage.capsules)
		);
	}

	void Simulation::integrateAndApplyConstraints(Real deltaTime)
	{
		const IndexRange dynamicRange = objectStorage.bodies.range(BodyGroup::Dynamic);

		// Get memory for acceleration array.
		objectStorage.bodies.acquireAccelerationScratchField(scratchPool);

		Vec2* accelerationPtr;
		{
			accelerationPtr = objectStorage.bodies.getAccelerationPtr().get();
			if (accelerationPtr == nullptr)
			{
				std::cerr << "[Simulation][integrateAndApplyConstraints]: Failed to acquire memory for acceleration array. Integration, constraints and updaters won't run.\n";
				return;
			}
		}

		// Reset acceleration.
		{
			std::fill(
				accelerationPtr + dynamicRange.begin,
				accelerationPtr + dynamicRange.end,
				Vec2()
			);
		}

		// Accelerate.
		updaterManager.run(UpdaterPhase::Acceleration, *this, objectStorage.bodies, deltaTime);

		// Integrate and apply constraints.
		Integrator::Context integratorContext
		{
			objectStorage.bodies,
			dynamicRange,
			deltaTime,
			accelerationPtr
		};

		if (simulationSettings.integratorType == Integrator::IntegratorType::SemiImplicit)
		{
			// Integration first phase.
			Integrator::semiImplicit_Velocities(integratorContext);
			updaterManager.run(UpdaterPhase::BeforeConstraints, *this, objectStorage.bodies, deltaTime);
			objectStorage.bodies.giveBackAccelerationScratchField(scratchPool);

			// Solve constraints.
			applyBodyHolderConstraint(deltaTime, mainBodyHolder);
			solveConstraints(deltaTime);

			// Integration second phase.
			Integrator::semiImplicit_Kinematics(integratorContext);
		}
		else if (simulationSettings.integratorType == Integrator::IntegratorType::VelocityVerlet)
		{
			// Integration first phase.
			Integrator::velocityVerlet_Phase1(integratorContext);
			updaterManager.run(UpdaterPhase::BeforeConstraints, *this, objectStorage.bodies, deltaTime);

			// Solve constraints.
			applyBodyHolderConstraint(deltaTime, mainBodyHolder);
			solveConstraints(deltaTime);

			// Integration second phase.
			Integrator::velocityVerlet_Phase2(integratorContext);

			objectStorage.bodies.giveBackAccelerationScratchField(scratchPool);
		}
	}

	void Simulation::solveConstraints(Real deltaTime)
	{
		PROFILE_SCOPE_NC("Solve constraints", Profiling::Color::OliveDrab);

		std::array<ConstraintScheduler::ScheduledSolver, size_t(ConstraintType::COUNT)> scheduledSolvers;
		size_t scheduledCount = 0;

		for (IConstraintSystem* system : constraintStorage.getSystems())
		{
			if (system->getCount() == 0) continue;

			system->prepare(objectStorage.bodies, scratchPool);

			IConstraintSolver& solver = system->getSolver();
			if (solver.getWaveCount() == 0)
			{
				solver.releaseScratch(scratchPool);
				continue;
			}

			scheduledSolvers[scheduledCount++] = { &solver, system->iterations };
		}

		constraintScheduler.solve({ scheduledSolvers.data(), scheduledCount }, deltaTime, scratchPool);
	}

	void Simulation::collisionStep()
	{
		// Broad phase.
		DynamicScratch<DensePair> broad = scratchPool.acquireDynamic<DensePair>(
			broadPhaseCollisionDetector.getPairCapacityHint());

		broadPhaseCollisionDetector.findCollisions(scratchPool, broad);
		if (broad.empty())
		{
			narrowPhaseCollisionDetector.resetCollisionData();
			return;
		}

		// Narrow phase.
		std::span<CollisionData> narrow = narrowPhaseCollisionDetector.findCollisions(scratchPool, broad);
		broad.release();
		if (narrow.empty())
		{
			narrowPhaseCollisionDetector.rebuildContactCache();
			return;
		}

		// Wake colliding sleeping bodies before solving.
		{
			PROFILE_SCOPE_N("Wake colliding bodies");
			sleepManager.wakeIslandsOfContacts(narrow);
		}
		wakeSleepingContactData();
		narrow = narrowPhaseCollisionDetector.getBodyCollisionData();

		// Update span.
		islandBodyCollisionEdges = collisionSolver.fillCollidingBodyPairs(narrow);

		// Collision resolution.
		collisionSolver.solveCollisions(
			scratchPool,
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
		sceneEditor.flushCommands();
		wakeIslandsOfEditedStatics();
		setDataViewers();
		handleDestroyedMaterials();
		setDataViewers();

		wakeSleepingContactData();
		sleepContactData();
	}

	void Simulation::handleDestroyedMaterials()
	{
		{
			auto& changedMaterials = materialManager.changedMaterials;
			for (MaterialIndex materialIndex : changedMaterials)
			{
				wakeCollidersUsingMaterial(materialIndex);
			}
			changedMaterials.clear();
		}
		{
			auto& destroyedMaterials = materialManager.destroyedMaterials;
			for (MaterialIndex materialIndex : destroyedMaterials)
			{
				wakeCollidersUsingMaterial(materialIndex);

				MaterialIndex* const colliderMaterials = objectStorage.colliders.materialIndex.data();
				const size_t colliderCount = objectStorage.colliders.getCount();
				for (size_t i = 0; i < colliderCount; i++)
				{
					if (colliderMaterials[i] == materialIndex)
						colliderMaterials[i] = 0;
				}
			}
			materialManager.releaseDestroyedMaterials();
		}
	}

	void Simulation::wakeIslandsOfEditedStatics()
	{
		const std::span<const Handle> edited = sceneEditor.getEditedStaticColliders();
		if (edited.empty()) return;

		PROFILE_SCOPE_N("Wake on static change");

		// TODO: Static colliders created or moved onto sleeping bodies are not detected: no contact exists yet.
		staticEditIslandIds.clear();
		staticEditPartners.clear();
		narrowPhaseCollisionDetector.takeContactsOfColliders(scratchPool, edited, staticEditIslandIds, staticEditPartners);
		sceneEditor.clearEditedStaticColliders();

		sleepManager.wakeSleepIslands(staticEditIslandIds);

		BodySoA& bodies = objectStorage.bodies;
		for (const Handle partner : staticEditPartners)
		{
			const DenseIndex colliderIndex = objectStorage.colliders.indexOf(partner);
			if (colliderIndex == Handle::NULL_DENSE_INDEX) continue;

			const DenseIndex bodyIndex = objectStorage.colliders.bodyIndex[colliderIndex];
			if (bodies.inGroup(bodyIndex, BodyGroup::Dynamic)) bodies.sleepingTimer[bodyIndex] = 0.0f;
		}
	}

	void Simulation::updateDebugData(Real deltaTime, uint32_t stepCount)
	{
		constexpr Real DEBUG_DATA_SWITCH_INTERVAL = 0.25;

		debugDataTimeAccumulator += deltaTime;
		debugDataStepCount += stepCount;
		if (debugDataTimeAccumulator < DEBUG_DATA_SWITCH_INTERVAL) return;

		debugDataSnapshot.updatesHappened = static_cast<uint32_t>(std::round(debugDataStepCount / debugDataTimeAccumulator));
		debugDataSnapshot.updatesSupposedToHappen = static_cast<uint32_t>(std::round(Real(1) / simulationSettings.clockSettings.updateInterval));

		debugDataTimeAccumulator = 0;
		debugDataStepCount = 0;
	}

	void Simulation::rebuildSpatialData()
	{
		computeColliderWorldPositions(objectStorage.colliders.liveRange());
		computeColliderWorldRotations(objectStorage.colliders.liveRange());
		buildColliderAABBs(true);

		// Rebuild/refit trees.

		TreesUpdateParams params{};

		params.types[size_t(BvhTreeType::Dynamic)] = TreeUpdate::Rebuild;
		params.types[size_t(BvhTreeType::Static)] = TreeUpdate::Refit;
		params.types[size_t(BvhTreeType::Sleeping)] = TreeUpdate::Rebuild;

		params.ranges[size_t(BvhTreeType::Dynamic)] = objectStorage.colliders.range(BodyGroup::Dynamic);
		params.ranges[size_t(BvhTreeType::Static)] = objectStorage.colliders.range(BodyGroup::Static);
		params.ranges[size_t(BvhTreeType::Sleeping)] = objectStorage.colliders.range(BodyGroup::Sleeping);

		broadPhaseCollisionDetector.updateTrees(params, scratchPool);

		objectStorage.spatialDirty = false;
	}

	void Simulation::updateDynamicSpatialData()
	{
		computeColliderWorldPositions(objectStorage.colliders.range(BodyGroup::Dynamic));
		computeColliderWorldRotations(objectStorage.colliders.range(BodyGroup::Dynamic));
		buildColliderAABBs(false);

		TreesUpdateParams params{};

		params.types[size_t(BvhTreeType::Dynamic)] =
			simulationSettings.adaptiveTreeRefit ? TreeUpdate::RefitAdaptive : TreeUpdate::Rebuild;
		params.adaptiveRebuildRatio = simulationSettings.adaptiveTreeRebuildRatio;
		params.types[size_t(BvhTreeType::Static)] = TreeUpdate::None;
		params.types[size_t(BvhTreeType::Sleeping)] = TreeUpdate::None;

		params.ranges[size_t(BvhTreeType::Dynamic)] = objectStorage.colliders.range(BodyGroup::Dynamic);
		params.ranges[size_t(BvhTreeType::Static)] = objectStorage.colliders.range(BodyGroup::Static);
		params.ranges[size_t(BvhTreeType::Sleeping)] = objectStorage.colliders.range(BodyGroup::Sleeping);

		broadPhaseCollisionDetector.updateTrees(params, scratchPool);
	}

	void Simulation::reorderDynamicObjects()
	{
		const uint32_t interval = simulationSettings.spatialReorderInterval;
		if (interval == 0 || ++stepsSinceSpatialReorder < interval || objectStorage.spatialDirty)
		{
			return;
		}

		PROFILE_SCOPE_N("Reorder dynamic objects");

		const BvhTree& dynamicTree = *broadPhaseCollisionDetector.getTree(BvhTreeType::Dynamic);
		const IndexRange dynamicColliders = objectStorage.colliders.range(BodyGroup::Dynamic);
		if (dynamicTree.colliderCount() != dynamicColliders.end - dynamicColliders.begin)
		{
			return;
		}

		stepsSinceSpatialReorder = 0;
		objectStorage.reorderDynamicObjects({ dynamicTree.colliderIndexData(), dynamicTree.colliderCount() });

		// The tree stores collider indices, so it has to be rebuilt before anything queries it.
		TreesUpdateParams params{};
		params.types[size_t(BvhTreeType::Dynamic)] = TreeUpdate::Rebuild;
		params.types[size_t(BvhTreeType::Static)] = TreeUpdate::None;
		params.types[size_t(BvhTreeType::Sleeping)] = TreeUpdate::None;
		params.ranges[size_t(BvhTreeType::Dynamic)] = dynamicColliders;

		broadPhaseCollisionDetector.updateTrees(params, scratchPool);
	}

	void Simulation::wakeHeldBodies()
	{
		float* ECSTASY_RESTRICT sleepTimerPtr = objectStorage.bodies.sleepingTimer.data();
		for (const Interactivity::BodyHolder::HeldBody& held : mainBodyHolder.heldBodies)
		{
			const DenseIndex bodyIndex = objectStorage.bodies.indexOf(held.body);
			if (bodyIndex >= objectStorage.bodies.getCount()) continue;

			sleepTimerPtr[bodyIndex] = 0.0f;

			sleepManager.wakeBody(bodyIndex);
		}
	}

	void Simulation::wakeSleepingContactData()
	{
		if (!sleepManager.hasWokenIslands()) return;
		narrowPhaseCollisionDetector.wakeContactData(scratchPool, sleepManager.takeWokenIslandIds());
	}

	void Simulation::sleepContactData()
	{
		if (!sleepManager.consumeSleptFlag()) return;
		narrowPhaseCollisionDetector.sleepContactData(objectStorage.bodies.range(BodyGroup::Sleeping));
	}

	void Simulation::refreshSpatialData()
	{
		if (!objectStorage.spatialDirty) return;

		if (objectStorage.bodies.getCount() == 0)
		{
			broadPhaseCollisionDetector.resetCollisionData();
			objectStorage.spatialDirty = false;
			return;
		}

		broadPhaseCollisionDetector.setDataViewers(
			AABBSoAViewer(objectStorage.colliders),
			objectStorage.colliders.bodyIndex.data()
		);

		computeRotationCosSin(objectStorage.bodies, objectStorage.bodies.liveRange());
		rebuildSpatialData();
	}

	void Simulation::preUpdate(bool enableRenderInterpolation)
	{
		// Set old positions.
		if (enableRenderInterpolation)
		{
			PROFILE_SCOPE_NC("Set old position/rotation/wrap-count", Profiling::Color::Black);

			// Only dynamic bodies move. Static/sleeping ones keep render-old == current.
			BodySoA& bodies = objectStorage.bodies;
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
		// Commands flushed after the last step may have changed collider lists/shapes: full rebuild, not a dynamic refit.
		if (objectStorage.spatialDirty)
		{
			rebuildSpatialData();
			return;
		}

		// TODO: Maybe update anyway for raycasting? Yes, later.
		if (!enableRenderInterpolation) return;

		// That's for renderer to have actual information.
		computeColliderWorldPositions(objectStorage.colliders.range(BodyGroup::Dynamic));
		computeColliderWorldRotations(objectStorage.colliders.range(BodyGroup::Dynamic));
		buildColliderAABBs(false);

		broadPhaseCollisionDetector.refitTrees(BvhTreeTypeFlag::Dynamic);
	}

	void Simulation::buildColliderAABBs(bool includeStaticAndSleeping)
	{
		PROFILE_SCOPE_NC("Build collider AABBs", Profiling::Color::Green);

		// Ranges are in SHAPE index space.
		const auto shapeRange = [includeStaticAndSleeping](const auto& shapes)
			{
				return includeStaticAndSleeping ? shapes.liveRange() : shapes.range(BodyGroup::Dynamic);
			};
		ObjectStorage& storage = objectStorage;
		buildCircleAABBs(storage.colliders, storage.circles, shapeRange(storage.circles));
		buildBoxAABBs(storage.colliders, storage.boxes, shapeRange(storage.boxes));
		buildPolygonAABBs(storage.colliders, storage.polygons, shapeRange(storage.polygons));
		buildCapsuleAABBs(storage.colliders, storage.capsules, shapeRange(storage.capsules));
	}

	void Simulation::computeColliderWorldPositions(IndexRange colliderRange)
	{
		PROFILE_SCOPE_N("Compute collider world positions");

		const Vec2* ECSTASY_RESTRICT comPtr = objectStorage.bodies.com.data();
		const Real* ECSTASY_RESTRICT bodyCosPtr = objectStorage.bodies.rotationCos.data();
		const Real* ECSTASY_RESTRICT bodySinPtr = objectStorage.bodies.rotationSin.data();

		const DenseIndex* ECSTASY_RESTRICT ownerPtr = objectStorage.colliders.bodyIndex.data();
		const Vec2* ECSTASY_RESTRICT comOffsetPtr = objectStorage.colliders.comOffset.data();

		Real* ECSTASY_RESTRICT worldPosXPtr = objectStorage.colliders.worldPosX.data();
		Real* ECSTASY_RESTRICT worldPosYPtr = objectStorage.colliders.worldPosY.data();

		// The offset is body-local and relative to the center of mass, so only the body rotation applies.
		// The collider's own local rotation affects its orientation only.
		for (size_t i = colliderRange.begin; i < colliderRange.end; i++)
		{
			const DenseIndex body = ownerPtr[i];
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
		PROFILE_SCOPE_N("Compute collider world rotations");

		if (colliderRange.empty()) return;

		// worldRotation = bodyRotation + localRotation.
		{
			const Real* ECSTASY_RESTRICT bodyRotationPtr = objectStorage.bodies.rotation.data();
			const DenseIndex* ECSTASY_RESTRICT ownerPtr = objectStorage.colliders.bodyIndex.data();
			const Real* ECSTASY_RESTRICT localRotationPtr = objectStorage.colliders.localRotation.data();
			Real* ECSTASY_RESTRICT worldRotationPtr = objectStorage.colliders.worldRotation.data();

			for (size_t i = colliderRange.begin; i < colliderRange.end; i++)
			{
				const DenseIndex body = ownerPtr[i];
				worldRotationPtr[i] = bodyRotationPtr[body] + localRotationPtr[i];
			}
		}

		// Wrap rotations to [0, 2pi) range.
		wrapColliderRotations(objectStorage.colliders, colliderRange);

		// Compute cos/sin.
		FastCosSin::array(
			objectStorage.colliders.worldRotation.data() + colliderRange.begin,
			objectStorage.colliders.worldRotationCos.data() + colliderRange.begin,
			objectStorage.colliders.worldRotationSin.data() + colliderRange.begin,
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
			const DenseIndex bodyIndex = objectStorage.bodies.indexOf(held.body);
			if (bodyIndex >= objectStorage.bodies.getCount()) continue;

			const Real invMass = objectStorage.bodies.invMass[bodyIndex];
			if (invMass == 0.0) continue; // Static objects can't be dragged.

			const Real invInertia = objectStorage.bodies.invInertia[bodyIndex];

			const Real cosRot = objectStorage.bodies.rotationCos[bodyIndex];
			const Real sinRot = objectStorage.bodies.rotationSin[bodyIndex];

			// Grab point relative to the COM (body-local offset is relative to the body origin).
			const Vec2 localCenterOfMass = objectStorage.bodies.localCenterOfMass[bodyIndex];
			const Vec2 localR = held.localOffset - localCenterOfMass;

			const Vec2 worldR = Vec2(
				localR.x * cosRot - localR.y * sinRot,
				localR.x * sinRot + localR.y * cosRot
			);

			const Vec2 worldCenterOfMass = objectStorage.bodies.com[bodyIndex];
			const Vec2 worldGrabPoint = worldCenterOfMass + worldR;

			// Target position of this body's anchor.
			const Vec2 targetPosition = holderPosition + held.targetOffset;

			// Calculate grab point velocity on the rotating body.
			const Vec2 linearVelocity = objectStorage.bodies.velocity[bodyIndex];
			const Real angularVelocity = objectStorage.bodies.angularVelocity[bodyIndex];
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
			objectStorage.bodies.velocity[bodyIndex] += force * invMass * deltaTime;

			// Apply torque.
			if (invInertia > 0.0)
			{
				const Real torque = worldR.x * force.y - worldR.y * force.x;
				objectStorage.bodies.angularVelocity[bodyIndex] += (torque * invInertia) * deltaTime;
			}

			// Apply strong angular velocity damping.
			objectStorage.bodies.angularVelocity[bodyIndex] *= angularDamping;
		}
	}
}