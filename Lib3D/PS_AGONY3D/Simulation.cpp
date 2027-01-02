#include "Simulation.h"

#include "SimulationImpl/ColliderAABBBuilder.h"

#include "Sleep/SleepDetector.h"

#include "Common/IslandBuilder.h"
#include "Common/Profiling/Profiler.h"
#include "Common/LowLevel/ControlStatus.h"

#include "Ecstasy/Core/Portability.h"

#include <algorithm>
#include <cmath>
#include <iostream>
#include <numeric>

namespace PS_AGONY3D
{
	Simulation::Simulation() :
		objectStorage(constraintStorage),
		sleepManager(objectStorage, constraintStorage),
		sceneEditor(materialManager, objectStorage, constraintStorage, sleepManager)
	{}

	void Simulation::update(Real deltaTime, bool enableRenderInterpolation)
	{
		PROFILE_SCOPE_NC("Simulation update", Profiling::Color::Wheat);

		if (deltaTime <= 0 && !stepRequested)
		{
			return;
		}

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
				Threading::WorkerRange{0u, workerCount}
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
			if (colliderMaterials[i] != materialIndex)
			{
				continue;
			}

			const DenseIndex body = ownerPtr[i];
			if (body - sleeping.begin < sleeping.size())
			{
				staticEditIslandIds.push_back(sleepIdPtr[body]);
			}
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
		{
			return false;
		}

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
		{
			return false;
		}

		if (callbackIndex == 0)
		{
			colliders.callbackId[colliderIndex] = 0;
			colliders.eventThreshold[colliderIndex] = NO_COLLISION_EVENT_THRESHOLD;
			return true;
		}

		if (!collisionCallbackManager.isAlive(callbackIndex) || !(impulseThreshold >= Real(0)))
		{
			return false;
		}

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

	void Simulation::mainBodyHolderRotateAroundPivot(const Quat& deltaRotation)
	{
		for (Interactivity::BodyHolder::HeldBody& held : mainBodyHolder.heldBodies)
		{
			DenseIndex bodyIndex = objectStorage.bodies.indexOf(held.body);
			if (bodyIndex == Handle::NULL_DENSE_INDEX || objectStorage.bodies.invMass[bodyIndex] == Real(0))
			{
				continue;
			}

			bodyIndex = sleepManager.wakeBody(bodyIndex);

			// The anchor turns around the holder and the body around its center of mass, so the assembly turns as a whole.
			held.targetOffset = deltaRotation * held.targetOffset;
			objectStorage.bodies.rotation[bodyIndex] = glm::normalize(deltaRotation * objectStorage.bodies.rotation[bodyIndex]);
			objectStorage.spatialDirty = true;
		}
	}

	void Simulation::collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const
	{
		const uint32_t root = memoryTracking.createNode("Simulation", 0, parentNodeIndex);

		memoryTracking.createNode("Bodies", objectStorage.bodies.getMemoryUsage(), root);
		memoryTracking.createNode("Colliders", objectStorage.colliders.getMemoryUsage(), root);

		const uint32_t shapes = memoryTracking.createNode("Shapes", 0, root);
		memoryTracking.createNode("Spheres", objectStorage.spheres.getMemoryUsage(), shapes);
		memoryTracking.createNode("Boxes", objectStorage.boxes.getMemoryUsage(), shapes);
		memoryTracking.createNode("Polyhedra", objectStorage.polyhedra.getMemoryUsage(), shapes);
		memoryTracking.createNode("Capsules", objectStorage.capsules.getMemoryUsage(), shapes);

		const uint32_t constraints = memoryTracking.createNode("Constraints", 0, root);
		for (int i = 0; i < int(PS_AGONY3D::ConstraintType::COUNT); i++)
		{
			const auto& system = getConstraintSystem(PS_AGONY3D::ConstraintType(i));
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

		for (int i = 0; i < int(PS_AGONY3D::ConstraintType::COUNT); i++)
		{
			const auto& system = getConstraintSystem(PS_AGONY3D::ConstraintType(i));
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

		if (!simulationSettings.sleepingEnabled)
		{
			sleepManager.wakeAllBodies();
		}
		wakeHeldBodies();
		setDataViewers();

		// Must run while no dense indices are held by the step.
		reorderDynamicObjects();

		// Edits don't update collider poses, and continuous collision reads them before integration.
		if (objectStorage.spatialDirty)
		{
			computeColliderWorldPoses(objectStorage.colliders.liveRange());
		}

		// Continuous collision: remember the pre-integration pose (after wakes, they reorder bodies).
		const bool continuousCollision = simulationSettings.continuousCollisionEnabled;
		if (continuousCollision)
		{
			continuousCollisionDetector.settings = simulationSettings.ccdSettings;
			continuousCollisionDetector.snapshotPoses(objectStorage.bodies, objectStorage.colliders, scratchPool);
		}

		integrateAndApplyConstraints(deltaTime);

		// Full pass only after structural changes (create/destroy/sleep/commands); otherwise dynamic bodies only.
		if (objectStorage.spatialDirty)
		{
			rebuildSpatialData();
		}
		else
		{
			updateDynamicSpatialData();
		}

		// Fast dynamic vs static: move tunneling bodies back to their time of impact, then refresh their AABBs.
		if (continuousCollision)
		{
			const auto* staticTreePtr = broadPhaseCollisionDetector.getTree(BvhTreeType::Static);
			const auto* sleepingTreePtr = broadPhaseCollisionDetector.getTree(BvhTreeType::Sleeping);

			bool const anyHit = continuousCollisionDetector.resolve(
				scratchPool,
				objectStorage.bodies, objectStorage.colliders,
				objectStorage.spheres,
				objectStorage.boxes,
				objectStorage.polyhedra,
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

		objectStorage.bodies.giveBackInertiaScratchField(scratchPool);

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
			SphereSoAViewer(objectStorage.spheres),
			BoxSoAViewer(objectStorage.boxes),
			PolyhedronSoAViewer(objectStorage.polyhedra),
			CapsuleSoAViewer(objectStorage.capsules)
		);

		collisionSolver.setDataViewers(
			objectStorage.bodies,
			ColliderSoAViewer(objectStorage.colliders),
			materialManager.getMaterials().data()
		);

		raycaster.setDataViewers(
			ColliderSoAViewer(objectStorage.colliders),
			SphereSoAViewer(objectStorage.spheres),
			BoxSoAViewer(objectStorage.boxes),
			PolyhedronSoAViewer(objectStorage.polyhedra),
			CapsuleSoAViewer(objectStorage.capsules)
		);
	}

	void Simulation::integrateAndApplyConstraints(Real deltaTime)
	{
		const IndexRange dynamicRange = objectStorage.bodies.range(BodyGroup::Dynamic);

		// Get memory for acceleration array.
		objectStorage.bodies.acquireAccelerationScratchField(scratchPool);

		Vec3* accelerationPtr;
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
				Vec3(0)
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
			if (mainBodyHolder.isHolding() || hasConstraints())
			{
				updateWorldInertia();
			}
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
			if (mainBodyHolder.isHolding() || hasConstraints())
			{
				updateWorldInertia();
			}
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
			if (system->getCount() == 0)
			{
				continue;
			}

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

	bool Simulation::hasConstraints() const noexcept
	{
		return std::ranges::any_of(constraintStorage.getSystems(), [](const IConstraintSystem* system)
			{
				return system->getCount() != 0;
			});
	}

	void Simulation::updateWorldInertia()
	{
		objectStorage.bodies.acquireInertiaScratchField(scratchPool);
		{
			PROFILE_SCOPE_N("Update world inertia");
			objectStorage.bodies.updateWorldInertia(objectStorage.bodies.range(BodyGroup::Dynamic));
		}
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

		// Rotations changed and woken bodies joined the dynamic range.
		updateWorldInertia();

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
					{
						colliderMaterials[i] = 0;
					}
				}
			}
			materialManager.releaseDestroyedMaterials();
		}
	}

	void Simulation::wakeIslandsOfEditedStatics()
	{
		const std::span<const Handle> edited = sceneEditor.getEditedStaticColliders();
		if (edited.empty())
		{
			return;
		}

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
			if (colliderIndex == Handle::NULL_DENSE_INDEX)
			{
				continue;
			}

			const DenseIndex bodyIndex = objectStorage.colliders.bodyIndex[colliderIndex];
			if (bodies.inGroup(bodyIndex, BodyGroup::Dynamic))
			{
				bodies.sleepingTimer[bodyIndex] = 0.0f;
			}
		}
	}

	void Simulation::updateDebugData(Real deltaTime, uint32_t stepCount)
	{
		constexpr Real DEBUG_DATA_SWITCH_INTERVAL = 0.25;

		debugDataTimeAccumulator += deltaTime;
		debugDataStepCount += stepCount;
		if (debugDataTimeAccumulator < DEBUG_DATA_SWITCH_INTERVAL)
		{
			return;
		}

		debugDataSnapshot.updatesHappened = static_cast<uint32_t>(std::round(debugDataStepCount / debugDataTimeAccumulator));
		debugDataSnapshot.updatesSupposedToHappen = static_cast<uint32_t>(std::round(Real(1) / simulationSettings.clockSettings.updateInterval));

		debugDataTimeAccumulator = 0;
		debugDataStepCount = 0;
	}

	void Simulation::rebuildSpatialData()
	{
		computeColliderWorldPoses(objectStorage.colliders.liveRange());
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
		computeColliderWorldPoses(objectStorage.colliders.range(BodyGroup::Dynamic));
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
			if (bodyIndex == Handle::NULL_DENSE_INDEX)
			{
				continue;
			}

			sleepTimerPtr[bodyIndex] = 0.0f;

			sleepManager.wakeBody(bodyIndex);
		}
	}

	void Simulation::wakeSleepingContactData()
	{
		if (!sleepManager.hasWokenIslands())
		{
			return;
		}
		narrowPhaseCollisionDetector.wakeContactData(scratchPool, sleepManager.takeWokenIslandIds());
	}

	void Simulation::sleepContactData()
	{
		if (!sleepManager.consumeSleptFlag())
		{
			return;
		}
		narrowPhaseCollisionDetector.sleepContactData(objectStorage.bodies.range(BodyGroup::Sleeping));
	}

	void Simulation::refreshSpatialData()
	{
		if (!objectStorage.spatialDirty)
		{
			return;
		}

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

		rebuildSpatialData();
	}

	void Simulation::preUpdate(bool enableRenderInterpolation)
	{
		// Set old positions.
		if (enableRenderInterpolation)
		{
			PROFILE_SCOPE_NC("Set old position/rotation", Profiling::Color::Black);

			// Only dynamic bodies move. Static/sleeping ones keep render-old == current.
			BodySoA& bodies = objectStorage.bodies;
			const IndexRange dynamic = bodies.range(BodyGroup::Dynamic);
			const size_t begin = dynamic.begin;
			const size_t count = dynamic.size();

			std::copy_n(bodies.com.data() + begin, count, bodies.renderOldCom.data() + begin);
			std::copy_n(bodies.rotation.data() + begin, count, bodies.renderOldRotation.data() + begin);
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
		if (!enableRenderInterpolation)
		{
			return;
		}

		// That's for renderer to have actual information.
		computeColliderWorldPoses(objectStorage.colliders.range(BodyGroup::Dynamic));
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
		buildSphereAABBs(storage.colliders, storage.spheres, shapeRange(storage.spheres));
		buildBoxAABBs(storage.colliders, storage.boxes, shapeRange(storage.boxes));
		buildPolyhedronAABBs(storage.colliders, storage.polyhedra, shapeRange(storage.polyhedra));
		buildCapsuleAABBs(storage.colliders, storage.capsules, shapeRange(storage.capsules));
	}

	void Simulation::computeColliderWorldPoses(IndexRange colliderRange)
	{
		PROFILE_SCOPE_N("Compute collider world poses");

		const Vec3* ECSTASY_RESTRICT comPtr = objectStorage.bodies.com.data();
		const Quat* ECSTASY_RESTRICT bodyRotationPtr = objectStorage.bodies.rotation.data();

		const DenseIndex* ECSTASY_RESTRICT ownerPtr = objectStorage.colliders.bodyIndex.data();
		const Vec3* ECSTASY_RESTRICT comOffsetPtr = objectStorage.colliders.comOffset.data();
		const Quat* ECSTASY_RESTRICT localRotationPtr = objectStorage.colliders.localRotation.data();

		Real* ECSTASY_RESTRICT worldPosXPtr = objectStorage.colliders.worldPosX.data();
		Real* ECSTASY_RESTRICT worldPosYPtr = objectStorage.colliders.worldPosY.data();
		Real* ECSTASY_RESTRICT worldPosZPtr = objectStorage.colliders.worldPosZ.data();
		Quat* ECSTASY_RESTRICT worldRotationPtr = objectStorage.colliders.worldRotation.data();

		for (size_t i = colliderRange.begin; i < colliderRange.end; i++)
		{
			const DenseIndex body = ownerPtr[i];
			const Quat bodyRotation = bodyRotationPtr[body];
			const Vec3 position = comPtr[body] + bodyRotation * comOffsetPtr[i];

			worldPosXPtr[i] = position.x;
			worldPosYPtr[i] = position.y;
			worldPosZPtr[i] = position.z;
			worldRotationPtr[i] = bodyRotation * localRotationPtr[i];
		}
	}

	void Simulation::applyBodyHolderConstraint(Real deltaTime, const Interactivity::BodyHolder& holder)
	{
		if (!holder.isHolding())
		{
			return;
		}

		// Shared by all held bodies.
		const Vec3 holderPosition = holder.getPosition();
		const Vec3 targetVelocity = holder.getVelocity();

		// PD Controller for target acceleration at the grab point.
		// Scale frequency down dynamically to maintain explicit Euler stability (freq < 0.5 / deltaTime).
		constexpr Real BASE_FREQUENCY = 30;
		const Real frequency = std::fmin(BASE_FREQUENCY, Real(0.5) / deltaTime);

		const Real stiffness = frequency * frequency;
		const Real damping = Real(2) * frequency;
		const Real angularDamping = std::pow(Real(0.1), deltaTime);

		const SymmetricMat3* ECSTASY_RESTRICT invInertiaPtr = objectStorage.bodies.getInvInertiaWorldPtr().get();

		for (const Interactivity::BodyHolder::HeldBody& held : holder.heldBodies)
		{
			const DenseIndex bodyIndex = objectStorage.bodies.indexOf(held.body);
			if (bodyIndex == Handle::NULL_DENSE_INDEX)
			{
				continue;
			}

			const Real invMass = objectStorage.bodies.invMass[bodyIndex];
			if (invMass == Real(0)) continue; // Static objects can't be dragged.

			const SymmetricMat3& invInertia = invInertiaPtr[bodyIndex];

			// Grab point relative to the COM (body-local offset is relative to the body origin).
			const Vec3 localArm = held.localOffset - objectStorage.bodies.localCenterOfMass[bodyIndex];
			const Vec3 arm = objectStorage.bodies.rotation[bodyIndex] * localArm;
			const Vec3 grabPoint = objectStorage.bodies.com[bodyIndex] + arm;
			const Vec3 grabPointVelocity = objectStorage.bodies.velocity[bodyIndex]
				+ glm::cross(objectStorage.bodies.angularVelocity[bodyIndex], arm);

			const Vec3 positionError = holderPosition + held.targetOffset - grabPoint;
			const Vec3 velocityError = targetVelocity - grabPointVelocity;
			const Vec3 desiredAcceleration = stiffness * positionError + damping * velocityError;

			const Mat3 armCrossMatrix
			{
				Vec3(0, arm.z, -arm.y),
				Vec3(-arm.z, 0, arm.x),
				Vec3(arm.y, -arm.x, 0)
			};
			const Mat3 inverseEffectiveMass = Mat3(invMass) - armCrossMatrix * toMat3(invInertia) * armCrossMatrix;
			const Vec3 force = glm::inverse(inverseEffectiveMass) * desiredAcceleration;

			objectStorage.bodies.velocity[bodyIndex] += force * (invMass * deltaTime);
			objectStorage.bodies.angularVelocity[bodyIndex] += invInertia * glm::cross(arm, force) * deltaTime;
			objectStorage.bodies.angularVelocity[bodyIndex] *= angularDamping;
		}
	}
}
