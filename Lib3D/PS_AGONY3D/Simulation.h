#pragma once
#include "Common/Constants.h"
#include "Common/LowLevel/ControlStatus.h"
#include "Common/MemoryUsageTracking.h"
#include "Common/ScratchStorage/ScratchPool.h"

#include "CollisionDetection/Broad/BroadPhaseCollisionDetector.h"
#include "CollisionDetection/Narrow/NarrowPhaseCollisionDetector.h"
#include "CollisionDetection/CCD/ContinuousCollisionDetector.h"

#include "Raycast/Raycast.h"

#include "Common/Constraints/Solvers/ConstraintScheduler.h"
#include "CollisionSolving/CollisionSolver.h"

#include "Interactivity/BodyHolder.h"

#include "Integration/Integrator.h"
#include "SimulationImpl/CollisionCallbackManager.h"
#include "SimulationImpl/UpdaterManager.h"
#include "Common/SimulationImpl/FixedClock.h"

#include "Constraints/ConstraintStorage.h"

#include "Scene/SceneEditor.h"

#include "SimulationAPIs/AllAPIs.h"

#include <vector>
#include <optional>
#include <array>
#include <span>
#include <string_view>

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	class Simulation
	{
	public:
		struct DebugData
		{
			// UPS.
			uint32_t updatesHappened = 0;
			uint32_t updatesSupposedToHappen = 0;
		};

		struct ExecutionPolicies
		{
			const size_t maxWorkerCount;

			ExecutionPolicy* const broadPhase;
			ExecutionPolicy* const narrowPhase;
			ExecutionPolicy* const collisionSolver;
			ExecutionPolicy* const constraintSolvers;

			size_t max()
			{
				return std::max({
					1u, broadPhase->maxWorkerCount, narrowPhase->maxWorkerCount, collisionSolver->maxWorkerCount, constraintSolvers->maxWorkerCount
				});
			}
		};

		struct SimulationSettings
		{
			// Clock.
			FixedClock::Settings clockSettings;

			// Solving. Constraint iterations live in IConstraintSystem::iterations.
			uint32_t collisionVelocitySolvingIterations = 6;
			uint32_t collisionPositionSolvingIterations = 3;

			// Collision events. Also requires at least one registered collision callback.
			bool collisionEventsEnabled = true;

			// Integration.
			Integrator::IntegratorType integratorType = Integrator::IntegratorType::VelocityVerlet;

			// Continuous collision (fast dynamic vs static). Zero cost when disabled.
			bool continuousCollisionEnabled = true;
			ContinuousCollisionDetector::Settings ccdSettings;

			// Sleep. Disabling wakes every sleeping body and skips island building.
			bool sleepingEnabled = true;
			// Compared against linear speed + angular speed * body bound radius.
			Real sleepSpeedThreshold = 0.1f;
			Real sleepTimeThreshold = 0.5f;

			// BVH.
			bool adaptiveTreeRefit = true;
			Real adaptiveTreeRebuildRatio = Real(1.5);

			// Memory layout. Physics steps between spatial reorders of dynamic objects. 0 disables.
			uint32_t spatialReorderInterval = 60;
		};
	private:
		// Materials. Declared before sceneEditor, which references it.
		MaterialManager materialManager;

		CollisionCallbackManager collisionCallbackManager;

		// Internal helpers.
		ConstraintStorage constraintStorage;
		ObjectStorage objectStorage;
		SleepManager sleepManager;
		SceneEditor sceneEditor;
		FixedClock clock;
		UpdaterManager updaterManager;

		ConstraintScheduler constraintScheduler;

		//
		Raycaster raycaster;

		// Non-owning facades. Must be declared after everything they reference.
		ObjectAPI objectAPI{ sceneEditor, objectStorage };
		ConstraintAPI constraintAPI{ sceneEditor, objectStorage, constraintStorage };
		QueryAPI queryAPI{ raycaster };
		UpdaterAPI updaterAPI{ updaterManager };
		MaterialAPI materialAPI{ materialManager };

		// Settings.
		SimulationSettings simulationSettings;

		// Phases.
		BroadPhaseCollisionDetector broadPhaseCollisionDetector;
		NarrowPhaseCollisionDetector narrowPhaseCollisionDetector;
		ContinuousCollisionDetector continuousCollisionDetector;

		// Solvers.
		CollisionSolver collisionSolver;

		// Time.
		Real simulationRunTimer = 0;
		uint32_t stepsSinceSpatialReorder = 0;

		// Debug data.
		Real debugDataTimeAccumulator = 0;
		uint32_t debugDataStepCount = 0;
		DebugData debugDataSnapshot;

		// Interactivity.
		Interactivity::BodyHolder mainBodyHolder;

		// Pause.
		bool paused = false;
		bool stepRequested = false;

		// Render.
		Real renderAlpha = 0;

		// Control status of the thread that called update.
		ControlStatus::State callerControlStatus{};

		// Islands.
		std::span<const DensePair> islandBodyCollisionEdges{};

		// Static edit wake scratch.
		std::vector<uint32_t> staticEditIslandIds;
		std::vector<Handle> staticEditPartners;

		// Scratch storage.
		ScratchPool scratchPool;
	public:
		Simulation();
		~Simulation() = default;
		Simulation(const Simulation&) = delete;
		Simulation& operator=(const Simulation&) = delete;
		Simulation(Simulation&&) = delete;
		Simulation& operator=(Simulation&&) = delete;

		void update(Real deltaTime, bool enableRenderInterpolation);

		void setPause(bool pause) noexcept { paused = pause; }
		bool isPaused() const noexcept { return paused; }

		void requestStep() noexcept { stepRequested = true; }

		// Profiles a single part of the physics step 'stepCount' times. Changes the simulation state.
		// Returns false for an unknown name.
		bool runBenchmark(std::string_view name, uint64_t stepCount);

		// Collision callbacks. Fired at the end of a physics step, per collider side, when the impact impulse
		// (approach speed * effective mass) reaches the collider's threshold.
		// nullopt if 'function' is null or the table is full.
		std::optional<CollisionCallbackIndex> createCollisionCallback(CollisionCallback function, void* userData = nullptr);

		// Colliders using it are reset to no callback. Returns false for id 0 and dead ids.
		bool destroyCollisionCallback(CollisionCallbackIndex callbackIndex);

		// Id 0 clears the collider's callback (threshold ignored).
		// Returns false for an invalid collider, a dead callback id, or a non-positive threshold.
		bool setColliderCollisionCallback(DenseIndex colliderIndex, CollisionCallbackIndex callbackIndex, Real impulseThreshold);

		void mainBodyHolderRotateAroundPivot(const Quat& deltaRotation);

		const BroadPhaseCollisionDetector& getBroadPhaseCollisionDetector() const noexcept { return broadPhaseCollisionDetector; };
		const NarrowPhaseCollisionDetector& getNarrowPhaseCollisionDetector() const noexcept { return narrowPhaseCollisionDetector; };

		auto getBodyCollisionData() const noexcept { return narrowPhaseCollisionDetector.getBodyCollisionData(); }

		SimulationSettings& getSimulationSettings() noexcept { return simulationSettings; }
		ExecutionPolicies getExecutionPolicies() noexcept
		{
			return ExecutionPolicies
			{
				.maxWorkerCount = Threading::getThreadingBackend().getThreadCount() + 1, // Include main thread.
				.broadPhase = &broadPhaseCollisionDetector.getExecutionPolicy(),
				.narrowPhase = &narrowPhaseCollisionDetector.getExecutionPolicy(),
				.collisionSolver = &collisionSolver.getExecutionPolicy(),
				.constraintSolvers = &constraintScheduler.getExecutionPolicy()
			};
		}

		DebugData getDebugData() const noexcept { return debugDataSnapshot; }
		void collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const;

		IConstraintSystem& getConstraintSystem(ConstraintType type) noexcept { return constraintStorage.getSystem(type); }
		const IConstraintSystem& getConstraintSystem(ConstraintType type) const noexcept { return constraintStorage.getSystem(type); }

		Interactivity::BodyHolder& getMainBodyHolder() noexcept { return mainBodyHolder; }

		Real getRenderAlpha() const noexcept { return renderAlpha; }

		// Fills 'outMask' array. True if body is slow enough to sleep.
		// Indexed by 'bodyIndex - dynamicRange.begin'.
		void getQuietMask(
			std::vector<uint8_t>& outMask
		) const;

		ObjectAPI& objects() noexcept { return objectAPI; }
		const ObjectAPI& objects() const noexcept { return objectAPI; }
		ConstraintAPI& constraints() noexcept { return constraintAPI; }
		const ConstraintAPI& constraints() const noexcept { return constraintAPI; }
		QueryAPI& queries() noexcept { return queryAPI; }
		const QueryAPI& queries() const noexcept { return queryAPI; }
		UpdaterAPI& updaters() noexcept { return updaterAPI; }
		const UpdaterAPI& updaters() const noexcept { return updaterAPI; }
		MaterialAPI& materials() noexcept { return materialAPI; }
		const MaterialAPI& materials() const noexcept { return materialAPI; }

		SimulationAPIs apis() noexcept
		{
			return SimulationAPIs{ objectAPI, constraintAPI, queryAPI, updaterAPI, materialAPI };
		}

		ConstSimulationAPIs apis() const noexcept
		{
			return ConstSimulationAPIs{ objectAPI, constraintAPI, queryAPI, updaterAPI, materialAPI };
		}
	private:
		void physicsStep(Real deltaTime);

		void setDataViewers();

		void integrateAndApplyConstraints(Real deltaTime);

		void solveConstraints(Real deltaTime);

		// Acquires the scratch field and computes the world inverse inertia of dynamic bodies. Others stay zero.
		void updateWorldInertia();

		bool hasConstraints() const noexcept;

		void collisionStep();

		void flushCommands();

		void handleDestroyedMaterials();

		// Static bodies are not part of islands: islands resting on an edited static collider are woken through
		// its saved contacts, and awake bodies touching it are kept from falling asleep this step.
		void wakeIslandsOfEditedStatics();

		// Wakes sleeping islands of bodies with a collider using the material. Static colliders using it are marked
		// edited, so islands resting on them wake at the next flush.
		void wakeCollidersUsingMaterial(MaterialIndex materialIndex);

		void updateDebugData(Real deltaTime, uint32_t stepCount);

		void dispatchCollisionEvents();

		void preUpdate(bool enableRenderInterpolation);
		void postUpdate(bool enableRenderInterpolation);

		// Rebuilds BVH trees for collider changes made outside physics steps (paused, or no step this frame).
		void refreshSpatialData();
		// Full pass over all body groups and trees. Needed after structural changes (spatialDirty).
		void rebuildSpatialData();
		// Per-step pass: dynamic bodies and the dynamic tree only.
		void updateDynamicSpatialData();

		// Held bodies are modified by the holder every step, so they must be awake before integration.
		void wakeHeldBodies();

		// Periodically sorts dynamic objects in memory by the dynamic tree order.
		void reorderDynamicObjects();

		// Consume and clear sceneEditor.wokenBodies / sleptBodies.
		// Saved contact data is restored on wake (warm starting) and stored on sleep.
		void wakeSleepingContactData();
		void sleepContactData();

		void buildColliderAABBs(bool includeStaticAndSleeping);

		void computeColliderWorldPoses(IndexRange colliderRange);

		void applyBodyHolderConstraint(Real deltaTime, const Interactivity::BodyHolder& holder);

		// Benchmarks.

		struct BodyMotion
		{
			CacheLineAlignedVector<Vec3> com;
			CacheLineAlignedVector<Vec3> velocity;
			CacheLineAlignedVector<Vec3> angularVelocity;
		};

		BodyMotion saveBodyMotion() const;
		void restoreBodyMotion(const BodyMotion& motion);

		DynamicScratch<DensePair> findBenchmarkPairs();
		// Contacts with accumulated impulses, as in a running simulation. Bodies are left unchanged.
		std::span<CollisionData> prepareBenchmarkContacts(std::span<const DensePair> pairs);
		void solveBenchmarkContacts(std::span<CollisionData> contacts);

		void benchmarkIntegration(uint64_t stepCount);
		void benchmarkBroadPhaseRebuild(uint64_t stepCount);
		void benchmarkBroadPhaseRefit(uint64_t stepCount);
		void benchmarkBroadPhaseQuery(uint64_t stepCount);
		void benchmarkNarrowPhase(uint64_t stepCount);
		void benchmarkSolver(uint64_t stepCount);
	};
}