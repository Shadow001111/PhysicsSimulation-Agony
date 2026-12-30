#include "Simulation.h"

#include "Common/Profiling/Profiler.h"

#include <algorithm>
#include <utility>

namespace PS_AGONY3D
{
	bool Simulation::runBenchmark(std::string_view name, uint64_t stepCount)
	{
		using Benchmark = void (Simulation::*)(uint64_t);

		static constexpr std::array<std::pair<std::string_view, Benchmark>, 6> benchmarks
		{ {
			{ "integration", &Simulation::benchmarkIntegration },
			{ "broadphase-rebuild", &Simulation::benchmarkBroadPhaseRebuild },
			{ "broadphase-refit", &Simulation::benchmarkBroadPhaseRefit },
			{ "broadphase-query", &Simulation::benchmarkBroadPhaseQuery },
			{ "narrowphase", &Simulation::benchmarkNarrowPhase },
			{ "solver", &Simulation::benchmarkSolver }
		} };

		for (const auto& [benchmarkName, benchmark] : benchmarks)
		{
			if (benchmarkName != name) continue;

			flushCommands();
			refreshSpatialData();

			// Needed by the collision solver.
			updateWorldInertia();
			(this->*benchmark)(stepCount);
			objectStorage.bodies.giveBackInertiaScratchField(scratchPool);
			return true;
		}
		return false;
	}

	Simulation::BodyMotion Simulation::saveBodyMotion() const
	{
		return { objectStorage.bodies.com, objectStorage.bodies.velocity, objectStorage.bodies.angularVelocity };
	}

	void Simulation::restoreBodyMotion(const BodyMotion& motion)
	{
		// Copies in place: data viewers keep pointing to valid memory.
		std::ranges::copy(motion.com, objectStorage.bodies.com.begin());
		std::ranges::copy(motion.velocity, objectStorage.bodies.velocity.begin());
		std::ranges::copy(motion.angularVelocity, objectStorage.bodies.angularVelocity.begin());
	}

	DynamicScratch<DensePair> Simulation::findBenchmarkPairs()
	{
		DynamicScratch<DensePair> pairs = scratchPool.acquireDynamic<DensePair>(
			broadPhaseCollisionDetector.getPairCapacityHint());

		broadPhaseCollisionDetector.findCollisions(scratchPool, pairs);
		return pairs;
	}

	std::span<CollisionData> Simulation::prepareBenchmarkContacts(std::span<const DensePair> pairs)
	{
		const std::span<CollisionData> contacts = narrowPhaseCollisionDetector.findCollisions(scratchPool, pairs);
		collisionSolver.fillCollidingBodyPairs(contacts);

		const BodyMotion motion = saveBodyMotion();
		solveBenchmarkContacts(contacts);
		restoreBodyMotion(motion);

		narrowPhaseCollisionDetector.rebuildContactCache();
		return contacts;
	}

	void Simulation::solveBenchmarkContacts(std::span<CollisionData> contacts)
	{
		collisionSolver.solveCollisions(
			scratchPool,
			contacts,
			simulationSettings.collisionVelocitySolvingIterations,
			simulationSettings.collisionPositionSolvingIterations
		);
	}

	void Simulation::benchmarkIntegration(uint64_t stepCount)
	{
		const IndexRange dynamicRange = objectStorage.bodies.range(BodyGroup::Dynamic);

		objectStorage.bodies.acquireAccelerationScratchField(scratchPool);
		Vec3* const accelerationPtr = objectStorage.bodies.getAccelerationPtr().get();
		if (accelerationPtr == nullptr) return;

		std::fill(accelerationPtr + dynamicRange.begin, accelerationPtr + dynamicRange.end, Vec3(0));

		const Integrator::Context integratorContext
		{
			objectStorage.bodies,
			dynamicRange,
			static_cast<Real>(simulationSettings.clockSettings.updateInterval),
			accelerationPtr
		};

		const bool semiImplicit = simulationSettings.integratorType == Integrator::IntegratorType::SemiImplicit;
		for (uint64_t step = 0; step < stepCount; step++)
		{
			PROFILE_SCOPE_N("Benchmark: Integration");

			if (semiImplicit)
			{
				Integrator::semiImplicit_Velocities(integratorContext);
				Integrator::semiImplicit_Kinematics(integratorContext);
			}
			else
			{
				Integrator::velocityVerlet_Phase1(integratorContext);
				Integrator::velocityVerlet_Phase2(integratorContext);
			}
		}

		objectStorage.bodies.giveBackAccelerationScratchField(scratchPool);
	}

	void Simulation::benchmarkBroadPhaseRebuild(uint64_t stepCount)
	{
		TreesUpdateParams params{};
		params.types[size_t(BvhTreeType::Dynamic)] = TreeUpdate::Rebuild;
		params.types[size_t(BvhTreeType::Static)] = TreeUpdate::None;
		params.types[size_t(BvhTreeType::Sleeping)] = TreeUpdate::None;
		params.ranges[size_t(BvhTreeType::Dynamic)] = objectStorage.colliders.range(BodyGroup::Dynamic);

		for (uint64_t step = 0; step < stepCount; step++)
		{
			PROFILE_SCOPE_N("Benchmark: Broad phase rebuild");

			broadPhaseCollisionDetector.updateTrees(params, scratchPool);
		}
	}

	void Simulation::benchmarkBroadPhaseRefit(uint64_t stepCount)
	{
		for (uint64_t step = 0; step < stepCount; step++)
		{
			PROFILE_SCOPE_N("Benchmark: Broad phase refit");

			broadPhaseCollisionDetector.refitTrees(BvhTreeTypeFlag::Dynamic);
		}
	}

	void Simulation::benchmarkBroadPhaseQuery(uint64_t stepCount)
	{
		DynamicScratch<DensePair> pairs = findBenchmarkPairs();

		for (uint64_t step = 0; step < stepCount; step++)
		{
			PROFILE_SCOPE_N("Benchmark: Broad phase query");

			broadPhaseCollisionDetector.findCollisions(scratchPool, pairs);
		}
	}

	void Simulation::benchmarkNarrowPhase(uint64_t stepCount)
	{
		DynamicScratch<DensePair> pairs = findBenchmarkPairs();
		prepareBenchmarkContacts(pairs);

		for (uint64_t step = 0; step < stepCount; step++)
		{
			PROFILE_SCOPE_N("Benchmark: Narrow phase");

			narrowPhaseCollisionDetector.findCollisions(scratchPool, pairs);
		}
	}

	void Simulation::benchmarkSolver(uint64_t stepCount)
	{
		DynamicScratch<DensePair> pairs = findBenchmarkPairs();
		const std::span<CollisionData> contacts = prepareBenchmarkContacts(pairs);

		const BodyMotion motion = saveBodyMotion();
		const std::vector<CollisionData> savedContacts(contacts.begin(), contacts.end());
		const auto restore = [&]
			{
				restoreBodyMotion(motion);
				std::ranges::copy(savedContacts, contacts.begin());
			};

		for (uint64_t step = 0; step < stepCount; step++)
		{
			restore();

			PROFILE_SCOPE_N("Benchmark: Solver");

			solveBenchmarkContacts(contacts);
		}

		restore();
	}
}
