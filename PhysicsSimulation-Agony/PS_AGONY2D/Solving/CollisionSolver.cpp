#include "CollisionSolver.h"

#include "PS_AGONY2D/Threading.h"
#include "PS_AGONY2D/Profiling/TracyProfiler.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>
#include <iostream>

namespace PS_AGONY2D
{
	void CollisionSolver::setDataViewers(
		BodySoA& bodiesIn,
		const ColliderSoAViewer& collidersIn,
		const Material* materials
	)
	{
		SolverBase::setResources(bodiesIn);
		this->colliders = collidersIn;
		this->materials = materials;
	}

	std::span<const ObjectPair> CollisionSolver::fillCollidingBodyPairs(std::span<const CollisionData> collisionData)
	{
		TRACY_SCOPE_NC("Collect body pairs from collision data", PS_AGONY2D::Profiling::Color::Red);
		const ObjectDenseIndex* ECSTASY_RESTRICT bodyOwnerPtr = colliders.bodyIndex;

		collidingBodyPairs.resize(collisionData.size());
		for (size_t i = 0; i < collisionData.size(); i++)
		{
			const auto& data = collisionData[i];
			auto& pair = collidingBodyPairs[i];
			pair.a = bodyOwnerPtr[colliders.handles->indexOfUnchecked(data.colliderA)];
			pair.b = bodyOwnerPtr[colliders.handles->indexOfUnchecked(data.colliderB)];
		}
		return collidingBodyPairs;
	}

	void CollisionSolver::solveCollisions(
		std::span<CollisionData> collisionData,
		uint32_t velocityIterations,
		uint32_t positionIterations
	)
	{
		TRACY_SCOPE_NC("Solve collisions", PS_AGONY2D::Profiling::Color::OliveDrab);

		const size_t collisionCount = collisionData.size();
		const size_t workerCount = planWorkerCount(collisionCount);

		collisionEvents.clear();

		// Single-threaded path.
		if (workerCount <= 1)
		{
			activeCollisionCount = collisionCount;
			computeConstraintData(collisionData, nullptr);

			{
				TRACY_SCOPE_N("Solve collision constraints (Single-threaded)");

				const SolvingPlan::Pass fullPass{ 0, static_cast<uint32_t>(collisionCount) };

				applyWarmStarting(fullPass);

				for (uint32_t i = 0; i < velocityIterations; i++)
				{
					solveVelocityConstraints(fullPass);
				}
				for (uint32_t i = 0; i < positionIterations; i++)
				{
					solvePositionConstraints(fullPass);
				}
			}

			scatterImpulses(collisionData, nullptr);
			return;
		}

		// Multi-threading path.
		{
			TRACY_SCOPE_NC("Plan execution", PS_AGONY2D::Profiling::Color::Blue);

			const IndexRange staticRange = bodies->range(BodyGroup::Static);
			const IndexRange dynamicRange = bodies->range(BodyGroup::Dynamic);
			const IndexRange sleepingRange = bodies->range(BodyGroup::Sleeping);
			const IndexRange claimRange{ sleepingRange.begin, dynamicRange.end };

			if (sleepingRange.end != dynamicRange.begin) [[unlikely]]
			{
				std::cerr << "[PS_AGONY2D][CollisionSolver::solveCollisions]: Dynamic range doesn't start after sleeping range\n";
				std::abort();
			}

			// Rating: Results in faster execution, but I think it may have huge worst-case scenario dependent on body ordering.
			SolvingPlanner::threadLocal().planCacheLineAwareExecution(
				solvingPlan,
				collidingBodyPairs,
				claimRange,
				staticRange, false,
				workerCount,
				sizeof(Real)
			);

			//SolvingPlanner::threadLocal().planSimdAwareExecution(
			//	solvingPlan,
			//	collidingBodyPairs,
			//	claimRange,
			//	staticRange, false,
			//	workerCount,
			//	4
			//);
		}

		// Constraint data is gathered straight through the plan's indices, so no separate reorder copy of the full data is needed.
		const auto& flatIndices = solvingPlan.getFlatIndices();
		const size_t* flatIndicesPtr = flatIndices.data();

		activeCollisionCount = collisionCount;
		computeConstraintData(collisionData, flatIndicesPtr); // TODO: Make it multithreaded.

		{
			TRACY_SCOPE_N("Solve collision constraints (Multi-threaded)");
			solveConstraintsThreaded(velocityIterations, positionIterations);
		}

		scatterImpulses(collisionData, flatIndicesPtr);
	}

	void CollisionSolver::resetCollisionData()
	{
		activeCollisionCount = 0;
		collisionEvents.clear();
	}

	void CollisionSolver::setCollisionEventRecording(bool enabled)
	{
		recordCollisionEvents = enabled;
		if (enabled && collisionEvents.capacity() == 0)
			collisionEvents.reserve(128);
	}

	Vec2 CollisionSolver::computeConstraintErrors() const
	{
		TRACY_SCOPE_NC("Compute (body collision) constraint errors", PS_AGONY2D::Profiling::Color::Gray);

		const size_t collisionCount = activeCollisionCount;
		if (collisionCount == 0) return { Real(0), Real(0) };

		const Vec2* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Vec2* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		const Real* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();

		Real totalApproachSpeed = Real(0);
		Real totalPenetration = Real(0);

		for (size_t c = 0; c < collisionCount; c++)
		{
			const VelocityHotData& data = velocityHotContainer[c];
			const ObjectDenseIndex bodyIndexA = data.bodyA;
			const ObjectDenseIndex bodyIndexB = data.bodyB;

			const Vec2 comA = comPtr[bodyIndexA];
			const Vec2 comB = comPtr[bodyIndexB];

			const Real currentPenetration = positionHotContainer[c].penetrationBase - glm::dot(comB - comA, data.normal);

			totalPenetration += std::fmax(currentPenetration, Real(0));

			// Velocity error: sum of remaining closing speed along the normal at each active contact point.
			const VelocityConstraintData& velocityConstraintData = velocityConstraintContainer[c];

			const Vec2 linearVelocityA = velocityPtr[bodyIndexA];
			const Vec2 linearVelocityB = velocityPtr[bodyIndexB];
			const Real angularVelocityA = angularVelocityPtr[bodyIndexA];
			const Real angularVelocityB = angularVelocityPtr[bodyIndexB];

			for (uint32_t i = 0; i < data.contactCount; i++)
			{
				const auto& contactData = velocityConstraintData.points[i];

				const Real negVelocityAlongNormal = -(glm::dot(linearVelocityB - linearVelocityA, data.normal) +
					contactData.rBn * angularVelocityB - contactData.rAn * angularVelocityA);

				const Real approachSpeed = negVelocityAlongNormal; // Positive when bodies are still closing.

				totalApproachSpeed += approachSpeed * (approachSpeed > Real(0));
			}
		}

		return { totalApproachSpeed, totalPenetration };
	}

	size_t CollisionSolver::getMemoryUsage() const
	{
		size_t total = sizeof(CollisionSolver);

		total += getVectorMemoryUsage(velocityHotContainer);
		total += getVectorMemoryUsage(positionHotContainer);
		total += getVectorMemoryUsage(velocityConstraintContainer);
		total += getVectorMemoryUsage(frictionDataContainer);

		total += getVectorMemoryUsage(collidingBodyPairs);
		total += getVectorMemoryUsage(collisionEvents);

		total += solvingPlan.getMemoryUsage();

		return total;
	}

	size_t CollisionSolver::planWorkerCount(size_t collisionCount) const
	{
		// Having two additional threads drops execution time to 83% only.
		// I think cache-sharing is happening between threads.
		// I have SolvingPlanner function to arrange them by cache lines, but it's heavily reliant on body indices ordering.
		// It struggles much if collision graph is dense and random. It also makes wave count explode.
		// Efficiency metric matters (I guess), but wave count matters more (I guess).
		//return 0;

		static constexpr size_t COLLISION_COUNT_PER_WORKER = 1660;// 3320;
		static constexpr size_t MIN_COLLISION_COUNT_FOR_THREADING = COLLISION_COUNT_PER_WORKER * 2;

		// Single-threaded path.
		if (collisionCount < MIN_COLLISION_COUNT_FOR_THREADING)
		{
			return 0;
		}

		// Multi-threading path.
		auto& threadingBackend = Threading::getThreadingBackend();

		const size_t availableWorkerCount = threadingBackend.getThreadCount() + 1; // Include main thread.
		const size_t neededWorkerCount = collisionCount / COLLISION_COUNT_PER_WORKER;

		return std::min(availableWorkerCount, neededWorkerCount);
	}

	void CollisionSolver::computeConstraintData(std::span<CollisionData> source, const size_t* ECSTASY_RESTRICT order)
	{
		TRACY_SCOPE_NC("Compute constraint data", PS_AGONY2D::Profiling::Color::Chocolate);

		Vec2* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Vec2* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		const Real* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const Real* ECSTASY_RESTRICT invInertiaPtr = bodies->invInertia.data();
		const MaterialIndex* ECSTASY_RESTRICT colliderMaterialIndexPtr = colliders.materialIndex;
		const CollisionCallbackIndex* ECSTASY_RESTRICT colliderCallbackIdPtr = colliders.callbackId;
		const Real* ECSTASY_RESTRICT colliderEventThresholdPtr = colliders.eventThreshold;
		const ObjectDenseIndex* ECSTASY_RESTRICT bodyIndexPtr = colliders.bodyIndex;
		const bool recordEvents = recordCollisionEvents;

		const size_t collisionCount = source.size();

		// Resize containers.
		velocityHotContainer.resize(collisionCount);
		positionHotContainer.resize(collisionCount);
		velocityConstraintContainer.resize(collisionCount);
		frictionDataContainer.resize(collisionCount);

		const CollisionData* ECSTASY_RESTRICT sourcePtr = source.data();

		// Compute constant data.
		// No need to zero-initialize point data. Active points will have their data overwritten.
		for (size_t c = 0; c < collisionCount; c++)
		{
			const auto& data = sourcePtr[order ? order[c] : c];

			const ObjectDenseIndex colliderA = colliders.handles->indexOfUnchecked(data.colliderA);
			const ObjectDenseIndex colliderB = colliders.handles->indexOfUnchecked(data.colliderB);

			const ObjectDenseIndex bodyA = bodyIndexPtr[colliderA];
			const ObjectDenseIndex bodyB = bodyIndexPtr[colliderB];

			const Vec2 comA = comPtr[bodyA];
			const Vec2 comB = comPtr[bodyB];

			const Real invMassA = invMassPtr[bodyA];
			const Real invMassB = invMassPtr[bodyB];
			const Real invInertiaA = invInertiaPtr[bodyA];
			const Real invInertiaB = invInertiaPtr[bodyB];

			// Anchors cancel out, so only the initial relative position along the normal matters.
			{
				VelocityHotData& velocityHot = velocityHotContainer[c];
				velocityHot.bodyA = bodyA;
				velocityHot.bodyB = bodyB;
				velocityHot.normal = data.normal;
				velocityHot.contactCount = data.contactCount;
				velocityHot.impulses = data.persistentContactData;
				velocityHot.invMassA = invMassA;
				velocityHot.invMassB = invMassB;
				velocityHot.invInertiaA = invInertiaA;
				velocityHot.invInertiaB = invInertiaB;
			}
			{
				PositionHotData& positionHot = positionHotContainer[c];
				positionHot.bodyA = bodyA;
				positionHot.bodyB = bodyB;
				positionHot.normal = data.normal;
				positionHot.penetrationBase = data.penetration + glm::dot(comB - comA, data.normal) - simulationSettings.positionCorrectionSlop;
			}
			{
				auto& velocityConstraint = velocityConstraintContainer[c];
				auto& frictionData = frictionDataContainer[c];

				const Material* materialA = materials + colliderMaterialIndexPtr[colliderA];
				const Material* materialB = materials + colliderMaterialIndexPtr[colliderB];

				const Real elasticity = (materialA->elasticity + materialB->elasticity) * Real(0.5);
				frictionData.staticFriction = std::sqrt(std::fmax(Real(0), materialA->staticFriction * materialB->staticFriction));
				frictionData.dynamicFriction = std::sqrt(std::fmax(Real(0), materialA->dynamicFriction * materialB->dynamicFriction));

				const Real effectiveMass = invMassA + invMassB;
				Real impactImpulse = Real(0);

				const Vec2 normal = data.normal;
				const Vec2 tangent{ -normal.y, normal.x };

				const Vec2 linearVelocityA = velocityPtr[bodyA];
				const Vec2 linearVelocityB = velocityPtr[bodyB];
				const Real angularVelocityA = angularVelocityPtr[bodyA];
				const Real angularVelocityB = angularVelocityPtr[bodyB];

				for (uint32_t i = 0; i < data.contactCount; i++)
				{
					const Vec2 contactPoint = data.contactPoints[i];
					auto& point = velocityConstraint.points[i];

					const Vec2 rA = contactPoint - comA;
					const Vec2 rB = contactPoint - comB;
					const Vec2 rAPerp = { -rA.y, rA.x };
					const Vec2 rBPerp = { -rB.y, rB.x };

					point.rAn = glm::dot(rAPerp, normal);
					point.rBn = glm::dot(rBPerp, normal);
					point.rAt = glm::dot(rAPerp, tangent);
					point.rBt = glm::dot(rBPerp, tangent);

					const Real normalDenom = effectiveMass
						+ point.rAn * point.rAn * invInertiaA
						+ point.rBn * point.rBn * invInertiaB;
					point.normalMass = normalDenom > Real(0) ? Real(1) / normalDenom : Real(0);

					const Real tangentDenom = effectiveMass
						+ point.rAt * point.rAt * invInertiaA
						+ point.rBt * point.rBt * invInertiaB;
					point.tangentMass = tangentDenom > Real(0) ? Real(1) / tangentDenom : Real(0);

					const Real negVelocityAlongNormal = -(glm::dot(linearVelocityB - linearVelocityA, normal) +
						point.rBn * angularVelocityB - point.rAn * angularVelocityA);

					point.velocityBias = (negVelocityAlongNormal > SimulationSettings::RESTITUTION_VELOCITY_THRESHOLD) ? elasticity * negVelocityAlongNormal : Real(0);

					if (recordEvents)
						impactImpulse = std::fmax(impactImpulse, negVelocityAlongNormal * point.normalMass);
				}

				// Collision event.
				if (impactImpulse <= Real(0)) continue; // || !recordEvents.

				const CollisionCallbackIndex callbackA = colliderCallbackIdPtr[colliderA];
				const CollisionCallbackIndex callbackB = colliderCallbackIdPtr[colliderB];

				const bool fireA = callbackA != 0 && impactImpulse >= colliderEventThresholdPtr[colliderA];
				const bool fireB = callbackB != 0 && impactImpulse >= colliderEventThresholdPtr[colliderB];

				if (!fireA && !fireB) continue;

				const Vec2 eventPoint = data.contactCount > 1 ?
					(data.contactPoints[0] + data.contactPoints[1]) * Real(0.5) :
					data.contactPoints[0];

				const Handle handleA = bodies->handles.handleAtUnchecked(bodyA);
				const Handle handleB = bodies->handles.handleAtUnchecked(bodyB);

				if (fireA)
					collisionEvents.emplace_back(
						data.colliderA, data.colliderB,
						handleA, handleB,
						eventPoint,
						data.normal,
						impactImpulse,
						callbackA
					);
				if (fireB)
					collisionEvents.emplace_back(
						data.colliderB, data.colliderA,
						handleB, handleA,
						eventPoint,
						-data.normal,
						impactImpulse,
						callbackB
					);
			}
		}
	}

	void CollisionSolver::scatterImpulses(std::span<CollisionData> target, const size_t* ECSTASY_RESTRICT order) const
	{
		TRACY_SCOPE_N("Scatter persistent contact data back");

		const VelocityHotData* ECSTASY_RESTRICT hotPtr = velocityHotContainer.data();
		CollisionData* ECSTASY_RESTRICT targetPtr = target.data();

		const size_t collisionCount = target.size();
		if (order)
		{
			for (size_t i = 0; i < collisionCount; i++)
			{
				targetPtr[order[i]].persistentContactData = hotPtr[i].impulses;
			}
		}
		else
		{
			for (size_t i = 0; i < collisionCount; i++)
			{
				targetPtr[i].persistentContactData = hotPtr[i].impulses;
			}
		}
	}

	void CollisionSolver::applyWarmStarting(SolvingPlan::Pass pass)
	{
		TRACY_SCOPE_NC("Apply warm starting (body collisions)", PS_AGONY2D::Profiling::Color::Violet);

		std::span<const VelocityHotData> collisionDataSpan(velocityHotContainer.data() + pass.begin, pass.size);
		std::span<const VelocityConstraintData> constraintDataSpan(velocityConstraintContainer.data() + pass.begin, pass.size);

		// Get pointers.
		Vec2* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Real* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();

		// Main loop.
		const size_t collisionCount = collisionDataSpan.size();
		for (size_t c = 0; c < collisionCount; c++)
		{
			const VelocityHotData& collisionData = collisionDataSpan[c];
			const VelocityConstraintData& velocityConstraintData = constraintDataSpan[c];

			// Get body indices.
			const ObjectDenseIndex bodyIndexA = collisionData.bodyA;
			const ObjectDenseIndex bodyIndexB = collisionData.bodyB;

			Vec2 linearVelocityA = velocityPtr[bodyIndexA];
			Vec2 linearVelocityB = velocityPtr[bodyIndexB];
			Real angularVelocityA = angularVelocityPtr[bodyIndexA];
			Real angularVelocityB = angularVelocityPtr[bodyIndexB];

			const Vec2 normal = collisionData.normal;
			const uint32_t contactCount = collisionData.contactCount;

			const Vec2 tangent = { -normal.y, normal.x };

			const Real invMassA = collisionData.invMassA;
			const Real invMassB = collisionData.invMassB;
			const Real invInertiaA = collisionData.invInertiaA;
			const Real invInertiaB = collisionData.invInertiaB;

			std::array<Real, 2> n{};
			std::array<Real, 2> t{};
			for (uint32_t i = 0; i < contactCount; i++)
			{
				n[i] = collisionData.impulses[i].normalImpulseAccumulator;
				t[i] = collisionData.impulses[i].tangentImpulseAccumulator;
			}
			{ // Can apply sum of impulses, because they don't change outcome.
				// TODO: Make branchless and without loading values into local array.
				const auto& p0 = velocityConstraintData.points[0];
				const auto& p1 = velocityConstraintData.points[1];

				const Real jn0 = n[0], jt0 = t[0];
				const Real jn1 = n[1], jt1 = t[1];

				const Vec2 impulseSum = (jn0 + jn1) * normal + (jt0 + jt1) * tangent;
				linearVelocityA -= impulseSum * invMassA;
				linearVelocityB += impulseSum * invMassB;
				angularVelocityA -= (jn0 * p0.rAn + jt0 * p0.rAt + jn1 * p1.rAn + jt1 * p1.rAt) * invInertiaA;
				angularVelocityB += (jn0 * p0.rBn + jt0 * p0.rBt + jn1 * p1.rBn + jt1 * p1.rBt) * invInertiaB;
			}

			// Store velocities.
			if (invMassA > Real(0)) [[likely]]
			{
				velocityPtr[bodyIndexA] = linearVelocityA;
				angularVelocityPtr[bodyIndexA] = angularVelocityA;
			}
			if (invMassB > Real(0)) [[likely]]
			{
				velocityPtr[bodyIndexB] = linearVelocityB;
				angularVelocityPtr[bodyIndexB] = angularVelocityB;
			}
		}
	}

	void CollisionSolver::solveConstraintsThreaded(
		uint32_t velocityIterations,
		uint32_t positionIterations
	)
	{
		const size_t workerCount = solvingPlan.getWorkerCount();

		const auto& passOffsets = solvingPlan.getPassOffsets();
		const size_t waveCount = passOffsets.size() / workerCount;
		const auto* ECSTASY_RESTRICT passOffsetsPtr = passOffsets.data();

		if (waveCount == 0 || (velocityIterations == 0 && positionIterations == 0)) [[unlikely]]
		{
			return;
		}

		const uint32_t positionSolvingStartTick = static_cast<uint32_t>(waveCount) * velocityIterations;
		const uint32_t totalTicks = positionSolvingStartTick + static_cast<uint32_t>(waveCount) * positionIterations;

		runThreadedWaves(workerCount, waveCount, static_cast<uint32_t>(waveCount),
			[&](size_t waveIndex, size_t workerIndex, uint32_t passTicket)
			{
				const size_t passGlobalIndex = waveIndex * workerCount + workerIndex;
				const auto& passOffset = passOffsetsPtr[passGlobalIndex];
				if (passOffset.size == 0) return;

				applyWarmStarting(passOffset);
			}
		);

		runThreadedWaves(workerCount, waveCount, totalTicks,
			[&](size_t waveIndex, size_t workerIndex, uint32_t passTicket)
			{
				const size_t passGlobalIndex = waveIndex * workerCount + workerIndex;
				const auto& passOffset = passOffsetsPtr[passGlobalIndex];

				// Get work from current wave and execute it. If empty, skip.
				if (passOffset.size == 0) [[unlikely]] return;

				if (passTicket >= positionSolvingStartTick)
				{
					solvePositionConstraints(passOffset);
				}
				else
				{
					solveVelocityConstraints(passOffset);
				}
			}
		);
	}
}