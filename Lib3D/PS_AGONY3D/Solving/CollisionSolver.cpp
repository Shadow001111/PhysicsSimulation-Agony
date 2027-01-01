#include "CollisionSolver.h"

#include "Common/Threading/BaseBackend.h"
#include "Common/Profiling/Profiler.h"

#include "Ecstasy/Core/Portability.h"

#include <cmath>
#include <iostream>
#include <ranges>

namespace PS_AGONY3D
{
	namespace
	{
		// Orthonormal basis around a unit normal.
		__forceinline void computeTangents(const Vec3& normal, Vec3& tangent1, Vec3& tangent2)
		{
			const Real sign = std::copysign(Real(1), normal.z);
			const Real inverseSum = Real(-1) / (sign + normal.z);
			const Real crossTerm = normal.x * normal.y * inverseSum;
			tangent1 = Vec3(Real(1) + sign * normal.x * normal.x * inverseSum, sign * crossTerm, -sign * normal.x);
			tangent2 = Vec3(crossTerm, sign + normal.y * normal.y * inverseSum, -normal.y);
		}

		__forceinline Real computeEffectiveMass(
			Real invMassSum,
			const Vec3& rA,
			const Vec3& rB,
			const SymmetricMat3& invInertiaA,
			const SymmetricMat3& invInertiaB,
			const Vec3& axis
		)
		{
			const Vec3 angularA = glm::cross(rA, axis);
			const Vec3 angularB = glm::cross(rB, axis);
			const Real denom = invMassSum
				+ glm::dot(angularA, invInertiaA * angularA)
				+ glm::dot(angularB, invInertiaB * angularB);
			return denom > Real(0) ? Real(1) / denom : Real(0);
		}
	}

	void CollisionSolver::setDataViewers(
		BodySoA& bodiesIn,
		const ColliderSoAViewer& collidersIn,
		const Material* materials
	)
	{
		bodies = &bodiesIn;
		this->colliders = collidersIn;
		this->materials = materials;
	}

	std::span<const DensePair> CollisionSolver::fillCollidingBodyPairs(std::span<const CollisionData> collisionData)
	{
		PROFILE_SCOPE_NC("Collect body pairs from collision data", Profiling::Color::Red);
		const DenseIndex* ECSTASY_RESTRICT bodyOwnerPtr = colliders.bodyIndex;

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
		ScratchPool& scratchPool,
		std::span<CollisionData> collisionData,
		uint32_t velocityIterations,
		uint32_t positionIterations
	)
	{
		collisionEvents.clear();
		if (collisionData.empty()) [[unlikely]]
		{
			return;
		}

		PROFILE_SCOPE_NC("Solve collisions", Profiling::Color::OliveDrab);

		const size_t collisionCount = collisionData.size();
		const size_t workerCount = planWorkerCount(collisionCount);

		// Get memory.
		auto velocityHotScratch = scratchPool.acquireSpan<VelocityHotData>(collisionCount);
		auto positionHotScratch = scratchPool.acquireSpan<PositionHotData>(collisionCount);
		auto velocityConstraintScratch = scratchPool.acquireSpan<VelocityConstraintData>(collisionCount);
		auto frictionDatarScratch = scratchPool.acquireSpan<FrictionData>(collisionCount);

		velocityHotContainer = velocityHotScratch;
		positionHotContainer = positionHotScratch;
		velocityConstraintContainer = velocityConstraintScratch;
		frictionDataContainer = frictionDatarScratch;

		// Single-threaded path.
		if (workerCount <= 1)
		{
			computeConstraintData(collisionData, nullptr);

			{
				PROFILE_SCOPE_N("Solve collision constraints (Single-threaded)");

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

				scatterImpulses(collisionData, nullptr, fullPass);
			}
			return;
		}

		// Multi-threading path.
		{
			PROFILE_SCOPE_NC("Plan execution", Profiling::Color::Blue);

			const IndexRange staticRange = bodies->range(BodyGroup::Static);
			const IndexRange dynamicRange = bodies->range(BodyGroup::Dynamic);
			const IndexRange sleepingRange = bodies->range(BodyGroup::Sleeping);
			const IndexRange claimRange{ sleepingRange.begin, dynamicRange.end };

			if (sleepingRange.end != dynamicRange.begin) [[unlikely]]
			{
				std::cerr << "[PS_AGONY3D][CollisionSolver::solveCollisions]: Dynamic range doesn't start after sleeping range! Won't execute.\n";
				return;
			}

			SolvingPlanner::threadLocal().planCacheLineAwareExecution(
				solvingPlan,
				collidingBodyPairs,
				claimRange,
				staticRange, false,
				workerCount,
				sizeof(Vec3)
			);
		}

		// Constraint data is gathered straight through the plan's indices, so no separate reorder copy of the full data is needed.
		const auto& flatIndices = solvingPlan.getFlatIndices();
		const size_t* flatIndicesPtr = flatIndices.data();

		computeConstraintData(collisionData, flatIndicesPtr);

		{
			PROFILE_SCOPE_N("Solve collision constraints (Multi-threaded)");
			solveConstraintsThreaded(collisionData, velocityIterations, positionIterations);
		}
	}

	void CollisionSolver::resetCollisionData()
	{
		collisionEvents.clear();
	}

	void CollisionSolver::setCollisionEventRecording(bool enabled)
	{
		recordCollisionEvents = enabled;
		if (enabled && collisionEvents.capacity() == 0)
		{
			collisionEvents.reserve(128);
		}
	}

	void CollisionSolver::collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const
	{
		SolverBase::collectMemoryUsage(memoryTracking, parentNodeIndex);

		memoryTracking.createNode("Colliding body pairs", getVectorMemoryUsage(collidingBodyPairs), parentNodeIndex);
		memoryTracking.createNode("Collision events", getVectorMemoryUsage(collisionEvents), parentNodeIndex);
	}

	size_t CollisionSolver::planWorkerCount(size_t collisionCount) const
	{
		static constexpr size_t COLLISION_COUNT_PER_WORKER = 1660;

		auto& threadingBackend = Threading::getThreadingBackend();

		const size_t availableThreadCount = threadingBackend.getThreadCount() + 1; // Include main thread.
		const size_t neededWorkerCount = collisionCount / COLLISION_COUNT_PER_WORKER;

		return std::min<size_t>({ availableThreadCount, neededWorkerCount, executionPolicy.maxWorkerCount });
	}

	void CollisionSolver::computeConstraintData(
		std::span<CollisionData> source,
		const size_t* ECSTASY_RESTRICT order
	)
	{
		PROFILE_SCOPE_NC("Compute constraint data", Profiling::Color::Chocolate);

		Vec3* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Vec3* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		const Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const SymmetricMat3* ECSTASY_RESTRICT invInertiaPtr = bodies->getInvInertiaWorldPtr().get();
		const MaterialIndex* ECSTASY_RESTRICT colliderMaterialIndexPtr = colliders.materialIndex;
		const CollisionCallbackIndex* ECSTASY_RESTRICT colliderCallbackIdPtr = colliders.callbackId;
		const Real* ECSTASY_RESTRICT colliderEventThresholdPtr = colliders.eventThreshold;
		const DenseIndex* ECSTASY_RESTRICT bodyIndexPtr = colliders.bodyIndex;
		const bool recordEvents = recordCollisionEvents;
		const CollisionData* ECSTASY_RESTRICT sourcePtr = source.data();

		const size_t collisionCount = source.size();

		const auto computeRange = [&](size_t begin, size_t end, CacheLineAlignedVector<CollisionEvent>& outEvents)
			{
				// Compute constant data.
				// No need to zero-initialize point data. Active points will have their data overwritten.
				for (size_t constraintIndex = begin; constraintIndex < end; constraintIndex++)
				{
					const auto& data = sourcePtr[order ? order[constraintIndex] : constraintIndex];

					const DenseIndex colliderA = colliders.handles->indexOfUnchecked(data.colliderA);
					const DenseIndex colliderB = colliders.handles->indexOfUnchecked(data.colliderB);

					const DenseIndex bodyA = bodyIndexPtr[colliderA];
					const DenseIndex bodyB = bodyIndexPtr[colliderB];

					const Vec3 comA = comPtr[bodyA];
					const Vec3 comB = comPtr[bodyB];

					const Real invMassA = invMassPtr[bodyA];
					const Real invMassB = invMassPtr[bodyB];
					const SymmetricMat3& invInertiaA = invInertiaPtr[bodyA];
					const SymmetricMat3& invInertiaB = invInertiaPtr[bodyB];

					// Anchors cancel out, so only the initial relative position along the normal matters.
					Vec3 tangent1, tangent2;
					computeTangents(data.normal, tangent1, tangent2);

					{
						VelocityHotData& velocityHot = velocityHotContainer[constraintIndex];
						velocityHot.bodyA = bodyA;
						velocityHot.bodyB = bodyB;
						velocityHot.normal = data.normal;
						velocityHot.contactCount = data.contactCount;
						velocityHot.tangent1 = tangent1;
						velocityHot.tangent2 = tangent2;

						// Copy impulses.
						// +
						// The normal may have rotated since the last step. Keep friction impulses tangential.
						for (uint32_t i = 0; i < data.contactCount; i++)
						{
							auto& imp = velocityHot.impulses[i];
							const auto& pers = data.persistentContactData;
							imp.normalImpulseAccumulator  = pers.normalImpulseAccumulator[i];
							imp.tangentImpulseAccumulator = pers.tangentImpulseAccumulator[i];

							Vec3& tangentImpulse = imp.tangentImpulseAccumulator;
							tangentImpulse -= data.normal * glm::dot(tangentImpulse, data.normal);
						}

						velocityHot.invMassA = invMassA;
						velocityHot.invMassB = invMassB;
						velocityHot.invInertiaA = invInertiaA;
						velocityHot.invInertiaB = invInertiaB;
					}
					{
						PositionHotData& positionHot = positionHotContainer[constraintIndex];
						positionHot.bodyA = bodyA;
						positionHot.bodyB = bodyB;
						positionHot.normal = data.normal;
						positionHot.penetrationBase = data.penetration + glm::dot(comB - comA, data.normal) - simulationSettings.positionCorrectionSlop;
					}
					Real elasticity;
					{
						FrictionData& frictionData = frictionDataContainer[constraintIndex];

						const Material* materialA = materials + colliderMaterialIndexPtr[colliderA];
						const Material* materialB = materials + colliderMaterialIndexPtr[colliderB];

						elasticity = (materialA->elasticity + materialB->elasticity) * Real(0.5);
						frictionData.staticFriction = std::sqrt(std::fmax(Real(0), materialA->staticFriction * materialB->staticFriction));
						frictionData.dynamicFriction = std::sqrt(std::fmax(Real(0), materialA->dynamicFriction * materialB->dynamicFriction));
					}
					{
						VelocityConstraintData& velocityConstraint = velocityConstraintContainer[constraintIndex];

						const Real effectiveMass = invMassA + invMassB;
						Real impactImpulse = Real(0);

						const Vec3 normal = data.normal;

						const Vec3 linearVelocityA = velocityPtr[bodyA];
						const Vec3 linearVelocityB = velocityPtr[bodyB];
						const Vec3 angularVelocityA = angularVelocityPtr[bodyA];
						const Vec3 angularVelocityB = angularVelocityPtr[bodyB];

						for (uint32_t i = 0; i < data.contactCount; i++)
						{
							const Vec3 contactPoint = data.contactPoints[i];
							auto& point = velocityConstraint.points[i];

							point.rA = contactPoint - comA;
							point.rB = contactPoint - comB;

							point.normalMass = computeEffectiveMass(effectiveMass, point.rA, point.rB, invInertiaA, invInertiaB, normal);
							point.tangentMass1 = computeEffectiveMass(effectiveMass, point.rA, point.rB, invInertiaA, invInertiaB, tangent1);
							point.tangentMass2 = computeEffectiveMass(effectiveMass, point.rA, point.rB, invInertiaA, invInertiaB, tangent2);

							const Vec3 relativeVelocity = linearVelocityB + glm::cross(angularVelocityB, point.rB)
								- linearVelocityA - glm::cross(angularVelocityA, point.rA);
							const Real negVelocityAlongNormal = -glm::dot(relativeVelocity, normal);

							point.velocityBias = (negVelocityAlongNormal > Settings::RESTITUTION_VELOCITY_THRESHOLD) ? elasticity * negVelocityAlongNormal : Real(0);

							if (recordEvents)
							{
								impactImpulse = std::fmax(impactImpulse, negVelocityAlongNormal * point.normalMass);
							}
						}

						// Collision event.
						if (impactImpulse <= Real(0))
						{
							continue;
						}

						const CollisionCallbackIndex callbackA = colliderCallbackIdPtr[colliderA];
						const CollisionCallbackIndex callbackB = colliderCallbackIdPtr[colliderB];

						const bool fireA = callbackA != 0 && impactImpulse >= colliderEventThresholdPtr[colliderA];
						const bool fireB = callbackB != 0 && impactImpulse >= colliderEventThresholdPtr[colliderB];

						if (!fireA && !fireB)
						{
							continue;
						}

						Vec3 eventPoint = data.contactPoints[0];
						for (uint32_t i = 1; i < data.contactCount; i++)
						{
							eventPoint += data.contactPoints[i];
						}
						eventPoint /= static_cast<Real>(data.contactCount);

						const Handle handleA = bodies->handles.handleAtUnchecked(bodyA);
						const Handle handleB = bodies->handles.handleAtUnchecked(bodyB);

						if (fireA)
							outEvents.emplace_back(
								data.colliderA, data.colliderB,
								handleA, handleB,
								eventPoint,
								data.normal,
								impactImpulse,
								callbackA
							);
						if (fireB)
							outEvents.emplace_back(
								data.colliderB, data.colliderA,
								handleB, handleA,
								eventPoint,
								-data.normal,
								impactImpulse,
								callbackB
							);
					}
				}
			};

		if (!order)
		{
			computeRange(0, collisionCount, collisionEvents);
			return;
		}

		const size_t workerCount = solvingPlan.getWorkerCount();
		const auto passOffsets = solvingPlan.getPassOffsets();
		const size_t waveCount = passOffsets.size() / workerCount;

		// One buffer per pass keeps events in solving order.
		CacheLineAlignedVector<PassEventBuffer> passEvents;
		if (recordEvents)
		{
			passEvents.resize(passOffsets.size());
		}

		// Each worker builds the constraints it will solve.
		runThreadedWaves(workerCount, 1, 1,
			[&](size_t, size_t workerIndex, uint32_t)
			{
				CacheLineAlignedVector<CollisionEvent> unusedEvents;
				for (size_t waveIndex = 0; waveIndex < waveCount; waveIndex++)
				{
					const size_t passIndex = waveIndex * workerCount + workerIndex;
					const auto& pass = passOffsets[passIndex];
					computeRange(pass.begin, pass.begin + pass.size, recordEvents ? passEvents[passIndex].events : unusedEvents);
				}
			}
		);

		if (recordEvents)
		{
			size_t totalEvents = 0;
			for (const auto& buffer : passEvents)
			{
				totalEvents += buffer.events.size();
			}
			collisionEvents.reserve(totalEvents);

			for (const auto& buffer : passEvents)
			{
				collisionEvents.insert(collisionEvents.end(), buffer.events.begin(), buffer.events.end());
			}
		}
	}

	void CollisionSolver::scatterImpulses(std::span<CollisionData> target, const size_t* ECSTASY_RESTRICT order, SolvingPlan::Pass pass) const
	{
		PROFILE_SCOPE_N("Scatter persistent contact data back");

		const VelocityHotData* ECSTASY_RESTRICT hotPtr = velocityHotContainer.data();
		CollisionData* ECSTASY_RESTRICT targetPtr = target.data();

		const auto scatterContacts = [](const VelocityHotData& hot, CollisionData& data)
			{
				auto& persistent = data.persistentContactData;
				for (uint32_t i = 0; i < hot.contactCount; i++)
				{
					persistent.normalImpulseAccumulator[i] = hot.impulses[i].normalImpulseAccumulator;
					persistent.tangentImpulseAccumulator[i] = hot.impulses[i].tangentImpulseAccumulator;
				}
			};

		const size_t end = pass.begin + pass.size;
		if (order)
		{
			for (size_t i = pass.begin; i < end; i++)
			{
				scatterContacts(hotPtr[i], targetPtr[order[i]]);
			}
		}
		else
		{
			for (size_t i = pass.begin; i < end; i++)
			{
				scatterContacts(hotPtr[i], targetPtr[i]);
			}
		}
	}

	void CollisionSolver::applyWarmStarting(SolvingPlan::Pass pass)
	{
		PROFILE_SCOPE_NC("Apply warm starting (body collisions)", Profiling::Color::Violet);

		std::span<const VelocityHotData> collisionDataSpan(velocityHotContainer.data() + pass.begin, pass.size);
		std::span<const VelocityConstraintData> constraintDataSpan(velocityConstraintContainer.data() + pass.begin, pass.size);

		// Get pointers.
		Vec3* ECSTASY_RESTRICT velocityPtr = bodies->velocity.data();
		Vec3* ECSTASY_RESTRICT angularVelocityPtr = bodies->angularVelocity.data();

		// Main loop.
		const size_t collisionCount = collisionDataSpan.size();
		for (size_t constraintIndex = 0; constraintIndex < collisionCount; constraintIndex++)
		{
			const VelocityHotData& collisionData = collisionDataSpan[constraintIndex];
			const VelocityConstraintData& velocityConstraintData = constraintDataSpan[constraintIndex];

			// Get body indices.
			const DenseIndex bodyIndexA = collisionData.bodyA;
			const DenseIndex bodyIndexB = collisionData.bodyB;

			const Vec3 normal = collisionData.normal;
			const uint32_t contactCount = collisionData.contactCount;

			// Can apply sum of impulses, because they don't change outcome.
			Vec3 impulseSum{ 0 };
			Vec3 torqueSumA{ 0 };
			Vec3 torqueSumB{ 0 };
			for (uint32_t i = 0; i < contactCount; i++)
			{
				const auto& point = velocityConstraintData.points[i];
				const Vec3 impulse = normal * collisionData.impulses[i].normalImpulseAccumulator
					+ collisionData.impulses[i].tangentImpulseAccumulator;

				impulseSum += impulse;
				torqueSumA += glm::cross(point.rA, impulse);
				torqueSumB += glm::cross(point.rB, impulse);
			}

			// Store velocities.
			const Real invMassA = collisionData.invMassA;
			const Real invMassB = collisionData.invMassB;
			if (invMassA > Real(0)) [[likely]]
			{
				velocityPtr[bodyIndexA] -= impulseSum * invMassA;
				angularVelocityPtr[bodyIndexA] -= collisionData.invInertiaA * torqueSumA;
			}
			if (invMassB > Real(0)) [[likely]]
			{
				velocityPtr[bodyIndexB] += impulseSum * invMassB;
				angularVelocityPtr[bodyIndexB] += collisionData.invInertiaB * torqueSumB;
			}
		}
	}

	void CollisionSolver::solveConstraintsThreaded(
		std::span<CollisionData> collisionData,
		uint32_t velocityIterations,
		uint32_t positionIterations
	)
	{
		const size_t workerCount = solvingPlan.getWorkerCount();

		const auto& passOffsets = solvingPlan.getPassOffsets();
		const size_t waveCount = passOffsets.size() / workerCount;
		const auto* ECSTASY_RESTRICT passOffsetsPtr = passOffsets.data();

		if (waveCount == 0) [[unlikely]]
		{
			return;
		}

		// Phases run in this order, each covering all waves once per iteration.
		std::array schedule{
			PhaseSchedule{ SolvePhase::WarmStarting, 1 },
			PhaseSchedule{ SolvePhase::Velocity, velocityIterations },
			PhaseSchedule{ SolvePhase::Position, positionIterations }
		};

		uint32_t totalTicks = 0;
		uint32_t scatterTick = 0;
		for (auto& entry : schedule)
		{
			totalTicks += static_cast<uint32_t>(waveCount) * entry.iterations;
			entry.endTick = totalTicks;

			// Impulses are final after the last velocity tick.
			if (entry.phase == SolvePhase::Velocity)
			{
				scatterTick = totalTicks - 1;
			}
		}

		const size_t* flatIndicesPtr = solvingPlan.getFlatIndices().data();

		runThreadedWaves(workerCount, waveCount, totalTicks,
			[&](size_t waveIndex, size_t workerIndex, uint32_t passTicket)
			{
				const size_t passGlobalIndex = waveIndex * workerCount + workerIndex;
				const auto& passOffset = passOffsetsPtr[passGlobalIndex];

				// Get work from current wave and execute it. If empty, skip.
				if (passOffset.size != 0) [[likely]]
				{
					size_t phaseIndex = 0;
					while (passTicket >= schedule[phaseIndex].endTick)
					{
						phaseIndex++;
					}

					switch (schedule[phaseIndex].phase)
					{
					case SolvePhase::WarmStarting:
						applyWarmStarting(passOffset);
						break;
					case SolvePhase::Velocity:
						solveVelocityConstraints(passOffset);
						break;
					case SolvePhase::Position:
						solvePositionConstraints(passOffset);
						break;
					}
				}

				// Each worker writes back all of its passes at once.
				if (passTicket == scatterTick)
				{
					for (size_t wave = 0; wave < waveCount; wave++)
					{
						scatterImpulses(collisionData, flatIndicesPtr, passOffsetsPtr[wave * workerCount + workerIndex]);
					}
				}
			}
		);
	}
}