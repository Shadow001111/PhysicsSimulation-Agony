#pragma once
#include "Common/Threading/BaseBackend.h"
#include "Common/Profiling/Profiler.h"

#include "Ecstasy/Core/Portability.h"

#include <algorithm>
#include <cmath>
#include <iostream>

namespace PS_AGONY_COMMON
{
	template<typename CollisionData>
	void CollisionSolverBase<CollisionData>::setDataViewers(
		BodySoA& bodiesIn,
		const ColliderSoAViewer& collidersIn,
		const Material* materials
	)
	{
		bodies = &bodiesIn;
		this->colliders = collidersIn;
		this->materials = materials;
	}

	template<typename CollisionData>
	std::span<const DensePair> CollisionSolverBase<CollisionData>::fillCollidingBodyPairs(std::span<const CollisionData> collisionData)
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

	template<typename CollisionData>
	void CollisionSolverBase<CollisionData>::solveCollisions(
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
				std::cerr << "[" << Typenames::LOG_PREFIX << "][CollisionSolver::solveCollisions]: Dynamic range doesn't start after sleeping range! Won't execute.\n";
				return;
			}

			SolvingPlanner::threadLocal().planCacheLineAwareExecution(
				solvingPlan,
				collidingBodyPairs,
				claimRange,
				staticRange, false,
				workerCount,
				sizeof(typename Typenames::PlannerElement)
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

	template<typename CollisionData>
	void CollisionSolverBase<CollisionData>::resetCollisionData()
	{
		collisionEvents.clear();
	}

	template<typename CollisionData>
	void CollisionSolverBase<CollisionData>::setCollisionEventRecording(bool enabled)
	{
		recordCollisionEvents = enabled;
		if (enabled && collisionEvents.capacity() == 0)
		{
			collisionEvents.reserve(128);
		}
	}

	template<typename CollisionData>
	void CollisionSolverBase<CollisionData>::collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const
	{
		SolverBase::collectMemoryUsage(memoryTracking, parentNodeIndex);

		memoryTracking.createNode("Colliding body pairs", getVectorMemoryUsage(collidingBodyPairs), parentNodeIndex);
		memoryTracking.createNode("Collision events", getVectorMemoryUsage(collisionEvents), parentNodeIndex);
	}

	template<typename CollisionData>
	size_t CollisionSolverBase<CollisionData>::planWorkerCount(size_t collisionCount) const
	{
		static constexpr size_t COLLISION_COUNT_PER_WORKER = 1660;

		auto& threadingBackend = Threading::getThreadingBackend();

		const size_t availableThreadCount = threadingBackend.getThreadCount() + 1; // Include main thread.
		const size_t neededWorkerCount = collisionCount / COLLISION_COUNT_PER_WORKER;

		return std::min<size_t>({ availableThreadCount, neededWorkerCount, executionPolicy.maxWorkerCount });
	}

	template<typename CollisionData>
	void CollisionSolverBase<CollisionData>::computeConstraintData(
		std::span<CollisionData> source,
		const size_t* order
	)
	{
		PROFILE_SCOPE_NC("Compute constraint data", Profiling::Color::Chocolate);

		if (!order)
		{
			buildConstraints(source, 0, source.size(), nullptr, collisionEvents);
			return;
		}

		const size_t workerCount = solvingPlan.getWorkerCount();
		const auto passOffsets = solvingPlan.getPassOffsets();
		const size_t waveCount = passOffsets.size() / workerCount;

		const bool recordEvents = recordCollisionEvents;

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
					buildConstraints(source, pass.begin, pass.begin + pass.size, order, recordEvents ? passEvents[passIndex].events : unusedEvents);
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

	template<typename CollisionData>
	template<typename VelocityBuilder>
	void CollisionSolverBase<CollisionData>::buildConstraintRange(
		std::span<CollisionData> source,
		size_t begin,
		size_t end,
		const size_t* ECSTASY_RESTRICT order,
		CacheLineAlignedVector<CollisionEvent>& outEvents,
		VelocityBuilder&& buildVelocityData
	)
	{
		const Vector* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();
		const MaterialIndex* ECSTASY_RESTRICT colliderMaterialIndexPtr = colliders.materialIndex;
		const CollisionCallbackIndex* ECSTASY_RESTRICT colliderCallbackIdPtr = colliders.callbackId;
		const Real* ECSTASY_RESTRICT colliderEventThresholdPtr = colliders.eventThreshold;
		const DenseIndex* ECSTASY_RESTRICT bodyIndexPtr = colliders.bodyIndex;
		const CollisionData* ECSTASY_RESTRICT sourcePtr = source.data();

		// Compute constant data.
		// No need to zero-initialize point data. Active points will have their data overwritten.
		for (size_t constraintIndex = begin; constraintIndex < end; constraintIndex++)
		{
			const auto& data = sourcePtr[order ? order[constraintIndex] : constraintIndex];

			const DenseIndex colliderA = colliders.handles->indexOfUnchecked(data.colliderA);
			const DenseIndex colliderB = colliders.handles->indexOfUnchecked(data.colliderB);

			const DenseIndex bodyA = bodyIndexPtr[colliderA];
			const DenseIndex bodyB = bodyIndexPtr[colliderB];

			const Vector comA = comPtr[bodyA];
			const Vector comB = comPtr[bodyB];

			VelocityHotData& velocityHot = velocityHotContainer[constraintIndex];
			velocityHot.bodyA = bodyA;
			velocityHot.bodyB = bodyB;
			velocityHot.normal = data.normal;
			velocityHot.contactCount = data.contactCount;
			velocityHot.invMassA = invMassPtr[bodyA];
			velocityHot.invMassB = invMassPtr[bodyB];

			// Anchors cancel out, so only the initial relative position along the normal matters.
			{
				PositionHotData& positionHot = positionHotContainer[constraintIndex];
				positionHot.bodyA = bodyA;
				positionHot.bodyB = bodyB;
				positionHot.normal = data.normal;
				positionHot.penetrationBase = data.penetration + glm::dot(comB - comA, data.normal) - simulationSettings.positionCorrectionSlop;
			}
			Real elasticity;
			{
				auto& frictionData = frictionDataContainer[constraintIndex];

				const Material* materialA = materials + colliderMaterialIndexPtr[colliderA];
				const Material* materialB = materials + colliderMaterialIndexPtr[colliderB];

				elasticity = (materialA->elasticity + materialB->elasticity) * Real(0.5);
				frictionData.staticFriction = std::sqrt(std::fmax(Real(0), materialA->staticFriction * materialB->staticFriction));
				frictionData.dynamicFriction = std::sqrt(std::fmax(Real(0), materialA->dynamicFriction * materialB->dynamicFriction));
			}

			const Real impactImpulse = buildVelocityData(constraintIndex, data, velocityHot, comA, comB, elasticity);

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

			Vector eventPoint = data.contactPoints[0];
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

	template<typename CollisionData>
	template<typename ImpulseCopier>
	void CollisionSolverBase<CollisionData>::scatterImpulseRange(
		std::span<CollisionData> target,
		const size_t* ECSTASY_RESTRICT order,
		SolvingPlan::Pass pass,
		ImpulseCopier&& copyImpulses
	) const
	{
		PROFILE_SCOPE_N("Scatter persistent contact data back");

		const VelocityHotData* ECSTASY_RESTRICT hotPtr = velocityHotContainer.data();
		CollisionData* ECSTASY_RESTRICT targetPtr = target.data();

		const size_t end = pass.begin + pass.size;
		if (order)
		{
			for (size_t i = pass.begin; i < end; i++)
			{
				copyImpulses(hotPtr[i], targetPtr[order[i]]);
			}
		}
		else
		{
			for (size_t i = pass.begin; i < end; i++)
			{
				copyImpulses(hotPtr[i], targetPtr[i]);
			}
		}
	}

	template<typename CollisionData>
	void CollisionSolverBase<CollisionData>::solvePositionConstraints(SolvingPlan::Pass pass)
	{
		PROFILE_SCOPE_NC("Solve collision position constraints", Profiling::Color::Indigo);

		const PositionHotData* ECSTASY_RESTRICT collisionDataPtr = positionHotContainer.data();

		Vector* ECSTASY_RESTRICT comPtr = bodies->com.data();
		const Real* ECSTASY_RESTRICT invMassPtr = bodies->invMass.data();

		for (size_t constraintIndex = pass.begin; constraintIndex < pass.begin + pass.size; constraintIndex++)
		{
			const auto& data = collisionDataPtr[constraintIndex];
			const DenseIndex bodyIndexA = data.bodyA;
			const DenseIndex bodyIndexB = data.bodyB;

			const Vector comA = comPtr[bodyIndexA];
			const Vector comB = comPtr[bodyIndexB];

			// Penetration already resolved since measurement is the change of relative position along the normal.
			const Real currentPenetration = data.penetrationBase - glm::dot(comB - comA, data.normal);

			if (currentPenetration <= Real(0))
			{
				continue;
			}

			const Real invMassA = invMassPtr[bodyIndexA];
			const Real invMassB = invMassPtr[bodyIndexB];

			const Real totalCorrection = currentPenetration / (invMassA + invMassB) * simulationSettings.positionCorrectionPercent;
			const Real correctionA = invMassA * totalCorrection;
			const Real correctionB = invMassB * totalCorrection;

			const Vector correctionAVec = data.normal * correctionA;
			const Vector correctionBVec = data.normal * correctionB;

			// Store results.
			if (invMassA > 0) [[likely]]
			{
				comPtr[bodyIndexA] -= correctionAVec;
			}
			if (invMassB > 0) [[likely]]
			{
				comPtr[bodyIndexB] += correctionBVec;
			}
		}
	}

	template<typename CollisionData>
	void CollisionSolverBase<CollisionData>::solveConstraintsThreaded(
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
