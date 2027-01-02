#pragma once
#include "Common/Types/Material.h"
#include "Common/Types/FloatingPoint.h"
#include "Common/ScratchStorage/ScratchPool.h"

#include "Common/SolverCore/SolverBase.h"

#include <array>
#include <span>

namespace PS_AGONY_COMMON
{
	struct CollisionSolverSettings
	{
		static constexpr Real RESTITUTION_VELOCITY_THRESHOLD = 0.5;

		// Iterations.
		uint32_t velocitySolvingIterations = 6;
		uint32_t positionSolvingIterations = 3;

		// Baumgarte stabilization.
		Real positionCorrectionPercent = 0.5;
		Real positionCorrectionSlop = 0.001;
	};

	template<typename CollisionData>
	struct CollisionSolverTypenames;

	template<typename CollisionData>
	class CollisionSolverBase : public SolverBase
	{
	protected:
		// Structures / classes.

		using Typenames = CollisionSolverTypenames<CollisionData>;
		using Vector = typename Typenames::Vector;
		using BodySoA = typename Typenames::BodySoA;
		using ColliderSoAViewer = typename Typenames::ColliderSoAViewer;
		using CollisionEvent = typename Typenames::CollisionEvent;
		using VelocityConstraintData = typename Typenames::VelocityConstraintData;
		using VelocityHotData = typename Typenames::VelocityHotData;

		struct FrictionData
		{
			Real staticFriction;
			Real dynamicFriction;
		};

		struct PositionHotData
		{
			DenseIndex bodyA, bodyB;
			Vector normal;
			Real penetrationBase;
		};
	private:
		enum class SolvePhase
		{
			WarmStarting,
			Velocity,
			Position
		};

		struct PhaseSchedule
		{
			SolvePhase phase;
			uint32_t iterations;
			uint32_t endTick = 0;
		};

		struct alignas(64) PassEventBuffer
		{
			CacheLineAlignedVector<CollisionEvent> events;
		};
	protected:
		// Member fields.

		BodySoA* bodies = nullptr;
		const Material* materials = nullptr;
		ColliderSoAViewer colliders;

		CacheLineAlignedVector<DensePair> collidingBodyPairs;

		std::span<VelocityHotData> velocityHotContainer;
		std::span<PositionHotData> positionHotContainer;
		std::span<VelocityConstraintData> velocityConstraintContainer;
		std::span<FrictionData> frictionDataContainer;

		// Collision events, recorded while building constraints in solving order (deterministic). Cleared every solve.
		CacheLineAlignedVector<CollisionEvent> collisionEvents;
		bool recordCollisionEvents = false;

		ExecutionPolicy executionPolicy{ UINT32_MAX };
	public:
		using Settings = typename CollisionSolverTypenames<CollisionData>::Settings;

		Settings settings;

		CollisionSolverBase() = default;
		~CollisionSolverBase() override = default;
		CollisionSolverBase(const CollisionSolverBase&) = delete;
		CollisionSolverBase& operator=(const CollisionSolverBase&) = delete;
		CollisionSolverBase(CollisionSolverBase&&) = delete;
		CollisionSolverBase& operator=(CollisionSolverBase&&) = delete;

		void setDataViewers(
			BodySoA& bodies,
			const ColliderSoAViewer& colliders,
			const Material* materials
		);

		// Fills internal array with colliders' owners.
		// Must be called before solving.
		std::span<const DensePair> fillCollidingBodyPairs(std::span<const CollisionData> collisionData);

		void solveCollisions(
			ScratchPool& scratchPool,
			std::span<CollisionData> collisionData
		);

		void resetCollisionData();

		// Runtime gate. When false, the solver does no event work at all.
		void setCollisionEventRecording(bool enabled);

		// Valid until the next solveCollisions/reportNoCollisions.
		std::span<const CollisionEvent> getCollisionEvents() const noexcept { return collisionEvents; }

		ExecutionPolicy& getExecutionPolicy() noexcept { return executionPolicy; }

		void collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const override;
	protected:
		// Collision constraint solving.

		// If 'order' is not null, constraint c is built from source[order[c]].
		virtual void buildConstraints(
			std::span<CollisionData> source,
			size_t begin,
			size_t end,
			const size_t* order,
			CacheLineAlignedVector<CollisionEvent>& outEvents
		) = 0;

		// Writes the solved impulses back to the detector's persistent contact data.
		virtual void scatterImpulses(std::span<CollisionData> target, const size_t* order, SolvingPlan::Pass pass) const = 0;

		virtual void applyWarmStarting(SolvingPlan::Pass pass) = 0;

		virtual void solveVelocityConstraints(SolvingPlan::Pass pass) = 0;

		// Builds the shared data. 'buildVelocityData' fills the rest and returns the impact impulse.
		template<typename VelocityBuilder>
		void buildConstraintRange(
			std::span<CollisionData> source,
			size_t begin,
			size_t end,
			const size_t* order,
			CacheLineAlignedVector<CollisionEvent>& outEvents,
			VelocityBuilder&& buildVelocityData
		);

		template<typename ImpulseCopier>
		void scatterImpulseRange(
			std::span<CollisionData> target,
			const size_t* order,
			SolvingPlan::Pass pass,
			ImpulseCopier&& copyImpulses
		) const;
	private:
		size_t planWorkerCount(size_t collisionCount) const;

		void computeConstraintData(
			std::span<CollisionData> source,
			const size_t* order
		);

		void solvePositionConstraints(SolvingPlan::Pass pass);

		void solveConstraintsThreaded(std::span<CollisionData> collisionData);
	};
}

#include "Common/SolverCore/CollisionSolverBase.inl"