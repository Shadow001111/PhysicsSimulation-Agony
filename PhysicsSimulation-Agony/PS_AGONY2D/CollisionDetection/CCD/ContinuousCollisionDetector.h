#pragma once
#include "PS_AGONY2D/ScratchPool.h"

#include "PS_AGONY2D/CollisionDetection/Broad/BvhTree.h"
#include "PS_AGONY2D/Objects/AllObjectSoA.h"

namespace PS_AGONY2D
{
	namespace CcdDetail
	{
		struct StaticSweepData;
	}

	// Continuous collision: fast DYNAMIC colliders vs STATIC and SLEEPING colliders only.
	//
	// Translation only:
	//   Each fast collider is swept from its previous to its current position against the static and sleeping BVHs.
	//   Exact mode (default): the real shape of the collider is swept.
	//   Cheap mode: a "core" circle at the collider origin (radius = coreFraction * min extent) is swept instead.
	//   On the earliest hit the body is moved back along the hit collider's displacement to that time of impact. Velocity and rotation
	//   are kept: the narrow phase then sees a normal (overlapping) contact and the existing solver resolves it in the same step.
	//
	// Limits: no rotational CCD, no dynamic-vs-dynamic. Collider origin must lie inside its shape (polygons whose origin
	// is outside are skipped).
	class ContinuousCollisionDetector
	{
		ScratchPool* scratchPoolPtr = nullptr;

		// Orientation before integration.
		TypedScratch<Vec2> prevComSB;
		TypedScratch<Real> prevColliderXSB;
		TypedScratch<Real> prevColliderYSB;

		TypedScratch<Real> bodyHitTimeSB; // Indexed by body. Invariant: all 1 between calls.
		TypedScratch<Vec2> bodyHitShiftSB; // Indexed by body. Valid while the body hit time is below 1.

		CacheLineAlignedVector<ObjectDenseIndex> hitBodies; // TODO: Reuse as scratch.
	public:
		struct Settings
		{
			bool cheapMode = false; // Sweep a core circle instead of the real shape. Faster, less precise.
			Real fastFactor = 1.0; // Fast when displacement > fastFactor * min extent.
			Real coreFraction = 0.5; // Cheap mode only. Core radius / min extent. < 1: sliding on a surface never "hits".
			Real penetrationFraction = 0.05; // Exact mode only. Overlap left at impact / min extent, so the solver sees a contact.
		};

		static constexpr Real MIN_DISPLACEMENT_SQUARED = Real(1e-8); // Skip (almost) stationary bodies before any other work.

		Settings settings;
	public:
		void setScratchPool(ScratchPool& scratchPool);

		void snapshotPoses(const BodySoA& bodies, const ColliderSoA& colliders);

		bool resolve(
			BodySoA& bodies,
			ColliderSoA& colliders,
			const CircleSoA& circles,
			const BoxSoA& boxes,
			const PolygonSoA& polygons,
			const CapsuleSoA& capsules,
			const BroadPhaseInternal::BvhTree* staticTree = nullptr,
			const BroadPhaseInternal::BvhTree* sleepingTree = nullptr
		);

		size_t getMemoryUsage() const;
	private:
		void giveScratchBack();

		// Sweeps all fast dynamic colliders of one shape range with a core circle.
		void processCheap(
			IndexRange shapeRange,
			const ObjectDenseIndex* ECSTASY_RESTRICT colliderIndexPtr,
			const BodySoA& bodies,
			const ColliderSoA& colliders,
			const CcdDetail::StaticSweepData& sweepData
		);

		// Sweeps all fast dynamic colliders of one shape type with their real shape.
		template<ColliderShapeType Type>
		void processExact(
			IndexRange shapeRange,
			const ObjectDenseIndex* ECSTASY_RESTRICT colliderIndexPtr,
			const BodySoA& bodies,
			const ColliderSoA& colliders,
			const CcdDetail::StaticSweepData& sweepData
		);
	};
}
