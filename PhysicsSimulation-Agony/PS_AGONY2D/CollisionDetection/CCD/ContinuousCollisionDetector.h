#pragma once
#include "PS_AGONY2D/Objects/AllObjectSoA.h"
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/Limits.h"
#include "PS_AGONY2D/CollisionDetection/Broad/BvhTree.h"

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
	// Pipeline contract (per physics step):
	//   1. snapshotPoses()  after bodies were woken/reordered, BEFORE integration.
	//   2. resolve()        after collider world positions + static/sleeping/dynamic trees are valid, BEFORE the broad phase pairs.
	//                       Returns true when any body moved: caller must rebuild dynamic AABBs and refit the dynamic tree.
	//
	// Limits: no rotational CCD, no dynamic-vs-dynamic. Collider origin must lie inside its shape (polygons whose origin
	// is outside are skipped).
	//
	// Useful note: Stateless/pipeline. Inside containers can reuse memory from shared buffers.
	class ContinuousCollisionDetector
	{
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

		// Orientation before integration.
		CacheLineAlignedVector<Vec2> prevCom;
		CacheLineAlignedVector<Real> prevColliderX;
		CacheLineAlignedVector<Real> prevColliderY;

		CacheLineAlignedVector<ObjectDenseIndex> hitBodies; // Per step scratch.
		CacheLineAlignedVector<Real> bodyHitTime; // Indexed by body. Invariant: all 1 between calls.
		CacheLineAlignedVector<Vec2> bodyHitShift; // Indexed by body. Valid while the body hit time is below 1.
	};
}
