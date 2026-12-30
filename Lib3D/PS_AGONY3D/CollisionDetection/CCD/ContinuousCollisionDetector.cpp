#include "ContinuousCollisionDetector.h"
#include "Common.h"

#include "Common/Profiling/Profiler.h"

#include "Ecstasy/Core/Portability.h"

#include <algorithm>
#include <ranges>

namespace PS_AGONY3D
{
	void ContinuousCollisionDetector::snapshotPoses(const BodySoA& bodies, const ColliderSoA& colliders, ScratchPool& scratchPool)
	{
		const size_t bodyCount = bodies.getCount();
		const size_t colliderCount = colliders.getCount();

		const IndexRange dynamicBodies = bodies.range(BodyGroup::Dynamic);
		const IndexRange dynamicColliders = colliders.range(BodyGroup::Dynamic);

		// Resize scratch data (doesn't shrink).
		// TODO: Reserve for dynamic bodies only. Dynamic bodies are stored together with no spaces.
		prevComSB = scratchPool.acquireSpan<Vec3>(bodyCount);
		prevColliderXSB = scratchPool.acquireSpan<Real>(colliderCount);
		prevColliderYSB = scratchPool.acquireSpan<Real>(colliderCount);
		prevColliderZSB = scratchPool.acquireSpan<Real>(colliderCount);

		// Copy data.
		std::copy_n(bodies.com.data() + dynamicBodies.begin, dynamicBodies.size(), prevComSB.data() + dynamicBodies.begin);
		std::copy_n(colliders.worldPosX.data() + dynamicColliders.begin, dynamicColliders.size(), prevColliderXSB.data() + dynamicColliders.begin);
		std::copy_n(colliders.worldPosY.data() + dynamicColliders.begin, dynamicColliders.size(), prevColliderYSB.data() + dynamicColliders.begin);
		std::copy_n(colliders.worldPosZ.data() + dynamicColliders.begin, dynamicColliders.size(), prevColliderZSB.data() + dynamicColliders.begin);
	}

	bool ContinuousCollisionDetector::resolve(
		ScratchPool& scratchPool,
		BodySoA& bodies,
		ColliderSoA& colliders,
		const SphereSoA& spheres,
		const BoxSoA& boxes,
		const PolyhedronSoA& polyhedra,
		const CapsuleSoA& capsules,
		const BvhTree* staticTree,
		const BvhTree* sleepingTree
	)
	{
		PROFILE_SCOPE_N("Continuous collision");

		const bool hasStatic = staticTree && !staticTree->empty();
		const bool hasSleeping = sleepingTree && !sleepingTree->empty();
		if (!hasStatic && !hasSleeping)
		{
			giveScratchBack(scratchPool);
			return false;
		}
		if (colliders.range(BodyGroup::Dynamic).empty())
		{
			giveScratchBack(scratchPool);
			return false;
		}

		const CcdDetail::StaticShapes shapes = {
			colliders.worldPosX.data(), colliders.worldPosY.data(), colliders.worldPosZ.data(),
			colliders.worldRotation.data(),
			colliders.maxExtent.data(),
			colliders.shapeType.data(), colliders.shapeIndex.data(),
			spheres.radius.data(),
			boxes.halfWidth.data(), boxes.halfHeight.data(), boxes.halfDepth.data(),
			polyhedra.geometry.data(),
			capsules.halfLength.data(), capsules.radius.data()
		};

		const CcdDetail::StaticSweepData sweepData = {
			shapes,
			hasStatic ? staticTree->view() : BvhTreeView{},
			hasSleeping ? sleepingTree->view() : BvhTreeView{},
			hasStatic, hasSleeping
		};

		hitBodies.clear();
		const IndexRange bodyRange = bodies.range(BodyGroup::Dynamic);

		{
			const size_t bodyCount = bodyRange.size();

			bodyHitShiftSB = scratchPool.acquireSpan<Vec3>(bodyCount);
			bodyHitTimeSB = scratchPool.acquireSpan<Real>(bodyCount);

			std::ranges::fill(bodyHitTimeSB.view(), Real(1));
		}

		// TODO: Try rewriting in stages to use SIMD.
		// TODO: In tree traversal, replace the swept - AABB node test with a ray - vs - AABB slab test(nodes inflated by coreRadius).
		//		 Diagonal fast movers get a much tighter sweep than the AABB.
		//		 Also prune nodes whose entry time is greater than bestTime, and push the nearer child last so it is visited first.
		//	     (Tried that, but didn't work out).

		#define PASS(shapeSoA) shapeSoA.range(BodyGroup::Dynamic), shapeSoA.colliderIndices.data(), bodies, colliders, sweepData
		if (settings.cheapMode)
		{
			{
				PROFILE_SCOPE_N("CCD: Spheres");
				processCheap(PASS(spheres));
			}
			{
				PROFILE_SCOPE_N("CCD: Boxes");
				processCheap(PASS(boxes));
			}
			{
				PROFILE_SCOPE_N("CCD: Polyhedra");
				processCheap(PASS(polyhedra));
			}
			{
				PROFILE_SCOPE_N("CCD: Capsules");
				processCheap(PASS(capsules));
			}
		}
		else
		{
			{
				PROFILE_SCOPE_N("CCD: Spheres");
				processExact<ColliderShapeType::Sphere>(PASS(spheres));
			}
			{
				PROFILE_SCOPE_N("CCD: Boxes");
				processExact<ColliderShapeType::Box>(PASS(boxes));
			}
			{
				PROFILE_SCOPE_N("CCD: Polyhedra");
				processExact<ColliderShapeType::Polyhedron>(PASS(polyhedra));
			}
			{
				PROFILE_SCOPE_N("CCD: Capsules");
				processExact<ColliderShapeType::Capsule>(PASS(capsules));
			}
		}
		#undef PASS

		if (hitBodies.empty())
		{
			giveScratchBack(scratchPool);
			return false;
		}

		// Move bodies back by the shift of the collider that hit first. Translation only: rotation stays valid.
		Real* ECSTASY_RESTRICT shiftedHitTimePtr = bodyHitTimeSB.data() - bodyRange.begin;
		Vec3* ECSTASY_RESTRICT comPtr = bodies.com.data();
		Real* ECSTASY_RESTRICT worldPosXPtr = colliders.worldPosX.data();
		Real* ECSTASY_RESTRICT worldPosYPtr = colliders.worldPosY.data();
		Real* ECSTASY_RESTRICT worldPosZPtr = colliders.worldPosZ.data();
		const Vec3* ECSTASY_RESTRICT shiftedHitShiftPtr = bodyHitShiftSB.data() - bodyRange.begin;
		{
			PROFILE_SCOPE_N("CCD: Shift hit bodies");
			for (const DenseIndex body : hitBodies)
			{
				shiftedHitTimePtr[body] = Real(1); // Restore invariant.

				const Vec3 shift = shiftedHitShiftPtr[body];

				comPtr[body] += shift;

				for (const DenseIndex collider : bodies.colliderIndices[body])
				{
					worldPosXPtr[collider] += shift.x;
					worldPosYPtr[collider] += shift.y;
					worldPosZPtr[collider] += shift.z;
				}
			}
		}
		giveScratchBack(scratchPool);
		return true;
	}

	size_t ContinuousCollisionDetector::getMemoryUsage() const
	{
		return getVectorMemoryUsage(hitBodies);
	}

	void ContinuousCollisionDetector::giveScratchBack(ScratchPool& scratchPool)
	{
		prevComSB.release();
		prevColliderXSB.release();
		prevColliderYSB.release();
		prevColliderZSB.release();
		bodyHitTimeSB.release();
		bodyHitShiftSB.release();
	}
}