#pragma once
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/CollisionDetection/Broad/BvhTree.h"
#include "PS_AGONY2D/Objects/AllObjectSoA.h"

#include <cstdint>
#include <limits>

namespace PS_AGONY2D
{
	struct Ray
	{
		Vec2 origin{ Real(0), Real(0) };
		Vec2 direction{ Real(1), Real(0) };
		Real maxDistance = std::numeric_limits<Real>::max();
	};

	struct RaycastHit
	{
		ObjectDenseIndex colliderIndex = -1;
		ObjectDenseIndex bodyIndex = -1;
		Vec2 point{ Real(0), Real(0) };
		Vec2 normal{ Real(0), Real(0) };
		Real distance = Real(0);
		bool hit = false;
	};

	struct RaycastFilter
	{
		ObjectDenseIndex ignoreBody = -1;
		uint32_t layerMask = ~uint32_t(0);
		bool hitTriggers = false;
	};

	class Raycaster
	{
	public:
		void setDataViewers(
			const ColliderSoAViewer& colliders,
			const CircleSoAViewer& circles,
			const BoxSoAViewer& boxes,
			const PolygonSoAViewer& polygons,
			const CapsuleSoAViewer& capsules
		);

		RaycastHit raycast(
			const Ray& ray,
			const BroadPhaseInternal::BvhTree& tree,
			const RaycastFilter& filter = {}
		) const;

		bool raycastAny(
			const Ray& ray,
			const BroadPhaseInternal::BvhTree& tree,
			const RaycastFilter& filter = {}
		) const;
	private:
		struct LocalHit
		{
			Real distance = std::numeric_limits<Real>::max();
			Vec2 localNormal{ Real(0), Real(0) };
		};

		template <bool StopOnFirstHit>
		RaycastHit executeRaycast(
			const Ray& ray,
			const BroadPhaseInternal::BvhTree& tree,
			const RaycastFilter& filter
		) const;

		LocalHit intersectCollider(
			ObjectDenseIndex colliderIndex,
			Vec2 origin,
			Vec2 dir,
			Real best
		) const;

		LocalHit rayCircle(ObjectDenseIndex shapeIndex, Vec2 q0, Vec2 dl, Real best) const;
		LocalHit rayBox(ObjectDenseIndex shapeIndex, Vec2 q0, Vec2 dl, Real best) const;
		LocalHit rayPolygon(ObjectDenseIndex shapeIndex, Vec2 q0, Vec2 dl, Real best) const;
		LocalHit rayCapsule(ObjectDenseIndex shapeIndex, Vec2 q0, Vec2 dl, Real best) const;

		ColliderSoAViewer colliders{};
		CircleSoAViewer circles{};
		BoxSoAViewer boxes{};
		PolygonSoAViewer polygons{};
		CapsuleSoAViewer capsules{};
	};
}