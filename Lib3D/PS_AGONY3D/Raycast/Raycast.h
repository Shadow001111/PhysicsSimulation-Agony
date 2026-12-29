#pragma once

#include "PS_AGONY3D/CollisionDetection/Broad/BvhTree.h"
#include "PS_AGONY3D/Objects/AllObjectSoA.h"

#include <cstdint>
#include <limits>

namespace PS_AGONY3D
{
	struct Ray
	{
		Vec3 origin{ Real(0), Real(0), Real(0) };
		Vec3 direction{ Real(1), Real(0), Real(0) };
		Real maxDistance = std::numeric_limits<Real>::max();
	};

	struct RaycastHit
	{
		DenseIndex colliderIndex = -1;
		DenseIndex bodyIndex = -1;
		Vec3 point{ Real(0), Real(0), Real(0) };
		Vec3 normal{ Real(0), Real(0), Real(0) };
		Real distance = Real(0);
		bool hit = false;
	};

	struct RaycastFilter
	{
		DenseIndex ignoreBody = -1;
		uint32_t layerMask = ~uint32_t(0);
		bool hitTriggers = false;
	};

	class Raycaster
	{
	public:
		void setDataViewers(
			const ColliderSoAViewer& colliders,
			const SphereSoAViewer& spheres,
			const BoxSoAViewer& boxes,
			const PolyhedronSoAViewer& polyhedra,
			const CapsuleSoAViewer& capsules
		);

		RaycastHit raycast(
			const Ray& ray,
			const BvhTree& tree,
			const RaycastFilter& filter = {}
		) const;

		bool raycastAny(
			const Ray& ray,
			const BvhTree& tree,
			const RaycastFilter& filter = {}
		) const;
	private:
		struct LocalHit
		{
			Real distance = std::numeric_limits<Real>::max();
			Vec3 localNormal{ Real(0), Real(0), Real(0) };
		};

		template <bool StopOnFirstHit>
		RaycastHit executeRaycast(
			const Ray& ray,
			const BvhTree& tree,
			const RaycastFilter& filter
		) const;

		LocalHit intersectCollider(
			DenseIndex colliderIndex,
			Vec3 origin,
			Vec3 direction,
			Real best
		) const;

		LocalHit raySphere(DenseIndex shapeIndex, Vec3 localOrigin, Vec3 localDirection, Real best) const;
		LocalHit rayBox(DenseIndex shapeIndex, Vec3 localOrigin, Vec3 localDirection, Real best) const;
		LocalHit rayPolyhedron(DenseIndex shapeIndex, Vec3 localOrigin, Vec3 localDirection, Real best) const;
		LocalHit rayCapsule(DenseIndex shapeIndex, Vec3 localOrigin, Vec3 localDirection, Real best) const;

		ColliderSoAViewer colliders{};
		SphereSoAViewer spheres{};
		BoxSoAViewer boxes{};
		PolyhedronSoAViewer polyhedra{};
		CapsuleSoAViewer capsules{};
	};
}