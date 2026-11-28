#pragma once
#include "PS_AGONY2D/CollisionDetection/Raycast/Raycast.h"

namespace PS_AGONY2D
{
	class QueryAPI
	{
		Raycaster& raycaster;
	public:
		QueryAPI(Raycaster& raycaster) noexcept :
			raycaster(raycaster)
		{
		}

		QueryAPI(const QueryAPI&) = delete;
		QueryAPI& operator=(const QueryAPI&) = delete;

		RaycastHit raycast(
			const Ray& ray,
			const BroadPhaseInternal::BvhTree& tree,
			const RaycastFilter& filter = {}
		) const
		{
			return raycaster.raycast(ray, tree, filter);
		}

		bool raycastAny(
			const Ray& ray,
			const BroadPhaseInternal::BvhTree& tree,
			const RaycastFilter& filter = {}
		) const
		{
			return raycaster.raycastAny(ray, tree, filter);
		}
	};
}