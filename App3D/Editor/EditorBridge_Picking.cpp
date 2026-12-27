#include "EditorBridge.h"

namespace PS_AGONY_EDITOR::Bridge
{
	std::optional<PickResult> pickCollider(Simulation& simulation, const Ray& ray)
	{
		const auto& detector = simulation.getBroadPhaseCollisionDetector();

		Ray closestRay = ray;
		RaycastHit closest;

		for (size_t treeIndex = 0; treeIndex < static_cast<size_t>(BvhTreeType::COUNT); treeIndex++)
		{
			const RaycastHit hit = simulation.queries().raycast(closestRay, *detector.getTree(static_cast<BvhTreeType>(treeIndex)));
			if (hit.hit)
			{
				closest = hit;
				closestRay.maxDistance = hit.distance;
			}
		}

		if (!closest.hit)
		{
			return std::nullopt;
		}

		ObjectAPI& objects = simulation.objects();
		return PickResult{
			objects.getBodyHandle(closest.bodyIndex),
			objects.getColliderHandle(closest.colliderIndex),
			closest.point,
			closest.normal
		};
	}

	void queryBodiesInFrustum(Simulation& simulation, const std::array<Plane, 6>& planes, QueryScratch& scratch, std::vector<Handle>& out)
	{
		scratch.found.clear();
		simulation.getBroadPhaseCollisionDetector().queryCollidersInShape(
			PS_AGONY3D::BroadPhaseInternal::FrustumQuery(planes),
			BvhTreeTypeFlag::All,
			scratch.found);

		ObjectAPI& objects = simulation.objects();
		const ColliderSoAViewer colliders = objects.getColliders();

		out.clear();
		for (const DenseIndex colliderIndex : scratch.found)
		{
			out.push_back(objects.getBodyHandle(colliders.bodyIndex[colliderIndex]));
		}
	}
}
