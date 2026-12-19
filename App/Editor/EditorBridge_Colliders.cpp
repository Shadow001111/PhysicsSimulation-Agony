#include "EditorBridge.h"

#include <algorithm>

namespace PS_AGONY_EDITOR::Bridge
{
	bool isColliderValid(Simulation& sim, Handle collider)
	{
		return sim.objects().isColliderValid(collider);
	}

	std::optional<ColliderInfo> getColliderInfo(Simulation& sim, Handle collider)
	{
		return sim.objects().getColliderDataH(collider);
	}

	void getBodyColliders(Simulation& sim, Handle body, std::vector<Handle>& out)
	{
		out.clear();
		ObjectAPI& objects = sim.objects();
		const ObjectDenseIndex bodyIndex = objects.getBodyIndex(body);
		if (bodyIndex == Handle::NULL_DENSE_INDEX) return;

		for (const ObjectDenseIndex colliderIndex : objects.getBodyColliders(bodyIndex))
		{
			out.push_back(objects.getColliderHandle(colliderIndex));
		}
		std::sort(out.begin(), out.end(), slotLess);
	}

	void getBodyColliderBounds(Simulation& sim, Handle body, std::vector<AABB>& out)
	{
		out.clear();
		ObjectAPI& objects = sim.objects();
		const ObjectDenseIndex bodyIndex = objects.getBodyIndex(body);
		if (bodyIndex == Handle::NULL_DENSE_INDEX) return;

		const ColliderSoAViewer colliders = objects.getColliders();
		for (const ObjectDenseIndex colliderIndex : objects.getBodyColliders(bodyIndex))
		{
			out.push_back(AABB{
				.minX = colliders.aabbMinX[colliderIndex],
				.minY = colliders.aabbMinY[colliderIndex],
				.maxX = colliders.aabbMaxX[colliderIndex],
				.maxY = colliders.aabbMaxY[colliderIndex]
				});
		}
	}

	void setColliderLocalOffset(Simulation& sim, Handle collider, Vec2 offset)
	{
		sim.objects().setColliderLocalOffset(collider, offset);
	}

	void setColliderLocalRotation(Simulation& sim, Handle collider, Real rotation)
	{
		sim.objects().setColliderLocalRotation(collider, rotation);
	}

	void setColliderMaterial(Simulation& sim, Handle collider, int materialIndex)
	{
		sim.objects().setColliderMaterial(collider, static_cast<MaterialIndex>(std::max(materialIndex, 0)));
	}

	void setCircleRadius(Simulation& sim, Handle collider, Real radius)
	{
		sim.objects().setCircleRadius(collider, radius);
	}

	void setBoxSize(Simulation& sim, Handle collider, Vec2 size)
	{
		sim.objects().setBoxSize(collider, size);
	}

	void setCapsuleShape(Simulation& sim, Handle collider, Real length, Real radius)
	{
		sim.objects().setCapsuleShape(collider, length, radius);
	}

	bool setColliderCallback(Simulation& sim, Handle collider, CollisionCallbackIndex callbackId, Real threshold)
	{
		const ObjectDenseIndex colliderIndex = sim.objects().getColliderIndex(collider);
		return sim.setColliderCollisionCallback(colliderIndex, callbackId, threshold);
	}

	bool addCircleCollider(Simulation& sim, Handle body, Real radius)
	{
		CreateParams::CircleCollider params{};
		params.base.bodyHandle = body;
		params.radius = radius;
		return static_cast<bool>(sim.objects().createCircleColliderH(params));
	}

	bool addBoxCollider(Simulation& sim, Handle body, Vec2 size)
	{
		CreateParams::BoxCollider params{};
		params.base.bodyHandle = body;
		params.size = size;
		return static_cast<bool>(sim.objects().createBoxColliderH(params));
	}

	bool addCapsuleCollider(Simulation& sim, Handle body, Real length, Real radius)
	{
		CreateParams::CapsuleCollider params{};
		params.base.bodyHandle = body;
		params.length = length;
		params.radius = radius;
		return static_cast<bool>(sim.objects().createCapsuleColliderH(params));
	}

	void destroyCollider(Simulation& sim, Handle collider)
	{
		sim.objects().destroyCollider(collider);
	}
}
