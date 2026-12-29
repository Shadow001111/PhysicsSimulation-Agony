#include "EditorBridge.h"

#include <algorithm>

namespace PS_AGONY_EDITOR::Bridge
{
	bool isColliderValid(Simulation& simulation, Handle collider)
	{
		return simulation.objects().isColliderValid(collider);
	}

	std::optional<ColliderInfo> getColliderInfo(Simulation& simulation, Handle collider)
	{
		return simulation.objects().getColliderDataH(collider);
	}

	void getBodyColliders(Simulation& simulation, Handle body, std::vector<Handle>& out)
	{
		out.clear();
		ObjectAPI& objects = simulation.objects();
		const DenseIndex bodyIndex = objects.getBodyIndex(body);
		if (bodyIndex == Handle::NULL_DENSE_INDEX)
		{
			return;
		}
		for (const DenseIndex colliderIndex : objects.getBodyColliders(bodyIndex))
		{
			out.push_back(objects.getColliderHandle(colliderIndex));
		}
		std::sort(out.begin(), out.end(), slotLess);
	}

	void getBodyColliderBounds(Simulation& simulation, Handle body, std::vector<ColliderBounds>& out)
	{
		out.clear();
		ObjectAPI& objects = simulation.objects();
		const DenseIndex bodyIndex = objects.getBodyIndex(body);
		if (bodyIndex == Handle::NULL_DENSE_INDEX)
		{
			return;
		}
		for (const DenseIndex colliderIndex : objects.getBodyColliders(bodyIndex))
		{
			const auto info = objects.getColliderDataH(objects.getColliderHandle(colliderIndex));
			if (info)
			{
				out.push_back({ info->shapeType, info->worldPosition, info->worldRotation, info->radius, info->halfExtents, info->polyhedron, info->halfLength });
			}
		}
	}

	void setColliderLocalOffset(Simulation& simulation, Handle collider, Vec3 offset)
	{
		simulation.objects().setColliderLocalOffset(collider, offset);
	}

	void setColliderLocalRotation(Simulation& simulation, Handle collider, Quat rotation)
	{
		simulation.objects().setColliderLocalRotation(collider, rotation);
	}

	void setColliderMaterial(Simulation& simulation, Handle collider, int materialIndex)
	{
		simulation.objects().setColliderMaterial(collider, static_cast<MaterialIndex>(std::max(materialIndex, 0)));
	}

	void setSphereRadius(Simulation& simulation, Handle collider, Real radius)
	{
		simulation.objects().setSphereRadius(collider, radius);
	}

	void setBoxSize(Simulation& simulation, Handle collider, Vec3 size)
	{
		simulation.objects().setBoxSize(collider, size);
	}

	void setCapsuleShape(Simulation& simulation, Handle collider, Real length, Real radius)
	{
		simulation.objects().setCapsuleShape(collider, length, radius);
	}

	bool setColliderCallback(Simulation& simulation, Handle collider, CollisionCallbackIndex callbackId, Real threshold)
	{
		const DenseIndex colliderIndex = simulation.objects().getColliderIndex(collider);
		return simulation.setColliderCollisionCallback(colliderIndex, callbackId, threshold);
	}

	bool addSphereCollider(Simulation& simulation, Handle body, Real radius)
	{
		CreateParams::SphereCollider params{};
		params.base.bodyHandle = body;
		params.radius = radius;
		return static_cast<bool>(simulation.objects().createSphereColliderH(params));
	}

	bool addBoxCollider(Simulation& simulation, Handle body, Vec3 size)
	{
		CreateParams::BoxCollider params{};
		params.base.bodyHandle = body;
		params.size = size;
		return static_cast<bool>(simulation.objects().createBoxColliderH(params));
	}

	bool addCapsuleCollider(Simulation& simulation, Handle body, Real length, Real radius)
	{
		CreateParams::CapsuleCollider params{};
		params.base.bodyHandle = body;
		params.length = length;
		params.radius = radius;
		return static_cast<bool>(simulation.objects().createCapsuleColliderH(params));
	}

	void destroyCollider(Simulation& simulation, Handle collider)
	{
		simulation.objects().destroyCollider(collider);
	}
}
