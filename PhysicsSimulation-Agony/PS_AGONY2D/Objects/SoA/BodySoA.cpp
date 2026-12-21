#include "BodySoA.h"

#include "PS_AGONY2D/FastCosSin.h"

namespace PS_AGONY2D
{
	ObjectDenseIndex BodySoA::append(
		Vec2 centerOfMass, Vec2 vel, Real rot, Real anglVel,
		Real mass, Real invMass, Real inertia, Real invInertia,
		Vec2 localCenterOfMass
	)
	{
		const ObjectDenseIndex newIndex = getCount();

		const auto [cos, sin] = FastCosSin::scalar(rot);

		this->renderOldCom.push_back(centerOfMass);
		this->renderOldRotation.push_back(rot);
		this->renderRotationWrapCount.push_back(0);

		this->com.push_back(centerOfMass);
		this->localCenterOfMass.push_back(localCenterOfMass);
		this->velocity.push_back(vel);
		this->rotation.push_back(rot);
		this->angularVelocity.push_back(anglVel);
		this->mass.push_back(mass);
		this->invMass.push_back(invMass);
		this->inertia.push_back(inertia);
		this->invInertia.push_back(invInertia);
		this->rotationCos.push_back(cos);
		this->rotationSin.push_back(sin);
		this->boundRadius.push_back(0);
		this->sleepingTimer.push_back(0.0f);
		this->islandId.push_back(-1);
		this->sleepIslandId.push_back(-1);

		this->attachments.emplace_back();
		this->colliderIndices.emplace_back();
		this->handles.push();

		// Grow scratch buffers by capacity, to follow vector's exponential growth.
		if (acceleration.bufferPointer())
		{
			acceleration.grow(com.capacity());
			acceleration.data()[newIndex] = Vec2();
		}
		return newIndex;
	}

	void BodySoA::swapWithBack(ObjectDenseIndex index)
	{
		if (index >= getCount()) [[unlikely]]
		{
			return;
		}
		handles.swapWithBack(index);

		#define SWAP_FIELD(name, type) std::swap((name)[index], (name).back());
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(SWAP_FIELD)
		#undef SWAP_FIELD

		#define SWAP_VECTOR_FIELD(name, innerType) std::swap((name)[index], (name).back());
		PS_AGONY_BODY_SOA_VECTOR_FIELDS(SWAP_VECTOR_FIELD)
		#undef SWAP_VECTOR_FIELD

		const size_t backIndex = getCount() - 1;

		#define SWAP_VECTOR_FIELD(name, type) if ((name).bufferPointer()) std::swap((name).data()[index], (name).data()[(backIndex)]);
		PS_AGONY_BODY_SOA_SCRATCH_SCALAR_FIELDS(SWAP_VECTOR_FIELD)
		#undef SWAP_VECTOR_FIELD
	}

	void BodySoA::acquireAccelerationScratchField(ScratchPool& scratchPool)
	{
		if (!acceleration.bufferPointer()) [[likely]]
		{
			acceleration = scratchPool.acquire<Vec2>();
			acceleration.grow(com.capacity());
		}
	}

	void BodySoA::giveBackAccelerationScratchField(ScratchPool& scratchPool)
	{
		if (acceleration.bufferPointer()) [[likely]]
		{
			scratchPool.giveBack(acceleration);
		}
	}

	void BodySoA::swap(ObjectDenseIndex a, ObjectDenseIndex b)
	{
		if (a == b || a >= getCount() || b >= getCount()) [[unlikely]]
		{
			return;
		}

		handles.swap(a, b);

		#define SWAP_FIELD(name, type) std::swap((name)[a], (name)[b]);
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(SWAP_FIELD)
		#undef SWAP_FIELD

		#define SWAP_VECTOR_FIELD(name, innerType) std::swap((name)[a], (name)[b]);
		PS_AGONY_BODY_SOA_VECTOR_FIELDS(SWAP_VECTOR_FIELD)
		#undef SWAP_VECTOR_FIELD

		#define SWAP_VECTOR_FIELD(name, type) if ((name).bufferPointer()) std::swap((name).data()[a], (name).data()[b]);
		PS_AGONY_BODY_SOA_SCRATCH_SCALAR_FIELDS(SWAP_VECTOR_FIELD)
		#undef SWAP_VECTOR_FIELD
	}

	void BodySoA::popBack()
	{
		if (getCount() == 0) [[unlikely]]
		{
			return;
		}
		handles.popBack();

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(POP_FIELD)
		#undef POP_FIELD

		#define POP_VECTOR_FIELD(name, innerType) name.pop_back();
		PS_AGONY_BODY_SOA_VECTOR_FIELDS(POP_VECTOR_FIELD)
		#undef POP_VECTOR_FIELD

		// Scratch doesn't pop.
	}

	void BodySoA::addAttachment(ObjectDenseIndex bodyIndex, ConstraintType type, ObjectDenseIndex objectIndex)
	{
		if (bodyIndex >= attachments.size()) [[unlikely]]
		{
			return;
		}
		attachments[bodyIndex].push_back({ type, objectIndex });
	}

	void BodySoA::removeAttachment(ObjectDenseIndex bodyIndex, ConstraintType type, ObjectDenseIndex objectIndex)
	{
		if (bodyIndex >= attachments.size()) [[unlikely]]
		{
			return;
		}
		auto& list = attachments[bodyIndex];
		for (size_t i = 0; i < list.size(); i++)
		{
			if (list[i].type == type && list[i].objectIndex == objectIndex)
			{
				list[i] = list.back();
				list.pop_back();
				return;
			}
		}
	}

	void BodySoA::replaceAttachment(ObjectDenseIndex bodyIndex, ConstraintType type, ObjectDenseIndex oldObjectIndex, ObjectDenseIndex newObjectIndex)
	{
		if (bodyIndex >= attachments.size()) [[unlikely]]
		{
			return;
		}
		for (auto& attachment : attachments[bodyIndex])
		{
			if (attachment.type == type && attachment.objectIndex == oldObjectIndex)
			{
				attachment.objectIndex = newObjectIndex;
				return;
			}
		}
	}

	void BodySoA::addCollider(ObjectDenseIndex bodyIndex, ObjectDenseIndex colliderIndex)
	{
		if (bodyIndex >= colliderIndices.size()) [[unlikely]] return;
		colliderIndices[bodyIndex].push_back(colliderIndex);
	}

	void BodySoA::removeCollider(ObjectDenseIndex bodyIndex, ObjectDenseIndex colliderIndex)
	{
		if (bodyIndex >= colliderIndices.size()) [[unlikely]] return;
		auto& list = colliderIndices[bodyIndex];
		for (size_t i = 0; i < list.size(); i++)
		{
			if (list[i] == colliderIndex)
			{
				list[i] = list.back();
				list.pop_back();
				return;
			}
		}
	}

	std::optional<BodyData> BodySoA::getBodyData(ObjectDenseIndex index) const noexcept
	{
		if (index >= getCount()) [[unlikely]] return std::nullopt;
		const Real cosR = rotationCos[index];
		const Real sinR = rotationSin[index];

		const Vec2 localCom = localCenterOfMass[index];
		const Vec2 worldCom = com[index];

		const Real posX = worldCom.x - (cosR * localCom.x - sinR * localCom.y);
		const Real posY = worldCom.y - (sinR * localCom.x + cosR * localCom.y);

		return BodyData
		{
			{ posX, posY },
			localCom,
			worldCom,
			velocity[index],
			rotation[index], angularVelocity[index],
			mass[index], invMass[index],
			inertia[index], invInertia[index],
			rotationCos[index], rotationSin[index],
			handles.handleAtUnchecked(index)
		};
	}

	size_t BodySoA::getMemoryUsage() const noexcept
	{
		size_t total = handles.getMemoryUsage();

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		#define MEM_VECTOR_FIELD(name, innerType) \
		total += getVectorMemoryUsage(name); \
		for (const auto& innerVec : name) { total += getVectorMemoryUsage(innerVec); }
		
		PS_AGONY_BODY_SOA_VECTOR_FIELDS(MEM_VECTOR_FIELD)
		#undef MEM_VECTOR_FIELD

		return total;
	}

	BodySoAViewer::BodySoAViewer(const BodySoA& data) noexcept :
		count(data.getCount())
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data();
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		PS_AGONY_BODY_SOA_VECTOR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD
	}
}