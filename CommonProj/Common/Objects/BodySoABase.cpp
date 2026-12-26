#include "BodySoABase.h"

#include <utility>

namespace PS_AGONY_COMMON
{
	void BodySoABase::appendBase(Real bodyMass, Real inverseMass)
	{
		mass.push_back(bodyMass);
		invMass.push_back(inverseMass);
		boundRadius.push_back(0);
		sleepingTimer.push_back(0.0f);
		islandId.push_back(-1);
		sleepIslandId.push_back(-1);

		attachments.emplace_back();
		colliderIndices.emplace_back();
		handles.push();
	}

	void BodySoABase::swapBase(DenseIndex indexA, DenseIndex indexB)
	{
		handles.swap(indexA, indexB);

		#define SWAP_FIELD(name, type) std::swap(name[indexA], name[indexB]);
		PS_AGONY_BODY_SOA_BASE_SCALAR_FIELDS(SWAP_FIELD)
		PS_AGONY_BODY_SOA_BASE_VECTOR_FIELDS(SWAP_FIELD)
		#undef SWAP_FIELD
	}

	void BodySoABase::popBackBase()
	{
		handles.popBack();

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_BODY_SOA_BASE_SCALAR_FIELDS(POP_FIELD)
		PS_AGONY_BODY_SOA_BASE_VECTOR_FIELDS(POP_FIELD)
		#undef POP_FIELD
	}

	void BodySoABase::addAttachment(DenseIndex bodyIndex, ConstraintTypeId type, DenseIndex objectIndex)
	{
		if (bodyIndex >= attachments.size()) [[unlikely]]
		{
			return;
		}
		attachments[bodyIndex].push_back({ type, objectIndex });
	}

	void BodySoABase::removeAttachment(DenseIndex bodyIndex, ConstraintTypeId type, DenseIndex objectIndex)
	{
		if (bodyIndex >= attachments.size()) [[unlikely]]
		{
			return;
		}
		auto& bodyList = attachments[bodyIndex];
		for (size_t listIndex = 0; listIndex < bodyList.size(); listIndex++)
		{
			if (bodyList[listIndex].type == type && bodyList[listIndex].objectIndex == objectIndex)
			{
				bodyList[listIndex] = bodyList.back();
				bodyList.pop_back();
				return;
			}
		}
	}

	void BodySoABase::replaceAttachment(DenseIndex bodyIndex, ConstraintTypeId type, DenseIndex oldObjectIndex, DenseIndex newObjectIndex)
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

	void BodySoABase::addCollider(DenseIndex bodyIndex, DenseIndex colliderIndex)
	{
		if (bodyIndex >= colliderIndices.size()) [[unlikely]] return;
		colliderIndices[bodyIndex].push_back(colliderIndex);
	}

	void BodySoABase::removeCollider(DenseIndex bodyIndex, DenseIndex colliderIndex)
	{
		if (bodyIndex >= colliderIndices.size()) [[unlikely]] return;
		auto& bodyList = colliderIndices[bodyIndex];
		for (size_t listIndex = 0; listIndex < bodyList.size(); listIndex++)
		{
			if (bodyList[listIndex] == colliderIndex)
			{
				bodyList[listIndex] = bodyList.back();
				bodyList.pop_back();
				return;
			}
		}
	}

	size_t BodySoABase::getBaseMemoryUsage() const noexcept
	{
		size_t total = handles.getMemoryUsage();

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_BODY_SOA_BASE_SCALAR_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		#define MEM_VECTOR_FIELD(name, innerType) \
		total += getVectorMemoryUsage(name); \
		for (const auto& innerVector : name) { total += getVectorMemoryUsage(innerVector); }

		PS_AGONY_BODY_SOA_BASE_VECTOR_FIELDS(MEM_VECTOR_FIELD)
		#undef MEM_VECTOR_FIELD

		return total;
	}

	BodySoABaseViewer::BodySoABaseViewer(const BodySoABase& data) noexcept :
		count(data.getCount())
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data();
		PS_AGONY_BODY_SOA_BASE_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		PS_AGONY_BODY_SOA_BASE_VECTOR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD
	}
}
