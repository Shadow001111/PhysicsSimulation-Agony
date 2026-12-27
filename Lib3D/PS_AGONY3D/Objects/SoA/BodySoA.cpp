#include "BodySoA.h"

#include <algorithm>

namespace PS_AGONY3D
{
	DenseIndex BodySoA::append(
		Vec3 centerOfMass, Vec3 initialVelocity, Quat initialRotation, Vec3 initialAngularVelocity,
		Real bodyMass, Real inverseMass, const SymmetricMat3& inverseInertia,
		Vec3 localCenter
	)
	{
		const DenseIndex newIndex = getCount();

		renderOldCom.push_back(centerOfMass);
		renderOldRotation.push_back(initialRotation);

		com.push_back(centerOfMass);
		localCenterOfMass.push_back(localCenter);
		velocity.push_back(initialVelocity);
		rotation.push_back(initialRotation);
		angularVelocity.push_back(initialAngularVelocity);
		invInertia.push_back(inverseInertia);

		appendBase(bodyMass, inverseMass);

		if (acceleration.data())
		{
			acceleration.push_back(Vec3(0));
		}
		if (invInertiaWorld.data())
		{
			const Mat3 rotationMatrix = glm::mat3_cast(initialRotation);
			invInertiaWorld.push_back(rotateTensor(rotationMatrix, inverseInertia));
		}
		return newIndex;
	}

	void BodySoA::acquireAccelerationScratchField(ScratchPool& scratchPool)
	{
		if (!acceleration.data()) [[likely]]
		{
			// At least 1, so data() is non-null while acquired.
			acceleration = scratchPool.acquireDynamic<Vec3>(std::max<size_t>(com.capacity(), 1));
			acceleration.resize(com.size(), Vec3(0));
		}
	}

	void BodySoA::giveBackAccelerationScratchField(ScratchPool& scratchPool)
	{
		acceleration.release();
	}

	void BodySoA::acquireInertiaScratchField(ScratchPool& scratchPool)
	{
		if (!invInertiaWorld.data()) [[likely]]
		{
			invInertiaWorld = scratchPool.acquireDynamic<SymmetricMat3>(std::max<size_t>(com.capacity(), 1));
			invInertiaWorld.resize(com.size(), SymmetricMat3{});
		}
	}

	void BodySoA::giveBackInertiaScratchField(ScratchPool& scratchPool)
	{
		invInertiaWorld.release();
	}

	// TODO: Move somewhere else.
	void BodySoA::updateWorldInertia(IndexRange range) noexcept
	{
		for (DenseIndex bodyIndex = range.begin; bodyIndex < range.end; bodyIndex++)
		{
			const Mat3 rotationMatrix = glm::mat3_cast(rotation[bodyIndex]);
			invInertiaWorld[bodyIndex] = rotateTensor(rotationMatrix, invInertia[bodyIndex]);
		}
	}

	void BodySoA::swap(DenseIndex indexA, DenseIndex indexB)
	{
		if (indexA == indexB || indexA >= getCount() || indexB >= getCount()) [[unlikely]]
		{
			return;
		}

		swapBase(indexA, indexB);

		#define SWAP_FIELD(name, type) std::swap((name)[indexA], (name)[indexB]);
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(SWAP_FIELD)
		#undef SWAP_FIELD

		#define SWAP_SCRATCH_FIELD(name, type) \
			if ((name).data()) \
			{ \
				std::swap((name)[indexA], (name)[indexB]); \
			}
		PS_AGONY_BODY_SOA_SCRATCH_SCALAR_FIELDS(SWAP_SCRATCH_FIELD)
		#undef SWAP_SCRATCH_FIELD
	}

	void BodySoA::popBack()
	{
		if (getCount() == 0) [[unlikely]]
		{
			return;
		}
		popBackBase();

		#define POP_FIELD(name, type) name.pop_back();
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(POP_FIELD)
		#undef POP_FIELD

		#define POP_SCRATCH_FIELD(name, type) \
			if (name.data()) \
			{ \
				name.pop_back(); \
			}
		PS_AGONY_BODY_SOA_SCRATCH_SCALAR_FIELDS(POP_SCRATCH_FIELD)
		#undef POP_SCRATCH_FIELD
	}

	std::optional<BodyData> BodySoA::getBodyData(DenseIndex index) const noexcept
	{
		if (index >= getCount()) [[unlikely]]
		{
			return std::nullopt;
		}
		const Quat worldRotation = rotation[index];
		const Vec3 localCenter = localCenterOfMass[index];
		const Vec3 worldCenter = com[index];

		return BodyData
		{
			worldCenter - worldRotation * localCenter,
			localCenter,
			worldCenter,
			velocity[index],
			worldRotation, angularVelocity[index],
			mass[index], invMass[index],
			inverseOrZero(invInertia[index]), invInertia[index],
			handles.handleAtUnchecked(index)
		};
	}

	size_t BodySoA::getMemoryUsage() const noexcept
	{
		size_t total = getBaseMemoryUsage();

		#define MEM_FIELD(name, type) total += getVectorMemoryUsage(name);
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(MEM_FIELD)
		#undef MEM_FIELD

		return total;
	}

	BodySoAViewer::BodySoAViewer(const BodySoA& data) noexcept :
		BodySoABaseViewer(data)
	{
		#define INIT_VIEWER_FIELD(name, type) name = data.name.data();
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(INIT_VIEWER_FIELD)
		#undef INIT_VIEWER_FIELD
	}
}
