#include "BodySoA.h"

#include "Common/FastCosSin.h"

namespace PS_AGONY2D
{
	DenseIndex BodySoA::append(
		Vec2 centerOfMass, Vec2 vel, Real rot, Real anglVel,
		Real mass, Real invMass, Real inertia, Real invInertia,
		Vec2 localCenterOfMass
	)
	{
		const DenseIndex newIndex = getCount();

		const auto [cos, sin] = FastCosSin::scalar(rot);

		this->renderOldCom.push_back(centerOfMass);
		this->renderOldRotation.push_back(rot);
		this->renderRotationWrapCount.push_back(0);

		this->com.push_back(centerOfMass);
		this->localCenterOfMass.push_back(localCenterOfMass);
		this->velocity.push_back(vel);
		this->rotation.push_back(rot);
		this->angularVelocity.push_back(anglVel);
		this->inertia.push_back(inertia);
		this->invInertia.push_back(invInertia);
		this->rotationCos.push_back(cos);
		this->rotationSin.push_back(sin);

		appendBase(mass, invMass);

		// Grow scratch buffers by capacity, to follow vector's exponential growth.
		if (acceleration.data())
		{
			acceleration.push_back(Vec2());
		}
		return newIndex;
	}

	void BodySoA::acquireAccelerationScratchField(ScratchPool& scratchPool)
	{
		if (!acceleration.data()) [[likely]]
		{
			// At least 1, so data() is non-null while acquired.
			acceleration = scratchPool.acquireDynamic<Vec2>(std::max<size_t>(com.capacity(), 1));
			acceleration.resize(com.size(), Vec2());
		}
	}

	void BodySoA::giveBackAccelerationScratchField(ScratchPool& scratchPool)
	{
		acceleration.release();
	}

	void BodySoA::swap(DenseIndex a, DenseIndex b)
	{
		if (a == b || a >= getCount() || b >= getCount()) [[unlikely]]
		{
			return;
		}

		swapBase(a, b);

		#define SWAP_FIELD(name, type) std::swap((name)[a], (name)[b]);
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(SWAP_FIELD)
		#undef SWAP_FIELD

		#define SWAP_VECTOR_FIELD(name, type) if ((name).data()) { std::swap((name)[a], (name)[b]); }
		PS_AGONY_BODY_SOA_SCRATCH_SCALAR_FIELDS(SWAP_VECTOR_FIELD)
		#undef SWAP_VECTOR_FIELD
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

		if (acceleration.data())
		{
			acceleration.pop_back();
		}
	}

	std::optional<BodyData> BodySoA::getBodyData(DenseIndex index) const noexcept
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