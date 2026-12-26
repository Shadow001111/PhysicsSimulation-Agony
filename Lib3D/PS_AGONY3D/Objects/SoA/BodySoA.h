#pragma once
#include "PS_AGONY3D/Types/SymmetricMat3.h"
#include "PS_AGONY3D/Types/Types.h"

#include "Common/Objects/BodySoABase.h"
#include "Common/ScratchStorage/ScratchPool.h"
#include "Common/Types/Ptr.h"

#include <optional>

// Define all scalar SoA fields.
// 'com' is the world center of mass; bodies rotate around it. Body origin = com - R * localCenterOfMass.
#define PS_AGONY_BODY_SOA_SCALAR_FIELDS(F) \
	F(renderOldCom, Vec3) \
	F(renderOldRotation, Quat) \
	F(com, Vec3) \
	F(localCenterOfMass, Vec3) \
	F(velocity, Vec3) \
	F(rotation, Quat) \
	F(angularVelocity, Vec3) \
	F(invInertia, SymmetricMat3)

// Define scratch scalar fields.
#define PS_AGONY_BODY_SOA_SCRATCH_SCALAR_FIELDS(F) \
	F(acceleration, Vec3) \
	F(invInertiaWorld, SymmetricMat3)

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	struct BodyData
	{
		Vec3 position; // Body origin in world space.
		Vec3 localCenterOfMass;
		Vec3 worldCenter; // Center of mass in world space.
		Vec3 velocity;
		Quat rotation;
		Vec3 angularVelocity;
		Real mass, invMass;
		SymmetricMat3 inertia, invInertia; // Body space, about the center of mass.
		Handle handle;
	};

	class BodySoA : public BodySoABase
	{
		#define DECLARE_VECTOR_FIELD(name, type) DynamicScratch<type> name;
		PS_AGONY_BODY_SOA_SCRATCH_SCALAR_FIELDS(DECLARE_VECTOR_FIELD)
		#undef DECLARE_VECTOR_FIELD
	public:
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(DECLARE_FIELD)
		#undef DECLARE_FIELD

		void acquireAccelerationScratchField(ScratchPool& scratchPool);
		void giveBackAccelerationScratchField(ScratchPool& scratchPool);

		auto getAccelerationPtr() noexcept { return NullablePtr(acceleration.data()); }
		auto getAccelerationPtr() const noexcept { return NullablePtr(acceleration.data()); }

		void acquireInertiaScratchField(ScratchPool& scratchPool);
		void giveBackInertiaScratchField(ScratchPool& scratchPool);

		// World inverse inertia of bodies in 'range'. Needs the acquired scratch field.
		void updateWorldInertia(IndexRange range) noexcept;

		auto getInvInertiaWorldPtr() noexcept { return NullablePtr(invInertiaWorld.data()); }
		auto getInvInertiaWorldPtr() const noexcept { return NullablePtr(invInertiaWorld.data()); }

		// Swaps two bodies in every field (handles included). Does not touch groups or external references.
		void swap(DenseIndex indexA, DenseIndex indexB);

		DenseIndex append(
			Vec3 centerOfMass, Vec3 initialVelocity, Quat initialRotation, Vec3 initialAngularVelocity,
			Real bodyMass, Real inverseMass, const SymmetricMat3& inverseInertia,
			Vec3 localCenter
		);

		void popBack();

		std::optional<BodyData> getBodyData(DenseIndex index) const noexcept;

		size_t getMemoryUsage() const noexcept;
	};

	class BodySoAViewer : public BodySoABaseViewer
	{
	public:
		#define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
		#undef DECLARE_VIEWER_FIELD

		BodySoAViewer() = default;
		explicit BodySoAViewer(const BodySoA& data) noexcept;
	};
}
