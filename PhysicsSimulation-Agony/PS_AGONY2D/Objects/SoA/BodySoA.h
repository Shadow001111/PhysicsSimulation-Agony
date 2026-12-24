#pragma once
#include "Common/Objects/BodySoABase.h"
#include "Common/ScratchStorage/ScratchPool.h"
#include "PS_AGONY2D/Types/Types.h"
#include "Common/Types/Ptr.h"

#include <cstdint>
#include <vector>
#include <optional>

// Define all scalar SoA fields.
// 'com' is the world center of mass; bodies rotate around it. Body origin = com - R * localCenterOfMass.
#define PS_AGONY_BODY_SOA_SCALAR_FIELDS(F) \
    F(renderOldCom, Vec2) \
    F(renderOldRotation, Real) \
    F(renderRotationWrapCount, Real) \
    F(com, Vec2) \
    F(localCenterOfMass, Vec2) \
    F(velocity, Vec2) \
    F(rotation, Real) \
    F(angularVelocity, Real) \
    F(inertia, Real) \
    F(invInertia, Real) \
    F(rotationCos, Real) \
    F(rotationSin, Real)

// Define scratch scalar fields.
#define PS_AGONY_BODY_SOA_SCRATCH_SCALAR_FIELDS(F) \
    F(acceleration, Vec2)

namespace PS_AGONY2D
{
	using namespace PS_AGONY_COMMON;

	struct BodyData
	{
		Vec2 position; // Body origin in world space.
		Vec2 localCenterOfMass;
		Vec2 worldCenter; // Center of mass in world space.
		Vec2 velocity;
		Real rotation;
		Real angularVelocity;
		Real mass, invMass;
		Real inertia, invInertia;
		Real rotationCos, rotationSin;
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

		// Swaps two bodies in every field (handles included). Does not touch groups or external references.
		void swap(DenseIndex a, DenseIndex b);

		DenseIndex append(
			Vec2 centerOfMass, Vec2 vel, Real rot, Real anglVel,
			Real mass, Real invMass, Real inertia, Real invInertia,
			Vec2 localCenterOfMass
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