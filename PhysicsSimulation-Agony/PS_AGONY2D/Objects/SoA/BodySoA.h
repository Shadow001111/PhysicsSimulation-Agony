#pragma once
#include "PS_AGONY2D/ContainerUtilities.h"
#include "PS_AGONY2D/HandleTable.h"
#include "PS_AGONY2D/Objects/BodyGroup.h"
#include "PS_AGONY2D/ScratchStorage/ScratchPool.h"
#include "PS_AGONY2D/Types/Types.h"
#include "PS_AGONY2D/Types/Ptr.h"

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
    F(mass, Real) \
    F(invMass, Real) \
    F(inertia, Real) \
    F(invInertia, Real) \
    F(rotationCos, Real) \
    F(rotationSin, Real) \
    F(boundRadius, Real) \
    F(sleepingTimer, float) \
    F(islandId, uint32_t) \
    F(sleepIslandId, uint32_t)

// Define complex vector-of-vector fields.
#define PS_AGONY_BODY_SOA_VECTOR_FIELDS(F) \
    F(attachments, BodyAttachment) \
    F(colliderIndices, ObjectDenseIndex)

// Define scratch scalar fields.
#define PS_AGONY_BODY_SOA_SCRATCH_SCALAR_FIELDS(F) \
    F(acceleration, Vec2)

namespace PS_AGONY2D
{
	inline constexpr uint32_t FIRST_SLEEP_ISLAND_ID = 2;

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

	class BodySoA
	{
		#define DECLARE_VECTOR_FIELD(name, type) DynamicScratch<type> name;
		PS_AGONY_BODY_SOA_SCRATCH_SCALAR_FIELDS(DECLARE_VECTOR_FIELD)
		#undef DECLARE_VECTOR_FIELD
	public:
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(DECLARE_FIELD)
		#undef DECLARE_FIELD

		#define DECLARE_VECTOR_FIELD(name, innerType) CacheLineAlignedVector<std::vector<innerType>> name;
		PS_AGONY_BODY_SOA_VECTOR_FIELDS(DECLARE_VECTOR_FIELD)
		#undef DECLARE_VECTOR_FIELD

		HandleTable handles;

		// Changed by ObjectStorage only.
		GroupRanges<BodyGroup> groups;
	public:
		void acquireAccelerationScratchField(ScratchPool& scratchPool);
		void giveBackAccelerationScratchField(ScratchPool& scratchPool);

		auto getAccelerationPtr() noexcept { return NullablePtr(acceleration.data()); }
		auto getAccelerationPtr() const noexcept { return NullablePtr(acceleration.data()); }

		IndexRange range(BodyGroup group) const noexcept { return groups.range(group, getCount()); }
		IndexRange liveRange() const noexcept { return groups.liveRange(); }
		BodyGroup groupOf(ObjectDenseIndex index) const noexcept { return groups.groupOf(index); }

		bool inGroup(ObjectDenseIndex index, BodyGroup group) const noexcept
		{
			const IndexRange groupRange = range(group);
			return index - groupRange.begin < groupRange.size();
		}

		// Swaps two bodies in every field (handles included). Does not touch groups or external references.
		void swap(ObjectDenseIndex a, ObjectDenseIndex b);

		ObjectDenseIndex append(
			Vec2 centerOfMass, Vec2 vel, Real rot, Real anglVel,
			Real mass, Real invMass, Real inertia, Real invInertia,
			Vec2 localCenterOfMass
		);

		void popBack();

		void addAttachment(ObjectDenseIndex bodyIndex, ConstraintType type, ObjectDenseIndex objectIndex);
		void removeAttachment(ObjectDenseIndex bodyIndex, ConstraintType type, ObjectDenseIndex objectIndex);
		// In place (position in the list is kept). No-op if not found.
		void replaceAttachment(ObjectDenseIndex bodyIndex, ConstraintType type, ObjectDenseIndex oldObjectIndex, ObjectDenseIndex newObjectIndex);

		void addCollider(ObjectDenseIndex bodyIndex, ObjectDenseIndex colliderIndex);
		void removeCollider(ObjectDenseIndex bodyIndex, ObjectDenseIndex colliderIndex);

		bool isValid(Handle h) const noexcept { return handles.isValid(h); }
		ObjectDenseIndex indexOf(Handle h) const noexcept { return handles.indexOf(h); }
		ObjectDenseIndex indexOfUnchecked(Handle h) const noexcept { return handles.indexOfUnchecked(h); }
		Handle handleAtUnchecked(ObjectDenseIndex index) const noexcept { return handles.handleAtUnchecked(index); }

		std::optional<BodyData> getBodyData(ObjectDenseIndex index) const noexcept;

		size_t getCount() const noexcept { return com.size(); }
		size_t getMemoryUsage() const noexcept;
	};

	class BodySoAViewer
	{
		size_t count = 0;
	public:
		#define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
		PS_AGONY_BODY_SOA_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
		#undef DECLARE_VIEWER_FIELD

		#define DECLARE_VIEWER_VECTOR_FIELD(name, innerType) const std::vector<innerType>* name = nullptr;
		PS_AGONY_BODY_SOA_VECTOR_FIELDS(DECLARE_VIEWER_VECTOR_FIELD)
		#undef DECLARE_VIEWER_VECTOR_FIELD

		BodySoAViewer() = default;
		explicit BodySoAViewer(const BodySoA& data) noexcept;

		size_t getCount() const noexcept { return count; }
	};
}