#pragma once
#include "Common/Objects/ColliderSoABase.h"

#include "PS_AGONY3D/Types/CollisionEvent.h"
#include "PS_AGONY3D/Objects/ColliderShapeType.h"

// Define all scalar SoA fields.
// comOffset = localOffset - owner's localCenterOfMass. Kept in sync by SceneEditor.
#define PS_AGONY_COLLIDER_SOA_SCALAR_FIELDS(F) \
	F(localOffset, Vec3) \
	F(comOffset, Vec3) \
	F(localRotation, Quat) \
	F(worldPosX, Real) \
	F(worldPosY, Real) \
	F(worldPosZ, Real) \
	F(worldRotation, Quat) \
	F(aabbMinX, Real) \
	F(aabbMinY, Real) \
	F(aabbMinZ, Real) \
	F(aabbMaxX, Real) \
	F(aabbMaxY, Real) \
	F(aabbMaxZ, Real)

namespace PS_AGONY3D
{
	struct ColliderSoA : ColliderSoABase
	{
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_COLLIDER_SOA_SCALAR_FIELDS(DECLARE_FIELD)
		#undef DECLARE_FIELD

		DenseIndex append(
			DenseIndex ownerBodyIndex,
			Vec3 offset,
			Quat rotation,
			MaterialIndex material,
			ColliderShapeType ownedShapeType,
			DenseIndex ownedShapeIndex
		);

		// Swaps two colliders in every field (handles included). Does not touch groups or external references.
		void swap(DenseIndex indexA, DenseIndex indexB);

		void popBack();

		size_t getMemoryUsage() const noexcept;
	};

	class ColliderSoAViewer : public ColliderSoABaseViewer
	{
	public:
		#define DECLARE_VIEWER_FIELD(name, type) const type* name = nullptr;
		PS_AGONY_COLLIDER_SOA_SCALAR_FIELDS(DECLARE_VIEWER_FIELD)
		#undef DECLARE_VIEWER_FIELD

		ColliderSoAViewer() = default;
		explicit ColliderSoAViewer(const ColliderSoA& data) noexcept;
	};

	class AABBSoAViewer
	{
		size_t count = 0;
	public:
		const Real* minX = nullptr;
		const Real* minY = nullptr;
		const Real* minZ = nullptr;
		const Real* maxX = nullptr;
		const Real* maxY = nullptr;
		const Real* maxZ = nullptr;

		AABBSoAViewer() = default;
		explicit AABBSoAViewer(const ColliderSoA& data) noexcept;

		size_t getCount() const noexcept { return count; }
	};
}
