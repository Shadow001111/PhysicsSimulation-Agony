#pragma once
#include "Common/Objects/ColliderSoABase.h"

#include "PS_AGONY2D/Types/CollisionEvent.h"
#include "PS_AGONY2D/Objects/ColliderShapeType.h"

// Define all scalar SoA fields.
// comOffset = localOffset - owner's localCenterOfMass. Kept in sync by SceneEditor.
#define PS_AGONY_COLLIDER_SOA_SCALAR_FIELDS(F) \
	F(localOffset, Vec2) \
	F(comOffset, Vec2) \
	F(localRotation, Real) \
	F(worldPosX, Real) \
	F(worldPosY, Real) \
	F(worldRotation, Real) \
	F(worldRotationCos, Real) \
	F(worldRotationSin, Real) \
	F(aabbMinX, Real) \
	F(aabbMinY, Real) \
	F(aabbMaxX, Real) \
	F(aabbMaxY, Real)

namespace PS_AGONY2D
{
	struct ColliderSoA : ColliderSoABase
	{
		#define DECLARE_FIELD(name, type) CacheLineAlignedVector<type> name;
		PS_AGONY_COLLIDER_SOA_SCALAR_FIELDS(DECLARE_FIELD)
		#undef DECLARE_FIELD

		DenseIndex append(
			DenseIndex bodyIndexIn,
			Vec2 localOffset,
			Real localRotationIn,
			MaterialIndex materialIndexIn,
			ColliderShapeType shapeTypeIn,
			DenseIndex shapeIndexIn
		);

		// Swaps two colliders in every field (handles included). Does not touch groups or external references.
		void swap(DenseIndex a, DenseIndex b);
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
		const Real* maxX = nullptr;
		const Real* maxY = nullptr;

		AABBSoAViewer() = default;
		explicit AABBSoAViewer(const ColliderSoA& data) noexcept;

		size_t getCount() const noexcept { return count; }
	};
}