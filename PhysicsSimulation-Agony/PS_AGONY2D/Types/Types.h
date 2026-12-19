#pragma once
#include <cstdint>

#define GLM_ENABLE_EXPERIMENTAL
#include <glm/glm.hpp>
#include <glm/gtx/structured_bindings.hpp>

namespace PS_AGONY2D
{
	// Can be changed.

	using Real = float;

	// Can't be changed.

	using ObjectDenseIndex = uint32_t;
	using MaterialIndex = uint32_t;

	struct ObjectPair
	{
		ObjectDenseIndex a, b;
	};

	struct IndexRange
	{
		ObjectDenseIndex begin = 0;
		ObjectDenseIndex end = 0;

		ObjectDenseIndex size() const noexcept { return end - begin; }
		bool empty() const noexcept { return begin == end; }
	};

	struct ObjectDeletion
	{
		ObjectDenseIndex deletedIndex;
		ObjectDenseIndex swappedFromIndex;
	};

	enum class ColliderShapeType : uint8_t
	{
		Circle,
		Box,
		Polygon,
		Capsule,
		COUNT
	};

	struct AABB
	{
		Real minX, maxX, minY, maxY;
	};

	enum class ConstraintType : uint16_t
	{
		Spring,
		RevoluteJoint,
		PrismaticJoint,
		SliderJoint,
		Motor,
		COUNT
	};

	struct BodyAttachment
	{
		ConstraintType type;
		ObjectDenseIndex objectIndex;
	};

	// Glm.
	using Vec2 = glm::vec<2, Real>;
	using Vec3 = glm::vec<3, Real>;
	using Vec4 = glm::vec<4, Real>;

	using Mat3 = glm::mat<3, 3, Real>;
	using Mat4 = glm::mat<4, 4, Real>;
}