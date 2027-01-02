#pragma once

#include "PS_AGONY3D/Simulation.h"

#include <glm/vec3.hpp>

#include <array>
#include <cmath>
#include <cstddef>
#include <cstdint>

namespace Game
{
	using PS_AGONY3D::Real;
	using PS_AGONY3D::Vec3;
	using PS_AGONY3D::Quat;

	inline constexpr Real BLOCK_SIZE = Real(0.5);

	enum class BlockType : uint8_t
	{
		Cube,
		Wheel,
		Count
	};

	inline constexpr size_t BLOCK_TYPE_COUNT = static_cast<size_t>(BlockType::Count);

	struct BlockDefinition
	{
		Real mass;
		PS_AGONY3D::Material material;
	};

	inline constexpr PS_AGONY3D::Material BLOCK_MATERIAL = { .elasticity = 0.2f, .staticFriction = 0.7f, .dynamicFriction = 0.5f };

	// Masses follow volume, as inertia is spread over colliders by volume.
	inline constexpr BlockDefinition BLOCK_DEFINITIONS[BLOCK_TYPE_COUNT] = {
		{ Real(1), BLOCK_MATERIAL },
		{ Real(7), BLOCK_MATERIAL }
	};

	inline constexpr const BlockDefinition& getDefinition(BlockType type)
	{
		return BLOCK_DEFINITIONS[static_cast<size_t>(type)];
	}

	// A wheel is 3 cells across and 1 cell wide.
	inline constexpr int WHEEL_SIDES = 16;
	inline constexpr int WHEEL_CELL_COUNT = 9;

	inline glm::ivec3 getWheelCell(const glm::ivec3& center, int axis, int index)
	{
		glm::ivec3 cell = center;
		cell[(axis + 1) % 3] += index % 3 - 1;
		cell[(axis + 2) % 3] += index / 3 - 1;
		return cell;
	}

	// Prism around the origin, along the given axis.
	inline const std::array<Vec3, WHEEL_SIDES * 2>& getWheelVertices(int axis)
	{
		static const auto vertices = []
			{
				constexpr Real TWO_PI = Real(6.28318530718);
				constexpr Real RADIUS = BLOCK_SIZE * Real(1.5);
				constexpr Real HALF_WIDTH = BLOCK_SIZE * Real(0.5);

				std::array<std::array<Vec3, WHEEL_SIDES * 2>, 3> result{};
				for (int direction = 0; direction < 3; direction++)
				{
					for (int side = 0; side < WHEEL_SIDES; side++)
					{
						const Real angle = TWO_PI * static_cast<Real>(side) / static_cast<Real>(WHEEL_SIDES);
						Vec3 vertex{ 0 };
						vertex[(direction + 1) % 3] = RADIUS * std::cos(angle);
						vertex[(direction + 2) % 3] = RADIUS * std::sin(angle);
						vertex[direction] = -HALF_WIDTH;
						result[direction][side * 2] = vertex;
						vertex[direction] = HALF_WIDTH;
						result[direction][side * 2 + 1] = vertex;
					}
				}
				return result;
			}();
		return vertices[axis];
	}
}
