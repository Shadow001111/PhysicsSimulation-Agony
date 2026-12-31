#pragma once

#include "PS_AGONY3D/Types/Camera3D.h"
#include "PS_AGONY3D/Types/SymmetricMat3.h"

#include <glm/vec3.hpp>
#include <glm/gtc/quaternion.hpp>

#include <cstdint>
#include <vector>

namespace Game
{
	using PS_AGONY3D::Real;
	using PS_AGONY3D::Vec3;
	using PS_AGONY3D::Quat;

	// Cells are in the local grid of their part.
	struct BlueprintPart
	{
		Vec3 position{ 0 };
		Quat rotation{ 1, 0, 0, 0 };
		bool isAnchored = false;
		std::vector<glm::ivec3> cells;
	};

	// Joins cellA of part A with the cell next to it, which belongs to part B.
	struct BlueprintBearing
	{
		uint32_t partA = 0;
		uint32_t partB = 0;
		glm::ivec3 cellA{ 0 };
		glm::ivec3 direction{ 0, 1, 0 };
		bool isMotor = false;
		bool isReversed = false;
	};

	struct Blueprint
	{
		std::vector<BlueprintPart> parts;
		std::vector<BlueprintBearing> bearings;
	};
}
