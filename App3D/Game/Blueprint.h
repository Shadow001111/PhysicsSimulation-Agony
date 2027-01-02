#pragma once

#include "Blocks.h"

#include <glm/gtc/quaternion.hpp>

#include <vector>

namespace Game
{
	// Cells are in the local grid of their part.
	struct BlueprintWheel
	{
		glm::ivec3 center{ 0 };
		int axis = 2;
	};

	struct BlueprintPart
	{
		Vec3 position{ 0 };
		Quat rotation{ 1, 0, 0, 0 };
		bool isAnchored = false;
		std::vector<glm::ivec3> cells;
		std::vector<BlueprintWheel> wheels;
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
