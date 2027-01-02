#pragma once

#include "../Blueprint.h"

namespace Game::Prefabs
{
	// Four motor wheels. Up drives towards local +X.
	inline Blueprint makeCar()
	{
		const Vec3 origin(0, BLOCK_SIZE * Real(1.5), 0);

		Blueprint blueprint;
		BlueprintPart chassis{ .position = origin };
		for (int x = -4; x <= 4; x++)
		{
			for (int z = -1; z <= 1; z++)
			{
				chassis.cells.push_back({ x, 0, z });
				if (x <= -2)
				{
					chassis.cells.push_back({ x, 1, z });
				}
			}
		}
		blueprint.parts.push_back(std::move(chassis));

		for (const int x : { -3, 3 })
		{
			for (const int side : { -1, 1 })
			{
				const uint32_t wheelIndex = static_cast<uint32_t>(blueprint.parts.size());
				blueprint.parts.push_back({ .position = origin, .wheels = { { { x, 0, side * 2 }, 2 } } });
				blueprint.bearings.push_back({ 0, wheelIndex, { x, 0, side }, { 0, 0, side }, true, side > 0 });
			}
		}
		return blueprint;
	}
}
