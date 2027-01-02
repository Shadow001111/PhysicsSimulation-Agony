#pragma once

#include "../Blueprint.h"

namespace Game::Prefabs
{
	// Anchored post with a motor driven arm.
	inline Blueprint makeSpinner()
	{
		const Vec3 origin(0, BLOCK_SIZE * Real(0.5), 0);

		BlueprintPart arm{ .position = origin };
		for (int x = -3; x <= 3; x++)
		{
			arm.cells.push_back({ x, 2, 0 });
		}

		Blueprint blueprint;
		blueprint.parts.push_back({ .position = origin, .isAnchored = true, .cells = { { 0, 0, 0 }, { 0, 1, 0 } } });
		blueprint.parts.push_back(std::move(arm));
		blueprint.bearings.push_back({ 0, 1, { 0, 1, 0 }, { 0, 1, 0 }, true, false });
		return blueprint;
	}
}
