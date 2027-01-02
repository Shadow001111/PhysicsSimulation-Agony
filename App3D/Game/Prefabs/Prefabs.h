#pragma once

#include "Car.h"
#include "Spinner.h"

namespace Game::Prefabs
{
	struct Prefab
	{
		const char* name;
		Blueprint (*create)();
	};

	inline constexpr Prefab PREFABS[] = {
		{ "Car", makeCar },
		{ "Spinner", makeSpinner }
	};
}
