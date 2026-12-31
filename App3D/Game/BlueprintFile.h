#pragma once

#include "Blueprint.h"

#include <filesystem>
#include <optional>

namespace Game
{
	bool saveBlueprint(const std::filesystem::path& path, const Blueprint& blueprint);
	std::optional<Blueprint> loadBlueprint(const std::filesystem::path& path);
}
