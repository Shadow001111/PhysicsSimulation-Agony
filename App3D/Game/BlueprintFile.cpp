#include "BlueprintFile.h"

#include <cstdlib>
#include <fstream>
#include <iomanip>
#include <limits>
#include <string>

namespace Game
{
	namespace
	{
		constexpr const char* FILE_TAG = "AGONY_BLUEPRINT";
		constexpr int FILE_VERSION = 1;

		std::istream& operator>>(std::istream& stream, glm::ivec3& cell)
		{
			return stream >> cell.x >> cell.y >> cell.z;
		}

		std::ostream& operator<<(std::ostream& stream, const glm::ivec3& cell)
		{
			return stream << cell.x << ' ' << cell.y << ' ' << cell.z;
		}
	}

	bool saveBlueprint(const std::filesystem::path& path, const Blueprint& blueprint)
	{
		std::error_code error;
		std::filesystem::create_directories(path.parent_path(), error);

		std::ofstream file(path);
		if (!file)
		{
			return false;
		}
		file << std::setprecision(std::numeric_limits<Real>::max_digits10);
		file << FILE_TAG << ' ' << FILE_VERSION << '\n';

		file << blueprint.parts.size() << '\n';
		for (const BlueprintPart& part : blueprint.parts)
		{
			file << part.isAnchored << ' '
				<< part.position.x << ' ' << part.position.y << ' ' << part.position.z << ' '
				<< part.rotation.w << ' ' << part.rotation.x << ' ' << part.rotation.y << ' ' << part.rotation.z << ' '
				<< part.cells.size() << '\n';
			for (const glm::ivec3& cell : part.cells)
			{
				file << cell << '\n';
			}
		}

		file << blueprint.bearings.size() << '\n';
		for (const BlueprintBearing& bearing : blueprint.bearings)
		{
			file << bearing.partA << ' ' << bearing.partB << ' ' << bearing.cellA << ' ' << bearing.direction << ' '
				<< bearing.isMotor << ' ' << bearing.isReversed << '\n';
		}
		return file.good();
	}

	std::optional<Blueprint> loadBlueprint(const std::filesystem::path& path)
	{
		std::ifstream file(path);
		std::string tag;
		int version = 0;
		size_t partCount = 0;
		if (!(file >> tag >> version >> partCount) || tag != FILE_TAG || version != FILE_VERSION)
		{
			return std::nullopt;
		}

		Blueprint blueprint;
		for (size_t partIndex = 0; partIndex < partCount; partIndex++)
		{
			BlueprintPart part;
			size_t cellCount = 0;
			file >> part.isAnchored
				>> part.position.x >> part.position.y >> part.position.z
				>> part.rotation.w >> part.rotation.x >> part.rotation.y >> part.rotation.z
				>> cellCount;
			for (size_t cellIndex = 0; cellIndex < cellCount && file; cellIndex++)
			{
				glm::ivec3 cell{ 0 };
				file >> cell;
				part.cells.push_back(cell);
			}
			if (!file || part.cells.empty())
			{
				return std::nullopt;
			}
			blueprint.parts.push_back(std::move(part));
		}

		size_t bearingCount = 0;
		file >> bearingCount;
		for (size_t bearingIndex = 0; bearingIndex < bearingCount && file; bearingIndex++)
		{
			BlueprintBearing bearing;
			file >> bearing.partA >> bearing.partB >> bearing.cellA >> bearing.direction >> bearing.isMotor >> bearing.isReversed;

			const glm::ivec3& direction = bearing.direction;
			const bool isUnit = std::abs(direction.x) + std::abs(direction.y) + std::abs(direction.z) == 1;
			if (!file || !isUnit || bearing.partA == bearing.partB
				|| bearing.partA >= blueprint.parts.size() || bearing.partB >= blueprint.parts.size())
			{
				return std::nullopt;
			}
			blueprint.bearings.push_back(bearing);
		}

		if (!file)
		{
			return std::nullopt;
		}
		return blueprint;
	}
}
