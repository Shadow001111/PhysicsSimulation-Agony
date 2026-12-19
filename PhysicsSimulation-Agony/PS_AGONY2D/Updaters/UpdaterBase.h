#pragma once
#include "PS_AGONY2D/HandleTable.h"
#include "PS_AGONY2D/Objects/SoA/BodySoA.h"
#include "PS_AGONY2D/Types/Types.h"

#include <cstddef>
#include <cstdint>

namespace PS_AGONY2D
{
	class Simulation;
	class TargetUpdaterBase;

	enum class UpdaterPhase : uint8_t
	{
		Acceleration, // After gravity, before integration.
		BeforeConstraints, // After velocity integration, before constraint solving.
		Count
	};

	struct UpdaterRunData
	{
		BodySoA& bodies;
		const Simulation& simulation;
		IndexRange dynamicRange;
		Real deltaTime;
		CacheLineAlignedVector<ObjectDenseIndex>& resolvedTargets;
	};

	class UpdaterBase
	{
		friend class UpdaterManager;
	public:
		virtual ~UpdaterBase() = default;

		virtual size_t getExtraMemoryUsage() const noexcept { return 0; }

		virtual TargetUpdaterBase* asTarget() noexcept { return nullptr; }
	private:
		virtual void execute(const UpdaterRunData& runData) = 0;
	};
}