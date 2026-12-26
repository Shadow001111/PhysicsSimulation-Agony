#pragma once
#include "Common/HandleTable.h"
#include "PS_AGONY3D/Objects/SoA/BodySoA.h"
#include "PS_AGONY3D/Types/Types.h"

#include <cstddef>
#include <cstdint>

namespace PS_AGONY3D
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
		CacheLineAlignedVector<DenseIndex>& resolvedTargets;
	};

	class UpdaterBase
	{
		friend class UpdaterManager;
	public:
		virtual ~UpdaterBase() = default;

		virtual size_t getExtraMemoryUsage() const noexcept
		{
			return 0;
		}

		virtual TargetUpdaterBase* asTarget() noexcept
		{
			return nullptr;
		}
	private:
		virtual void execute(const UpdaterRunData& runData) = 0;
	};
}
