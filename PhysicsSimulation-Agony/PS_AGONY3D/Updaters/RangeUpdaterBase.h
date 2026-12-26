#pragma once
#include "PS_AGONY3D/Updaters/UpdaterBase.h"

namespace PS_AGONY3D
{
	struct RangeUpdaterContext
	{
		BodySoA& bodies;
		const Simulation& simulation;
		IndexRange dynamicRange;
		Real deltaTime;
	};

	class RangeUpdaterBase : public UpdaterBase
	{
	public:
		// Called once per phase run, even when the dynamic range is empty.
		virtual void update(const RangeUpdaterContext& context) = 0;
	private:
		void execute(const UpdaterRunData& runData) final
		{
			update({ runData.bodies, runData.simulation, runData.dynamicRange, runData.deltaTime });
		}
	};
}
