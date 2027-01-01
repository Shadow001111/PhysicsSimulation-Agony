#include "ControlStatus.h"

#include <pmmintrin.h>

namespace PS_AGONY_COMMON::ControlStatus
{
	State getState()
	{
		const unsigned controlStatus = _mm_getcsr();

		State state;
		state.ftz = (controlStatus & _MM_FLUSH_ZERO_MASK) != 0;
		state.daz = (controlStatus & _MM_DENORMALS_ZERO_MASK) != 0;
		return state;
	}

	void setState(const State& state)
	{
		unsigned controlStatus = _mm_getcsr();
		controlStatus &= ~(_MM_FLUSH_ZERO_MASK | _MM_DENORMALS_ZERO_MASK);

		if (state.ftz)
		{
			controlStatus |= _MM_FLUSH_ZERO_ON;
		}

		if (state.daz)
		{
			controlStatus |= _MM_DENORMALS_ZERO_ON;
		}

		_mm_setcsr(controlStatus);
	}
}