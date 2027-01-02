#pragma once

namespace PS_AGONY_COMMON::ControlStatus
{
	// For now, only floating-point math control.

	struct State
	{
		bool ftz;
		bool daz;
	};

	// Control status of the library code.
#ifdef PS_AGONY_DISABLE_DENORMALS
	inline constexpr State LIBRARY_STATE{ .ftz = true, .daz = true };
#else
	inline constexpr State LIBRARY_STATE{ .ftz = false, .daz = false };
#endif

	State getState();
	void setState(const State& state);

	// Sets new state, returns old on destruction.
	struct RAII
	{
		State oldState;

		RAII(const State& newState)
		{
			oldState = getState();
			setState(newState);
		}

		~RAII()
		{
			setState(oldState);
		}
	};
}