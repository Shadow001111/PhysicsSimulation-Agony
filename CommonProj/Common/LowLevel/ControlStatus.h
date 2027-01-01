
namespace PS_AGONY_COMMON::ControlStatus
{
	// For now, only floating-point math control.

	struct State
	{
		bool ftz;
		bool daz;
	};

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