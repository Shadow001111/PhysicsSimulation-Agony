#include "SceneCommandQueue.h"

namespace PS_AGONY3D
{
	void SceneCommandQueue::push(SceneCommandType type, Handle handle, const SceneCommandValues& values, uint32_t index)
	{
		commands.push_back({ type, handle, values, index });
	}

	void SceneCommandQueue::clear() noexcept
	{
		commands.clear();
	}
}
