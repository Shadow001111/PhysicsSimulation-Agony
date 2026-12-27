#pragma once
#include "Common/Threading.h"

#include "Ecstasy/Threading/ThreadPool.h"

namespace PS_AGONY3D::Threading
{
	using namespace PS_AGONY_COMMON::Threading;

	class EcstasyThreadingBackend final : public IThreadingBackend
	{
		Ecstasy::Threading::ThreadPool& pool;
	public:
		explicit EcstasyThreadingBackend(Ecstasy::Threading::ThreadPool& inPool) noexcept : pool(inPool) {}

		size_t getThreadCount() const noexcept override { return pool.getThreadCount(); }

		void launch(size_t taskCount, TaskFn function, void* context, std::span<const uint32_t> targets = {}) override
		{
			if (taskCount == 0)
			{
				return;
			}

			static thread_local std::vector<Ecstasy::Threading::Task> tasks;
			tasks.clear();
			tasks.reserve(taskCount);
			for (size_t taskIndex = 0; taskIndex < taskCount; taskIndex++)
			{
				tasks.emplace_back([function, context, taskIndex]() { function(context, taskIndex); });
			}
			pool.enqueueBulk(tasks, targets);
		}
	};
}
