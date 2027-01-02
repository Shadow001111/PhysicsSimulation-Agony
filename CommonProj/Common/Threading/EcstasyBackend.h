#pragma once
#include "BaseBackend.h"

#include "Ecstasy/Threading/ThreadPool.h"

namespace PS_AGONY_COMMON::Threading
{
	using namespace PS_AGONY_COMMON::Threading;

	class EcstasyThreadingBackend final : public IThreadingBackend
	{
		Ecstasy::Threading::ThreadPool& pool;
	public:
		explicit EcstasyThreadingBackend(Ecstasy::Threading::ThreadPool& poolIn) noexcept : pool(poolIn) {}

		size_t getThreadCount() const noexcept override { return pool.getThreadCount(); }

		void launch(size_t taskCount, TaskFn fn, void* context, std::span<const uint32_t> targets = {}) override
		{
			if (taskCount == 0) return;

			static thread_local std::vector<Ecstasy::Threading::Task> tasks;
			tasks.clear();
			tasks.reserve(taskCount);
			for (size_t i = 0; i < taskCount; i++)
			{
				tasks.emplace_back([fn, context, i]() { fn(context, i); });
			}
			pool.enqueueBulk(tasks, targets);
		}

		void launch(size_t taskCount, TaskFn fn, void* context, WorkerRange range) override
		{
			if (taskCount == 0) return;

			static thread_local std::vector<Ecstasy::Threading::Task> tasks;
			tasks.clear();
			tasks.reserve(taskCount);
			for (size_t i = 0; i < taskCount; i++)
			{
				tasks.emplace_back([fn, context, i]() { fn(context, i); });
			}
			pool.enqueueBulk(tasks, Ecstasy::Threading::WorkerRange{range.start, range.size});
		}

		void launchPrivate(size_t taskCount, TaskFn fn, void* context, std::span<const uint32_t> targets = {}) override
		{
			if (taskCount == 0) return;

			static thread_local std::vector<Ecstasy::Threading::Task> tasks;
			tasks.clear();
			tasks.reserve(taskCount);
			for (size_t i = 0; i < taskCount; i++)
			{
				tasks.emplace_back([fn, context, i]() { fn(context, i); });
			}
			pool.enqueuePrivateBulk(tasks, targets);
		}

		void launchPrivate(size_t taskCount, TaskFn fn, void* context, WorkerRange range) override
		{
			if (taskCount == 0) return;

			static thread_local std::vector<Ecstasy::Threading::Task> tasks;
			tasks.clear();
			tasks.reserve(taskCount);
			for (size_t i = 0; i < taskCount; i++)
			{
				tasks.emplace_back([fn, context, i]() { fn(context, i); });
			}
			pool.enqueuePrivateBulk(tasks, Ecstasy::Threading::WorkerRange{ range.start, range.size });
		}
	};
}
