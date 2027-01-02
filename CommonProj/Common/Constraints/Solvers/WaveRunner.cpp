#include "WaveRunner.h"

#include "Common/Threading/BaseBackend.h"
#include "Common/LowLevel/ControlStatus.h"

#include "Common/Profiling/Profiler.h"
#include "Ecstasy/Core/Portability.h"

namespace PS_AGONY_COMMON
{
	void WaveRunner::runImpl(size_t workerCount, uint32_t tickCount, TaskFn fn, void* context)
	{
		if (tickCount == 0 || workerCount == 0) [[unlikely]]
		{
			return;
		}

		auto& threadingBackend = Threading::getThreadingBackend();

		workerData.resize(workerCount);
		for (auto& w : workerData)
		{
			w.isDestroyed.store(false, std::memory_order_release);
		}

		currentTicket.store(0, std::memory_order_release);
		workNotDone.store(static_cast<uint32_t>(workerCount), std::memory_order_release);

		auto workerFunc = [&](size_t workerIndex)
			{
				uint32_t localTicket = 0;
				while (localTicket < tickCount)
				{
					fn(context, localTicket, workerIndex);

					// Last worker to finish the tick advances it and wakes everyone.
					const uint32_t remaining = workNotDone.fetch_sub(1, std::memory_order_acq_rel) - 1;
					if (remaining == 0)
					{
						workNotDone.store(static_cast<uint32_t>(workerCount), std::memory_order_release);
						currentTicket.fetch_add(1, std::memory_order_release);
						currentTicket.notify_all();
						localTicket++;
					}
					else
					{
						for (int i = 0; i < 2'000; i++)
						{
							ECSTASY_SPIN_PAUSE();
							if (currentTicket.load(std::memory_order_acquire) != localTicket)
								break;
						}

						if (currentTicket.load(std::memory_order_acquire) == localTicket)
						{
							currentTicket.wait(localTicket, std::memory_order_acquire);
						}

						localTicket = currentTicket.load(std::memory_order_acquire);
					}
				}

				// Main (slot 0) never signals itself.
				if (workerIndex != 0)
				{
					workerData[workerIndex].isDestroyed.store(true, std::memory_order_release);
					workerData[workerIndex].isDestroyed.notify_one();
				}
			};

		// workerCount = participants (pool + main). Main takes slot 0.
		const size_t launchCount = workerCount - 1;
		if (launchCount > 0)
		{
			// Backend index i is 0-based -> pool slots 1..launchCount.
			threadingBackend.launchPrivate(
				launchCount,
				[](void* ctx, size_t i)
				{
					const ControlStatus::RAII controlStatus{ ControlStatus::LIBRARY_STATE };
					(*static_cast<decltype(workerFunc)*>(ctx))(i + 1);
				},
				&workerFunc
			);
		}
		workerFunc(0);

		{
			PROFILE_SCOPE_NC("Wait for workers to finish", Profiling::Color::Brown);
			for (size_t i = 1; i < workerCount; i++)
			{
				workerData[i].isDestroyed.wait(false, std::memory_order_acquire);
			}
		}
	}
}