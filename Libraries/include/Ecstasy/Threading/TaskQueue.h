#pragma once
#include "Task.h"

#include "Ecstasy/Core/Portability.h"

#include <atomic>
#include <bit>
#include <cstddef>
#include <memory>

namespace Ecstasy::Threading
{
    // Bounded lock-free ring. Any thread can push.
    class TaskQueue
    {
        // 'sequence' tells whether the slot is ready to be written or read.
        struct alignas(64) Slot
        {
            std::atomic<size_t> sequence;
            Task task;
        };

        const size_t mask;
        const std::unique_ptr<Slot[]> slots;

        // Separated to avoid false sharing between producers and consumers.
        alignas(64) std::atomic<size_t> head{ 0 };
        alignas(64) std::atomic<size_t> tail{ 0 };

        void consume(Slot& slot, size_t position, Task& task) noexcept
        {
            task = std::move(slot.task);
            slot.sequence.store(position + mask + 1, std::memory_order_release);
        }
    public:
        explicit TaskQueue(size_t capacity) :
            mask(std::bit_ceil(capacity) - 1),
            slots(std::make_unique<Slot[]>(mask + 1))
        {
            for (size_t i = 0; i <= mask; i++)
            {
                slots[i].sequence.store(i, std::memory_order_relaxed);
            }
        }

        TaskQueue(const TaskQueue&) = delete;
        TaskQueue& operator=(const TaskQueue&) = delete;

        // Moves from 'task' only on success. Fails if full.
        bool tryPush(Task& task) noexcept
        {
            size_t position = tail.load(std::memory_order_relaxed);
            while (true)
            {
                Slot& slot = slots[position & mask];
                const auto difference = static_cast<std::ptrdiff_t>(slot.sequence.load(std::memory_order_acquire) - position);
                if (difference < 0)
                {
                    return false;
                }
                if (difference > 0)
                {
                    position = tail.load(std::memory_order_relaxed);
                }
                else if (tail.compare_exchange_weak(position, position + 1, std::memory_order_relaxed))
                {
                    slot.task = std::move(task);
                    slot.sequence.store(position + 1, std::memory_order_release);
                    return true;
                }
            }
        }

        // For multiple consumers.
        bool tryPop(Task& task) noexcept
        {
            size_t position = head.load(std::memory_order_relaxed);
            while (true)
            {
                Slot& slot = slots[position & mask];
                const auto difference = static_cast<std::ptrdiff_t>(slot.sequence.load(std::memory_order_acquire) - (position + 1));
                if (difference < 0)
                {
                    return false;
                }
                if (difference > 0)
                {
                    position = head.load(std::memory_order_relaxed);
                }
                else if (head.compare_exchange_weak(position, position + 1, std::memory_order_relaxed))
                {
                    consume(slot, position, task);
                    return true;
                }
            }
        }

        // For a single consumer. Must not be mixed with tryPop on the same queue.
        bool tryPopExclusive(Task& task) noexcept
        {
            if (isEmpty())
            {
                return false;
            }
            const size_t position = head.load(std::memory_order_relaxed);
            head.store(position + 1, std::memory_order_relaxed);
            consume(slots[position & mask], position, task);
            return true;
        }

        // Exact only for a single consumer.
        bool isEmpty() const noexcept
        {
            const size_t position = head.load(std::memory_order_relaxed);
            return slots[position & mask].sequence.load(std::memory_order_acquire) != position + 1;
        }
    };
}
