#pragma once
#include "TaskQueue.h"

#include <thread>
#include <future>
#include <atomic>
#include <latch>
#include <span>
#include <functional>
#include <limits>
#include <cassert>

#include "ThreadUtils.h"
#include <vector>
#include <stdexcept>

namespace Ecstasy::Threading
{
    class ThreadPool;  // forward declaration

    // Passed to onThreadStart. Indices are unique among this pool's workers.
    struct WorkerInfo
    {
        size_t globalIndex = 0;                 // Worker index in the pool.
        CoreType type = CoreType::Unknown;
        size_t typeIndex = 0;                   // Index among this pool's workers of the same type, from 0.
        const CpuInfo* cpu = nullptr;           // nullptr if unpinned.
    };

    class alignas(64) WorkerThread
    {
    public:
        TaskQueue sharedTasks{ 1024 * 64 };
        TaskQueue privateTasks{ 1024 * 4 };     // Only this worker pops from it.
        std::thread thread;
        size_t threadId;
        WorkerInfo info;
        std::atomic<bool> stop{ false };
        alignas(64) std::atomic<uint32_t> wakeVersion{ 0 };

        WorkerThread(size_t idx) : threadId(idx) {}

        void run(ThreadPool* pool);
    private:
        void configureThread(ThreadPool* pool);
    };

    class WorkerThreadContainer
    {
        using Allocator = std::allocator<WorkerThread>;
        Allocator allocator;
        size_t threadCount = 0;
        WorkerThread* storage = nullptr;
    public:
        WorkerThreadContainer() noexcept = default;

        explicit WorkerThreadContainer(size_t count) :
            threadCount(count),
            storage(std::allocator_traits<Allocator>::allocate(allocator, count))
        {
            size_t index = 0;
            try
            {
                // Construct new workers.
                for (; index < count; index++)
                {
                    new (storage + index) WorkerThread(index);
                }
            }
            catch (...)
            {
                // Destroy already constructed workers and free memory.
                for (size_t i = 0; i < index; i++)
                {
                    storage[i].~WorkerThread();
                }
                std::allocator_traits<Allocator>::deallocate(allocator, storage, count);
                throw;
            }
        }

        // Non-copyable, non-movable - the container owns the storage.
        WorkerThreadContainer(const WorkerThreadContainer&) = delete;
        WorkerThreadContainer& operator=(const WorkerThreadContainer&) = delete;

        WorkerThreadContainer(WorkerThreadContainer&& other) :
            allocator(std::move(other.allocator)),
            threadCount(other.threadCount),
            storage(other.storage)
        {
            other.threadCount = 0;
            other.storage = nullptr;
        }

        WorkerThreadContainer& operator=(WorkerThreadContainer&& other)
        {
            if (this != &other)
            {
                // Destroy current workers and free storage.
                if (storage)
                {
                    destroy();
                }
                // Transfer ownership.
                threadCount = other.threadCount;
                storage = other.storage;
                allocator = std::move(other.allocator);
                other.threadCount = 0;
                other.storage = nullptr;
            }
            return *this;
        }

        ~WorkerThreadContainer()
        {
            destroy();
        }

        void destroy()
        {
            if (storage)
            {
                for (size_t i = 0; i < threadCount; i++)
                {
                    storage[i].~WorkerThread();
                }
                std::allocator_traits<Allocator>::deallocate(allocator, storage, threadCount);
                storage = nullptr;
            }
        }

        // Direct access to the workers.
        WorkerThread& operator[](size_t i) { return storage[i]; }
        const WorkerThread& operator[](size_t i) const { return storage[i]; }

        size_t getThreadCount() const noexcept { return threadCount; }
    };

    struct ThreadPoolConfig
    {
        static constexpr size_t AutoThreadCount = std::numeric_limits<size_t>::max();

        // AutoThreadCount = one worker per selected CPU. 0 = no workers, tasks run on the calling thread.
        // Clamped to the selected CPU count.
        size_t numThreads = AutoThreadCount;
        CoreSet coreSet = CoreSet::All;
        SmtMode smtMode = SmtMode::Logical;
        bool pin = true;                            // Pin worker i to one CPU of the ordered list.
        std::vector<uint32_t> affinity;             // Explicit CPU ids (group * 64 + index). Overrides coreSet/smtMode.
        std::function<void(const WorkerInfo&)> onThreadStart;  // Runs on each worker after pin/priority, before its loop.
        ThreadPriority priority = ThreadPriority::Normal;
        uint32_t spinCount = 5000;                  // Idle spins before a worker sleeps.
        size_t reservedCpus = 0;                    // Taken from the front of the ordered CPU list, not given to workers.
        // With SMT, the sibling of a reserved CPU may still run a worker and
        // shares execution units with main. Set reserveWholeCore to avoid that.
        // At least one CPU always stays with the workers.
        bool reserveWholeCore = false;              // Also exclude SMT siblings (same coreId) of reserved CPUs from workers.
    };

    // 'size' consecutive workers from 'start', wrapping around. Size 0 = all workers.
    struct WorkerRange
    {
        uint32_t start;
        uint32_t size;

        constexpr WorkerRange(uint32_t start, uint32_t size) noexcept : start(start), size(size) {}
    };

    // TODO: Must use multiproducer queue, because enqueue can come from different threads.
    class ThreadPool
    {
        friend WorkerThread;
        friend class ParallelForRangeExecutor;

        alignas(64) WorkerThreadContainer workers;
        alignas(64) std::atomic<size_t> nextWorker{ 0 };

        // Tasks that are still sitting in shared queues and can be stolen/picked up.
        alignas(64) std::atomic<size_t> queuedTaskCount{ 0 };

        // Tasks that have not finished yet (queued + running).
        alignas(64) std::atomic<size_t> unfinishedTaskCount{ 0 };

        // Read-only after construction. pinnedCpus[i] = CPU of worker i (empty = unpinned).
        alignas(64) std::vector<CpuInfo> pinnedCpus;
        std::vector<CpuInfo> reservedCpus;  // Read-only after construction. For the main thread; no worker uses these.
        std::function<void(const WorkerInfo&)> onThreadStart;
        ThreadPriority priority;
        uint32_t spinCount;
        std::atomic<bool> stopped{ false };

        static void runTask(Task& task);

        void onTaskClaimed();
        void onTaskComplete();

        TaskQueue& getWorkerQueue(size_t idx) { return workers[idx].sharedTasks; }

        // Thread count if the caller is not a worker of this pool.
        size_t getCurrentWorkerIndex() const noexcept;

        template<class F, class... Args>
        static Task makeTask(F&& f, Args&&... args);

        template<class F, class... Args>
        static auto makeFutureTask(F&& f, Args&&... args)
            -> std::pair<Task, std::future<std::invoke_result_t<F, Args...>>>;

        template<typename ResultType>
        static auto makeFutureTasks(std::vector<std::function<ResultType()>>& funcs)
            -> std::pair<std::vector<Task>, std::vector<std::future<ResultType>>>;

        enum class QueueKind { Shared, Private };

        static void push(WorkerThread& worker, TaskQueue& queue, Task& task);

        void submit(std::span<Task> tasks, std::span<const uint32_t> targets, QueueKind queueKind);
        void submit(std::span<Task> tasks, WorkerRange range, QueueKind queueKind);

        // Splits tasks between 'slotCount' workers, 'workerAt' maps a slot to a worker index.
        template<class WorkerAt>
        void distribute(std::span<Task> tasks, size_t slotCount, WorkerAt workerAt, QueueKind queueKind);

        static void wake(WorkerThread& worker) noexcept
        {
            worker.wakeVersion.fetch_add(1, std::memory_order_release);
            worker.wakeVersion.notify_one();
        }

    public:
        explicit ThreadPool(const ThreadPoolConfig& config = {});
        ~ThreadPool();

        ThreadPool(const ThreadPool&) = delete;
        ThreadPool& operator=(const ThreadPool&) = delete;

        template<class F, class... Args>
        void enqueue(F&& f, Args&&... args);

        template<class F, class... Args>
        auto enqueueFuture(F&& f, Args&&... args) -> std::future<typename std::invoke_result_t<F, Args...>>;

        // 'targets': worker indices to distribute to and wake. Empty = all workers.
        void enqueueBulk(std::vector<Task>& tasks, std::span<const uint32_t> targets = {});
        void enqueueBulk(std::vector<Task>& tasks, WorkerRange range);

        template<typename ResultType>
        std::vector<std::future<ResultType>> enqueueFutureBulk(std::vector<std::function<ResultType()>> funcs, std::span<const uint32_t> targets = {});

        template<typename ResultType>
        std::vector<std::future<ResultType>> enqueueFutureBulk(std::vector<std::function<ResultType()>> funcs, WorkerRange range);

        // Private tasks cannot be stolen and run before shared ones.
        // A worker whose own private queue is full runs the task inline.
        template<class F, class... Args>
        void enqueuePrivate(F&& f, Args&&... args);

        template<class F, class... Args>
        auto enqueuePrivateFuture(F&& f, Args&&... args) -> std::future<std::invoke_result_t<F, Args...>>;

        void enqueuePrivateBulk(std::vector<Task>& tasks, std::span<const uint32_t> targets = {});
        void enqueuePrivateBulk(std::vector<Task>& tasks, WorkerRange range);

        template<typename ResultType>
        std::vector<std::future<ResultType>> enqueuePrivateFutureBulk(std::vector<std::function<ResultType()>> funcs, std::span<const uint32_t> targets = {});

        template<typename ResultType>
        std::vector<std::future<ResultType>> enqueuePrivateFutureBulk(std::vector<std::function<ResultType()>> funcs, WorkerRange range);

        void shutdown();
        size_t getThreadCount() const noexcept { return workers.getThreadCount(); }
        size_t getQueuedTasks() const noexcept { return queuedTaskCount.load(std::memory_order_relaxed); }
        size_t getPendingTasks() const noexcept { return unfinishedTaskCount.load(std::memory_order_relaxed); }

        std::span<const CpuInfo> getPinnedCpus() const noexcept { return pinnedCpus; }
        std::span<const CpuInfo> getReservedCpus() const noexcept { return reservedCpus; }
        // Valid after construction (written before the worker threads start).
        const WorkerInfo& getWorkerInfo(size_t i) const noexcept { return workers[i].info; }
        void printTopology() const { printCpuTopology(pinnedCpus); }
    };

    template<class F, class... Args>
    inline Task ThreadPool::makeTask(F&& f, Args&&... args)
    {
        return [f = std::forward<F>(f), ...args = std::forward<Args>(args)]() mutable
            {
                std::invoke(std::move(f), std::move(args)...);
            };
    }

    template<class F, class... Args>
    inline auto ThreadPool::makeFutureTask(F&& f, Args&&... args)
        -> std::pair<Task, std::future<std::invoke_result_t<F, Args...>>>
    {
        using return_type = std::invoke_result_t<F, Args...>;
        auto packaged = std::packaged_task<return_type()>(
            std::bind(std::forward<F>(f), std::forward<Args>(args)...)
        );
        std::future<return_type> result = packaged.get_future();

        return { Task([t = std::move(packaged)]() mutable { t(); }), std::move(result) };
    }

    template<class F, class... Args>
    inline void ThreadPool::enqueue(F&& f, Args&&... args)
    {
        Task task = makeTask(std::forward<F>(f), std::forward<Args>(args)...);
        submit({ &task, 1 }, std::span<const uint32_t>{}, QueueKind::Shared);
    }

    template<class F, class... Args>
    inline auto ThreadPool::enqueueFuture(F&& f, Args&&... args)
        -> std::future<typename std::invoke_result_t<F, Args...>>
    {
        auto [task, result] = makeFutureTask(std::forward<F>(f), std::forward<Args>(args)...);
        submit({ &task, 1 }, std::span<const uint32_t>{}, QueueKind::Shared);
        return std::move(result);
    }

    template<class F, class... Args>
    inline void ThreadPool::enqueuePrivate(F&& f, Args&&... args)
    {
        Task task = makeTask(std::forward<F>(f), std::forward<Args>(args)...);
        submit({ &task, 1 }, std::span<const uint32_t>{}, QueueKind::Private);
    }

    template<class F, class... Args>
    inline auto ThreadPool::enqueuePrivateFuture(F&& f, Args&&... args)
        -> std::future<std::invoke_result_t<F, Args...>>
    {
        auto [task, result] = makeFutureTask(std::forward<F>(f), std::forward<Args>(args)...);
        submit({ &task, 1 }, std::span<const uint32_t>{}, QueueKind::Private);
        return std::move(result);
    }

    template<typename ResultType>
    inline auto ThreadPool::makeFutureTasks(std::vector<std::function<ResultType()>>& funcs)
        -> std::pair<std::vector<Task>, std::vector<std::future<ResultType>>>
    {
        std::vector<Task> tasks;
        std::vector<std::future<ResultType>> futures;
        tasks.reserve(funcs.size());
        futures.reserve(funcs.size());

        for (auto& func : funcs)
        {
            std::packaged_task<ResultType()> packaged(std::move(func));
            futures.push_back(packaged.get_future());
            tasks.emplace_back([packaged = std::move(packaged)]() mutable { packaged(); });
        }

        return { std::move(tasks), std::move(futures) };
    }

    template<typename ResultType>
    inline std::vector<std::future<ResultType>> ThreadPool::enqueueFutureBulk(
        std::vector<std::function<ResultType()>> funcs, std::span<const uint32_t> targets)
    {
        auto [tasks, futures] = makeFutureTasks(funcs);
        submit(tasks, targets, QueueKind::Shared);
        return std::move(futures);
    }

    template<typename ResultType>
    inline std::vector<std::future<ResultType>> ThreadPool::enqueueFutureBulk(
        std::vector<std::function<ResultType()>> funcs, WorkerRange range)
    {
        auto [tasks, futures] = makeFutureTasks(funcs);
        submit(tasks, range, QueueKind::Shared);
        return std::move(futures);
    }

    template<typename ResultType>
    inline std::vector<std::future<ResultType>> ThreadPool::enqueuePrivateFutureBulk(
        std::vector<std::function<ResultType()>> funcs, std::span<const uint32_t> targets)
    {
        auto [tasks, futures] = makeFutureTasks(funcs);
        submit(tasks, targets, QueueKind::Private);
        return std::move(futures);
    }

    template<typename ResultType>
    inline std::vector<std::future<ResultType>> ThreadPool::enqueuePrivateFutureBulk(
        std::vector<std::function<ResultType()>> funcs, WorkerRange range)
    {
        auto [tasks, futures] = makeFutureTasks(funcs);
        submit(tasks, range, QueueKind::Private);
        return std::move(futures);
    }

    class ParallelForRangeExecutor
    {
        //static thread_local std::vector<Task> tasks;

        ThreadPool& pool;
        size_t begin, end;

        size_t chunkCount = 0, chunkSize = 0;
    public:
        ParallelForRangeExecutor(ThreadPool& pool, size_t begin, size_t end, size_t loadBalancingFactor);

        void execute(std::function<void(size_t, size_t, size_t)>&& func);

        // Chunk i runs on worker i % threadCount, through its private queue.
        void executePrivate(std::function<void(size_t, size_t, size_t)>&& func);

        size_t getChunkCount() const noexcept { return chunkCount; }

        static std::pair<size_t, size_t> getChunkCountAndSize(ThreadPool& pool, size_t taskRange, size_t loadBalancingFactor);
        static std::pair<size_t, size_t> getChunkCountAndSize(size_t threadCount, size_t taskRange, size_t loadBalancingFactor);
    };
}