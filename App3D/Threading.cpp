#include "Threading.h"
#include "EcstasyThreadingBackend.h"

#include "Common/Profiling/Profiler.h"

#include <format>
#include <iostream>
#include <string>

void createThreadingBackend(const LaunchConfig& launchConfig)
{
    auto onThreadStart = [](const Ecstasy::Threading::WorkerInfo& info)
        {
            std::string threadName;

            switch (info.type)
            {
            case Ecstasy::Threading::CoreType::Unknown:
                threadName = std::format("Worker_{}", info.globalIndex);
                break;
            case Ecstasy::Threading::CoreType::Performance:
                threadName = std::format("Worker_{}_P{}", info.globalIndex, info.typeIndex);
                break;
            case Ecstasy::Threading::CoreType::Efficiency:
                threadName = std::format("Worker_{}_E{}", info.globalIndex, info.typeIndex);
                break;
            }

            #ifdef TRACY_ENABLE
            tracy::SetThreadName(threadName.c_str());
            #elifdef DREAM_PROFILER_ENABLE
            Dream::SetThreadName(threadName);
            #endif
        };

    auto coreSet = launchConfig.ecores ? Ecstasy::Threading::CoreSet::All : Ecstasy::Threading::CoreSet::Performance;
    auto smtMode = launchConfig.smtEnabled ? Ecstasy::Threading::SmtMode::Logical : Ecstasy::Threading::SmtMode::Physical;

    Ecstasy::Threading::ThreadPoolConfig config = {
        .numThreads = 0, // Every. Maybe should clamp to some count, idk. Who will run this will 64 cores anyway? No difference, just a lot of empty threads.
        .coreSet = coreSet,
        .smtMode = smtMode,
        .pin = true,
        .onThreadStart = onThreadStart,
        .priority = Ecstasy::Threading::ThreadPriority::Highest,
        .reservedCpus = 1 // First CPU is for the main thread, which also runs tasks.
    };

    static Ecstasy::Threading::ThreadPool pool(config);
    static PS_AGONY3D::Threading::EcstasyThreadingBackend backend(pool);

    PS_AGONY3D::Threading::setThreadingBackend(&backend);

    // Pin main thread to the reserved CPU.
    if (const auto reserved = pool.getReservedCpus(); !reserved.empty())
    {
        if (!Ecstasy::Threading::pinCurrentThreadToCpu(reserved[0]))
        {
            std::cerr << "Failed to pin main thread to reserved CPU.\n";
        }
    }

    // Set main thread priority.
    if (!Ecstasy::Threading::setThreadPriority(Ecstasy::Threading::ThreadPriority::Highest))
    {
        std::cerr << "Failed to set main thread priority.\n";
    }

    std::cout << std::format("E-cores: {}, SMT: {}\n",
        launchConfig.ecores ? "on" : "off",
        launchConfig.smtEnabled ? "on" : "off");
    pool.printTopology();
}
