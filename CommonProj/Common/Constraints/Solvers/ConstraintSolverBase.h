#pragma once
#include "Common/SolverCore/SolverBase.h"

#include "Common/Objects/BodyGroup.h"
#include "Common/Types/Dense.h"
#include "Common/Types/FloatingPoint.h"
#include "Common/ContainerUtilities.h"
#include "Common/Threading/BaseBackend.h"
#include "Common/ScratchStorage/ScratchPool.h"

#include "Ecstasy/Core/Portability.h"
#include "Common/Profiling/Profiler.h"

#include <algorithm>
#include <new>
#include <numeric>
#include <span>
#include <vector>

namespace PS_AGONY_COMMON
{
	struct ConstraintSolverTuning
	{
		size_t constraintsPerWorker;
		size_t minWorkersForThreading = 2;
	};

	// What ConstraintScheduler needs from a solver. Every call is made by all workers of the
	// scheduler's current run; a solver with fewer workers than the run ignores the extra ones.
	class IConstraintSolver
	{
	public:
		virtual ~IConstraintSolver() = default;

		virtual size_t getWorkerCount() const noexcept = 0; // Workers this solver uses (1 = single-threaded).
		virtual size_t getWaveCount() const noexcept = 0;   // 0 = nothing to solve.
		virtual bool hasWarmStart() const noexcept = 0;

		virtual void computeData(Real deltaTime, size_t workerIndex) = 0;      // Read-only on bodies, so slices run in parallel.
		virtual void warmStartWave(size_t waveIndex, size_t workerIndex) = 0;  // Writes bodies, uses the solving plan.
		virtual void solveWave(size_t waveIndex, size_t workerIndex) = 0;      // One velocity iteration of one wave.
		virtual void releaseScratch(ScratchPool& scratchPool) = 0;             // Returns the solver's scratch buffers; call after the last wave.
	};

	// Shared solving logic. Derived provides:
	//   BodyRef makeBodyRef(size_t i) const;
	//   void planExecution(size_t workerCount, std::span<const BodyRef> bodyRefSpan);
	//   void computeConstraintData(Real, std::span<const size_t> indices, size_t outOffset);
	//   void solveVelocityConstraints(const SolvingPlan::Pass&);
	//   optional: void warmStart(const SolvingPlan::Pass&);
	template<class Derived, class Bodies, class Viewer, class ConstraintData, class BodyRef>
	class ConstraintSolverBase : public SolverBase, public IConstraintSolver
	{
		ConstraintSolverTuning tuning;

		std::vector<size_t> identityOrder; // Single-threaded order.
		std::span<const size_t> order;     // Active order: identityOrder, or the plan's flat indices.

		size_t plannedCount = 0;
		size_t plannedWorkerCount = 0;
		bool planValid = false;

		bool threaded = false;
		size_t workerCount = 1;
		size_t waveCount = 0;

	protected:
		Bodies* bodies = nullptr;
		Viewer viewer;
		ScratchSpan<ConstraintData> constraintScratch; // Indexed by position in `order`.

		explicit ConstraintSolverBase(const ConstraintSolverTuning& tuningIn) noexcept : tuning(tuningIn) {}

	public:
		void setDataViewers(Bodies& bodiesIn, const Viewer& viewerIn)
		{
			bodies = &bodiesIn;
			viewer = viewerIn;
		}

		void collectMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const override
		{
			SolverBase::collectMemoryUsage(memoryTracking, parentNodeIndex);
			memoryTracking.createNode("Identity order", getVectorMemoryUsage(identityOrder), parentNodeIndex);
		}

		// Chooses the execution mode and replans only when this type changed.
		void prepare(bool wasSoAChanged, ScratchPool& scratchPool)
		{
			Derived& self = static_cast<Derived&>(*this);

			const size_t count = viewer.getCount();
			if (count == 0)
			{
				order = {};
				threaded = false;
				workerCount = 1;
				waveCount = 0;
				planValid = false;
				return;
			}

			const size_t plannedWorkers = planWorkerCount(count);

			if (plannedWorkers <= 1)
			{
				if (identityOrder.size() != count)
				{
					identityOrder.resize(count);
					std::iota(identityOrder.begin(), identityOrder.end(), size_t(0));
				}
				order = identityOrder;
				threaded = false;
				workerCount = 1;
				waveCount = 1;
				planValid = false; // Plan (if any) is stale once we skip changes in single-threaded mode.
				constraintScratch = scratchPool.acquireSpan<ConstraintData>(count);
				return;
			}

			if (!planValid || wasSoAChanged || plannedCount != count || plannedWorkerCount != plannedWorkers)
			{
				ScratchSpan<BodyRef> bodyRefScratch = scratchPool.acquireSpan<BodyRef>(count);
				BodyRef* ECSTASY_RESTRICT bodyRefPtr = bodyRefScratch.data();

				for (size_t i = 0; i < count; i++)
				{
					bodyRefPtr[i] = self.makeBodyRef(i);
				}
				self.planExecution(plannedWorkers, std::span<const BodyRef>(bodyRefPtr, count));

				plannedCount = count;
				plannedWorkerCount = plannedWorkers;
				planValid = true;
			}

			threaded = true;
			workerCount = solvingPlan.getWorkerCount();
			order = solvingPlan.getFlatIndices(); // May be shorter than count: all-static constraints are not planned.
			waveCount = workerCount > 0 ? solvingPlan.getPassOffsets().size() / workerCount : 0;
			constraintScratch = scratchPool.acquireSpan<ConstraintData>(order.size());
		}

		size_t getWorkerCount() const noexcept override { return workerCount; }
		size_t getWaveCount() const noexcept override { return waveCount; }

		bool hasWarmStart() const noexcept override
		{
			return requires(Derived & d, SolvingPlan::Pass p) { d.warmStart(p); };
		}

		void computeData(Real deltaTime, size_t workerIndex) override
		{
			if (workerIndex >= workerCount) return;

			const size_t n = order.size();
			const size_t begin = n * workerIndex / workerCount;
			const size_t end = n * (workerIndex + 1) / workerCount;
			if (begin == end) return;

			static_cast<Derived&>(*this).computeConstraintData(deltaTime, order.subspan(begin, end - begin), begin);
		}

		void warmStartWave(size_t waveIndex, size_t workerIndex) override
		{
			if constexpr (requires(Derived & d, SolvingPlan::Pass p) { d.warmStart(p); })
			{
				SolvingPlan::Pass pass;
				if (!getPass(waveIndex, workerIndex, pass)) return;
				static_cast<Derived&>(*this).warmStart(pass);
			}
		}

		void solveWave(size_t waveIndex, size_t workerIndex) override
		{
			SolvingPlan::Pass pass;
			if (!getPass(waveIndex, workerIndex, pass)) return;
			static_cast<Derived&>(*this).solveVelocityConstraints(pass);
		}

		void releaseScratch(ScratchPool& scratchPool) override
		{
			constraintScratch.release();
		}
	private:
		bool getPass(size_t waveIndex, size_t workerIndex, SolvingPlan::Pass& out) const
		{
			if (workerIndex >= workerCount) return false;

			if (!threaded)
			{
				out = { 0, static_cast<uint32_t>(order.size()) };
				return out.size != 0;
			}

			out = solvingPlan.getPassOffsets()[waveIndex * workerCount + workerIndex];
			return out.size != 0;
		}

		size_t planWorkerCount(size_t count) const
		{
			const size_t minCountForThreading = tuning.constraintsPerWorker * tuning.minWorkersForThreading;

			if (count < minCountForThreading)
			{
				return 0;
			}

			auto& threadingBackend = Threading::getThreadingBackend();

			const size_t availableWorkerCount = threadingBackend.getThreadCount() + 1; // Include main thread.
			const size_t neededWorkerCount = count / tuning.constraintsPerWorker;

			return std::min(availableWorkerCount, neededWorkerCount);
		}
	};

	template<class Derived, class Bodies, class Viewer, class ConstraintData>
	class PairConstraintSolverBase : public ConstraintSolverBase<Derived, Bodies, Viewer, ConstraintData, DensePair>
	{
	protected:
		using ConstraintSolverBase<Derived, Bodies, Viewer, ConstraintData, DensePair>::ConstraintSolverBase;

	public:
		DensePair makeBodyRef(size_t i) const
		{
			return { this->viewer.bodyIndexPair[i] };
		}

		void planExecution(size_t workerCount, std::span<const DensePair> bodyRefSpan)
		{
			PROFILE_SCOPE_N("Plan pair constraint execution");

			const IndexRange staticRange = this->bodies->range(BodyGroup::Static);
			const IndexRange dynamicRange = this->bodies->range(BodyGroup::Dynamic);
			const IndexRange sleepingRange = this->bodies->range(BodyGroup::Sleeping);
			const IndexRange claimRange{ sleepingRange.begin, dynamicRange.end };

			SolvingPlanner::threadLocal().planCacheSharingAwareExecution(
				this->solvingPlan,
				bodyRefSpan,
				claimRange,
				staticRange,
				false,
				workerCount,
				sizeof(Real)
			);
		}
	};

	template<class Derived, class Bodies, class Viewer, class ConstraintData>
	class SingleConstraintSolverBase : public ConstraintSolverBase<Derived, Bodies, Viewer, ConstraintData, DenseIndex>
	{
	protected:
		using ConstraintSolverBase<Derived, Bodies, Viewer, ConstraintData, DenseIndex>::ConstraintSolverBase;

	public:
		DenseIndex makeBodyRef(size_t i) const
		{
			return this->viewer.bodyIndex[i];
		}

		void planExecution(size_t workerCount, std::span<const DenseIndex> bodyRefSpan)
		{
			PROFILE_SCOPE_N("Plan single constraint execution");

			const IndexRange staticRange = this->bodies->range(BodyGroup::Static);
			const IndexRange dynamicRange = this->bodies->range(BodyGroup::Dynamic);
			const IndexRange sleepingRange = this->bodies->range(BodyGroup::Sleeping);
			const IndexRange claimRange{ sleepingRange.begin, dynamicRange.end };

			SolvingPlanner::threadLocal().planSingleStandardExecution(
				this->solvingPlan,
				bodyRefSpan,
				claimRange,
				staticRange,
				false,
				workerCount
			);
		}
	};
}