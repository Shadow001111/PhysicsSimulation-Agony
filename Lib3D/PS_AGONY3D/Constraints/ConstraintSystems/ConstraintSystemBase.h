#pragma once
#include "Common/Constraints/ConstraintGroup.h"
#include "Common/Constraints/Solvers/ConstraintSolverBase.h"

#include "PS_AGONY3D/Objects/SoA/BodySoA.h"
#include "PS_AGONY3D/Constraints/ConstraintType.h"

#include <array>
#include <cstdint>
#include <span>
#include <vector>

namespace PS_AGONY3D
{
	using namespace PS_AGONY_COMMON;

	struct ConstraintCommand
	{
		uint8_t type{ 0 };  // Per-system command enum.
		Handle handle{};
		Vec3 value{ 0 };    // Scalar commands use x.
	};

	// One implementation per ConstraintType. Owns the constraint SoA and its solver.
	class IConstraintSystem
	{
	public:
		uint32_t iterations = 6;

		// Group layout lives in the SoA. Changed by ConstraintStorage only.
		virtual IndexRange range(ConstraintGroup group) const noexcept = 0;
		virtual ConstraintGroup groupOf(DenseIndex index) const noexcept = 0;
		virtual GroupRanges<ConstraintGroup>& groups() noexcept = 0;
		// Flags that the Active range changed (content, order or body layout).
		virtual void markSoAChanged() noexcept = 0;

		virtual ~IConstraintSystem() = default;

		// Swaps two constraints in every field (handles included). Does not touch groups or body attachments.
		virtual void swap(DenseIndex indexA, DenseIndex indexB) = 0;
		// Removes the last constraint. Callers move it to the Unused group first.
		virtual void popBack() = 0;
		// index must be in range.
		virtual void getBodyIndices(DenseIndex index, DenseIndex& bodyIndexA, DenseIndex& bodyIndexB) const noexcept = 0;
		// Returns Handle::NULL_DENSE_INDEX if stale.
		virtual DenseIndex indexOf(Handle handle) const noexcept = 0;
		virtual void remapBodyIndex(DenseIndex index, DenseIndex oldBodyIndex, DenseIndex newBodyIndex) = 0;

		// Applies and clears the queued commands. Stale handles are dropped.
		// Appends the body handles of every edited constraint to bodiesToWake.
		virtual void flushCommands(const BodySoA& bodies, std::vector<Handle>& bodiesToWake) = 0;

		// Binds data views and replans if this type changed.
		virtual void prepare(BodySoA& bodies, ScratchPool& scratchPool) = 0;

		// Body pairs of the Active range. Element i is constraint index range(Active).begin + i.
		virtual std::span<const DensePair> getActiveEdges() const = 0;

		virtual IConstraintSolver& getSolver() noexcept = 0;

		virtual size_t getCount() const noexcept = 0;
		virtual size_t getSoAMemoryUsage() const noexcept = 0;
		virtual void collectSolverMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const = 0;

		virtual ConstraintType getType() const noexcept = 0;
		virtual const char* getName() const noexcept = 0;
	};

	using ConstraintSystemArray = std::array<IConstraintSystem*, static_cast<size_t>(ConstraintType::COUNT)>;

	template<ConstraintType Type, class SoA, class Viewer, class Solver, class Derived>
	class ConstraintSystemBase : public IConstraintSystem
	{
	public:
		static constexpr ConstraintType TYPE = Type;
	protected:
		SoA soa;
		Solver solver;
		std::vector<ConstraintCommand> commands;

		template<class CommandType>
		void pushCommand(CommandType type, Handle handle, const Vec3& value)
		{
			commands.push_back({ static_cast<uint8_t>(type), handle, value });
		}

		// Calls apply(command, denseIndex) for each live handle and reports the touched bodies.
		template<class Function>
		void flushImpl(const BodySoA& bodies, std::vector<Handle>& bodiesToWake, Function&& apply)
		{
			for (const ConstraintCommand& command : commands)
			{
				const DenseIndex constraintIndex = soa.indexOf(command.handle);
				if (constraintIndex == Handle::NULL_DENSE_INDEX)
				{
					continue;
				}
				apply(command, constraintIndex);

				const DensePair pair = soa.bodyIndexPair[constraintIndex];
				bodiesToWake.push_back(bodies.handleAtUnchecked(pair.a));
				bodiesToWake.push_back(bodies.handleAtUnchecked(pair.b));
			}
			commands.clear();
		}

		// Normalizes in place; false if the axis is (near) zero-length.
		static bool normalizeAxis(Vec3& axis) noexcept
		{
			const Real lengthSquared = glm::dot(axis, axis);
			if (!(lengthSquared > Real(1e-12)))
			{
				return false;
			}
			axis /= glm::sqrt(lengthSquared);
			return true;
		}

		// Normalized axis, or (1, 0, 0) if zero-length.
		static Vec3 sanitizeAxis(Vec3 axis) noexcept
		{
			return normalizeAxis(axis) ? axis : Vec3(1, 0, 0);
		}

		// Appends a constraint (body indices first in args). Returns its dense index.
		template<class... Args>
		DenseIndex createImpl(Args&&... args)
		{
			return static_cast<DenseIndex>(soa.append(std::forward<Args>(args)...));
		}
	public:
		IndexRange range(ConstraintGroup group) const noexcept final { return soa.range(group); }
		ConstraintGroup groupOf(DenseIndex index) const noexcept final { return soa.groupOf(index); }
		GroupRanges<ConstraintGroup>& groups() noexcept final { return soa.groups; }
		void markSoAChanged() noexcept final { soa.wasSoAChanged = true; }

		void swap(DenseIndex indexA, DenseIndex indexB) final { soa.swap(indexA, indexB); }
		void popBack() final { soa.popBack(); }

		void getBodyIndices(DenseIndex index, DenseIndex& bodyIndexA, DenseIndex& bodyIndexB) const noexcept final
		{
			const DensePair pair = soa.bodyIndexPair[index];
			bodyIndexA = pair.a;
			bodyIndexB = pair.b;
		}

		void remapBodyIndex(DenseIndex index, DenseIndex oldBodyIndex, DenseIndex newBodyIndex) final
		{
			if (index >= soa.getCount()) [[unlikely]]
			{
				return;
			}

			DensePair& pair = soa.bodyIndexPair[index];
			if (pair.a == oldBodyIndex)
			{
				pair.a = newBodyIndex;
			}
			if (pair.b == oldBodyIndex)
			{
				pair.b = newBodyIndex;
			}
			if (index >= soa.groups.starts[size_t(ConstraintGroup::Active)])
			{
				soa.wasSoAChanged = true;
			}
		}

		void prepare(BodySoA& bodies, ScratchPool& scratchPool) final
		{
			solver.setDataViewers(bodies, Viewer(soa, soa.range(ConstraintGroup::Active)));
			solver.prepare(soa.wasSoAChanged, scratchPool);
			soa.wasSoAChanged = false;
		}

		std::span<const DensePair> getActiveEdges() const final
		{
			const IndexRange active = soa.range(ConstraintGroup::Active);
			return std::span<const DensePair>(soa.bodyIndexPair.data() + active.begin, active.end - active.begin);
		}

		IConstraintSolver& getSolver() noexcept final { return solver; }

		Viewer getViewer() const noexcept { return Viewer(soa); }

		bool isValid(Handle handle) const noexcept { return soa.indexOf(handle) != Handle::NULL_DENSE_INDEX; }
		DenseIndex indexOf(Handle handle) const noexcept final { return soa.indexOf(handle); }

		// nullopt if stale. Derived provides getDataAt.
		auto getData(Handle handle, const BodySoA& bodies) const noexcept
		{
			return static_cast<const Derived&>(*this).getDataAt(soa.indexOf(handle), bodies);
		}

		Handle handleAtUnchecked(DenseIndex index) const noexcept { return soa.handleAtUnchecked(index); }

		size_t getCount() const noexcept final { return soa.getCount(); }
		size_t getSoAMemoryUsage() const noexcept final { return soa.getMemoryUsage(); }
		void collectSolverMemoryUsage(MemoryUsageTracking& memoryTracking, uint32_t parentNodeIndex) const final { solver.collectMemoryUsage(memoryTracking, parentNodeIndex); }

		ConstraintType getType() const noexcept final { return Type; }
	};
}
