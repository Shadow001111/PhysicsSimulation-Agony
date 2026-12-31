#pragma once

#include "BaseRenderer.h"

#include <functional>
#include <memory>
#include <optional>
#include <utility>
#include <vector>

namespace PS_AGONY_RENDER
{
	// Renderers are created on first activation and live until destroyed.
	// Requests take effect in applyRequests(). The first added renderer is active by default.
	template<class FrameContext>
	class RendererSlots
	{
	public:
		using Renderer = BaseRenderer<FrameContext>;
		using Factory = std::function<std::unique_ptr<Renderer>()>;

		// 'name' must outlive the slots.
		void add(const char* name, Factory factory)
		{
			slots.push_back({ name, std::move(factory), nullptr });
		}

		void requestActivate(size_t index) noexcept
		{
			requestedIndex = index;
		}

		// Ignored for the active renderer.
		void requestDestroy(size_t index) noexcept
		{
			destroyIndex = index;
		}

		void applyRequests()
		{
			Slot& requested = slots[requestedIndex];
			if (!requested.renderer)
			{
				requested.renderer = requested.factory();
				requested.renderer->init();
			}
			activeIndex = requestedIndex;

			if (destroyIndex && *destroyIndex != activeIndex)
			{
				slots[*destroyIndex].renderer.reset();
			}
			destroyIndex.reset();
		}

		[[nodiscard]] Renderer& getActive() noexcept { return *slots[activeIndex].renderer; }
		[[nodiscard]] size_t getActiveIndex() const noexcept { return activeIndex; }
		[[nodiscard]] size_t getCount() const noexcept { return slots.size(); }
		[[nodiscard]] const char* getName(size_t index) const noexcept { return slots[index].name; }
		[[nodiscard]] bool isCreated(size_t index) const noexcept { return slots[index].renderer != nullptr; }

		[[nodiscard]] size_t getMemoryUsage() const noexcept
		{
			size_t total = 0;
			for (const Slot& slot : slots)
			{
				if (slot.renderer)
				{
					total += slot.renderer->getMemoryUsage();
				}
			}
			return total;
		}
	private:
		struct Slot
		{
			const char* name;
			Factory factory;
			std::unique_ptr<Renderer> renderer;
		};

		std::vector<Slot> slots;
		std::optional<size_t> destroyIndex;
		size_t activeIndex = 0;
		size_t requestedIndex = 0;
	};
}
