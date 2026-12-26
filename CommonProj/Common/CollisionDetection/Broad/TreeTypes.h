#pragma once
#include <cstdint>

namespace PS_AGONY_COMMON
{
	enum class BvhTreeType : uint8_t
	{
		Dynamic,
		Static,
		Sleeping,
		COUNT
	};

	struct TreePair
	{
		BvhTreeType first, second;
	};

	enum class BvhTreeTypeFlag : uint8_t
	{
		None = 0,
		Dynamic = 1 << size_t(BvhTreeType::Dynamic),
		Static = 1 << size_t(BvhTreeType::Static),
		Sleeping = 1 << size_t(BvhTreeType::Sleeping),
		All = (1 << size_t(BvhTreeType::COUNT)) - 1
	};

	constexpr BvhTreeTypeFlag operator|(BvhTreeTypeFlag a, BvhTreeTypeFlag b) noexcept
	{
		return static_cast<BvhTreeTypeFlag>(static_cast<uint8_t>(a) | static_cast<uint8_t>(b));
	}

	// With 'tree' at the end. Because used for memory collection.
	constexpr const char* treeTypeToString(BvhTreeType type) noexcept
	{
		switch (type)
		{
		case BvhTreeType::Dynamic: return "Dynamic tree";
		case BvhTreeType::Static: return "Static tree";
		case BvhTreeType::Sleeping: return "Sleeping tree";
		default: [[unlikely]] return "Unknown tree";
		}
	}
}