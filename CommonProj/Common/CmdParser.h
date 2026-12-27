#include <charconv>
#include <cstdint>
#include <iostream>
#include <span>
#include <string>
#include <string_view>
#include <type_traits>
#include <unordered_map>

namespace PS_AGONY_COMMON
{
	struct StringHash
	{
		using is_transparent = void;

		std::size_t operator()(std::string_view sv) const noexcept
		{
			return std::hash<std::string_view>{}(sv);
		}
	};

	struct StringEqual
	{
		using is_transparent = void;

		bool operator()(std::string_view lhs, std::string_view rhs) const noexcept
		{
			return lhs == rhs;
		}
	};

	class CmdParser
	{
		using ParseFn = bool (*)(std::string_view, void*);

		struct Option
		{
			void* target = nullptr;
			ParseFn parse = nullptr;
			bool isFlag = false;
			std::string_view typeName;
		};

		using Cont = std::unordered_map<
			std::string,
			Option,
			StringHash,
			StringEqual
		>;

		Cont options;
	public:
		void reset()
		{
			options.clear();
		}

		bool addFlag(std::string_view name, bool& reference)
		{
			return addOption(
				name,
				Option{ &reference, nullptr, true, "flag" }
			);
		}

		// Generic value registration.
		template<typename T>
		bool addValue(std::string_view name, T& reference)
		{
			static_assert(
				std::is_same_v<T, std::string> ||
				(std::is_integral_v<T> && !std::is_same_v<T, bool>) ||
				std::is_floating_point_v<T>,
				"Unsupported CmdParser type"
				);

			return addOption(
				name,
				Option{
					&reference,
					&parseValue<T>,
					false,
					getTypeName<T>()
				});
		}

		// Convenient registration methods.

		bool addU32(std::string_view name, uint32_t& reference)
		{
			return addValue(name, reference);
		}

		bool addU64(std::string_view name, uint64_t& reference)
		{
			return addValue(name, reference);
		}

		bool addFloat(std::string_view name, float& reference)
		{
			return addValue(name, reference);
		}

		bool addDouble(std::string_view name, double& reference)
		{
			return addValue(name, reference);
		}

		bool addString(std::string_view name, std::string& reference)
		{
			return addValue(name, reference);
		}

		// Expects only arguments, without argv[0].
		bool parse(int argc, char* argv[]);

		bool parse(std::span<char*> args);
	private:
		bool addOption(std::string_view name, Option option)
		{
			if (name.empty())
			{
				std::cerr << "Error: option name cannot be empty\n";
				return false;
			}

			const bool inserted = options.emplace(std::string(name), option).second;

			if (!inserted)
			{
				std::cerr << "Error: duplicate option '" << name << "'\n";
				return false;
			}

			return true;
		}

		// Generic value parser.
		template<typename T>
		static bool parseValue(std::string_view text, void* target)
		{
			// String.
			if constexpr (std::is_same_v<T, std::string>)
			{
				*static_cast<std::string*>(target) = text;
				return true;
			}

			// Integer.
			else if constexpr (std::is_integral_v<T>)
			{
				if (text.empty())
				{
					return false;
				}

				T value{};

				const auto result = std::from_chars(
					text.data(),
					text.data() + text.size(),
					value,
					10
				);

				if (result.ec != std::errc{} || result.ptr != text.data() + text.size())
				{
					return false;
				}

				*static_cast<T*>(target) = value;
				return true;
			}

			// Floating point.
			else if constexpr (std::is_floating_point_v<T>)
			{
				if (text.empty())
				{
					return false;
				}

				T value{};

				const auto result = std::from_chars(
					text.data(),
					text.data() + text.size(),
					value,
					std::chars_format::general
				);

				if (result.ec != std::errc{} ||
					result.ptr != text.data() + text.size() ||
					!std::isfinite(value)
					)
				{
					return false;
				}

				*static_cast<T*>(target) = value;
				return true;
			}
		}

		template<typename T>
		static constexpr std::string_view getTypeName()
		{
			if constexpr (std::is_same_v<T, std::string>)
			{
				return "string";
			}
			else if constexpr (std::is_floating_point_v<T>)
			{
				if constexpr (std::is_same_v<T, float>)
					return "float";
				else if constexpr (std::is_same_v<T, double>)
					return "double";
				else
					return "floating-point";
			}
			else if constexpr (std::is_unsigned_v<T>)
			{
				return "unsigned integer";
			}
			else
			{
				return "integer";
			}
		}

		bool takeValue(
			int argc,
			char* argv[],
			int& index,
			std::string_view flag,
			std::string_view& out
		);
	};
}
