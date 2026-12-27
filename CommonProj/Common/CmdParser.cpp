#include "CmdParser.h"

namespace PS_AGONY_COMMON
{
	bool CmdParser::parse(int argc, char* argv[])
	{
		if (argc < 0 || (argc > 0 && argv == nullptr))
		{
			std::cerr << "Error: invalid argument array.\n";
			return false;
		}

		bool success = true;

		for (int index = 0; index < argc; index++)
		{
			if (argv[index] == nullptr)
			{
				std::cerr << "Error: null argument at index " << index << ".\n";
				success = false;
				continue;
			}

			const std::string_view arg = argv[index];

			// Support --option=value.
			const std::size_t equals = arg.find('=');
			const bool hasInlineValue = equals != std::string_view::npos;

			const std::string_view name = hasInlineValue ? arg.substr(0, equals) : arg;

			// Find option.
			const auto it = options.find(name);

			if (it == options.end())
			{
				std::cerr << "Warning: unknown argument '" << arg << "'.\n";
				success = false;
				continue;
			}

			const Option& option = it->second;

			// Flags.
			if (option.isFlag)
			{
				if (hasInlineValue)
				{
					std::cerr << "Error: flag '" << name << "' does not take a value.\n";

					success = false;
					continue;
				}

				*static_cast<bool*>(option.target) = true;
				continue;
			}

			// Value arguments.
			std::string_view raw;

			if (hasInlineValue)
			{
				raw = arg.substr(equals + 1);
			}
			else if (!takeValue(argc, argv, index, name, raw))
			{
				success = false;
				continue;
			}

			// Parse value.
			if (!option.parse(raw, option.target))
			{
				std::cerr << "Error: invalid " << option.typeName
					<< " value '" << raw
					<< "' for '" << name << "'.\n";

				success = false;
			}
		}

		return success;
	}

	bool CmdParser::parse(std::span<char*> args)
	{
		if (args.size() > std::numeric_limits<int>::max())
		{
			std::cerr << "Error: too many command-line arguments.\n";
			return false;
		}

		return parse(static_cast<int>(args.size()), args.data());
	}

	bool CmdParser::takeValue(int argc, char* argv[], int& index, std::string_view flag, std::string_view& out)
	{
		if (index + 1 >= argc || argv[index + 1] == nullptr)
		{
			std::cerr << "Error: missing value for '" << flag << "'\n";
			return false;
		}

		const std::string_view next = argv[index + 1];

		// Detect another registered option instead of
		// accidentally consuming it as the current value.
		const std::size_t equals = next.find('=');
		const std::string_view nextName = next.substr(0, equals);

		if (options.find(nextName) != options.end())
		{
			std::cerr << "Error: missing value for '"
				<< flag << "' before '"
				<< nextName << "'\n";
			return false;
		}

		out = next;
		++index;

		return true;
	}
}
