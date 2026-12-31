#pragma once

#include <atomic>
#include <filesystem>
#include <mutex>
#include <optional>
#include <thread>

namespace PS_AGONY_COMMON::Video
{
	std::filesystem::path defaultVideoDirectory();

	// Native save dialog running on its own thread.
	class SaveDialog
	{
	public:
		void open(const std::filesystem::path& directory, const std::filesystem::path& fileName);
		bool isOpen() const { return opened; }

		// Selected path, returned once.
		std::optional<std::filesystem::path> takeResult();

	private:
		std::mutex mutex;
		std::optional<std::filesystem::path> result;
		std::atomic<bool> opened = false;
		std::jthread thread;
	};
}
