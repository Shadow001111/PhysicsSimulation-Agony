#pragma once

#include "RecorderSettings.h"

#include <atomic>
#include <condition_variable>
#include <cstddef>
#include <cstdint>
#include <deque>
#include <mutex>
#include <optional>
#include <thread>
#include <vector>

namespace PS_AGONY_COMMON::Video
{
	struct CursorSample
	{
		void* handle = nullptr;
		int positionX = 0;
		int positionY = 0;
	};

	// Cursor of the active window of the calling thread, in client coordinates.
	CursorSample sampleCursor();

	struct VideoFrame
	{
		std::vector<std::byte> pixels; // BGRA, bottom-up.
		CursorSample cursor;
		int64_t repeatCount = 1;
	};

	// Pipes raw frames to an FFmpeg process from a writer thread.
	class FfmpegEncoder
	{
	public:
		FfmpegEncoder() = default;
		~FfmpegEncoder();

		FfmpegEncoder(const FfmpegEncoder&) = delete;
		FfmpegEncoder& operator=(const FfmpegEncoder&) = delete;

		bool start(const RecorderSettings& settings, const std::filesystem::path& outputPath, int width, int height, std::string& errorMessage);

		// Empty when the encoder can't keep up.
		std::optional<VideoFrame> acquireFrame();
		void submitFrame(VideoFrame&& frame);

		// Doesn't block, remaining frames are flushed by the writer thread.
		void finish();

		bool isBusy() const { return busy; }
		bool hasFailed() const { return failed; }

	private:
		void writeFrames(int width, int height);

		static constexpr size_t MAX_FRAMES = 8;

		std::mutex mutex;
		std::condition_variable frameAvailable;
		std::deque<VideoFrame> queuedFrames;
		std::vector<VideoFrame> freeFrames;
		size_t allocatedFrames = 0;
		bool finishRequested = false;

		std::atomic<bool> busy = false;
		std::atomic<bool> failed = false;

		void* processHandle = nullptr;
		void* inputPipe = nullptr;

		std::jthread writerThread;
	};
}
