#pragma once

#include "FfmpegEncoder.h"
#include "RecorderSettings.h"
#include "SaveDialog.h"

#include <array>
#include <chrono>

namespace PS_AGONY_COMMON::Video
{
	// Records the default framebuffer of the current OpenGL context.
	class VideoRecorder
	{
	public:
		VideoRecorder();
		~VideoRecorder();

		VideoRecorder(const VideoRecorder&) = delete;
		VideoRecorder& operator=(const VideoRecorder&) = delete;

		// Stores settings in imgui.ini. Call once, before the first ImGui frame.
		void registerSettings();

		// Panel and hotkey.
		void drawUI();

		// Call before and after ImGui rendering, only one of them captures.
		void captureScene(int width, int height);
		void captureInterface(int width, int height);

		void stop();

	private:
		struct Readback
		{
			unsigned int buffer = 0;
			const std::byte* mapped = nullptr;
			void* fence = nullptr;
			CursorSample cursor;
			int64_t repeatCount = 0;
		};

		void capture(int width, int height);
		void start(int width, int height);
		void readPixels(int64_t repeatCount);
		bool collectReadback(bool wait);
		std::filesystem::path makeOutputPath() const;
		void drawSettings();

		static constexpr size_t READBACK_COUNT = 3;

		RecorderSettings settings;
		RecorderSettings activeSettings; // Snapshot of the current recording.
		FfmpegEncoder encoder;
		SaveDialog saveDialog;

		std::array<Readback, READBACK_COUNT> readbacks{};
		size_t oldestReadback = 0;
		size_t pendingReadbacks = 0;

		std::chrono::steady_clock::time_point startTime;
		int64_t scheduledFrames = 0;
		int64_t droppedRepeats = 0;
		int frameWidth = 0;
		int frameHeight = 0;

		bool startRequested = false;
		bool recording = false;

		std::filesystem::path outputPath;
		std::string statusMessage;
	};
}
