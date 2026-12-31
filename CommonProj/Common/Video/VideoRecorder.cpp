#include "VideoRecorder.h"

#include "Ecstasy/Graphics/WindowManager.h"

#include <cstring>
#include <ctime>
#include <format>

namespace PS_AGONY_COMMON::Video
{
	VideoRecorder::VideoRecorder()
	{
		settings.outputDirectory = pathToUtf8(defaultVideoDirectory());
	}

	VideoRecorder::~VideoRecorder()
	{
		stop();
	}

	void VideoRecorder::captureScene(int width, int height)
	{
		const RecorderSettings& current = recording ? activeSettings : settings;
		if (!current.includeInterface)
		{
			capture(width, height);
		}
	}

	void VideoRecorder::captureInterface(int width, int height)
	{
		const RecorderSettings& current = recording ? activeSettings : settings;
		if (current.includeInterface)
		{
			capture(width, height);
		}
	}

	void VideoRecorder::capture(int width, int height)
	{
		if (startRequested)
		{
			startRequested = false;
			start(width, height);
		}
		if (!recording)
		{
			return;
		}

		if (width != frameWidth || height != frameHeight)
		{
			stop();
			statusMessage = "Stopped: window was resized.";
			return;
		}
		if (encoder.hasFailed())
		{
			stop();
			return;
		}

		while (collectReadback(false))
		{
		}

		const std::chrono::duration<double> elapsed = std::chrono::steady_clock::now() - startTime;
		const int64_t dueFrames = static_cast<int64_t>(elapsed.count() * activeSettings.framesPerSecond) + 1;
		if (dueFrames <= scheduledFrames)
		{
			return;
		}

		if (pendingReadbacks == READBACK_COUNT && !collectReadback(true))
		{
			return;
		}

		readPixels(dueFrames - scheduledFrames);
		scheduledFrames = dueFrames;
	}

	void VideoRecorder::start(int width, int height)
	{
		activeSettings = settings;
		outputPath = makeOutputPath();

		std::error_code error;
		std::filesystem::create_directories(outputPath.parent_path(), error);

		if (!encoder.start(activeSettings, outputPath, width, height, statusMessage))
		{
			return;
		}

		frameWidth = width;
		frameHeight = height;

		const GLsizeiptr size = static_cast<GLsizeiptr>(width) * height * 4;
		constexpr GLbitfield mapFlags = GL_MAP_READ_BIT | GL_MAP_PERSISTENT_BIT | GL_MAP_COHERENT_BIT;

		for (Readback& readback : readbacks)
		{
			glCreateBuffers(1, &readback.buffer);
			glNamedBufferStorage(readback.buffer, size, nullptr, mapFlags | GL_CLIENT_STORAGE_BIT);
			readback.mapped = static_cast<const std::byte*>(glMapNamedBufferRange(readback.buffer, 0, size, mapFlags));
		}

		oldestReadback = 0;
		pendingReadbacks = 0;
		scheduledFrames = 0;
		droppedRepeats = 0;
		startTime = std::chrono::steady_clock::now();
		recording = true;
		statusMessage.clear();
	}

	void VideoRecorder::stop()
	{
		startRequested = false;
		if (!recording)
		{
			return;
		}
		recording = false;

		while (collectReadback(true))
		{
		}
		encoder.finish();

		for (Readback& readback : readbacks)
		{
			if (readback.fence)
			{
				glDeleteSync(static_cast<GLsync>(readback.fence));
			}
			glUnmapNamedBuffer(readback.buffer);
			glDeleteBuffers(1, &readback.buffer);
			readback = {};
		}
		pendingReadbacks = 0;
	}

	void VideoRecorder::readPixels(int64_t repeatCount)
	{
		Readback& readback = readbacks[(oldestReadback + pendingReadbacks) % READBACK_COUNT];

		GLint previousFramebuffer = 0;
		glGetIntegerv(GL_READ_FRAMEBUFFER_BINDING, &previousFramebuffer);

		glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
		glReadBuffer(GL_BACK);
		glBindBuffer(GL_PIXEL_PACK_BUFFER, readback.buffer);
		glReadPixels(0, 0, frameWidth, frameHeight, GL_BGRA, GL_UNSIGNED_BYTE, nullptr);
		glBindBuffer(GL_PIXEL_PACK_BUFFER, 0);
		glBindFramebuffer(GL_READ_FRAMEBUFFER, previousFramebuffer);

		readback.fence = glFenceSync(GL_SYNC_GPU_COMMANDS_COMPLETE, 0);
		readback.cursor = activeSettings.includeCursor ? sampleCursor() : CursorSample{};
		readback.repeatCount = repeatCount;
		pendingReadbacks++;
	}

	bool VideoRecorder::collectReadback(bool wait)
	{
		if (pendingReadbacks == 0)
		{
			return false;
		}

		Readback& readback = readbacks[oldestReadback];
		const GLsync fence = static_cast<GLsync>(readback.fence);
		const GLenum status = glClientWaitSync(fence, wait ? GL_SYNC_FLUSH_COMMANDS_BIT : 0, wait ? 1'000'000'000ull : 0ull);
		if (status != GL_ALREADY_SIGNALED && status != GL_CONDITION_SATISFIED)
		{
			return false;
		}

		glDeleteSync(fence);
		readback.fence = nullptr;

		if (std::optional<VideoFrame> frame = encoder.acquireFrame())
		{
			frame->pixels.resize(static_cast<size_t>(frameWidth) * frameHeight * 4);
			std::memcpy(frame->pixels.data(), readback.mapped, frame->pixels.size());
			frame->cursor = readback.cursor;
			frame->repeatCount = readback.repeatCount + droppedRepeats;
			droppedRepeats = 0;
			encoder.submitFrame(std::move(*frame));
		}
		else
		{
			// Extend the next frame to keep the video in real time.
			droppedRepeats += readback.repeatCount;
		}

		oldestReadback = (oldestReadback + 1) % READBACK_COUNT;
		pendingReadbacks--;
		return true;
	}

	std::filesystem::path VideoRecorder::makeOutputPath() const
	{
		std::string name = activeSettings.fileName.empty() ? "recording" : activeSettings.fileName;

		if (activeSettings.appendTimestamp)
		{
			const std::time_t now = std::time(nullptr);
			std::tm localTime{};
			localtime_s(&localTime, &now);
			name += std::format(
				"_{:04}-{:02}-{:02}_{:02}-{:02}-{:02}",
				localTime.tm_year + 1900, localTime.tm_mon + 1, localTime.tm_mday,
				localTime.tm_hour, localTime.tm_min, localTime.tm_sec
			);
		}

		const std::filesystem::path directory = pathFromUtf8(activeSettings.outputDirectory);
		const char* extension = activeSettings.container == VideoContainer::Mkv ? ".mkv" : ".mp4";

		std::filesystem::path path = directory / pathFromUtf8(name + extension);
		std::error_code error;
		for (int index = 2; std::filesystem::exists(path, error); index++)
		{
			path = directory / pathFromUtf8(std::format("{}_{}{}", name, index, extension));
		}
		return path;
	}
}
