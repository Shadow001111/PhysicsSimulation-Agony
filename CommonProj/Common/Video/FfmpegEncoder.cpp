#include "FfmpegEncoder.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#ifndef WIN32_LEAN_AND_MEAN
#define WIN32_LEAN_AND_MEAN
#endif
#include <windows.h>

#include <algorithm>
#include <array>
#include <cstring>
#include <format>

#pragma comment(lib, "user32.lib")
#pragma comment(lib, "gdi32.lib")

namespace PS_AGONY_COMMON::Video
{
	namespace
	{
		// Draws the system cursor on top of bottom-up BGRA frames.
		class CursorPainter
		{
		public:
			CursorPainter(int width, int height)
			{
				BITMAPINFO bitmapInfo{};
				bitmapInfo.bmiHeader.biSize = sizeof(BITMAPINFOHEADER);
				bitmapInfo.bmiHeader.biWidth = width;
				bitmapInfo.bmiHeader.biHeight = height;
				bitmapInfo.bmiHeader.biPlanes = 1;
				bitmapInfo.bmiHeader.biBitCount = 32;
				bitmapInfo.bmiHeader.biCompression = BI_RGB;

				deviceContext = CreateCompatibleDC(nullptr);
				bitmap = CreateDIBSection(deviceContext, &bitmapInfo, DIB_RGB_COLORS, &bitmapPixels, nullptr, 0);
				if (bitmap)
				{
					previousBitmap = SelectObject(deviceContext, bitmap);
				}
			}

			~CursorPainter()
			{
				if (bitmap)
				{
					SelectObject(deviceContext, previousBitmap);
					DeleteObject(bitmap);
				}
				DeleteDC(deviceContext);
			}

			CursorPainter(const CursorPainter&) = delete;
			CursorPainter& operator=(const CursorPainter&) = delete;

			void paint(VideoFrame& frame)
			{
				if (!bitmap || !frame.cursor.handle)
				{
					return;
				}

				std::memcpy(bitmapPixels, frame.pixels.data(), frame.pixels.size());
				DrawIconEx(deviceContext, frame.cursor.positionX, frame.cursor.positionY, static_cast<HICON>(frame.cursor.handle), 0, 0, 0, nullptr, DI_NORMAL);
				GdiFlush();
				std::memcpy(frame.pixels.data(), bitmapPixels, frame.pixels.size());
			}

		private:
			HDC deviceContext = nullptr;
			HBITMAP bitmap = nullptr;
			HGDIOBJ previousBitmap = nullptr;
			void* bitmapPixels = nullptr;
		};

		std::filesystem::path findExecutable(const RecorderSettings& settings)
		{
			if (!settings.ffmpegPath.empty())
			{
				return pathFromUtf8(settings.ffmpegPath);
			}

			std::array<wchar_t, 32768> modulePath{};
			GetModuleFileNameW(nullptr, modulePath.data(), static_cast<DWORD>(modulePath.size()));
			const std::filesystem::path bundled = std::filesystem::path(modulePath.data()).parent_path() / "ffmpeg" / "ffmpeg.exe";

			std::error_code error;
			return std::filesystem::exists(bundled, error) ? bundled : std::filesystem::path("ffmpeg.exe");
		}

		std::wstring codecArguments(const RecorderSettings& settings)
		{
			constexpr std::array<const wchar_t*, 9> softwarePresets
			{
				L"ultrafast", L"superfast", L"veryfast", L"faster", L"fast", L"medium", L"slow", L"slower", L"veryslow"
			};

			if (settings.codec == VideoCodec::H264Software)
			{
				const wchar_t* preset = softwarePresets[std::clamp(settings.softwarePreset, 0, 8)];
				const std::wstring rate = settings.lossless ? L"-qp 0" : std::format(L"-crf {}", settings.quality);
				return std::format(L"-c:v libx264 -preset {} {}", preset, rate);
			}

			std::wstring arguments;
			switch (settings.codec)
			{
			case VideoCodec::HevcNvenc:
				arguments = L"-c:v hevc_nvenc -tag:v hvc1";
				if (settings.fullChroma)
				{
					arguments += L" -profile:v rext";
				}
				break;
			case VideoCodec::Av1Nvenc:
				arguments = L"-c:v av1_nvenc";
				break;
			default:
				arguments = L"-c:v h264_nvenc";
				if (settings.fullChroma)
				{
					arguments += L" -profile:v high444p";
				}
				break;
			}

			arguments += std::format(L" -preset p{}", settings.nvencPreset);

			if (settings.lossless && settings.codec != VideoCodec::Av1Nvenc)
			{
				arguments += L" -tune lossless";
			}
			else
			{
				arguments += std::format(L" -tune hq -rc vbr -cq {} -b:v 0", settings.quality);
			}
			return arguments;
		}

		std::wstring buildCommandLine(const RecorderSettings& settings, const std::filesystem::path& outputPath, int width, int height)
		{
			const bool fullChroma = settings.fullChroma && settings.codec != VideoCodec::Av1Nvenc;

			std::wstring commandLine = std::format(
				L"\"{}\" -hide_banner -loglevel warning -y -f rawvideo -pixel_format bgra -video_size {}x{} -framerate {} -i pipe:0",
				findExecutable(settings).wstring(), width, height, settings.framesPerSecond
			);

			// Flip and round to even dimensions.
			commandLine += std::format(
				L" -vf \"vflip,scale=trunc(iw*{0}/200)*2:trunc(ih*{0}/200)*2:flags=lanczos:out_color_matrix=bt709:out_range=tv,format={1}\"",
				settings.scalePercent, fullChroma ? L"yuv444p" : L"yuv420p"
			);

			commandLine += L" " + codecArguments(settings);
			commandLine += L" -colorspace bt709 -color_primaries bt709 -color_trc bt709 -color_range tv";

			if (settings.container == VideoContainer::Mp4)
			{
				commandLine += L" -movflags +faststart";
			}

			if (!settings.extraArguments.empty())
			{
				commandLine += L" " + pathFromUtf8(settings.extraArguments).wstring();
			}

			commandLine += std::format(L" \"{}\"", outputPath.wstring());
			return commandLine;
		}

		bool writeAll(HANDLE pipe, const std::byte* data, size_t size)
		{
			while (size > 0)
			{
				DWORD written = 0;
				if (!WriteFile(pipe, data, static_cast<DWORD>(size), &written, nullptr))
				{
					return false;
				}
				data += written;
				size -= written;
			}
			return true;
		}
	}

	CursorSample sampleCursor()
	{
		CursorSample sample;

		const HWND window = GetActiveWindow();
		CURSORINFO cursorInfo{ .cbSize = sizeof(CURSORINFO) };
		if (!window || !GetCursorInfo(&cursorInfo) || cursorInfo.flags != CURSOR_SHOWING || !cursorInfo.hCursor)
		{
			return sample;
		}

		ICONINFO iconInfo{};
		if (!GetIconInfo(cursorInfo.hCursor, &iconInfo))
		{
			return sample;
		}

		POINT position = cursorInfo.ptScreenPos;
		ScreenToClient(window, &position);

		sample.handle = cursorInfo.hCursor;
		sample.positionX = position.x - static_cast<int>(iconInfo.xHotspot);
		sample.positionY = position.y - static_cast<int>(iconInfo.yHotspot);

		DeleteObject(iconInfo.hbmMask);
		if (iconInfo.hbmColor)
		{
			DeleteObject(iconInfo.hbmColor);
		}
		return sample;
	}

	FfmpegEncoder::~FfmpegEncoder()
	{
		finish();
	}

	bool FfmpegEncoder::start(const RecorderSettings& settings, const std::filesystem::path& outputPath, int width, int height, std::string& errorMessage)
	{
		if (busy)
		{
			errorMessage = "Previous recording is still being saved.";
			return false;
		}
		if (writerThread.joinable())
		{
			writerThread.join();
		}

		SECURITY_ATTRIBUTES inheritable{ .nLength = sizeof(SECURITY_ATTRIBUTES), .lpSecurityDescriptor = nullptr, .bInheritHandle = TRUE };

		HANDLE readPipe = nullptr;
		HANDLE writePipe = nullptr;
		if (!CreatePipe(&readPipe, &writePipe, &inheritable, static_cast<DWORD>(width) * height * 4))
		{
			errorMessage = "Failed to create pipe.";
			return false;
		}
		SetHandleInformation(writePipe, HANDLE_FLAG_INHERIT, 0);

		const std::filesystem::path logPath = outputPath.parent_path() / "ffmpeg.log";
		const HANDLE logFile = CreateFileW(logPath.c_str(), GENERIC_WRITE, FILE_SHARE_READ, &inheritable, CREATE_ALWAYS, FILE_ATTRIBUTE_NORMAL, nullptr);

		STARTUPINFOW startupInfo{};
		startupInfo.cb = sizeof(STARTUPINFOW);
		startupInfo.dwFlags = STARTF_USESTDHANDLES;
		startupInfo.hStdInput = readPipe;
		startupInfo.hStdOutput = logFile;
		startupInfo.hStdError = logFile;

		PROCESS_INFORMATION processInfo{};
		std::wstring commandLine = buildCommandLine(settings, outputPath, width, height);
		const BOOL created = CreateProcessW(nullptr, commandLine.data(), nullptr, nullptr, TRUE, CREATE_NO_WINDOW, nullptr, nullptr, &startupInfo, &processInfo);

		CloseHandle(readPipe);
		if (logFile != INVALID_HANDLE_VALUE)
		{
			CloseHandle(logFile);
		}

		if (!created)
		{
			CloseHandle(writePipe);
			errorMessage = "Failed to start FFmpeg.";
			return false;
		}
		CloseHandle(processInfo.hThread);

		processHandle = processInfo.hProcess;
		inputPipe = writePipe;
		finishRequested = false;
		failed = false;
		busy = true;

		// Resolution may differ from the previous recording.
		queuedFrames.clear();
		freeFrames.clear();
		allocatedFrames = 0;

		writerThread = std::jthread([this, width, height] { writeFrames(width, height); });
		return true;
	}

	std::optional<VideoFrame> FfmpegEncoder::acquireFrame()
	{
		const std::scoped_lock lock(mutex);

		if (!freeFrames.empty())
		{
			VideoFrame frame = std::move(freeFrames.back());
			freeFrames.pop_back();
			return frame;
		}
		if (allocatedFrames < MAX_FRAMES)
		{
			allocatedFrames++;
			return VideoFrame{};
		}
		return std::nullopt;
	}

	void FfmpegEncoder::submitFrame(VideoFrame&& frame)
	{
		{
			const std::scoped_lock lock(mutex);
			queuedFrames.push_back(std::move(frame));
		}
		frameAvailable.notify_one();
	}

	void FfmpegEncoder::finish()
	{
		{
			const std::scoped_lock lock(mutex);
			finishRequested = true;
		}
		frameAvailable.notify_one();
	}

	void FfmpegEncoder::writeFrames(int width, int height)
	{
		CursorPainter cursorPainter(width, height);

		while (!failed)
		{
			VideoFrame frame;
			{
				std::unique_lock lock(mutex);
				frameAvailable.wait(lock, [this] { return finishRequested || !queuedFrames.empty(); });
				if (queuedFrames.empty())
				{
					break;
				}
				frame = std::move(queuedFrames.front());
				queuedFrames.pop_front();
			}

			cursorPainter.paint(frame);

			for (int64_t repeat = 0; repeat < frame.repeatCount; repeat++)
			{
				if (!writeAll(inputPipe, frame.pixels.data(), frame.pixels.size()))
				{
					failed = true;
					break;
				}
			}

			const std::scoped_lock lock(mutex);
			freeFrames.push_back(std::move(frame));
		}

		// Closing the pipe ends the stream.
		CloseHandle(inputPipe);
		WaitForSingleObject(processHandle, INFINITE);

		DWORD exitCode = 0;
		if (!GetExitCodeProcess(processHandle, &exitCode) || exitCode != 0)
		{
			failed = true;
		}

		CloseHandle(processHandle);
		inputPipe = nullptr;
		processHandle = nullptr;
		busy = false;
	}
}
