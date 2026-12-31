#pragma once

#include <filesystem>
#include <string>

namespace PS_AGONY_COMMON::Video
{
	enum class VideoCodec : int
	{
		H264Nvenc,
		HevcNvenc,
		Av1Nvenc,
		H264Software
	};

	enum class VideoContainer : int
	{
		Mp4,
		Mkv
	};

	struct RecorderSettings
	{
		// Strings are UTF-8.
		std::string outputDirectory;
		std::string fileName = "recording";
		std::string ffmpegPath; // Empty: bundled executable, then PATH.
		std::string extraArguments;

		VideoCodec codec = VideoCodec::H264Nvenc;
		VideoContainer container = VideoContainer::Mp4;

		int framesPerSecond = 60;
		int quality = 19; // CQ or CRF, lower is better.
		int nvencPreset = 5; // p1 - p7.
		int softwarePreset = 4;
		int scalePercent = 100;
		int toggleKey = 9; // Offset from F1.

		bool lossless = false;
		bool fullChroma = false;
		bool includeInterface = true;
		bool includeCursor = true;
		bool appendTimestamp = true;
	};

	inline std::filesystem::path pathFromUtf8(const std::string& text)
	{
		return std::filesystem::path(std::u8string(text.begin(), text.end()));
	}

	inline std::string pathToUtf8(const std::filesystem::path& path)
	{
		const std::u8string text = path.u8string();
		return std::string(text.begin(), text.end());
	}
}
