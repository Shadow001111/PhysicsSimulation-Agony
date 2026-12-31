#include "VideoRecorder.h"

#include "imgui.h"
#include "imgui_internal.h"

#include <algorithm>
#include <charconv>
#include <string_view>

namespace PS_AGONY_COMMON::Video
{
	namespace
	{
		template <typename Visitor>
		void visitSettings(RecorderSettings& settings, Visitor&& visit)
		{
			visit("OutputDirectory", settings.outputDirectory);
			visit("FileName", settings.fileName);
			visit("FfmpegPath", settings.ffmpegPath);
			visit("ExtraArguments", settings.extraArguments);
			visit("Codec", settings.codec);
			visit("Container", settings.container);
			visit("FramesPerSecond", settings.framesPerSecond);
			visit("Quality", settings.quality);
			visit("NvencPreset", settings.nvencPreset);
			visit("SoftwarePreset", settings.softwarePreset);
			visit("ScalePercent", settings.scalePercent);
			visit("ToggleKey", settings.toggleKey);
			visit("Lossless", settings.lossless);
			visit("FullChroma", settings.fullChroma);
			visit("IncludeInterface", settings.includeInterface);
			visit("IncludeCursor", settings.includeCursor);
			visit("AppendTimestamp", settings.appendTimestamp);
		}

		void clampSettings(RecorderSettings& settings)
		{
			settings.codec = static_cast<VideoCodec>(std::clamp(static_cast<int>(settings.codec), 0, 3));
			settings.container = static_cast<VideoContainer>(std::clamp(static_cast<int>(settings.container), 0, 1));
			settings.framesPerSecond = std::clamp(settings.framesPerSecond, 1, 240);
			settings.quality = std::clamp(settings.quality, 1, 51);
			settings.nvencPreset = std::clamp(settings.nvencPreset, 1, 7);
			settings.softwarePreset = std::clamp(settings.softwarePreset, 0, 8);
			settings.scalePercent = std::clamp(settings.scalePercent, 10, 200);
			settings.toggleKey = std::clamp(settings.toggleKey, 0, 11);
		}

		void parseValue(std::string_view text, std::string& value)
		{
			value = text;
		}

		template <typename Value>
		void parseValue(std::string_view text, Value& value)
		{
			int number = 0;
			if (std::from_chars(text.data(), text.data() + text.size(), number).ec == std::errc{})
			{
				value = static_cast<Value>(number);
			}
		}

		int resizeString(ImGuiInputTextCallbackData* data)
		{
			if (data->EventFlag == ImGuiInputTextFlags_CallbackResize)
			{
				std::string& text = *static_cast<std::string*>(data->UserData);
				text.resize(data->BufTextLen);
				data->Buf = text.data();
			}
			return 0;
		}

		bool inputString(const char* label, std::string& text, const char* hint = "")
		{
			return ImGui::InputTextWithHint(label, hint, text.data(), text.capacity() + 1, ImGuiInputTextFlags_CallbackResize, resizeString, &text);
		}
	}

	void VideoRecorder::registerSettings()
	{
		ImGuiSettingsHandler handler;
		handler.TypeName = "VideoRecorder";
		handler.TypeHash = ImHashStr(handler.TypeName);
		handler.UserData = &settings;

		handler.ReadOpenFn = [](ImGuiContext*, ImGuiSettingsHandler* self, const char*) -> void*
			{
				return self->UserData;
			};

		handler.ReadLineFn = [](ImGuiContext*, ImGuiSettingsHandler*, void* entry, const char* line)
			{
				const std::string_view text = line;
				const size_t separator = text.find('=');
				if (separator == std::string_view::npos)
				{
					return;
				}

				RecorderSettings& loaded = *static_cast<RecorderSettings*>(entry);
				visitSettings(loaded, [&](std::string_view key, auto& value)
					{
						if (key == text.substr(0, separator))
						{
							parseValue(text.substr(separator + 1), value);
						}
					});
				clampSettings(loaded);
			};

		handler.WriteAllFn = [](ImGuiContext*, ImGuiSettingsHandler* self, ImGuiTextBuffer* buffer)
			{
				buffer->appendf("[%s][Settings]\n", self->TypeName);
				visitSettings(*static_cast<RecorderSettings*>(self->UserData), [&](const char* key, const auto& value)
					{
						if constexpr (std::is_same_v<std::remove_cvref_t<decltype(value)>, std::string>)
						{
							buffer->appendf("%s=%s\n", key, value.c_str());
						}
						else
						{
							buffer->appendf("%s=%d\n", key, static_cast<int>(value));
						}
					});
				buffer->append("\n");
			};

		ImGui::AddSettingsHandler(&handler);
	}

	void VideoRecorder::drawUI()
	{
		if (const auto selected = saveDialog.takeResult())
		{
			settings.outputDirectory = pathToUtf8(selected->parent_path());
			settings.fileName = pathToUtf8(selected->stem());
			settings.container = selected->extension() == ".mkv" ? VideoContainer::Mkv : VideoContainer::Mp4;
			ImGui::MarkIniSettingsDirty();
		}

		bool toggle = ImGui::IsKeyPressed(static_cast<ImGuiKey>(ImGuiKey_F1 + settings.toggleKey), false);

		ImGui::SetNextWindowPos(ImVec2(ImGui::GetIO().DisplaySize.x - 420.0f, 20.0f), ImGuiCond_FirstUseEver);
		ImGui::SetNextWindowSize(ImVec2(400.0f, 0.0f), ImGuiCond_FirstUseEver);
		ImGui::SetNextWindowCollapsed(true, ImGuiCond_FirstUseEver);

		if (ImGui::Begin("Video Recorder"))
		{
			const bool saving = !recording && encoder.isBusy();

			ImGui::BeginDisabled(saving);
			toggle |= ImGui::Button(recording ? "Stop recording" : "Start recording");
			ImGui::EndDisabled();

			if (recording)
			{
				ImGui::SameLine();
				ImGui::Text("%.1f s", static_cast<double>(scheduledFrames) / activeSettings.framesPerSecond);
			}
			else if (saving)
			{
				ImGui::SameLine();
				ImGui::TextUnformatted("Saving...");
			}

			if (!statusMessage.empty())
			{
				ImGui::TextWrapped("%s", statusMessage.c_str());
			}
			if (!recording && encoder.hasFailed())
			{
				ImGui::TextWrapped("FFmpeg failed, see ffmpeg.log in the output folder.");
			}
			if (!outputPath.empty())
			{
				ImGui::TextWrapped("%s", pathToUtf8(outputPath).c_str());
			}

			ImGui::Separator();
			ImGui::BeginDisabled(recording);
			drawSettings();
			ImGui::EndDisabled();
		}
		ImGui::End();

		if (toggle)
		{
			if (recording)
			{
				stop();
			}
			else
			{
				startRequested = !encoder.isBusy();
			}
		}
	}

	void VideoRecorder::drawSettings()
	{
		bool changed = false;

		ImGui::PushItemWidth(-140.0f);

		changed |= inputString("Folder", settings.outputDirectory);
		changed |= inputString("File name", settings.fileName);

		ImGui::BeginDisabled(saveDialog.isOpen());
		if (ImGui::Button("Browse..."))
		{
			const char* extension = settings.container == VideoContainer::Mkv ? ".mkv" : ".mp4";
			saveDialog.open(pathFromUtf8(settings.outputDirectory), pathFromUtf8(settings.fileName + extension));
		}
		ImGui::EndDisabled();

		ImGui::SameLine();
		changed |= ImGui::Checkbox("Timestamp", &settings.appendTimestamp);

		changed |= ImGui::Checkbox("Interface", &settings.includeInterface);
		ImGui::SameLine();
		changed |= ImGui::Checkbox("Cursor", &settings.includeCursor);

		int container = static_cast<int>(settings.container);
		changed |= ImGui::Combo("Container", &container, "MP4\0MKV\0");
		settings.container = static_cast<VideoContainer>(container);

		int codec = static_cast<int>(settings.codec);
		changed |= ImGui::Combo("Codec", &codec, "H.264 (NVENC)\0HEVC (NVENC)\0AV1 (NVENC)\0H.264 (x264)\0");
		settings.codec = static_cast<VideoCodec>(codec);

		changed |= ImGui::SliderInt("FPS", &settings.framesPerSecond, 1, 240, "%d", ImGuiSliderFlags_AlwaysClamp);
		changed |= ImGui::SliderInt("Scale %", &settings.scalePercent, 10, 200, "%d", ImGuiSliderFlags_AlwaysClamp);

		const bool isAv1 = settings.codec == VideoCodec::Av1Nvenc;

		ImGui::BeginDisabled(isAv1);
		changed |= ImGui::Checkbox("Lossless", &settings.lossless);
		ImGui::SameLine();
		changed |= ImGui::Checkbox("4:4:4 color", &settings.fullChroma);
		ImGui::EndDisabled();

		ImGui::BeginDisabled(settings.lossless && !isAv1);
		changed |= ImGui::SliderInt("Quality", &settings.quality, 1, 51, "%d", ImGuiSliderFlags_AlwaysClamp);
		ImGui::EndDisabled();

		if (settings.codec == VideoCodec::H264Software)
		{
			changed |= ImGui::Combo("Preset", &settings.softwarePreset, "ultrafast\0superfast\0veryfast\0faster\0fast\0medium\0slow\0slower\0veryslow\0");
		}
		else
		{
			changed |= ImGui::SliderInt("Preset", &settings.nvencPreset, 1, 7, "p%d", ImGuiSliderFlags_AlwaysClamp);
		}

		changed |= ImGui::Combo("Hotkey", &settings.toggleKey, "F1\0F2\0F3\0F4\0F5\0F6\0F7\0F8\0F9\0F10\0F11\0F12\0");
		changed |= inputString("FFmpeg path", settings.ffmpegPath, "bundled / PATH");
		changed |= inputString("Extra args", settings.extraArguments);

		ImGui::PopItemWidth();

		if (changed)
		{
			ImGui::MarkIniSettingsDirty();
		}
	}
}
