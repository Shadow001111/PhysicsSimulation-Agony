#include "SaveDialog.h"

#ifndef NOMINMAX
#define NOMINMAX
#endif
#include <windows.h>
#include <shlobj.h>
#include <shobjidl.h>

#include <utility>

#pragma comment(lib, "ole32.lib")
#pragma comment(lib, "shell32.lib")
#pragma comment(lib, "uuid.lib")

namespace PS_AGONY_COMMON::Video
{
	namespace
	{
		std::optional<std::filesystem::path> showDialog(const std::filesystem::path& directory, const std::filesystem::path& fileName)
		{
			IFileSaveDialog* dialog = nullptr;
			if (FAILED(CoCreateInstance(__uuidof(FileSaveDialog), nullptr, CLSCTX_INPROC_SERVER, IID_PPV_ARGS(&dialog))))
			{
				return std::nullopt;
			}

			const COMDLG_FILTERSPEC filters[] = { { L"MP4 video", L"*.mp4" }, { L"Matroska video", L"*.mkv" } };
			dialog->SetFileTypes(2, filters);
			dialog->SetFileTypeIndex(fileName.extension() == L".mkv" ? 2 : 1);
			dialog->SetDefaultExtension(L"mp4");
			dialog->SetFileName(fileName.c_str());

			// Existing recordings are never overwritten.
			DWORD options = 0;
			dialog->GetOptions(&options);
			dialog->SetOptions((options & ~FOS_OVERWRITEPROMPT) | FOS_FORCEFILESYSTEM);

			IShellItem* folder = nullptr;
			if (SUCCEEDED(SHCreateItemFromParsingName(directory.c_str(), nullptr, IID_PPV_ARGS(&folder))))
			{
				dialog->SetFolder(folder);
				folder->Release();
			}

			std::optional<std::filesystem::path> selected;
			IShellItem* item = nullptr;
			if (SUCCEEDED(dialog->Show(nullptr)) && SUCCEEDED(dialog->GetResult(&item)))
			{
				PWSTR path = nullptr;
				if (SUCCEEDED(item->GetDisplayName(SIGDN_FILESYSPATH, &path)))
				{
					selected = path;
					CoTaskMemFree(path);
				}
				item->Release();
			}

			dialog->Release();
			return selected;
		}
	}

	std::filesystem::path defaultVideoDirectory()
	{
		std::filesystem::path directory = "recordings";

		PWSTR videos = nullptr;
		if (SUCCEEDED(SHGetKnownFolderPath(FOLDERID_Videos, 0, nullptr, &videos)))
		{
			directory = std::filesystem::path(videos) / "AGONY";
		}
		CoTaskMemFree(videos);
		return directory;
	}

	void SaveDialog::open(const std::filesystem::path& directory, const std::filesystem::path& fileName)
	{
		if (opened.exchange(true))
		{
			return;
		}

		thread = std::jthread([this, directory, fileName]
			{
				if (SUCCEEDED(CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED)))
				{
					std::optional<std::filesystem::path> selected = showDialog(directory, fileName);
					CoUninitialize();

					const std::scoped_lock lock(mutex);
					result = std::move(selected);
				}
				opened = false;
			});
	}

	std::optional<std::filesystem::path> SaveDialog::takeResult()
	{
		const std::scoped_lock lock(mutex);
		return std::exchange(result, std::nullopt);
	}
}
