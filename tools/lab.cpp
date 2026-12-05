#include "lab_tasks.h"

#include <iostream>
#include <string>
#include <string_view>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#include <windows.h>
#include <shellapi.h>
#include "desktop.h"
#endif

namespace {

void write_c(const char* text, void* context) {
    *static_cast<std::ostream*>(context) << text;
}

int command(std::string_view mode) {
    if (mode == "--help") {
        std::cout << "pathlab_lab.exe [--c-example | --cpp-example | --tests | --full | --bench-hpa | --bench-mma]\n";
        return 0;
    }
    if (mode.size() > 2 && mode.substr(0, 2) == "--") return pathlab_lab_run(mode.substr(2), std::cout);
    return 2;
}

} // namespace

int pathlab_lab_run(std::string_view mode, std::ostream& output) {
    if (mode == "c-example") return pathlab_example_c(write_c, &output);
    if (mode == "cpp-example") return pathlab_example_cpp(output);
    if (mode == "c-tests") return pathlab_test_c(write_c, &output);
    if (mode == "cpp-tests") return pathlab_test_cpp(false, output);
    if (mode == "bench-hpa" || mode == "bench-mma") return pathlab_bench_hierarchy(mode == "bench-hpa", output);
    if (mode == "tests" || mode == "full") {
        const auto c = pathlab_test_c(write_c, &output);
        const auto cpp = pathlab_test_cpp(mode == "full", output);
        return c != 0 ? c : cpp;
    }
    return 2;
}

#ifdef _WIN32
int WINAPI WinMain(HINSTANCE, HINSTANCE, LPSTR, int) {
    int argc = 0;
    const auto args = CommandLineToArgvW(GetCommandLineW(), &argc);
    if (!args) return 1;
    std::wstring_view mode = argc > 1 ? args[1] : L"";
    int result = 0;
    try {
        if (argc == 1) {
            pathlab_desktop(0, true);
        } else if (argc == 3 && mode == L"--serve") {
            const std::wstring_view text(args[2]);
            unsigned port = 0;
            for (const auto digit : text) {
                if (digit < L'0' || digit > L'9' || port > 6553) {
                    port = 0;
                    break;
                }
                port = port * 10 + (digit - L'0');
            }
            if (port && port <= 65535) pathlab_desktop(static_cast<unsigned short>(port), false);
            else result = 2;
        } else if (argc == 2) {
            std::string ascii;
            for (const auto character : mode) {
                if (character > 127) break;
                ascii.push_back(static_cast<char>(character));
            }
            result = ascii.size() == mode.size() ? command(ascii) : 2;
        } else {
            result = 2;
        }
    } catch (const std::exception& error) {
        if (argc == 1) {
            wchar_t message[512]{};
            MultiByteToWideChar(CP_UTF8, 0, error.what(), -1, message, 512);
            MessageBoxW(nullptr, message, L"PathLab", MB_OK | MB_ICONERROR);
        } else {
            std::cerr << error.what() << '\n';
        }
        result = 1;
    }
    LocalFree(args);
    return result;
}
#else
int main(int argc, char** argv) {
    return argc == 2 ? command(argv[1]) : 2;
}
#endif
