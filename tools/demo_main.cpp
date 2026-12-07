#include "demo.h"
#include "pathlab/pathlab.h"

#include <exception>
#include <iostream>
#include <sstream>
#include <string>
#ifdef _WIN32
#include <cstdio>
#include <fcntl.h>
#include <io.h>
#endif

int main(int argc, char** argv) {
    if (argc == 2 && std::string(argv[1]) == "--version") {
        std::cout << pl_version() << ' ' << pl_commit_sha() << '\n';
        return 0;
    }
#ifdef _WIN32
    if (_setmode(_fileno(stdin), _O_BINARY) == -1) return 1;
#endif
    std::ios::sync_with_stdio(false);
    std::cin.tie(nullptr);
    try {
        if (argc == 2 && std::string(argv[1]) == "--rts-session") {
            std::unique_ptr<RtsSession> session;
            std::size_t size;
            while (std::cin >> size && std::cin.get() == '\n') {
                if (size > 17 * 1024 * 1024) return 1;
                std::string bytes(size, '\0');
                if (!std::cin.read(bytes.data(), size)) return 1;
                std::istringstream input(std::move(bytes));
                std::ostringstream output;
                if (session) session->advance(input, output);
                else session = std::make_unique<RtsSession>(input, output);
                std::cout << output.str() << '\n' << std::flush;
            }
        } else {
            pathlab_demo(std::cin, std::cout);
        }
    } catch (const std::exception& error) {
        std::cerr << error.what() << '\n';
        return 1;
    }
}
