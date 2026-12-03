#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <windows.h>
#include <shellapi.h>

#include "desktop.h"
#include "demo.h"
#include "lab_tasks.h"
#include "pathlab_ui.h"

#include <atomic>
#include <charconv>
#include <chrono>
#include <future>
#include <map>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {

constexpr std::size_t max_header = 8192, max_body = 17 * 1024 * 1024;
constexpr std::string_view plain = "text/plain; charset=utf-8", json = "application/json; charset=utf-8";

class Network {
public:
    Network() {
        WSADATA data{};
        if (WSAStartup(MAKEWORD(2, 2), &data)) throw std::runtime_error("无法初始化本地网络。");
    }
    ~Network() { WSACleanup(); }
};

struct Socket {
    SOCKET id;
    ~Socket() { if (id != INVALID_SOCKET) closesocket(id); }
};

struct Request {
    std::string method, path, host, origin, body;
    bool app_header = false;
};

bool send_all(SOCKET socket, std::string_view bytes) {
    while (!bytes.empty()) {
        const auto count = static_cast<int>(bytes.size() > 32768 ? 32768 : bytes.size());
        const auto sent = send(socket, bytes.data(), count, 0);
        if (sent <= 0) return false;
        bytes.remove_prefix(sent);
    }
    return true;
}

void respond(SOCKET socket, std::string_view status, std::string_view mime, std::string_view body) {
    std::string head = "HTTP/1.1 ";
    head += status;
    head += "\r\nConnection: close\r\nCache-Control: no-store\r\nX-Content-Type-Options: nosniff\r\n";
    head += "Content-Security-Policy: default-src 'self'; frame-ancestors 'none'; style-src 'self' 'unsafe-inline'\r\n";
    head += "Content-Type: ";
    head += mime;
    head += "\r\nContent-Length: " + std::to_string(body.size()) + "\r\n\r\n";
    if (send_all(socket, head)) send_all(socket, body);
}

bool read_request(SOCKET socket, Request& request) {
    std::string bytes;
    char buffer[4096];
    auto append = [&] {
        const auto count = recv(socket, buffer, sizeof buffer, 0);
        if (count <= 0) return false;
        bytes.append(buffer, count);
        return true;
    };
    auto end = bytes.find("\r\n\r\n");
    while (end == std::string::npos) {
        if (bytes.size() >= max_header || !append()) return false;
        end = bytes.find("\r\n\r\n");
    }
    if (end >= max_header) return false;
    std::size_t offset = bytes.find("\r\n");
    if (offset == std::string::npos) return false;
    std::istringstream first(bytes.substr(0, offset));
    std::string version;
    if (!(first >> request.method >> request.path >> version) || version != "HTTP/1.1") return false;
    std::size_t length = 0;
    bool has_length = false;
    while (offset < end) {
        offset += 2;
        const auto next = bytes.find("\r\n", offset);
        const auto colon = bytes.find(':', offset);
        if (colon >= next) return false;
        auto key = bytes.substr(offset, colon - offset);
        for (auto& c : key) if (c >= 'A' && c <= 'Z') c += 'a' - 'A';
        auto value = std::string_view(bytes).substr(colon + 1, next - colon - 1);
        const auto leading = value.find_first_not_of(" \t");
        value.remove_prefix(leading == std::string_view::npos ? value.size() : leading);
        if (key == "host") {
            if (!request.host.empty()) return false;
            request.host = value;
        } else if (key == "origin") {
            request.origin = value;
        } else if (key == "x-pathlab") {
            request.app_header = value == "1";
        } else if (key == "transfer-encoding") {
            return false;
        } else if (key == "content-length") {
            if (has_length || value.empty()) return false;
            const auto parsed = std::from_chars(value.data(), value.data() + value.size(), length);
            if (parsed.ec != std::errc{} || parsed.ptr != value.data() + value.size() || length > max_body) return false;
            has_length = true;
        }
        offset = next;
    }
    const auto body = end + 4;
    while (bytes.size() < body + length) if (!append()) return false;
    request.body = bytes.substr(body, length);
    return true;
}

class ResponseBuffer final : public std::streambuf {
public:
    std::string data;

private:
    int_type overflow(int_type value) override {
        if (traits_type::eq_int_type(value, traits_type::eof())) return traits_type::not_eof(value);
        const char byte = traits_type::to_char_type(value);
        return xsputn(&byte, 1) == 1 ? value : traits_type::eof();
    }
    std::streamsize xsputn(const char* bytes, std::streamsize size) override {
        constexpr std::size_t limit = 32 * 1024 * 1024;
        if (static_cast<std::size_t>(size) > limit - data.size()) throw std::length_error("Response too large");
        data.append(bytes, static_cast<std::size_t>(size));
        return size;
    }
};

struct Session {
    struct Live {
        std::mutex mutex;
        std::unique_ptr<RtsSession> simulation;
        std::chrono::steady_clock::time_point used;
    };
    std::string host, origin;
    std::atomic<bool> stopped{false};
    std::mutex lab;
    std::mutex live_mutex;
    std::map<unsigned, std::shared_ptr<Live>> live;
    unsigned next_live = 0;
};

void serve_rts(SOCKET client, Session& session, const Request& request) {
    using Clock = std::chrono::steady_clock;
    const auto path = std::string_view(request.path).substr(9);
    try {
        std::istringstream input(request.body);
        std::ostringstream output;
        if (path == "start") {
            auto live = std::make_shared<Session::Live>();
            unsigned id;
            {
                std::lock_guard lock(session.live_mutex);
                const auto now = Clock::now();
                for (auto it = session.live.begin(); it != session.live.end();) {
                    if (it->second.use_count() == 1 && now - it->second->used > std::chrono::minutes(30)) {
                        it = session.live.erase(it);
                    } else ++it;
                }
                if (session.live.size() >= 4) {
                    return respond(client, "503 Service Unavailable", json, "{\"error\":\"RTS 会话数已达上限\"}");
                }
                id = ++session.next_live;
                live->used = now;
                session.live.emplace(id, live);
            }
            try {
                std::lock_guard lock(live->mutex);
                live->simulation = std::make_unique<RtsSession>(input, output);
            } catch (...) {
                std::lock_guard lock(session.live_mutex);
                session.live.erase(id);
                throw;
            }
            return respond(client, "200 OK", json,
                           "{\"id\":" + std::to_string(id) + ",\"packet\":" + output.str() + "}");
        }
        const auto slash = path.find('/');
        if (slash == path.npos) return respond(client, "404 Not Found", json, "{\"error\":\"未知 RTS 接口\"}");
        const auto verb = path.substr(0, slash);
        const auto token = path.substr(slash + 1);
        unsigned id;
        const auto parsed = std::from_chars(token.data(), token.data() + token.size(), id);
        if (parsed.ec != std::errc{} || parsed.ptr != token.data() + token.size()) {
            return respond(client, "400 Bad Request", json, "{\"error\":\"无效的 RTS 会话\"}");
        }
        std::shared_ptr<Session::Live> live;
        {
            std::lock_guard lock(session.live_mutex);
            const auto found = session.live.find(id);
            if (verb == "close") {
                if (found != session.live.end()) session.live.erase(found);
                return respond(client, "200 OK", json, "{}");
            }
            if (verb != "step" || found == session.live.end()) {
                return respond(client, "404 Not Found", json, "{\"error\":\"RTS 会话已关闭\"}");
            }
            live = found->second;
            live->used = Clock::now();
        }
        {
            std::lock_guard lock(live->mutex);
            if (!live->simulation) throw std::runtime_error("RTS session not ready");
            live->simulation->advance(input, output);
        }
        respond(client, "200 OK", json, output.str());
    } catch (const std::exception& error) {
        const auto message = std::string_view(error.what()) == "Invalid or overlapping unit spawn"
            ? "{\"error\":\"编组起点空间不足\"}" : "{\"error\":\"RTS 实时模拟失败\"}";
        respond(client, "422 Unprocessable Content", json, message);
    }
}

void serve_request(SOCKET client, Session& session) {
    const Socket socket{client};
    const DWORD timeout = 3000;
    setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof timeout);
    setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&timeout), sizeof timeout);
    Request request;
    if (!read_request(client, request)) return respond(client, "400 Bad Request", plain, "无效的请求。");
    if (request.host != session.host || (!request.origin.empty() && request.origin != session.origin)) {
        return respond(client, "403 Forbidden", plain, "仅接受当前本地会话的请求。");
    }
    if (request.method == "GET") {
        if (request.path == "/api/session") return respond(client, "200 OK", json, "{\"desktop\":true}");
        if (request.path == "/") request.path = "/app/index.html";
        for (const auto& asset : embedded::assets) {
            if (request.path == asset.path) {
                return respond(client, "200 OK", asset.mime,
                               {reinterpret_cast<const char*>(asset.data), asset.size});
            }
        }
    }
    if (request.method == "POST" && request.app_header) {
        if (request.path.rfind("/api/rts/", 0) == 0) return serve_rts(client, session, request);
        if (request.path == "/api/exit") {
            respond(client, "200 OK", plain, "已退出。");
            session.stopped = true;
            return;
        }
        if (request.path == "/api/native") {
            try {
                std::istringstream input(request.body);
                ResponseBuffer response;
                std::ostream output(&response);
                output.exceptions(std::ios::badbit | std::ios::failbit);
                pathlab_demo(input, output);
                return respond(client, "200 OK", json, response.data);
            } catch (const std::exception& error) {
                const auto message = std::string_view(error.what()) == "Invalid or overlapping unit spawn"
                    ? "{\"error\":\"编组起点空间不足\"}" : "{\"error\":\"原生寻路运行失败\"}";
                return respond(client, "422 Unprocessable Content", json, message);
            }
        }
        if (request.path == "/api/lab") {
            std::unique_lock<std::mutex> lock(session.lab, std::try_to_lock);
            if (!lock) return respond(client, "503 Service Unavailable", plain, "另一个测试正在运行。");
            std::ostringstream output;
            const auto status = pathlab_lab_run(request.body, output);
            const auto message = status == 2 ? "未知的示例或测试。" : output.str();
            return respond(client, status == 0 ? "200 OK" : "422 Unprocessable Content", plain, message);
        }
    }
    respond(client, "404 Not Found", plain, "页面不存在。");
}

} // namespace

void pathlab_desktop(unsigned short port, bool open_browser) {
    const Network network;
    const Socket server{socket(AF_INET, SOCK_STREAM, IPPROTO_TCP)};
    if (server.id == INVALID_SOCKET) throw std::runtime_error("无法创建本地服务。");
    const BOOL exclusive = TRUE;
    if (setsockopt(server.id, SOL_SOCKET, SO_EXCLUSIVEADDRUSE,
                   reinterpret_cast<const char*>(&exclusive), sizeof exclusive) == SOCKET_ERROR) {
        throw std::runtime_error("无法设置本地端口。");
    }
    sockaddr_in address{};
    address.sin_family = AF_INET;
    address.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    bool bound = false;
    for (unsigned attempt = 0; attempt < (port ? 1u : 128u); ++attempt) {
        // Browsers allow this range without consulting their legacy blocked-port list.
        const auto candidate = port ? port : 49152 + ((GetCurrentProcessId() + attempt) % 16384);
        address.sin_port = htons(static_cast<unsigned short>(candidate));
        if (bind(server.id, reinterpret_cast<const sockaddr*>(&address), sizeof address) == 0) {
            bound = true;
            break;
        }
    }
    if (!bound || listen(server.id, SOMAXCONN) == SOCKET_ERROR) throw std::runtime_error("无法监听本地端口。");
    int address_size = sizeof address;
    if (getsockname(server.id, reinterpret_cast<sockaddr*>(&address), &address_size) == SOCKET_ERROR) {
        throw std::runtime_error("无法读取本地端口。");
    }
    Session session;
    session.host = "127.0.0.1:" + std::to_string(ntohs(address.sin_port));
    session.origin = "http://" + session.host;
    if (open_browser) {
        const std::wstring url(session.origin.begin(), session.origin.end());
        const auto launched = ShellExecuteW(nullptr, L"open", url.c_str(), nullptr, nullptr, SW_SHOWNORMAL);
        if (reinterpret_cast<INT_PTR>(launched) <= 32) throw std::runtime_error("无法打开默认浏览器。");
    }
    std::vector<std::future<void>> clients;
    while (!session.stopped) {
        for (auto it = clients.begin(); it != clients.end();) {
            if (it->wait_for(std::chrono::seconds(0)) == std::future_status::ready) it = clients.erase(it);
            else ++it;
        }
        fd_set ready;
        FD_ZERO(&ready);
        FD_SET(server.id, &ready);
        timeval timeout{0, 200000};
        const int count = select(0, &ready, nullptr, nullptr, &timeout);
        if (count < 0) throw std::runtime_error("本地服务连接中断。");
        if (!count || session.stopped) continue;
        const auto client = accept(server.id, nullptr, nullptr);
        if (client == INVALID_SOCKET) continue;
        if (clients.size() >= 16) closesocket(client);
        else {
            clients.push_back(std::async(std::launch::async, [client, &session] {
                try { serve_request(client, session); } catch (const std::exception&) {}
            }));
        }
    }
}
