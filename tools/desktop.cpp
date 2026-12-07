#define WIN32_LEAN_AND_MEAN
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>
#include <winhttp.h>
#include <shellapi.h>

#include "desktop.h"
#include "demo.h"
#include "lab_tasks.h"
#include "lockstep.h"
#include "pathlab_ui.h"
#include "pathlab/pathlab.h"

#include <atomic>
#include <charconv>
#include <chrono>
#include <future>
#include <map>
#include <mutex>
#include <set>
#include <sstream>
#include <stdexcept>
#include <string>
#include <string_view>
#include <vector>

namespace {

constexpr std::size_t max_header = 8192, max_body = 17 * 1024 * 1024;
constexpr std::string_view plain = "text/plain; charset=utf-8", json = "application/json; charset=utf-8";
constexpr std::string_view binary = "application/octet-stream";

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
    std::mutex lan_mutex;
    std::shared_ptr<Socket> lan_socket;
    std::shared_ptr<LockstepRoom> room;
    unsigned short lan_port = 0;
};

const char* sync_status(int status) {
    switch (status) {
        case 200: return "200 OK";
        case 400: return "400 Bad Request";
        case 403: return "403 Forbidden";
        case 404: return "404 Not Found";
        case 409: return "409 Conflict";
        case 503: return "503 Service Unavailable";
        default: return "502 Bad Gateway";
    }
}

bool read_port(std::string_view value, unsigned short& port) {
    const auto parsed = std::from_chars(value.data(), value.data() + value.size(), port);
    return parsed.ec == std::errc{} && parsed.ptr == value.data() + value.size() && port != 0;
}

std::string local_addresses() {
    char name[256]{};
    addrinfo hint{}, *list = nullptr;
    hint.ai_family = AF_INET;
    std::set<std::string> unique;
    if (!gethostname(name, sizeof name) && !getaddrinfo(name, nullptr, &hint, &list)) {
        for (auto* info = list; info; info = info->ai_next) {
            const auto* address = reinterpret_cast<const sockaddr_in*>(info->ai_addr);
            char ip[INET_ADDRSTRLEN]{};
            if (InetNtopA(AF_INET, &address->sin_addr, ip, sizeof ip) && std::string_view(ip).substr(0, 4) != "127.") {
                unique.insert(ip);
            }
        }
        freeaddrinfo(list);
    }
    std::string result = "[";
    for (const auto& ip : unique) {
        if (result.size() > 1) result += ',';
        result += '"' + ip + '"';
    }
    return result + ']';
}

constexpr std::size_t sync_frame_bytes = 1024 * 1024;

void serve_lan(SOCKET client, const std::shared_ptr<LockstepRoom>& room) {
    const Socket socket{client};
    const DWORD timeout = 2000;
    setsockopt(client, SOL_SOCKET, SO_RCVTIMEO, reinterpret_cast<const char*>(&timeout), sizeof timeout);
    setsockopt(client, SOL_SOCKET, SO_SNDTIMEO, reinterpret_cast<const char*>(&timeout), sizeof timeout);
    Request request;
    if (!read_request(client, request) || request.method != "POST" || !request.app_header ||
        !request.origin.empty() || request.path.rfind("/sync/", 0) != 0 ||
        (request.path != "/sync/start" && request.body.size() > (request.path == "/sync/frame" ? sync_frame_bytes : 16384))) {
        return respond(client, "403 Forbidden", json, "{\"error\":\"无效的联机请求\"}");
    }
    const auto reply = room->request(std::string_view(request.path).substr(6), request.body);
    respond(client, sync_status(reply.status), reply.binary ? binary : json, reply.body);
}

struct HttpHandle {
    HINTERNET id;
    ~HttpHandle() { if (id) WinHttpCloseHandle(id); }
};

SyncReply forward_peer(std::string_view path, const std::string& body) {
    const auto first = path.find('/');
    const auto second = first == path.npos ? path.npos : path.find('/', first + 1);
    if (second == path.npos) return {400, false, "{\"error\":\"无效的联机地址或指令\"}"};
    const std::string ip(path.substr(0, first));
    unsigned short port;
    const auto route = path.substr(second + 1);
    in_addr address{};
    if ((route != "start" && body.size() > (route == "frame" ? sync_frame_bytes : 16384)) ||
        InetPtonA(AF_INET, ip.c_str(), &address) != 1 || !read_port(path.substr(first + 1, second - first - 1), port) ||
        (route != "join" && route != "map" && route != "start" && route != "frame" && route != "status" && route != "leave")) {
        return {400, false, "{\"error\":\"请输入有效的 IPv4 地址和端口\"}"};
    }
    const SyncReply offline{502, false, "{\"error\":\"无法连接到房主，请检查 IP、端口和防火墙\"}"};
    const HttpHandle session{WinHttpOpen(L"PathLab Lockstep", WINHTTP_ACCESS_TYPE_NO_PROXY,
        WINHTTP_NO_PROXY_NAME, WINHTTP_NO_PROXY_BYPASS, 0)};
    if (!session.id) return offline;
    WinHttpSetTimeouts(session.id, 2000, 2000, 2500, 3000);
    const std::wstring host(ip.begin(), ip.end());
    const HttpHandle connection{WinHttpConnect(session.id, host.c_str(), port, 0)};
    if (!connection.id) return offline;
    const std::wstring target = L"/sync/" + std::wstring(route.begin(), route.end());
    const HttpHandle request{WinHttpOpenRequest(connection.id, L"POST", target.c_str(), nullptr,
        WINHTTP_NO_REFERER, WINHTTP_DEFAULT_ACCEPT_TYPES, 0)};
    if (!request.id) return offline;
    DWORD disable = WINHTTP_DISABLE_REDIRECTS | WINHTTP_DISABLE_COOKIES;
    WinHttpSetOption(request.id, WINHTTP_OPTION_DISABLE_FEATURE, &disable, sizeof disable);
    const auto size = static_cast<DWORD>(body.size());
    if (!WinHttpSendRequest(request.id, L"X-PathLab: 1\r\n", DWORD(-1), const_cast<char*>(body.data()),
                            size, size, 0) || !WinHttpReceiveResponse(request.id, nullptr)) return offline;
    DWORD status = 0, number_size = sizeof status;
    if (!WinHttpQueryHeaders(request.id, WINHTTP_QUERY_STATUS_CODE | WINHTTP_QUERY_FLAG_NUMBER,
                            WINHTTP_HEADER_NAME_BY_INDEX, &status, &number_size, WINHTTP_NO_HEADER_INDEX)) return offline;
    SyncReply result{static_cast<int>(status), status == 200 && route == "map", {}};
    char buffer[8192];
    DWORD read;
    while (WinHttpReadData(request.id, buffer, sizeof buffer, &read)) {
        if (!read) return result;
        if (result.body.size() + read > (result.binary || route == "frame" ? max_body : 131072)) break;
        result.body.append(buffer, read);
    }
    return offline;
}

void serve_sync(SOCKET client, Session& session, Request& request) {
    constexpr std::string_view host_prefix = "/api/sync/host/";
    constexpr std::string_view peer_prefix = "/api/sync/peer/";
    const auto path = std::string_view(request.path);
    if (path.rfind(peer_prefix, 0) == 0) {
        const auto reply = forward_peer(path.substr(peer_prefix.size()), request.body);
        return respond(client, sync_status(reply.status), reply.binary ? binary : json, reply.body);
    }
    unsigned short port;
    if (path.rfind(host_prefix, 0) != 0 || !read_port(path.substr(host_prefix.size()), port)) {
        return respond(client, "400 Bad Request", json, "{\"error\":\"无效的开服端口\"}");
    }
    try {
        auto room = std::make_shared<LockstepRoom>(std::move(request.body));
        {
            std::lock_guard lock(session.lan_mutex);
            if (session.room && !session.room->stopped()) {
                return respond(client, "409 Conflict", json, "{\"error\":\"此程序已有联机房间\"}");
            }
            if (!session.lan_socket || session.lan_port != port) {
                auto listener = std::shared_ptr<Socket>(new Socket{socket(AF_INET, SOCK_STREAM, IPPROTO_TCP)});
                sockaddr_in addr{};
                addr.sin_family = AF_INET;
                addr.sin_addr.s_addr = htonl(INADDR_ANY);
                addr.sin_port = htons(port);
                const BOOL exclusive = TRUE;
                if (listener->id == INVALID_SOCKET ||
                    setsockopt(listener->id, SOL_SOCKET, SO_EXCLUSIVEADDRUSE, reinterpret_cast<const char*>(&exclusive), sizeof exclusive) ||
                    bind(listener->id, reinterpret_cast<const sockaddr*>(&addr), sizeof addr) ||
                    listen(listener->id, SOMAXCONN)) {
                    return respond(client, "503 Service Unavailable", json, "{\"error\":\"无法监听该局域网端口\"}");
                }
                session.lan_socket = std::move(listener);
                session.lan_port = port;
            }
            session.room = room;
        }
        auto credentials = room->host_credentials(port);
        credentials.pop_back();
        respond(client, "200 OK", json, credentials + ",\"addresses\":" + local_addresses() + '}');
    } catch (const std::exception&) {
        respond(client, "400 Bad Request", json, "{\"error\":\"无法载入联机初始场景\"}");
    }
}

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
            if ((verb != "step" && verb != "sync") || found == session.live.end()) {
                return respond(client, "404 Not Found", json, "{\"error\":\"RTS 会话已关闭\"}");
            }
            live = found->second;
            live->used = Clock::now();
        }
        {
            std::lock_guard lock(live->mutex);
            if (!live->simulation) throw std::runtime_error("RTS session not ready");
            live->simulation->advance(input, output, verb == "sync");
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
        if (request.path == "/api/session") {
            const auto info = std::string("{\"desktop\":true,\"version\":\"") + pl_version() +
                "\",\"commit\":\"" + pl_commit_sha() + "\"}";
            return respond(client, "200 OK", json, info);
        }
        if (request.path == "/") request.path = "/app/index.html";
        for (const auto& asset : embedded::assets) {
            if (request.path == asset.path) {
                return respond(client, "200 OK", asset.mime,
                               {reinterpret_cast<const char*>(asset.data), asset.size});
            }
        }
    }
    if (request.method == "POST" && request.app_header) {
        if (request.path.rfind("/api/sync/", 0) == 0) return serve_sync(client, session, request);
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
            } catch (const std::length_error&) {
                return respond(client, "422 Unprocessable Content", json, "{\"error\":\"预计算达到容量预算，请缩小地图或降低障碍密度\"}");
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
        std::shared_ptr<Socket> lan;
        {
            std::lock_guard lock(session.lan_mutex);
            lan = session.lan_socket;
        }
        if (lan) FD_SET(lan->id, &ready);
        timeval timeout{0, 200000};
        const int count = select(0, &ready, nullptr, nullptr, &timeout);
        if (count < 0) throw std::runtime_error("本地服务连接中断。");
        if (!count || session.stopped) continue;
        if (FD_ISSET(server.id, &ready)) {
            const auto client = accept(server.id, nullptr, nullptr);
            if (client != INVALID_SOCKET) {
                if (clients.size() >= 32) closesocket(client);
                else clients.push_back(std::async(std::launch::async, [client, &session] {
                    try { serve_request(client, session); } catch (const std::exception&) {}
                }));
            }
        }
        if (lan && FD_ISSET(lan->id, &ready)) {
            const auto client = accept(lan->id, nullptr, nullptr);
            if (client == INVALID_SOCKET) continue;
            std::shared_ptr<LockstepRoom> room;
            {
                std::lock_guard lock(session.lan_mutex);
                if (lan == session.lan_socket) room = session.room;
            }
            if (!room || clients.size() >= 32) closesocket(client);
            else clients.push_back(std::async(std::launch::async, [client, room] {
                try { serve_lan(client, room); } catch (const std::exception&) {}
            }));
        }
    }
}
