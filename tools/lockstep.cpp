#include "lockstep.h"
#include "demo.h"

#include <algorithm>
#include <chrono>
#include <cstdint>
#include <mutex>
#include <random>
#include <sstream>
#include <stdexcept>
#include <vector>

using Clock = std::chrono::steady_clock;
namespace {
struct Action {
    int kind = 0, x = 0, y = 0, z = 0, anchor = 0;
    std::vector<std::int32_t> units;
};

constexpr int version = 15;
constexpr int max_players = 4;
constexpr auto frame_interval = std::chrono::milliseconds(100);

SyncReply error(int status, const char* message) {
    return {status, false, std::string("{\"error\":\"") + message + "\"}"};
}
}

struct LockstepRoom::State {
    struct Player {
        unsigned id;
        std::uint64_t token;
        Clock::time_point seen;
        bool submitted = false;
        std::uint64_t hash = 0;
        std::vector<Action> actions;
    };

    explicit State(std::string bytes) : scenario(std::move(bytes)) {
        std::istringstream input(scenario);
        std::ostringstream output;
        RtsSession validation(input, output);
        width = validation.width();
        height = validation.height();
        units = validation.unit_count();
        code = 10000000 + static_cast<unsigned>(rng() % 90000000);
        add_player();
    }

    mutable std::mutex mutex;
    std::string scenario;
    int width, height, units;
    std::mt19937_64 rng{std::random_device{}()};
    unsigned code, next_id = 0;
    std::vector<Player> players;
    bool started = false;
    std::string stopped_reason;
    std::uint64_t frame = 0;
    std::string ready;
    Clock::time_point due;

    Player& add_player() {
        std::uint64_t token;
        do { token = rng(); } while (!token || std::any_of(players.begin(), players.end(),
            [token](const Player& p) { return p.token == token; }));
        players.push_back({++next_id, token, Clock::now()});
        return players.back();
    }

    std::string credentials(const Player& p) const {
        return "{\"v\":" + std::to_string(version) + ",\"id\":" + std::to_string(p.id) +
            ",\"token\":\"" + std::to_string(p.token) + "\"";
    }

    std::string status_fields() const {
        std::ostringstream out;
        out << "\"started\":" << (started ? "true" : "false") << ",\"verified\":";
        if (frame) out << frame - 1; else out << "null";
        out << ",\"players\":[";
        for (std::size_t i = 0; i < players.size(); ++i) out << (i ? "," : "") << players[i].id;
        out << ']';
        return out.str();
    }

    bool valid_action(const Action& a, std::size_t seat) const {
        const auto& [kind, x, y, z, anchor, ids] = a;
        const auto owns = [&](int id) { return (id - 1) % players.size() == seat; };
        if (kind == 0 || kind == 7) {
            return x >= 0 && x < width && y >= 0 && y < height && z == 0 &&
                (kind == 0 || std::binary_search(ids.begin(), ids.end(), anchor)) &&
                std::all_of(ids.begin(), ids.end(), owns);
        }
        if (kind == 1) return x >= 0 && x < width * height && (y == 0 || y == 1);
        if (kind == 2) return x >= 0 && x < width * height && y >= 0 && y <= 15;
        if (kind == 3 || kind == 8) return x >= 1 && x <= units && owns(x) && y >= 1 && y <= (kind == 8 ? 4 : 7);
        if (seat != 0 || x != 0) return false;
        return (kind == 4 && y >= 0 && y <= 4) || (kind == 5 && y >= 0 && y <= 5);
    }
};

LockstepRoom::LockstepRoom(std::string scenario) : state_(std::make_unique<State>(std::move(scenario))) {}
LockstepRoom::~LockstepRoom() = default;

std::string LockstepRoom::host_credentials(unsigned short port) const {
    std::lock_guard lock(state_->mutex);
    return state_->credentials(state_->players.front()) + ",\"port\":" + std::to_string(port) +
        ",\"code\":\"" + std::to_string(state_->code) + "\"}";
}

bool LockstepRoom::stopped() const {
    std::lock_guard lock(state_->mutex);
    return !state_->stopped_reason.empty();
}

SyncReply LockstepRoom::request(std::string_view route, const std::string& body) {
    auto& s = *state_;
    std::lock_guard lock(s.mutex);
    if (!s.stopped_reason.empty()) return error(409, s.stopped_reason.c_str());
    std::istringstream input(body);
    if (route == "join") {
        int protocol;
        unsigned code;
        if (!(input >> protocol >> code) || protocol != version || code != s.code) {
            return error(403, "房间码或联机协议版本不匹配");
        }
        if (s.started || s.players.size() >= max_players || s.players.size() >= static_cast<unsigned>(s.units)) {
            return error(409, "房间已开始或没有空闲单位");
        }
        return {200, false, s.credentials(s.add_player()) + '}'};
    }
    std::uint64_t token;
    if (!(input >> token)) return error(403, "联机凭证无效");
    auto player = std::find_if(s.players.begin(), s.players.end(), [token](const auto& p) { return p.token == token; });
    if (player == s.players.end()) return error(403, "联机凭证无效");
    const auto now = Clock::now();
    player->seen = now;
    if (route == "leave") {
        if (s.started || player == s.players.begin()) s.stopped_reason = "有玩家离开，房间已停止";
        else s.players.erase(player);
        return {200, false, "{}"};
    }
    if (s.started) {
        for (const auto& peer : s.players) {
            if (now - peer.seen > std::chrono::seconds(20)) {
                s.stopped_reason = "玩家连接超时，房间已停止";
                return error(409, s.stopped_reason.c_str());
            }
        }
    }
    if (route == "map") return {200, true, s.scenario};
    if (route == "start") {
        if (player != s.players.begin() || s.started || s.players.size() < 2) {
            return error(409, "至少两名客户端加入后，由房主开始同步");
        }
        input >> std::ws;
        if (input.peek() != std::char_traits<char>::eof()) {
            try {
                const auto offset = static_cast<std::size_t>(input.tellg());
                std::string scenario = body.substr(offset);
                std::istringstream seed(scenario);
                std::ostringstream output;
                RtsSession validation(seed, output);
                if (validation.width() != s.width || validation.height() != s.height ||
                    validation.unit_count() != s.units) return error(400, "房间地图或单位数量已改变");
                s.scenario = std::move(scenario);
            } catch (const std::exception&) {
                return error(400, "练习场景无法用作联机起点");
            }
        }
        s.started = true;
        s.due = now;
        for (auto& peer : s.players) peer.seen = now;
    } else if (route == "frame") {
        std::uint64_t frame, hash;
        unsigned count;
        if (!(input >> frame >> hash >> count) || count > 256 || !s.started) return error(400, "帧输入无效");
        if (s.frame && frame == s.frame - 1) return {200, false, s.ready};
        if (frame != s.frame) return error(409, "帧号不一致");
        if (!player->submitted) {
            std::vector<Action> actions(count);
            for (auto& action : actions) {
                if (!(input >> action.kind >> action.x >> action.y)) return error(400, "指令格式无效");
                if (action.kind == 0 || action.kind == 7) {
                    if (!(input >> action.z)) return error(400, "指令格式无效");
                    if (action.kind == 7 && !(input >> action.anchor)) return error(400, "拖放单位无效");
                    try {
                        action.units = read_rts_unit_ids(input, s.units);
                    } catch (const std::invalid_argument&) {
                        return error(400, "单位列表无效");
                    }
                }
                if (!s.valid_action(action, static_cast<std::size_t>(player - s.players.begin()))) {
                    return error(403, "指令越界或单位归属不匹配");
                }
            }
            player->actions = std::move(actions);
            player->hash = hash;
            player->submitted = true;
        }
        const bool all = std::all_of(s.players.begin(), s.players.end(), [](const auto& p) { return p.submitted; });
        if (all) {
            if (std::any_of(s.players.begin(), s.players.end(), [hash](const auto& p) { return p.hash != hash; })) {
                s.stopped_reason = "第 " + std::to_string(s.frame) + " 帧状态哈希不一致，同步已停止";
                return error(409, s.stopped_reason.c_str());
            }
            if (now >= s.due) {
                std::ostringstream out;
                out << "{\"frame\":" << s.frame << ",\"actions\":[";
                bool comma = false;
                for (auto& peer : s.players) {
                    for (const auto& a : peer.actions) {
                        out << (comma ? "," : "") << '[' << a.kind << ',' << a.x << ',' << a.y;
                        if (a.kind == 0 || a.kind == 7) {
                            out << ',' << a.z << ",[";
                            for (std::size_t i = 0; i < a.units.size(); ++i) out << (i ? "," : "") << a.units[i];
                            out << ']';
                            if (a.kind == 7) out << ',' << a.anchor;
                        }
                        out << ']';
                        comma = true;
                    }
                    peer.submitted = false;
                    peer.actions.clear();
                }
                ++s.frame;
                s.due = now + frame_interval;
                out << "],\"hash\":\"" << hash << "\"," << s.status_fields() << '}';
                s.ready = out.str();
                return {200, false, s.ready};
            }
        }
    } else if (route != "status") {
        return error(404, "未知联机接口");
    }
    return {200, false, '{' + s.status_fields() + '}'};
}
