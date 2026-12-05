#include "pathlab/pathlab.hpp"

#include <algorithm>
#include <cstdlib>
#include <stdexcept>

namespace pathlab {

Cost Graph::estimate(Cell from, Cell to) const noexcept {
    const auto a = point(from), b = point(to);
    const int dx = std::abs(a.x - b.x), dy = std::abs(a.y - b.y), dz = std::abs(a.z - b.z);
    if (!dz) return 10 * std::max(dx, dy) + 4 * std::min(dx, dy);
    std::array<int, 3> delta{dx, dy, dz};
    std::sort(delta.begin(), delta.end());
    return 17 * delta[0] + 14 * (delta[1] - delta[0]) + 10 * (delta[2] - delta[1]);
}

Grid::Grid(int width, int height, int depth) : width_(width), height_(height), depth_(depth) {
    constexpr std::int64_t limit = 64 * 1024 * 1024;
    if (width <= 0 || height <= 0 || depth <= 0 ||
        static_cast<std::int64_t>(width) * height > limit / depth) {
        throw std::invalid_argument("Grid must have between 1 and 67,108,864 cells");
    }
    cell_count_ = width * height * depth;
    blocked_.resize((static_cast<std::size_t>(cell_count_) + 63) / 64);
    if (depth == 1 && width >= 128 && height >= 128) {
        rows_.resize(static_cast<std::size_t>((width + 63) / 64) * height);
        columns_.resize(static_cast<std::size_t>((height + 63) / 64) * width);
    }
}

Cell Grid::id(Point p) const noexcept {
    if (p.x < 0 || p.x >= width_ || p.y < 0 || p.y >= height_ || p.z < 0 || p.z >= depth_) return no_cell;
    return p.x + width_ * (p.y + height_ * p.z);
}

Point Grid::point(Cell cell) const noexcept {
    if (cell < 0 || cell >= size()) return {-1, -1, -1};
    return {cell % width_, cell / width_ % height_, cell / (width_ * height_)};
}

bool Grid::open(Cell cell) const noexcept {
    return cell >= 0 && cell < size() && !blocked(cell);
}

void Grid::set_blocked(Point p, bool blocked) {
    const auto cell = id(p);
    if (cell == no_cell) throw std::out_of_range("Cell outside grid");
    auto& word = blocked_[cell >> 6];
    const auto mask = std::uint64_t{1} << (cell & 63);
    word = blocked ? word | mask : word & ~mask;
    if (!rows_.empty()) {
        auto update = [blocked](auto& words, int stride, int line, int offset) {
            auto& word = words[static_cast<std::size_t>(line) * stride + offset / 64];
            const auto bit = UINT64_C(1) << (offset % 64);
            word = blocked ? word | bit : word & ~bit;
        };
        update(rows_, (width_ + 63) / 64, p.y, p.x);
        update(columns_, (height_ + 63) / 64, p.x, p.y);
    }
}

Grid Grid::with_clearance(int radius) const {
    if (radius < 0 || radius > 8) throw std::invalid_argument("Invalid 2D collision radius");
    return with_footprint(2 * radius + 1);
}

Grid Grid::with_footprint(int side) const {
    if (depth_ != 1 || side < 1 || side > 17) throw std::invalid_argument("Invalid 2D footprint");
    if (side == 1) return *this;
    const int low = (side - 1) / 2, high = side / 2;
    Grid result(width_, height_);
    detail::Buffer<std::uint8_t, MemoryKind::workspace> horizontal(size());
    // Two sliding windows expand obstacle cells by a square footprint in linear time.
    for (int y = 0; y < height_; ++y) {
        int count = 0;
        for (int x = -high; x < width_; ++x) {
            if (x + high < width_) count += blocked(id({x + high, y}));
            if (x - low - 1 >= 0) count -= blocked(id({x - low - 1, y}));
            if (x >= 0) horizontal[id({x, y})] = count != 0 || x < low || x + high >= width_;
        }
    }
    for (int x = 0; x < width_; ++x) {
        int count = 0;
        for (int y = -high; y < height_; ++y) {
            if (y + high < height_) count += horizontal[id({x, y + high})];
            if (y - low - 1 >= 0) count -= horizontal[id({x, y - low - 1})];
            if (y >= 0 && (count || y < low || y + high >= height_)) result.set_blocked({x, y});
        }
    }
    return result;
}

std::pair<Cell, std::uint32_t> Grid::jump_ray(Cell from, int dx, int dy, Cell goal) const noexcept {
    const bool horizontal = dx != 0;
    const int direction = horizontal ? dx : dy;
    const auto p = point(from), target = point(goal);
    const int source = horizontal ? p.x : p.y, line = horizontal ? p.y : p.x;
    const int extent = horizontal ? width_ : height_, line_count = horizontal ? height_ : width_;
    const int target_offset = (horizontal ? target.y : target.x) == line ? (horizontal ? target.x : target.y) : -1;
    const int stride = (extent + 63) / 64;
    const auto& words = horizontal ? rows_ : columns_;
    const auto load = [&](int row, int word) -> std::uint64_t {
        if (row < 0 || row >= line_count) return UINT64_MAX;
        if (word < 0 || word >= stride) return 0;
        return words[static_cast<std::size_t>(row) * stride + word];
    };
    const int first = source + direction;
    if (first < 0 || first >= extent) return {no_cell, 0};
    for (int word = first / 64; word >= 0 && word < stride; word += direction) {
        const auto walls = load(line, word);
        auto stops = walls;
        for (const int side : {-1, 1}) {
            const auto adjacent = load(line + side, word);
            const auto carry = load(line + side, word - direction);
            const auto previous = direction > 0 ? (adjacent << 1) | (carry >> 63) :
                                                 (adjacent >> 1) | (carry << 63);
            stops |= previous & ~adjacent;
        }
        if (target_offset >= 0 && target_offset / 64 == word) stops |= UINT64_C(1) << (target_offset % 64);
        if (word == first / 64) {
            stops &= direction > 0 ? UINT64_MAX << (first % 64) : UINT64_MAX >> (63 - first % 64);
        }
        if (word == stride - 1 && extent % 64) stops &= UINT64_MAX >> (64 - extent % 64);
        if (!stops) continue;
        // Locate the nearest marked cell in the ray direction.
        int bit = 0;
        for (int half = 32; half > 0; half /= 2) {
            const auto upper = stops >> half;
            const auto lower = stops & ((UINT64_C(1) << half) - 1);
            const bool choose_upper = direction > 0 ? !lower : upper != 0;
            stops = choose_upper ? upper : lower;
            if (choose_upper) bit += half;
        }
        const int distance = std::abs(word * 64 + bit - source);
        if ((walls >> bit) & 1) return {no_cell, static_cast<std::uint32_t>(distance - 1)};
        return {from + direction * distance * (horizontal ? 1 : width_), static_cast<std::uint32_t>(distance)};
    }
    return {no_cell, static_cast<std::uint32_t>(direction > 0 ? extent - 1 - source : source)};
}

Cell Grid::neighbor(Cell cell, int dx, int dy, int dz) const noexcept {
    if (!open(cell) || dx < -1 || dx > 1 || dy < -1 || dy > 1 || dz < -1 || dz > 1 ||
        (!dx && !dy && !dz)) return no_cell;
    const int x = cell % width_, y = cell / width_ % height_;
    if (x + dx < 0 || x + dx >= width_ || y + dy < 0 || y + dy >= height_) return no_cell;
    if (!dz) {
        const auto next = cell + dx + dy * width_;
        if (blocked(next) || (dx && dy && (blocked(cell + dx) || blocked(cell + dy * width_)))) return no_cell;
        return next;
    }
    const int z = cell / (width_ * height_);
    if (z + dz < 0 || z + dz >= depth_) return no_cell;
    const std::array<int, 3> offsets{dx, dy * width_, dz * width_ * height_};
    for (int mask = 1; mask < 8; ++mask) {
        int offset = 0;
        for (int axis = 0; axis < 3; ++axis) if (mask & (1 << axis)) offset += offsets[axis];
        if (blocked(cell + offset)) return no_cell;
    }
    return cell + offsets[0] + offsets[1] + offsets[2];
}

Edges Grid::neighbors(Cell cell) const noexcept {
    Edges edges;
    if (depth_ == 1) {
        if (!open(cell)) return edges;
        const int y = cell / width_, x = cell - y * width_;
        const bool left = x > 0 && !blocked(cell - 1);
        const bool right = x + 1 < width_ && !blocked(cell + 1);
        const auto add_row = [&](Cell center) {
            if (blocked(center)) return;
            if (left && !blocked(center - 1)) edges.add(center - 1, 14);
            edges.add(center, 10);
            if (right && !blocked(center + 1)) edges.add(center + 1, 14);
        };
        if (y > 0) add_row(cell - width_);
        if (left) edges.add(cell - 1, 10);
        if (right) edges.add(cell + 1, 10);
        if (y + 1 < height_) add_row(cell + width_);
        return edges;
    }
    constexpr Cost costs[]{0, 10, 14, 17};
    for (int dz = -1; dz <= 1; ++dz) {
        for (int dy = -1; dy <= 1; ++dy) {
            for (int dx = -1; dx <= 1; ++dx) {
                const auto next = neighbor(cell, dx, dy, dz);
                if (next != no_cell) edges.add(next, costs[std::abs(dx) + std::abs(dy) + std::abs(dz)]);
            }
        }
    }
    return edges;
}

} // namespace pathlab
