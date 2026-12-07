// Copyright (c) 2026 liulikui (original author of PathLab)
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <iosfwd>
#include <cstdint>
#include <memory>
#include <vector>

void pathlab_demo(std::istream& input, std::ostream& output);
std::vector<std::int32_t> read_rts_unit_ids(std::istream& input, int units);

class RtsSession {
public:
    RtsSession(std::istream& input, std::ostream& output);
    ~RtsSession();
    void advance(std::istream& input, std::ostream& output, bool lockstep = false);
    int width() const noexcept;
    int height() const noexcept;
    int unit_count() const noexcept;
private:
    struct State;
    std::unique_ptr<State> state_;
};
