// Copyright (c) 2026 liulikui (original author of PathLab)
// SPDX-License-Identifier: BSD-3-Clause

#pragma once

#include <memory>
#include <string>
#include <string_view>

struct SyncReply {
    int status = 200;
    bool binary = false;
    std::string body;
};

class LockstepRoom {
public:
    explicit LockstepRoom(std::string scenario);
    ~LockstepRoom();
    std::string host_credentials(unsigned short port) const;
    bool stopped() const;
    SyncReply request(std::string_view route, const std::string& body);
private:
    struct State;
    std::unique_ptr<State> state_;
};
