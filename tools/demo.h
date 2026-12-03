#pragma once

#include <iosfwd>
#include <memory>

void pathlab_demo(std::istream& input, std::ostream& output);

class RtsSession {
public:
    RtsSession(std::istream& input, std::ostream& output);
    ~RtsSession();
    void advance(std::istream& input, std::ostream& output);
private:
    struct State;
    std::unique_ptr<State> state_;
};
