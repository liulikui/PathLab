#pragma once

#include <iosfwd>
#include <memory>

void pathlab_demo(std::istream& input, std::ostream& output);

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
