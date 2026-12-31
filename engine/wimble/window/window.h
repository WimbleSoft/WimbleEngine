#pragma once

#include "wimble/core/types.h"

namespace wimble {

// The drawable area, physical pixels.
struct WindowSize {
    u32 width = 0;
    u32 height = 0;

    bool operator==(const WindowSize&) const = default;
};

struct WindowDesc {
    const char* title; // UTF-8
    WindowSize size;
    bool visible = true;
};

// What happened since the last poll_events call.
struct WindowEvents {
    bool close_requested; // the window does not close by itself, the caller decides
    bool resized;
    bool escape_pressed;
};

// Called at process start, before the first window.
void enable_dpi_awareness();

// All calls are made from the thread that opened the window.
class Window {
public:
    Window() = default;
    ~Window() { close(); }
    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    [[nodiscard]] bool open(const WindowDesc& desc);
    void close();

    // Handles the waiting messages and returns at once. While the user drags or resizes the window Windows runs its own
    // message loop, and the call does not return until that ends.
    [[nodiscard]] WindowEvents poll_events();
    // Sleeps until a new message arrives, does not handle it. Called between poll_events calls while the window is
    // minimized.
    void wait_events();

    void set_title(const char* title); // UTF-8

    // The last size is kept while minimized.
    [[nodiscard]] WindowSize size() const { return state_.size; }
    [[nodiscard]] bool minimized() const { return state_.minimized; }
    // HWND on Windows.
    [[nodiscard]] void* native_handle() const { return handle_; }

    // The state written by the window procedure.
    struct State {
        WindowSize size;
        bool minimized = false;
        bool close_requested = false;
        bool escape_pressed = false;
    };

private:
    void* handle_ = nullptr;
    State state_;
    WindowSize reported_size_;
};

} // namespace wimble
