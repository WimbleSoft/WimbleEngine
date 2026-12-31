#include "wimble/window/window.h"

#include "wimble/core/assert.h"
#include "wimble/core/log.h"

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

#pragma comment(lib, "user32.lib")

namespace wimble {

namespace {

constexpr wchar_t class_name[] = L"WimbleWindow";
constexpr DWORD window_style = WS_OVERLAPPEDWINDOW;
constexpr int max_title = 256;

bool is_dpi_aware() {
    return AreDpiAwarenessContextsEqual(GetThreadDpiAwarenessContext(), DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2) !=
           0;
}

[[maybe_unused]] bool is_owner_thread(void* handle) {
    return GetWindowThreadProcessId(static_cast<HWND>(handle), nullptr) == GetCurrentThreadId();
}

bool to_wide(const char* text, wchar_t (&wide)[max_title]) {
    const bool ok = MultiByteToWideChar(CP_UTF8, MB_ERR_INVALID_CHARS, text, -1, wide, max_title) != 0;
    WIMBLE_ASSERT(ok, "window title is too long or not UTF-8");
    return ok;
}

LRESULT CALLBACK window_procedure(HWND handle, UINT message, WPARAM wparam, LPARAM lparam) {
    if (message == WM_NCCREATE) {
        const auto* const create = reinterpret_cast<const CREATESTRUCTW*>(lparam);
        SetWindowLongPtrW(handle, GWLP_USERDATA, reinterpret_cast<LONG_PTR>(create->lpCreateParams));
        return DefWindowProcW(handle, message, wparam, lparam);
    }
    // WM_GETMINMAXINFO arrives before WM_NCCREATE.
    if (message == WM_GETMINMAXINFO) {
        auto* const limits = reinterpret_cast<MINMAXINFO*>(lparam);
        // The default upper limit is the screen size: a client area as large as the screen would be cut because of the
        // frame.
        limits->ptMaxTrackSize = {32767, 32767};
        // With the default lower limit the height of the client area can be zero.
        limits->ptMinTrackSize.y += 16;
        return 0;
    }

    auto* const state = reinterpret_cast<Window::State*>(GetWindowLongPtrW(handle, GWLP_USERDATA));
    if (state != nullptr) {
        switch (message) {
        case WM_SIZE:
            state->minimized = wparam == SIZE_MINIMIZED;
            if (!state->minimized) {
                state->size = {LOWORD(lparam), HIWORD(lparam)};
            }
            return 0;
        case WM_CLOSE:
            state->close_requested = true;
            return 0;
        case WM_KEYDOWN:
            if (wparam == VK_ESCAPE) {
                state->escape_pressed = true;
                return 0;
            }
            break;
        case WM_SYSCOMMAND:
            // Alt and F10 would enter the loop of the menu bar that does not exist and freeze the drawing. Alt+Space
            // opens the system menu. The last four bits belong to Windows.
            if ((wparam & 0xFFF0) == SC_KEYMENU && lparam != ' ') {
                return 0;
            }
            break;
        default:
            break;
        }
    }
    return DefWindowProcW(handle, message, wparam, lparam);
}

ATOM register_class() {
    WNDCLASSEXW description{};
    description.cbSize = sizeof(description);
    description.lpfnWndProc = window_procedure;
    description.hInstance = GetModuleHandleW(nullptr);
    description.hCursor = LoadCursor(nullptr, IDC_ARROW);
    description.lpszClassName = class_name;
    return RegisterClassExW(&description);
}

// The frame at the scale of the window's screen is taken into account, so it is called after the window is opened.
bool set_client_size(HWND handle, WindowSize size) {
    RECT frame{0, 0, static_cast<LONG>(size.width), static_cast<LONG>(size.height)};
    return AdjustWindowRectExForDpi(&frame, window_style, FALSE, 0, GetDpiForWindow(handle)) != 0 &&
           SetWindowPos(handle, nullptr, 0, 0, frame.right - frame.left, frame.bottom - frame.top,
                        SWP_NOMOVE | SWP_NOZORDER | SWP_NOACTIVATE) != 0;
}

} // namespace

void enable_dpi_awareness() {
    // The call fails if it is already on, so the state is checked and not the result.
    const BOOL ok = SetProcessDpiAwarenessContext(DPI_AWARENESS_CONTEXT_PER_MONITOR_AWARE_V2);
    const DWORD error = GetLastError();
    if (ok == 0 && !is_dpi_aware()) {
        log_error("window: cannot enable DPI awareness, error %lu", error);
    }
}

bool Window::open(const WindowDesc& desc) {
    WIMBLE_ASSERT(handle_ == nullptr, "window is already open");
    WIMBLE_ASSERT(desc.size.width != 0 && desc.size.height != 0);
    WIMBLE_ASSERT(is_dpi_aware(), "enable_dpi_awareness was not called");

    static const ATOM window_class = register_class();
    if (window_class == 0) {
        log_error("window: RegisterClassExW failed");
        return false;
    }
    wchar_t title[max_title];
    if (!to_wide(desc.title, title)) {
        log_error("window: title is too long or not UTF-8");
        return false;
    }

    state_ = {};
    const HWND handle =
        CreateWindowExW(0, class_name, title, window_style, CW_USEDEFAULT, CW_USEDEFAULT, CW_USEDEFAULT, CW_USEDEFAULT,
                        nullptr, nullptr, GetModuleHandleW(nullptr), &state_);
    if (handle == nullptr) {
        log_error("window: CreateWindowExW error %lu", GetLastError());
        return false;
    }
    handle_ = handle;
    RECT client{};
    if (!set_client_size(handle, desc.size) || GetClientRect(handle, &client) == 0) {
        log_error("window: cannot set the size, error %lu", GetLastError());
        close();
        return false;
    }
    state_.size = {static_cast<u32>(client.right), static_cast<u32>(client.bottom)};
    if (desc.visible) {
        ShowWindow(handle, SW_SHOW);
    }
    reported_size_ = state_.size;
    return true;
}

void Window::close() {
    if (handle_ == nullptr) {
        return;
    }
    const BOOL ok = DestroyWindow(static_cast<HWND>(handle_));
    WIMBLE_CHECK(ok != 0, "DestroyWindow error %lu", GetLastError());
    handle_ = nullptr;
}

WindowEvents Window::poll_events() {
    WIMBLE_ASSERT(is_owner_thread(handle_), "window used from another thread");
    // Not filtered by window: hidden windows that drivers open on this thread wait for messages too.
    MSG message;
    while (PeekMessageW(&message, nullptr, 0, 0, PM_REMOVE) != 0) {
        // Alt+Space opens the system menu with the WM_SYSCHAR this produces.
        TranslateMessage(&message);
        DispatchMessageW(&message);
    }
    const WindowEvents events{state_.close_requested, state_.size != reported_size_, state_.escape_pressed};
    state_.close_requested = false;
    state_.escape_pressed = false;
    reported_size_ = state_.size;
    return events;
}

void Window::wait_events() {
    WIMBLE_ASSERT(is_owner_thread(handle_), "window used from another thread");
    // WaitMessage can handle a message sent by another thread internally and go on sleeping.
    MsgWaitForMultipleObjectsEx(0, nullptr, INFINITE, QS_ALLINPUT, MWMO_INPUTAVAILABLE);
}

void Window::set_title(const char* title) {
    WIMBLE_ASSERT(is_owner_thread(handle_), "window used from another thread");
    wchar_t wide[max_title];
    if (to_wide(title, wide)) {
        SetWindowTextW(static_cast<HWND>(handle_), wide);
    }
}

} // namespace wimble
