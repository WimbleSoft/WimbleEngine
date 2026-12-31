#include "memory/no_heap.h"
#include "support/test.h"
#include "wimble/window/window.h"

#include <chrono>
#include <string>
#include <thread>
#include <vector>

#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <windows.h>

using namespace wimble;

namespace {

// The window is not shown.
void open_hidden(Window& window, WindowSize size) {
    enable_dpi_awareness();
    REQUIRE(window.open({.title = "wimble test", .size = size, .visible = false}));
}

HWND handle_of(const Window& window) {
    return static_cast<HWND>(window.native_handle());
}

WindowSize client_size(const Window& window) {
    RECT client{};
    REQUIRE(GetClientRect(handle_of(window), &client) != 0);
    return {static_cast<u32>(client.right), static_cast<u32>(client.bottom)};
}

void require_size(WindowSize actual, u32 width, u32 height) {
    REQUIRE_EQ(actual.width, width);
    REQUIRE_EQ(actual.height, height);
}

// The system commands that the window procedure does not swallow and leaves to Windows.
std::vector<WPARAM> g_system_commands;

LRESULT CALLBACK record_system_command(int code, WPARAM wparam, LPARAM lparam) {
    if (code == HCBT_SYSCOMMAND) {
        g_system_commands.push_back(wparam & 0xFFF0);
        return 1; // the command does not run, otherwise the menu test would block
    }
    return CallNextHookEx(nullptr, code, wparam, lparam);
}

} // namespace

TEST_CASE(window_client_area_has_the_requested_size) {
    // The second is larger than most screens, Windows' default limit would cut it.
    for (const WindowSize size : {WindowSize{640, 360}, WindowSize{5000, 3000}}) {
        Window window;
        open_hidden(window, size);
        require_size(window.size(), size.width, size.height);
        require_size(client_size(window), size.width, size.height);
        REQUIRE(!window.minimized());
        REQUIRE(IsWindowVisible(handle_of(window)) == 0);
        const WindowEvents events = window.poll_events();
        REQUIRE(!events.resized);
        REQUIRE(!events.close_requested);
        REQUIRE(!events.escape_pressed);
    }
}

TEST_CASE(window_reports_close_once_and_stays_open) {
    Window window;
    open_hidden(window, {320, 200});
    const HWND handle = handle_of(window);
    REQUIRE(PostMessageW(handle, WM_CLOSE, 0, 0) != 0);
    REQUIRE(window.poll_events().close_requested);
    REQUIRE(!window.poll_events().close_requested);
    REQUIRE(IsWindow(handle) != 0);

    // SendMessage does not enter the queue, it is handled outside poll_events.
    SendMessageW(handle, WM_CLOSE, 0, 0);
    REQUIRE(window.poll_events().close_requested);

    window.close();
    REQUIRE(window.native_handle() == nullptr);
    REQUIRE(IsWindow(handle) == 0);
}

TEST_CASE(window_reports_escape_only) {
    Window window;
    open_hidden(window, {320, 200});
    REQUIRE(PostMessageW(handle_of(window), WM_KEYDOWN, 'A', 0) != 0);
    REQUIRE(!window.poll_events().escape_pressed);
    REQUIRE(PostMessageW(handle_of(window), WM_KEYDOWN, VK_ESCAPE, 0) != 0);
    REQUIRE(window.poll_events().escape_pressed);
    REQUIRE(!window.poll_events().escape_pressed);
}

// The keys themselves are not sent: Windows would send Alt+F4 not to this window but to the one in front at that
// moment.
TEST_CASE(window_ignores_the_menu_keys) {
    Window window;
    open_hidden(window, {320, 200});
    const HWND handle = handle_of(window);
    g_system_commands.clear();
    const HHOOK hook = SetWindowsHookExW(WH_CBT, record_system_command, nullptr, GetCurrentThreadId());
    REQUIRE(hook != nullptr);
    SendMessageW(handle, WM_SYSCOMMAND, SC_KEYMENU, 0); // Alt or F10
    SendMessageW(handle, WM_SYSCOMMAND, SC_KEYMENU, 'f');
    REQUIRE_EQ(g_system_commands.size(), 0);
    SendMessageW(handle, WM_SYSCOMMAND, SC_KEYMENU, ' '); // Alt+Space
    SendMessageW(handle, WM_SYSCOMMAND, SC_CLOSE, 0);     // Alt+F4
    REQUIRE(UnhookWindowsHookEx(hook) != 0);
    REQUIRE_EQ(g_system_commands.size(), 2);
    REQUIRE_EQ(g_system_commands[0], SC_KEYMENU);
    REQUIRE_EQ(g_system_commands[1], SC_CLOSE);

    SendMessageW(handle, WM_SYSCOMMAND, SC_CLOSE, 0);
    REQUIRE(window.poll_events().close_requested);
}

TEST_CASE(window_reports_size_changes) {
    Window window;
    open_hidden(window, {320, 200});
    const HWND handle = handle_of(window);
    constexpr UINT flags = SWP_NOMOVE | SWP_NOZORDER | SWP_NOACTIVATE;

    REQUIRE(SetWindowPos(handle, nullptr, 0, 0, 900, 700, flags) != 0);
    REQUIRE(window.poll_events().resized);
    const WindowSize large = client_size(window);
    REQUIRE_GT(large.width, 320);
    REQUIRE_GT(large.height, 200);
    require_size(window.size(), large.width, large.height);
    REQUIRE(!window.poll_events().resized);

    // There is an area to draw even in the smallest window.
    REQUIRE(SetWindowPos(handle, nullptr, 0, 0, 1, 1, flags) != 0);
    REQUIRE(window.poll_events().resized);
    REQUIRE_GT(window.size().width, 0);
    REQUIRE_GT(window.size().height, 0);
}

TEST_CASE(window_keeps_its_size_while_minimized) {
    Window window;
    open_hidden(window, {320, 200});
    SendMessageW(handle_of(window), WM_SIZE, SIZE_MINIMIZED, 0);
    REQUIRE(!window.poll_events().resized);
    REQUIRE(window.minimized());
    require_size(window.size(), 320, 200);

    SendMessageW(handle_of(window), WM_SIZE, SIZE_RESTORED, MAKELPARAM(320, 200));
    REQUIRE(!window.poll_events().resized);
    REQUIRE(!window.minimized());
}

TEST_CASE(window_wait_sleeps_until_a_message_arrives) {
    Window window;
    open_hidden(window, {320, 200});
    REQUIRE(!window.poll_events().close_requested);
    const HWND handle = handle_of(window);
    std::thread sender([handle] {
        std::this_thread::sleep_for(std::chrono::milliseconds(100));
        REQUIRE(PostMessageW(handle, WM_CLOSE, 0, 0) != 0);
    });
    // Windows can put its own messages in between, but if the wait did not sleep the number of rounds would be very
    // large.
    u32 turns = 0;
    do {
        window.wait_events();
        ++turns;
    } while (!window.poll_events().close_requested);
    sender.join();
    REQUIRE_LT(turns, 100);
}

TEST_CASE(window_title_is_utf8) {
    Window window;
    open_hidden(window, {320, 200});
    window.set_title("k\xC3\xBCp 60 fps");
    wchar_t title[64] = {};
    REQUIRE_GT(GetWindowTextW(handle_of(window), title, 64), 0);
    REQUIRE(std::wstring(title) == L"k\u00FCp 60 fps");
}

TEST_CASE(window_does_not_touch_the_heap) {
    enable_dpi_awareness();
    test::require_no_heap([] {
        Window window;
        if (!window.open({.title = "wimble test", .size = {320, 200}, .visible = false})) {
            return false;
        }
        window.set_title("wimble");
        return !window.poll_events().close_requested;
    });
}
