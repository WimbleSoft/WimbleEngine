#pragma once

#include "wimble/core/types.h"

namespace wimble {

// Çizilebilir alan, fiziksel piksel.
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

// Son poll_events çağrısından beri olanlar.
struct WindowEvents {
    bool close_requested; // pencere kendiliğinden kapanmaz, kararı çağıran verir
    bool resized;
    bool escape_pressed;
};

// Süreç başlangıcında, ilk pencereden önce çağrılır.
void enable_dpi_awareness();

// Bütün çağrılar pencereyi açan thread'den yapılır.
class Window {
public:
    Window() = default;
    ~Window() { close(); }
    Window(const Window&) = delete;
    Window& operator=(const Window&) = delete;

    [[nodiscard]] bool open(const WindowDesc& desc);
    void close();

    // Bekleyen mesajları işler ve hemen döner. Kullanıcı pencereyi sürüklerken ya da boyutlandırırken Windows kendi
    // mesaj döngüsünü çalıştırır, çağrı o bitene kadar dönmez.
    [[nodiscard]] WindowEvents poll_events();
    // Yeni bir mesaj gelene kadar uyur, mesajı işlemez. Küçültülmüş pencerede poll_events'ler arasında çağrılır.
    void wait_events();

    void set_title(const char* title); // UTF-8

    // Küçültülmüşken son boyut korunur.
    [[nodiscard]] WindowSize size() const { return state_.size; }
    [[nodiscard]] bool minimized() const { return state_.minimized; }
    // Windows'ta HWND.
    [[nodiscard]] void* native_handle() const { return handle_; }

    // Pencere yordamının yazdığı durum.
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
