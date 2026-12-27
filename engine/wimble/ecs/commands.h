#pragma once

#include "wimble/core/types.h"
#include "wimble/ecs/component.h"
#include "wimble/ecs/entity.h"
#include "wimble/ecs/world.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"

#include <cstring>
#include <new>
#include <type_traits>

namespace wimble {

namespace detail {

class SystemPart;

enum class CommandKind : u32 { create, destroy, add, remove };

// Kayıtlar 8 bayt hizalıdır, bytes değerleriyle birlikte sonraki kayda uzaklıktır.
struct CommandHeader {
    CommandKind kind;
    u32 bytes;
};

// Arkasında count tane ComponentValue, onların arkasında değerler durur.
struct alignas(8) CreateCommand {
    CommandHeader header;
    Entity result; // uygulanınca yazılır, ona kadar geçersiz
    u32 count;
};

// destroy, add ve remove. Değer kaydın arkasında durur.
struct ComponentCommand {
    CommandHeader header;
    Entity entity;
    const CreateCommand* pending; // null değilse hedef onun sonucudur
    const void* value;
    u32 component;
};

struct CommandBlock {
    CommandBlock* next;
    usize used;
};

// Uygulama sırası. call: sistem gövdesinin kaydettikleri çift, paralel çağrılar tek sayı alır.
struct StreamKey {
    u32 system;
    u32 call;
    u64 begin; // parçanın ilk öğesi
};

struct CommandStream {
    StreamKey key;
    CommandStream* next;
    CommandBlock* first;
};

// Worker başına. Bir parça beklerken aynı worker başka parçalara kayıt yapabilir, bu yüzden akışlar arenadan
// alınan bağlı bloklardır. Arena uygulamadan sonra sıfırlanır.
struct alignas(64) WorkerCommands {
    Arena arena;
    CommandStream* streams = nullptr;
    SystemPart* current = nullptr; // bu worker'ın en içte çalıştırdığı parça
    u64 last_writer = 0; // bu bellekle kurulan son yazıcının numarası, güncellemeler arasında da artar
};

template <class T>
inline constexpr usize stored_bytes = std::is_empty_v<T> ? 0 : align_up(sizeof(T), 8);

} // namespace detail

// Komutlar uygulanınca oluşacak entity. Yalnızca onu döndüren yazıcının sonraki komutlarına hedef olabilir.
class PendingEntity {
private:
    friend class Commands;

    PendingEntity(const detail::CreateCommand* command, const detail::WorkerCommands* memory, u64 writer)
        : command_(command), memory_(memory), writer_(writer) {}

    const detail::CreateCommand* command_;
    // Yazıcının kimliği. Arenadaki bir adres yetmezdi: sıfırlanan arena sonraki güncellemede aynı adresi verir.
    const detail::WorkerCommands* memory_;
    u64 writer_;
};

// Yapısal değişiklikleri kaydeder, Schedule::update bütün sistemler bitince uygular. Yalnızca verildiği parçada
// kullanılır: parçanın içinden açılan parallel_for'da kayıt yapılamaz. Ölü entity'ye verilen komut atlanır.
class Commands {
public:
    Commands(const Commands&) = delete;
    Commands& operator=(const Commands&) = delete;

    template <class... Ts>
    PendingEntity create_entity(const Ts&... components) {
        static_assert(detail::are_distinct<Ts...>, "a component is given twice");
        constexpr usize count = sizeof...(Ts);
        constexpr usize bytes = sizeof(detail::CreateCommand) + count * sizeof(ComponentValue) +
                                (usize{0} + ... + detail::stored_bytes<Ts>);
        u8* const memory = record(bytes);
        const auto* const command = new (memory) detail::CreateCommand{
            {detail::CommandKind::create, static_cast<u32>(bytes)}, {}, static_cast<u32>(count)};
        [[maybe_unused]] u8* value = memory + sizeof(detail::CreateCommand);
        [[maybe_unused]] u8* data = value + count * sizeof(ComponentValue);
        (store(value, data, components), ...);
        return {command, memory_, writer_};
    }

    void destroy_entity(Entity entity) { push(detail::CommandKind::destroy, entity, nullptr, 0, 0); }
    void destroy_entity(PendingEntity entity) {
        push(detail::CommandKind::destroy, {}, resolve(entity), 0, 0);
    }

    template <class T>
    void add(Entity entity, const T& value) {
        push_value(entity, nullptr, value);
    }
    template <class T>
    void add(PendingEntity entity, const T& value) {
        push_value({}, resolve(entity), value);
    }
    // Sıfırlanmış olarak.
    template <class T>
    void add(Entity entity) {
        push(detail::CommandKind::add, entity, nullptr, component_index<T>(), 0);
    }
    template <class T>
    void add(PendingEntity entity) {
        push(detail::CommandKind::add, {}, resolve(entity), component_index<T>(), 0);
    }

    template <class T>
    void remove(Entity entity) {
        push(detail::CommandKind::remove, entity, nullptr, component_index<T>(), 0);
    }
    template <class T>
    void remove(PendingEntity entity) {
        push(detail::CommandKind::remove, {}, resolve(entity), component_index<T>(), 0);
    }

private:
    friend class detail::SystemPart;

    Commands(detail::WorkerCommands& memory, const JobSystem& jobs, u32 worker, const detail::StreamKey& key, bool open)
        : memory_(&memory), writer_(++memory.last_writer), jobs_(&jobs), key_(key), worker_(worker), open_(open) {}

    template <class T>
    static void store(u8*& value, u8*& data, [[maybe_unused]] const T& component) {
        new (value) ComponentValue{component_index<T>(), data};
        if constexpr (!std::is_empty_v<T>) {
            std::memcpy(data, &component, sizeof(T));
        }
        value += sizeof(ComponentValue);
        data += detail::stored_bytes<T>;
    }

    template <class T>
    void push_value(Entity entity, const detail::CreateCommand* pending, [[maybe_unused]] const T& value) {
        [[maybe_unused]] void* const target =
            push(detail::CommandKind::add, entity, pending, component_index<T>(), detail::stored_bytes<T>);
        if constexpr (!std::is_empty_v<T>) {
            std::memcpy(target, &value, sizeof(T));
        }
    }

    [[nodiscard]] const detail::CreateCommand* resolve(const PendingEntity& entity) const {
        WIMBLE_ASSERT(entity.memory_ == memory_ && entity.writer_ == writer_,
                      "pending entity belongs to other commands");
        return entity.command_;
    }

    // Değerin yazılacağı yeri döndürür, value_bytes 0 ise null.
    void* push(detail::CommandKind kind, Entity entity, const detail::CreateCommand* pending, u32 component,
               usize value_bytes);
    [[nodiscard]] u8* record(usize bytes);
    [[nodiscard]] void* allocate(usize bytes);
    void add_block(usize bytes);
    // Sonraki komutlar yeni anahtarla sıralanır.
    void begin_stream(const detail::StreamKey& key);

    detail::WorkerCommands* memory_;
    u64 writer_; // memory_ içinde tek
    const JobSystem* jobs_;
    detail::StreamKey key_;
    // İlk komutta açılır, komut kaydetmeyen parça bellek kullanmaz.
    detail::CommandStream* stream_ = nullptr;
    detail::CommandBlock* block_ = nullptr;
    usize block_left_ = 0;
    u32 worker_;
    bool open_;
};

} // namespace wimble
