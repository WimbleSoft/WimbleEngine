#pragma once

#include "wimble/core/types.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/body.h"
#include "wimble/physics/storage.h"

#include <atomic>

namespace wimble::physics {

enum class JointType : u8 { spherical, hinge };

// İlk 24 float üç sekizli olarak okunur. Açılar B'nin A'ya göre duruşundan, dönüş çerçevelerin Y ekseni çevresinde.
// Menteşede frame_a aralığın ortasını gösterir, lower ve upper oradan ölçülür.
struct alignas(64) Joint {
    Vec3 anchor_a; // gövdenin kaydındaki konuma göre, gövdenin ekseninde
    f32 lower;
    Vec3 anchor_b;
    f32 upper;
    Quat frame_a;
    Quat frame_b;
    // 0-2: noktanın, dünya ekseninde. 3-5: küreselde sürtünme torkunun, menteşede iki hizalama ve sürtünme.
    // 6: koni. 7: alt sınır eksi üst sınır. Çözücü yazar.
    f32 impulses[8];
    f32 cone;
    f32 friction_torque;
    u32 body_a;
    u32 body_b;
    u32 generation; // tekse eklem yaşıyor
    u32 next[2]; // iki gövdenin listesinde sonraki bağ
    JointType type;
    u8 color;
};
static_assert(sizeof(Joint) == 128);

// Aynı renkten ve türden, birlikte çözülen en çok sekiz eklem.
struct JointGroup {
    u32 first; // JointSet::order içinde
    u32 count;
    JointType type;
};

// Eklemlerin havuzu, gövde başına eklem listesi ve renkler. Aynı renkteki hiçbir iki eklem aynı hareketli gövdeye
// dokunmaz, türleri farklı olsa da. set_awake dışında yalnızca tek thread'den değişir.
class JointSet {
public:
    static constexpr u32 color_count = 32;

    // Yer yoksa WIMBLE_CHECK.
    void init(Arena& arena, u32 max_joints);

    // source'un numarası, rengi ve bağları boştur. Yer ya da iki gövdede birden boş renk yoksa no_index. Her gövdede en
    // çok 16 eklem varsa renk hep bulunur. awake: gövdelerinden en az biri hareketli ve uyanık.
    u32 add(const Joint& source, Body* bodies, bool awake);
    void remove(u32 index, Body* bodies);

    [[nodiscard]] bool is_valid(JointId id) const {
        return id.index < pool_.end() && (id.generation & 1) != 0 && joints_[id.index].generation == id.generation;
    }
    // İki gövde arasında eklem var mı.
    [[nodiscard]] bool connects(const Body* bodies, u32 body, u32 other) const;
    // visit(eklem, öbür gövde), gövdenin her eklemi için.
    template <class F>
    void for_each_of(const Body* bodies, u32 body, const F& visit) const {
        for (u32 link = bodies[body].first_joint; link != no_index; link = joints_[link / 2].next[link % 2]) {
            const Joint& joint = joints_[link / 2];
            visit(link / 2, link % 2 == 0 ? joint.body_b : joint.body_a);
        }
    }

    // Uyuyan eklem gruplara girmez. Bir eklemi iki gövdesinin worker'ı birden, aynı değere getirebilir. Ardından
    // groups_changed çağrılır.
    void set_awake(u32 index, bool awake) {
        lists_[index].store(awake ? list_of(joints_[index]) : no_list, std::memory_order_relaxed);
    }
    void groups_changed() { changed_ = true; }

    // Eklem eklendiyse, silindiyse, uyuduysa ya da uyandıysa grupları yeniden dizer: önce renk, sonra tür, sonra
    // numara. Farklı ragdoll'ların aynı yerdeki eklemleri böylece yan yana gelir, yalnızca listenin son grubunda boş
    // şerit kalır.
    void update_groups();
    // color'ın grupları [color_begin(color), color_begin(color + 1)).
    [[nodiscard]] u32 color_begin(u32 color) const { return color_first_group_[color]; }
    [[nodiscard]] const JointGroup& group(u32 index) const { return groups_[index]; }
    [[nodiscard]] u32 group_capacity() const { return group_capacity_; }
    // Grupların eklemlerinin numaraları, awake_count() tane.
    [[nodiscard]] const u32* order() const { return order_; }
    [[nodiscard]] u32 awake_count() const { return awake_count_; }

    [[nodiscard]] u32 count() const { return pool_.used(); }
    [[nodiscard]] Joint& joint(u32 index) { return joints_[index]; }
    [[nodiscard]] const Joint& joint(u32 index) const { return joints_[index]; }

private:
    static constexpr u32 type_count = 2;
    static constexpr u8 no_list = 0xFF;
    static_assert(color_count * type_count < no_list);

    [[nodiscard]] static u8 list_of(const Joint& joint) {
        return static_cast<u8>(joint.color * type_count + static_cast<u32>(joint.type));
    }
    void unlink(Body& body, u32 link);

    Joint* joints_ = nullptr;
    // Eklemin renk ve türe göre listesi, uyuyorsa ya da silinmişse no_list. Ayrı durur: gruplar tek çekirdekte dizilir,
    // eklemlerin kendisi okunsa her biri ayrı bir önbellek kaçırması olurdu.
    std::atomic<u8>* lists_ = nullptr;
    u32 awake_count_ = 0;
    IndexPool pool_;
    u32* order_ = nullptr;
    JointGroup* groups_ = nullptr;
    u32 group_capacity_ = 0;
    u32 color_first_group_[color_count + 1] = {};
    bool changed_ = false;
};

} // namespace wimble::physics
