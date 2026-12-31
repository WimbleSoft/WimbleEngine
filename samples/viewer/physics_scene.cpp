#include "viewer/physics_scene.h"

#include "wimble/core/assert.h"
#include "wimble/core/platform.h"
#include "wimble/ecs/component.h"
#include "wimble/math/mat3.h"
#include "wimble/physics/hull.h"

#include "shaders/box.ps.dxil.h"
#include "shaders/box.ps.spv.h"
#include "shaders/box.vs.dxil.h"
#include "shaders/box.vs.spv.h"
#include "shaders/ground.ps.dxil.h"
#include "shaders/ground.ps.spv.h"
#include "shaders/ground.vs.dxil.h"
#include "shaders/ground.vs.spv.h"

#include <cstring>

namespace wimble::viewer {

namespace {

constexpr usize upload_alignment = 64;
constexpr usize upload_grain = 128; // boxes, 8 KB
constexpr u32 box_vertex_count = 36;
constexpr f32 full_glow_impulse = 5000.0f; // N s, what stops a pyramid box from 5 m/s
constexpr f32 glow_decay = 0.92f; // per step, half of it fades in 8 steps

// Calm earth, stone and plant tones, in the format of BoxInstance::color.
constexpr u32 palette[8] = {0x7FA3BE, 0x6F86AD, 0x86A08C, 0x92877B, 0xA5917A, 0x6E9A90, 0x78A5B8, 0x8F7C94};

u32 body_color(u32 body) {
    // Neighboring numbers are spread to separate tones.
    return palette[(body * 0x9E3779B1u) >> 29];
}

} // namespace

BodyPlace interpolate(const physics::BodyState& from, const physics::BodyState& to, f32 alpha) {
    const DVec3 moved = to.position - from.position;
    const f64 part = static_cast<f64>(alpha);
    const Quat& a = from.rotation;
    const Quat& b = to.rotation;
    // q and -q are the same rotation.
    const f32 cosine = a.x * b.x + a.y * b.y + a.z * b.z + a.w * b.w;
    const f32 old = 1.0f - alpha;
    const f32 now = cosine < 0.0f ? -alpha : alpha;
    return {
        {from.position.x + moved.x * part, from.position.y + moved.y * part, from.position.z + moved.z * part},
        normalize(Quat{a.x * old + b.x * now, a.y * old + b.y * now, a.z * old + b.z * now, a.w * old + b.w * now}),
    };
}

usize PhysicsScene::upload_bytes() {
    return max_box_count * sizeof(BoxInstance) + upload_alignment;
}

bool PhysicsScene::init(gpu::Device& device) {
    device_ = &device;
    box_pipeline_ = device.create_pipeline({
        .vertex = {gpu::shader_bytes(box_vs_dxil), gpu::shader_bytes(box_vs_spv)},
        .pixel = {gpu::shader_bytes(box_ps_dxil), gpu::shader_bytes(box_ps_spv)},
        .depth_format = gpu::Format::d32,
        .depth_test = true,
        .name = "box",
    });
    ground_pipeline_ = device.create_pipeline({
        .vertex = {gpu::shader_bytes(ground_vs_dxil), gpu::shader_bytes(ground_vs_spv)},
        .pixel = {gpu::shader_bytes(ground_ps_dxil), gpu::shader_bytes(ground_ps_spv)},
        .depth_format = gpu::Format::d32,
        .depth_test = true,
        .name = "ground",
    });
    instances_ = device.create_buffer({.bytes = max_box_count * sizeof(BoxInstance), .name = "box instances"});
    if (!box_pipeline_.valid() || !ground_pipeline_.valid() || !instances_.valid()) {
        return false;
    }

    entities_.init({.max_entities = 4096, .max_chunks = 256, .max_archetypes = 16});
    world_.init(::samples::physics::pyramid_world());
    bridge_.init(entities_, world_);
    register_component<BoxLook>("viewer.box_look");
    looks_ = entities_.query<BoxLook>();
    ::samples::physics::build_pyramids(sink(), pyramids_, pyramid_base);
    bridge_.before_step(*jobs_);
    return true;
}

::samples::physics::BodySink PhysicsScene::sink() {
    return {this, [](void* context, const physics::BodyDesc& body) { static_cast<PhysicsScene*>(context)->spawn(body); }};
}

void PhysicsScene::spawn(const physics::BodyDesc& source) {
    // The shape the entity points to must stay until the body is created.
    u32 shape = 0;
    while (shape < shape_count_ && shapes_[shape].hull != source.shapes[0].hull) {
        ++shape;
    }
    if (shape == shape_count_) {
        WIMBLE_CHECK(shape < 3, "physics scene has too many shapes");
        shapes_[shape_count_++] = source.shapes[0];
    }
    physics::BodyDesc body = source;
    body.shapes = &shapes_[shape];
    if (body.type == physics::BodyType::fixed) {
        (void)entities_.create_entity(Pose{}, physics_ecs::BodyRef{}, body);
        return;
    }
    const BoxLook look{0.0f, shapes_[shape].hull->bounds_extent.x, body_color(box_count_ + 1)};
    boxes_[box_count_++] = entities_.create_entity(Pose{}, physics_ecs::BodyRef{}, body, look);
}

void PhysicsScene::update_glow() {
    entities_.for_each(looks_, [](Entity, BoxLook& look) { look.glow *= glow_decay; });
    const physics::StepEvents& events = world_.events();
    for (u32 i = 0; i < events.impact_count; ++i) {
        const physics::ImpactEvent& impact = events.impacts[i];
        const u64 users[2] = {impact.user_a, impact.user_b};
        for (const u64 user : users) {
            const Entity entity = physics_ecs::entity_of(user);
            if (entities_.is_alive(entity) && entities_.has<BoxLook>(entity)) {
                f32& glow = entities_.get<BoxLook>(entity).glow;
                glow += impact.impulse / full_glow_impulse;
                glow = glow < 1.0f ? glow : 1.0f;
            }
        }
    }
}

bool PhysicsScene::resize(u32 width, u32 height) {
    if (depth_.valid()) {
        device_->destroy(depth_);
    }
    depth_ = device_->create_texture(
        {.width = width, .height = height, .format = gpu::Format::d32, .name = "scene depth"});
    aspect_ = static_cast<f32>(width) / static_cast<f32>(height);
    return depth_.valid();
}

u64 PhysicsScene::advance(u32 steps, f32 alpha) {
    const u64 start = platform::now_ns();
    for (u32 i = 0; i < steps; ++i) {
        if (step_ == throw_step) {
            ::samples::physics::throw_boxes(sink());
        }
        bridge_.before_step(*jobs_);
        world_.step(*jobs_);
        bridge_.after_step(*jobs_);
        update_glow();
        step_ns_[step_ % summary_steps] = world_.stats().total_ns;
        ++step_;
    }
    alpha_ = alpha;
    return platform::now_ns() - start;
}

PhysicsScene::StepSummary PhysicsScene::step_summary() const {
    const u64 count = step_ < summary_steps ? step_ : summary_steps;
    u64 sum = 0;
    u64 worst = 0;
    for (u64 i = 0; i < count; ++i) {
        sum += step_ns_[i];
        worst = step_ns_[i] > worst ? step_ns_[i] : worst;
    }
    const physics::StepStats& stats = world_.stats();
    return {count != 0 ? sum / count : 0, worst, stats.awake_bodies, stats.manifolds};
}

Camera PhysicsScene::camera() const {
    const f64 time = step_ == 0 ? 0.0 : static_cast<f64>(step_ - 1) + static_cast<f64>(alpha_);
    return physics_camera(time, aspect_);
}

void PhysicsScene::write_instances(void* target, const DVec3& origin) {
    BoxInstance* const instances = static_cast<BoxInstance*>(target);
    jobs_->parallel_for(box_count_, upload_grain, [this, instances, &origin](usize begin, usize end, u32) {
        for (usize i = begin; i < end; ++i) {
            const Pose& pose = entities_.get<Pose>(boxes_[i]);
            const BoxLook& look = entities_.get<BoxLook>(boxes_[i]);
            physics::BodyState now{};
            now.position = {pose.position[0], pose.position[1], pose.position[2]};
            now.rotation = {pose.rotation[0], pose.rotation[1], pose.rotation[2], pose.rotation[3]};
            const physics::BodyId id = entities_.get<physics_ecs::BodyRef>(boxes_[i]).id();
            const BodyPlace place = interpolate(world_.previous_state(id), now, alpha_);
            const Mat3 turn = mat3_from_quat(place.rotation);
            const wimble::Vec3 offset = to_vec3(place.position - origin);
            const u32 glow = static_cast<u32>(look.glow * 255.0f + 0.5f);
            const BoxInstance instance{
                {
                    {turn.cx.x, turn.cy.x, turn.cz.x, offset.x},
                    {turn.cx.y, turn.cy.y, turn.cz.y, offset.y},
                    {turn.cx.z, turn.cy.z, turn.cz.z, offset.z},
                },
                {look.half_size, look.half_size, look.half_size},
                look.color | (glow << 24),
            };
            // Upload memory must only be written in order.
            std::memcpy(instances + i, &instance, sizeof(instance));
        }
    });
}

u64 PhysicsScene::record(gpu::CommandList& list, gpu::TextureHandle target) {
    const Camera view = camera();
    const usize instance_bytes = box_count_ * sizeof(BoxInstance);

    const u64 upload_start = platform::now_ns();
    const gpu::UploadAllocation upload = device_->allocate_upload(instance_bytes, upload_alignment);
    write_instances(upload.data, DVec3{view.position.x, view.position.y, view.position.z});
    const u64 upload_ns = platform::now_ns() - upload_start;

    const u32 upload_zone = list.begin_zone("upload");
    if (uploaded_) {
        list.transition(instances_, gpu::BufferUse::shader_read, gpu::BufferUse::copy_dest);
    }
    uploaded_ = true;
    list.copy_buffer(instances_, 0, upload.buffer, upload.offset, instance_bytes);
    list.transition(instances_, gpu::BufferUse::copy_dest, gpu::BufferUse::shader_read);
    list.end_zone(upload_zone);

    ScenePush ground_push{
        .clip_rows = {},
        .camera_position = {view.position.x, view.position.y, view.position.z},
        .vertex_buffer = 0,
        .sky_color = {sky_color.r, sky_color.g, sky_color.b},
        .transform_buffer = device_->shader_index(instances_),
        .agent_buffer = 0,
    };
    std::memcpy(ground_push.clip_rows, view.clip_rows, sizeof(ground_push.clip_rows));
    // The instances are relative to the camera: for the boxes the camera is at the origin. The depth row does not
    // depend on the position.
    ScenePush box_push = ground_push;
    for (f32& value : box_push.camera_position) {
        value = 0.0f;
    }
    box_push.clip_rows[0][3] = 0.0f;
    box_push.clip_rows[1][3] = 0.0f;
    box_push.clip_rows[3][3] = 0.0f;

    const u32 draw_zone = list.begin_zone("draw");
    list.transition(depth_, gpu::TextureUse::undefined, gpu::TextureUse::depth_target);
    list.begin_render_pass({
        .color = {.texture = target},
        .depth = {.texture = depth_, .store = gpu::StoreOp::discard},
    });
    list.set_push_constants(&box_push, sizeof(box_push));
    list.set_pipeline(box_pipeline_);
    list.draw(box_vertex_count, box_count_);
    // The ground comes later: pixels covered by the boxes are not painted for nothing.
    list.set_push_constants(&ground_push, sizeof(ground_push));
    list.set_pipeline(ground_pipeline_);
    list.draw(6, 1);
    list.end_render_pass();
    list.end_zone(draw_zone);
    return upload_ns;
}

} // namespace wimble::viewer
