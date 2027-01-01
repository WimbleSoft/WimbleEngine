#pragma once

#include "wimble/core/types.h"
#include "wimble/jobs/job_system.h"
#include "wimble/memory/arena.h"
#include "wimble/physics/body.h"
#include "wimble/physics/contacts.h"
#include "wimble/physics/events.h"
#include "wimble/physics/joints.h"
#include "wimble/physics/query.h"
#include "wimble/physics/requests.h"
#include "wimble/physics/sleep.h"
#include "wimble/physics/solver_body.h"
#include "wimble/physics/solver_contact.h"
#include "wimble/physics/solver_joint.h"
#include "wimble/physics/sort.h"
#include "wimble/physics/stages.h"
#include "wimble/physics/storage.h"
#include "wimble/physics/sweep.h"
#include "wimble/physics/tiles.h"
#include "wimble/physics/tree.h"
#include "wimble/physics/types.h"

#include <atomic>

namespace wimble::physics {

// Changing calls other than step are made only between steps and from one thread.
class World {
public:
    World() = default;
    ~World() { destroy(); }
    World(const World&) = delete;
    World& operator=(const World&) = delete;

    // Allocates all memory once, WIMBLE_CHECK if it is not enough. Also stops if the needed processor instructions are
    // missing.
    void init(const WorldDesc& desc);
    void destroy();

    // If one of the upper limits is reached returns an invalid id and the world does not change. WIMBLE_CHECK on a
    // broken description.
    BodyId create_body(const BodyDesc& desc);
    void destroy_body(BodyId id);
    [[nodiscard]] bool is_valid(BodyId id) const;
    // The state at the end of the last finished step.
    [[nodiscard]] BodyState state(BodyId id) const;
    // The state at the end of the step before that, drawing interpolates between the two. If the body has no history it
    // is the same as state.
    [[nodiscard]] BodyState previous_state(BodyId id) const;
    // Cannot be given to a static body. Wakes a sleeper.
    void set_velocity(BodyId id, Vec3 linear, Vec3 angular);

    // The material table, from 0 to max_materials - 1. init sets all of them to the default: friction 0.6, restitution
    // 0. A change applies in the next step to existing contacts too. It does not wake sleepers: one number in the table
    // would wake the whole map, a sleeper sees the new one when it wakes.
    void set_material(u8 number, const Material& value);
    // Changes the number of all shapes of the body. Wakes it and what it touches. Has no effect on a mesh whose own
    // triangles carry materials.
    void set_body_material(BodyId id, u8 number);

    // Bodies that touch or are joined and have been still for half a second fall asleep together. They also wake
    // together, inside the next step; if max_awake is full, when there is space.
    void wake(BodyId id);
    // A static body is never awake, a kinematic body is always awake.
    [[nodiscard]] bool is_awake(BodyId id) const;
    [[nodiscard]] u32 awake_count() const { return awake_count_; }

    // At least one of the bodies must be moving. Returns an invalid id if there is no space or no color free in both
    // bodies; up to 16 joints per body there is always a color. A joint whose body is removed is removed too.
    JointId create_joint(const SphericalDesc& desc);
    JointId create_joint(const HingeDesc& desc);
    void destroy_joint(JointId id);
    [[nodiscard]] bool is_joint_valid(JointId id) const { return bodies_ != nullptr && joints_.is_valid(id); }

    // Places or replaces the tile whose corner is (256 x, 256 z), or removes it if tile is null; needs
    // WorldDesc::has_tiles. Applied at the start of the next steps, in request order, at most two tiles per step. The
    // tile's memory must live until the step in which it is removed or replaced has finished, is_tile_used tells when.
    // Two tiles whose x and z are apart by multiples of 16 cannot be there together: if another holds the place it
    // returns false, that one must be removed first.
    //
    // When a tile arrives the sleepers on it wake. When it is removed the ones on it wait in place, their velocities
    // are stored.
    bool set_tile(i32 x, i32 z, const Tile* tile);
    // Is the tile in some place or waiting to be placed. If not, its memory can be released.
    [[nodiscard]] bool is_tile_used(const Tile* tile) const;
    // From the applied tiles, the height of the surface the contacts see. Minus infinity where there is no tile or
    // terrain, and in a hole.
    [[nodiscard]] f32 terrain_height(f64 x, f64 z) const;

    // In the state of the last finished step. While no step is running they can be called from any thread at the same
    // time. The result of rays[i] is in hits[i]; eight consecutive queries walk together, putting ones close to each
    // other side by side makes them faster. After a body is added or removed they are right but slow until the next
    // step.
    void raycast(const Ray* rays, Hit* hits, u32 count) const;
    void sweep(const SweepQuery* sweeps, Hit* hits, u32 count) const;
    // The capacity lowest numbered bodies touching the shape, in number order. Returns the total number touching. All
    // tiles together count as one body, with an invalid id and at the very end.
    u32 overlap(const OverlapQuery& query, BodyId* out, u32 capacity) const;

    // Advances by step_dt. Called from a worker of jobs.
    void step(JobSystem& jobs);

    // The collisions and frictions of the last step, valid until the next step.
    [[nodiscard]] const StepEvents& events() const { return events_; }

    // Can be called from any thread, also while a step is running. The requests are applied at the start of the first
    // step that begins after the writer is destroyed, in (stream, key) order. Two parts going to one step can share the
    // same key only if they were written one after another from the same thread.
    [[nodiscard]] RequestWriter requests(u32 stream, u64 key);

    // For the bridge. The bodies whose position may have changed in the last step: those awake, those that fell asleep
    // in that step and those that were moved.
    [[nodiscard]] const u32* awake_bodies() const { return awake_bodies_; }
    [[nodiscard]] const u32* new_sleepers() const { return sleepers_; }
    [[nodiscard]] u32 new_sleeper_count() const { return settle_steps_ == 2 ? sleeper_count_ : 0u; }
    template <class F>
    void for_each_placed(const F& visit) const {
        if (has_placed_) {
            placed_.for_each(body_pool_.end(), visit);
        }
    }
    // All body numbers are smaller than this.
    [[nodiscard]] u32 body_end() const { return body_pool_.end(); }
    // An invalid id if the slot is empty.
    [[nodiscard]] BodyId body_at(u32 index) const {
        const u32 generation = bodies_[index].generation;
        return (generation & 1) != 0 ? BodyId{index, generation} : BodyId{};
    }
    [[nodiscard]] u64 user(BodyId id) const { return users_[id.index]; }
    [[nodiscard]] const WorldDesc& desc() const { return desc_; }

    // The position, rotation and velocity bits of the living bodies, in body number order.
    [[nodiscard]] u64 state_hash() const;
    [[nodiscard]] const StepStats& stats() const { return stats_; }
    [[nodiscard]] const ContactSet& contacts() const { return contacts_; }

private:
    friend struct WorldTesting;
    struct SolverStages;

    // The phases in which the stage times are gathered. new_pairs, colors, sleep_lists, event_lists and separate
    // contain only stages with one part.
    enum Phase : u32 {
        phase_tree,
        phase_pairs,
        phase_new_pairs,
        phase_fill_pairs,
        phase_contacts,
        phase_colors,
        phase_color_changes,
        phase_prepare,
        phase_joints,
        phase_solve,
        phase_finish,
        phase_sleep,
        phase_sleep_lists,
        phase_events,
        phase_event_lists,
        phase_find_deep,
        phase_separate,
        phase_count,
    };
    static_assert(phase_count <= StageRunner::max_phases);

    struct alignas(64) WorkerData {
        u32 new_pair_next; // the empty part of the piece in new_pairs_ reserved for this worker
        u32 new_pair_end;
        u32 moved_shapes;
        u32 manifolds;
        u32 reused_manifolds;
        u32 points;
        u32 rested_bodies;
        u32 unlisted_surfaces; // triangle mesh surfaces that did not fit in the chain
        u32 staged_surface; // the empty slot in staged_ that this worker took, or no_index
        u32 swept_bodies;
        u32 lifted_bodies;
        u32 lively_bodies;
        u32 suspended_bodies;
        u32 deep_pairs;
    };

    static constexpr u32 event_candidates = 8192;
    struct EventCandidates {
        u64* keys = nullptr; // its strength and the number of the pair
        std::atomic<u32> count{0}; // can exceed event_candidates
    };
    // A pair looked at in a round of the separation.
    struct NearPair {
        u32 number;
        bool is_too_deep;
        CurrentSurface surface; // if it is too deep and not a triangle mesh
    };
    // This step of the touching pair, in world axes.
    struct ContactMeasure {
        DVec3 position;
        Vec3 normal;
        f32 impulse;
        f32 approach_speed;
        f32 energy;
        Vec3 impact_slide; // at the start of the step
        f32 normal_force;
        f32 friction_force;
        Vec3 slide; // at the end of the step
        f32 slide_speed;
        Vec3 advance;
        f32 rolling_speed;
        u8 material_a;
        u8 material_b;

        [[nodiscard]] bool is_impact() const;
        [[nodiscard]] bool is_friction() const;
        [[nodiscard]] f32 friction_power() const;
    };

    struct CastResult {
        SurfaceHit surface;
        u32 body; // no_index if it did not touch, the slot's body on a tile
        u32 shape;
    };

    // Consecutive contact or joint groups solved in the same stage: either one large color or several small ones. Small
    // ones are solved in a single part, in color order; waiting for all workers for each of them would take longer than
    // solving.
    struct SolverRun {
        World* world;
        u32 first_batch;
        u32 batch_count;
        u32 first_color;
        u32 end_color;
        bool single_part;
    };

    template <void (World::*Function)(u32 begin, u32 end, u32 worker)>
    static void stage(void* context, u32 begin, u32 end, u32 worker) {
        (static_cast<World*>(context)->*Function)(begin, end, worker);
    }

    // Stages whose ranges are spread over the workers.
    void find_suspended(u32 begin, u32 end, u32 worker); // places in the awake list
    void find_pairs(u32 begin, u32 end, u32 worker);
    void fill_new_pairs(u32 begin, u32 end, u32 worker);
    void collide_pairs(u32 begin, u32 end, u32 worker); // blocks of eight pairs
    void finish_new_surfaces(u32 begin, u32 end, u32 worker); // words of touched_ and grown_
    void gather_color_changes(u32 begin, u32 end, u32 worker); // words of changed_
    void finish_bodies(u32 begin, u32 end, u32 worker);
    void find_deep_pairs(u32 begin, u32 end, u32 worker); // blocks of eight pairs
    void measure_near_pairs(u32 begin, u32 end, u32);
    void wake_bodies(u32 begin, u32 end, u32); // new entries in the awake list
    void list_woken_pairs(u32 begin, u32 end, u32); // words of changing_pairs_
    void settle_bodies(u32 begin, u32 end, u32);
    void begin_islands(u32 begin, u32 end, u32);
    void join_pairs(u32 begin, u32 end, u32);
    void join_joints(u32 begin, u32 end, u32);
    void find_restless(u32 begin, u32 end, u32);
    void put_to_sleep(u32 begin, u32 end, u32);
    void drop_sleeping_colors(u32 begin, u32 end, u32);
    void gather_events(u32 begin, u32 end, u32); // living pairs
    void gather_event_block(u32 begin, u32 end); // at most gather_grain of them
    void fill_impacts(u32 begin, u32 end, u32);
    void fill_frictions(u32 begin, u32 end, u32);
    // Stages with one part. The size of the following ones depends on their result, and they add those to the list
    // themselves.
    void start_search(u32, u32, u32);
    void update_pairs(u32, u32, u32);
    void number_new_pairs(u32, u32, u32);
    void place_new_surfaces(u32, u32, u32);
    void remove_ended_pairs(u32, u32, u32);
    void finish_wake(u32, u32, u32);
    void count_color_changes(u32, u32, u32);
    void update_colors(u32, u32, u32);
    void finish_step(u32, u32, u32);
    void select_events(u32, u32, u32);
    void start_separation(u32, u32, u32);
    void start_rounds(u32, u32, u32);
    void push_near_pairs(u32, u32, u32);
    void end_step(u32, u32, u32);
    void choose_sleepers(u32, u32, u32);
    void finish_sleep(u32, u32, u32);

    void init_events(u32 body_count);
    void begin_events();
    void add_event_stages();
    [[nodiscard]] bool measure_contact(const ContactPair& pair, ContactMeasure& result) const;
    [[nodiscard]] u32 choose_events(EventCandidates& list, bool impacts, u32 limit, u32& dropped);

    void apply_requests();
    void apply_request(const RequestSlot& request);
    void apply_forces();
    void move_body(u32 index, const DVec3& position, const Quat& rotation);
    void cover_motion(u32 body);

    void apply_tile_changes();
    [[nodiscard]] bool has_tile(i32 x, i32 z) const;
    [[nodiscard]] bool has_ground(u32 body) const;
    [[nodiscard]] bool is_on_new_tile(u32 body) const;
    void hold_suspended(u32 begin, u32 end); // places in the awake list
    // A moving body that stays in place in this step: suspended or asleep.
    [[nodiscard]] bool is_held(u32 body) const {
        return is_dynamic(body) && (solver_index_[body] == 0 || bodies_[body].suspended);
    }
    [[nodiscard]] const BodyRecord& contact_record(u32 body, BodyRecord& copy) const;
    [[nodiscard]] Aabb box_in_tile(const Aabb& box, u32 slot) const;
    template <class F>
    void query_tiles(const Aabb& box, const F& visit) const;
    [[nodiscard]] bool has_left(const ContactPair& pair) const;

    void cast_group(const Caster* casters, const u32* masks, u32 count, CastResult* results, u32 jointed_body) const;
    [[nodiscard]] Hit make_hit(const CastResult& result) const;
    template <class Query>
    void cast_all(const Query* queries, Hit* hits, u32 count) const;
    [[nodiscard]] f32 smallest_inner_radius(u32 body) const;
    [[nodiscard]] bool is_fast(u32 body, const SolverBody& moved) const;
    void stop_at_surface(u32 body, const BodyRecord& from, BodyRecord& to) const;
    [[nodiscard]] bool lift_above_terrain(u32 body, const BodyRecord& from, BodyRecord& record) const;

    void collect_moved_shapes();
    void push_new_pair(WorkerData& data, u64 key);
    [[nodiscard]] u32 choose_new_pairs(u32 count);
    void add_contact_stages();
    void search_later(u32 shape);
    void retry_dropped_pairs();
    void refresh_new_pair(WorkerData& data, u32 index);
    [[nodiscard]] bool is_free(u32 body) const;
    [[nodiscard]] bool is_too_deep(const ContactPair& pair, CurrentSurface& surface) const;
    [[nodiscard]] bool push_apart(const CurrentSurface& surface, u32 a, u32 b);
    void add_separation_round();
    bool cover_shape(u32 number, const BodyRecord& record);
    void mark_surface(u32 manifold);
    [[nodiscard]] u32 count_touched_pairs();
    void make_room_for_surfaces(u32 mesh_surfaces);
    void finish_mesh_pair(WorkerData& data, u32 number, ContactPair& pair, bool reused);
    void note_points(u32 number, const ContactPair& pair);
    void count_contact(WorkerData& data, const ContactPair& pair, bool reused);
    void retry_overflow();
    [[nodiscard]] bool evict_dynamic_manifold(u32& end);
    void add_run(SolverRun* runs, u32& run_count, u32 color, u32 first_batch, u32 batch_count, bool splittable);
    void add_solver_stages();
    // The connection points are given at the origin of the bodies.
    JointId add_joint(Joint& joint, BodyId a, BodyId b);
    void add_tree_stages(BoxTree& tree);
    void update_trees();
    [[nodiscard]] bool is_dynamic(u32 body) const { return bodies_[body].type == BodyType::dynamic; }

    [[nodiscard]] bool is_asleep(u32 body) const { return solver_index_[body] == 0 && is_dynamic(body); }
    [[nodiscard]] bool is_driven(u32 body) const;
    void request_wake(u32 body);
    void wake_touched(const ContactPair& pair);
    [[nodiscard]] bool wake_islands();
    void move_shapes(BoxTree& from, BoxTree& to);
    [[nodiscard]] bool update_rest_timer(u32 body, const BodyRecord& record);
    [[nodiscard]] bool is_rested(u32 body) const;
    void add_island_stages();
    void join_bodies(u32 a, u32 b);

    [[nodiscard]] const BodyRecord* records() const { return records_[current_]; }
    // The result of the running step.
    [[nodiscard]] BodyRecord* next_records() const { return records_[(current_ + 1) % 3]; }
    [[nodiscard]] BodyState state_in(const BodyRecord* copy, BodyId id) const;

    WorldDesc desc_;
    Arena memory_;
    f32 substep_dt_ = 0.0f;
    u32 worker_count_ = 0; // of this step
    u32 current_ = 0; // the copy of the last finished step
    BodyRecord* records_[3] = {};
    Body* bodies_ = nullptr;
    IndexPool body_pool_;
    Shape* shapes_ = nullptr;
    Aabb* fat_boxes_ = nullptr; // per shape, the box in the tree
    IndexPool shape_pool_;
    u32 mesh_shape_count_ = 0;
    Material materials_[max_materials];

    // A 16 x 16 table that wraps around the world. A slot's body record comes after max_bodies, its position is the
    // tile's corner.
    struct TilePlace {
        i32 x;
        i32 z;
    };
    struct TileChange {
        TilePlace place;
        const Tile* tile;
    };
    const Tile* tiles_[tile_slots] = {};
    TilePlace tile_places_[tile_slots] = {};
    u32 tile_count_ = 0;
    TileChange tile_changes_[tile_slots] = {}; // at most one per slot, in request order
    u32 tile_change_count_ = 0;
    static constexpr u32 tile_changes_per_step = 2;
    u32 new_tiles_[tile_changes_per_step] = {}; // the slots of those that arrived in this step
    u32 new_tile_count_ = 0;
    ShapeTable all_shapes_{nullptr}; // those of shapes_ and of the tiles

    u32* awake_bodies_ = nullptr; // moving and kinematic
    u32 awake_count_ = 0;
    u32* solver_index_ = nullptr; // per body: its place in awake_bodies_ + 1, 0 for a static and a sleeping body

    SolverBodies solver_{}; // filled at the start of the step
    SolverBody* solver_bodies_ = nullptr;
    BodyInertia* inertias_ = nullptr;
    UnpushedMotion* unpushed_ = nullptr;
    WorldInertia* gyroscopic_inertias_ = nullptr;
    u8* gyroscopic_lanes_ = nullptr;
    ContactSources contact_sources_{}; // filled at the start of the step
    // ContactBatch<f32x8>, or ContactBatch<f32x8_ref> in tests. While the solver is not running the same memory is
    // new_pairs_, sort_scratch_ and color_changes_, during the contact computation staged_ and after the solver
    // near_pairs_.
    void* batches_ = nullptr;
    SolverRun runs_[ContactSet::color_count] = {};
    u32 run_count_ = 0;
    u32 color_first_batch_[ContactSet::color_count] = {};
    JointSet joints_;
    JointSources joint_sources_{}; // filled at the start of the step
    void* joint_batches_ = nullptr; // JointBatch<W>, W the same as in batches_
    SolverRun joint_runs_[JointSet::color_count] = {};
    u32 joint_run_count_ = 0;
    bool reference_solver_ = false;

    BoxTree static_tree_;
    BoxTree moving_tree_; // only the awake ones
    BoxTree sleeping_tree_;

    u32 step_index_ = 0;
    u32 sleeping_count_ = 0;
    RestTimer* rest_timers_ = nullptr; // per body
    IslandLink* island_links_ = nullptr; // per body, valid only for a sleeper
    SleepingIsland* sleeping_islands_ = nullptr; // indexed by IslandLink::island
    IndexPool sleeping_island_pool_;
    IslandForest islands_;
    AtomicBits restless_; // places in the awake list: those whose group cannot sleep
    AtomicBits wake_requests_; // sleeping bodies whose group will be woken
    AtomicBits changing_pairs_; // the pairs of bodies that fall asleep or wake whose entry in the live list changes
    AtomicBits changing_shapes_; // the shapes of the same bodies that change trees
    u32* sleepers_ = nullptr; // the ones that fell asleep last
    u32 sleeper_count_ = 0;
    u32 settle_steps_ = 0; // for how many more steps sleepers_ will be written
    bool search_started_ = false; // this step's pair search. Waking can come before or after it
    bool any_held_ = false; // in this step there may be a body that will not move with the velocity in its record
    u32 first_woken_ = 0; // the first place in awake_bodies_ of the last ones woken
    u32 first_woken_pair_ = 0; // that of the pairs, in ContactSet::live_pairs

    ContactSet contacts_;
    u32 overflow_cursor_ = 0; // the first place in the overflow set whose color will be searched again
    AtomicBits moved_; // shapes whose box changed or whose body woke, their pairs are searched in the next step
    AtomicBits searched_; // shapes whose pairs are searched in this step
    AtomicBits waiting_; // shapes whose pair was dropped for lack of space, searched again when their turn comes
    u32 waiting_count_ = 0;
    u32 waiting_cursor_ = 0; // the next word in waiting_
    AtomicBits ended_; // pairs whose boxes separated
    AtomicBits grown_; // triangle mesh pairs whose surfaces did not fit in their chain
    // Pairs with a contact point, so that the events do not have to read the others. The slot of an ended pair may stay
    // marked.
    AtomicBits with_points_;
    // The pairs that start touching in this step, except those of triangle meshes. Their surfaces wait in staged_: the
    // real numbers are given on one core, in pair number order. The manifold of a pair that found no space in staged_
    // stays no_index.
    AtomicBits touched_;
    Manifold* staged_ = nullptr;
    u32 staged_capacity_ = 0;
    IndexPool::Batch new_surfaces_{};
    // Surfaces that are new, have no points left, whose body woke, or that have not found space in the solver yet.
    AtomicBits changed_;
    ColorRequest* color_changes_ = nullptr; // those in changed_, in number order
    u32* color_change_first_ = nullptr; // the first place in color_changes_ of a word of changed_
    u32 color_change_count_ = 0;
    u32* shape_list_ = nullptr; // those in searched_, in number order
    u32 searched_count_ = 0;
    // New pairs during the pair search, before it and at the end of the step the workspace of the tree build.
    u64* new_pairs_ = nullptr;
    u64* sort_scratch_ = nullptr;
    u32 new_pair_capacity_ = 0;
    u32 new_pair_count_ = 0;
    KeySort new_pair_sort_;
    ContactSet::NewPairs reserved_pairs_{};
    WorkerData* workers_ = nullptr;

    u64* users_ = nullptr; // per body, 0 on a tile
    RequestQueue requests_;
    u32 request_parts_ = 0; // the parts this step took
    bool has_forces_ = false; // the parts are not released until apply_forces after the waking
    AtomicBits placed_; // bodies moved at the start of this step
    bool has_placed_ = false;

    AtomicBits near_; // the pairs of the next separation round: the deep ones, later all those of pushed bodies
    AtomicBits pushed_; // bodies moved in this round
    AtomicBits separated_; // in all rounds
    NearPair* near_pairs_ = nullptr; // those in near_, in number order
    u32 near_pair_capacity_ = 0;
    u32 near_pair_count_ = 0;
    u32 separation_round_ = 0;

    AtomicBits lively_; // bodies fast enough to exceed the event threshold, this step
    StepEvents events_{};
    ImpactEvent* impacts_ = nullptr;
    FrictionEvent* frictions_[2] = {}; // of this and the previous step
    // The pair of the event. Since numbers are given out again, the generations of the bodies are kept too.
    struct FrictionSource {
        u32 pair;
        BodyId body_a;
        BodyId body_b;
    };
    FrictionSource* friction_sources_[2] = {}; // in the same order as the events
    u32 friction_side_ = 0;
    u32 previous_friction_count_ = 0;
    u64* event_scratch_ = nullptr;
    alignas(64) EventCandidates impact_candidates_;
    alignas(64) EventCandidates friction_candidates_;

    alignas(64) std::atomic<u32> new_pair_cursor_{0};
    std::atomic<u32> new_pair_overflow_{0};
    alignas(64) std::atomic<u32> staged_cursor_{0};

    alignas(64) StepStats stats_{};
    StageRunner runner_;
};

} // namespace wimble::physics
