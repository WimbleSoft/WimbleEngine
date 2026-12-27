extends RefCounted
# docs/asama-1.md içindeki kalabalık sahnesinin GDScript sürümlerinde ortak sabitleri ve başlangıç değerleri.
# Vector2 (x, z) demektir. Bileşenleri float32 olduğu için hesaplar C++ sürümleriyle aynı yuvarlanır.

const TIME_STEP: float = 1.0 / 60.0
const RADIUS: float = 2.0
const PUSH_STRENGTH: float = 4.0
const MAX_SPEED: float = 2.5
const GOAL_RADIUS: float = 1.0
const MIN_TURNING_SPEED: float = 1e-6
const RESPONSE: float = 8.0 * TIME_STEP # 1'den küçük

const MASK: int = 0xFFFFFFFF


# [0, 1)
static func random_unit(agent: int, channel: int) -> float:
	var h: int = (((agent * 0x9E3779B1) & MASK) + ((channel * 0x85EBCA77) & MASK)) & MASK
	h ^= h >> 16
	h = (h * 0x21F0AAAD) & MASK
	h ^= h >> 15
	h = (h * 0x735A2D97) & MASK
	h ^= h >> 15
	return float(h >> 8) / 16777216.0


# float32'ye yuvarlanmış.
static func side_of(agent_count: int) -> float:
	return Vector2(sqrt(2.0 * float(agent_count)), 0.0).x


static func start_of(agent: int, side: float) -> Vector2:
	return Vector2(random_unit(agent, 0) * side, random_unit(agent, 1) * side)


static func goal_of(agent: int, goal_count: int, side: float) -> Vector2:
	return Vector2(random_unit(agent, 3 + 2 * goal_count) * side, random_unit(agent, 4 + 2 * goal_count) * side)


# float32'ye yuvarlanmış.
static func preferred_speed_of(agent: int) -> float:
	return (Vector2(random_unit(agent, 2), 0.0) * 0.8 + Vector2(1.0, 0.0)).x


static func store_agent(file: FileAccess, ground: Vector2, goal: Vector2, goal_count: int) -> void:
	file.store_float(ground.x)
	file.store_float(ground.y)
	file.store_float(goal.x)
	file.store_float(goal.y)
	file.store_32(goal_count)
