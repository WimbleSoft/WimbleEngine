extends Node3D
# The agent of the nodes_gd version. Its position is the node's position and is stored nowhere else.

const Crowd := preload("res://crowd.gd")
const CrowdGrid := preload("res://crowd_grid.gd")

var goal: Vector2 = Vector2.ZERO
var goal_count: int = 0

var _grid: CrowdGrid = null
var _velocity: Vector2 = Vector2.ZERO
var _preferred_speed: float = 0.0
var _side: float = 0.0
var _agent: int = 0


func setup(grid: CrowdGrid, agent: int, side: float) -> void:
	_grid = grid
	_agent = agent
	_side = side
	_preferred_speed = Crowd.preferred_speed_of(agent)
	goal = Crowd.goal_of(agent, 0, side)
	var start: Vector2 = Crowd.start_of(agent, side)
	position = Vector3(start.x, 0.0, start.y)


# Steps 2-7.
func _physics_process(_delta: float) -> void:
	var old: Vector3 = position
	var ground: Vector2 = Vector2(old.x, old.z)

	var wanted: Vector2 = goal - ground
	var distance: float = wanted.length()
	if distance > 0.0:
		wanted = wanted / distance * _preferred_speed

	# Neighbors are read only from the copy made at the start of the step.
	var starts: PackedInt32Array = _grid.cell_starts
	var sorted: PackedVector2Array = _grid.sorted_positions
	var row_cells: int = _grid.cells
	var last: int = row_cells - 1
	var cell_x: int = mini(int(ground.x / Crowd.RADIUS), last)
	var cell_z: int = mini(int(ground.y / Crowd.RADIUS), last)
	var first_x: int = maxi(cell_x - 1, 0)
	var past_x: int = mini(cell_x + 1, last) + 1
	var push: Vector2 = Vector2.ZERO
	for z: int in range(maxi(cell_z - 1, 0), mini(cell_z + 1, last) + 1):
		var row: int = z * row_cells
		for j: int in range(starts[row + first_x], starts[row + past_x]):
			var offset: Vector2 = ground - sorted[j]
			var r: float = offset.length()
			# The agent itself is in the list too and is rejected because its distance is 0.
			if r > 0.0 and r < Crowd.RADIUS:
				push += offset / r * (1.0 - r / Crowd.RADIUS)

	var velocity: Vector2 = _velocity
	velocity += (wanted + push * Crowd.PUSH_STRENGTH - velocity) * Crowd.RESPONSE
	var speed: float = velocity.length()
	if speed > Crowd.MAX_SPEED:
		velocity = velocity / speed * Crowd.MAX_SPEED
	_velocity = velocity

	ground = (ground + velocity * Crowd.TIME_STEP).clamp(Vector2.ZERO, Vector2(_side, _side))
	if (goal - ground).length() < Crowd.GOAL_RADIUS:
		goal_count += 1
		goal = Crowd.goal_of(_agent, goal_count, _side)

	var origin: Vector3 = Vector3(ground.x, 0.0, ground.y)
	speed = velocity.length()
	if speed >= Crowd.MIN_TURNING_SPEED:
		var forward: Vector2 = velocity / speed
		transform = Transform3D(
			Vector3(forward.y, 0.0, -forward.x), Vector3(0.0, 1.0, 0.0), Vector3(forward.x, 0.0, forward.y), origin)
	else:
		position = origin
