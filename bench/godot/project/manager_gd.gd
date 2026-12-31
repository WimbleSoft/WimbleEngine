extends Node
# The manager_gd version: one manager and packed arrays. The order in the arrays is the agent number.

const Crowd := preload("res://crowd.gd")
const CrowdGrid := preload("res://crowd_grid.gd")

const MATRIX_FLOATS: int = 12 # 3x4, row by row

var _grid: CrowdGrid = CrowdGrid.new()
var _side: float = 0.0
var _positions: PackedVector2Array = PackedVector2Array()
var _velocities: PackedVector2Array = PackedVector2Array()
var _goals: PackedVector2Array = PackedVector2Array()
var _goal_counts: PackedInt32Array = PackedInt32Array()
var _preferred_speeds: PackedFloat32Array = PackedFloat32Array()
var _matrices: PackedFloat32Array = PackedFloat32Array()


# Once.
func setup(agent_count: int) -> void:
	_side = Crowd.side_of(agent_count)
	_grid.setup(agent_count, _side)
	_positions.resize(agent_count)
	_velocities.resize(agent_count)
	_velocities.fill(Vector2.ZERO)
	_goals.resize(agent_count)
	_goal_counts.resize(agent_count)
	_goal_counts.fill(0)
	_preferred_speeds.resize(agent_count)
	_matrices.resize(agent_count * MATRIX_FLOATS)
	_matrices.fill(0.0)
	for i: int in range(agent_count):
		_positions[i] = Crowd.start_of(i, _side)
		_goals[i] = Crowd.goal_of(i, 0, _side)
		_preferred_speeds[i] = Crowd.preferred_speed_of(i)
		_matrices[i * MATRIX_FLOATS] = 1.0
		_matrices[i * MATRIX_FLOATS + 5] = 1.0
		_matrices[i * MATRIX_FLOATS + 10] = 1.0


func _physics_process(_delta: float) -> void:
	_grid.build(_positions)

	# The member references of the arrays being written are dropped, otherwise they may be copied on the first write.
	var positions: PackedVector2Array = _positions
	_positions = PackedVector2Array()
	var velocities: PackedVector2Array = _velocities
	_velocities = PackedVector2Array()
	var goals: PackedVector2Array = _goals
	_goals = PackedVector2Array()
	var goal_counts: PackedInt32Array = _goal_counts
	_goal_counts = PackedInt32Array()
	var matrices: PackedFloat32Array = _matrices
	_matrices = PackedFloat32Array()

	var preferred_speeds: PackedFloat32Array = _preferred_speeds
	var starts: PackedInt32Array = _grid.cell_starts
	var sorted: PackedVector2Array = _grid.sorted_positions
	var row_cells: int = _grid.cells
	var last: int = row_cells - 1
	var field_end: Vector2 = Vector2(_side, _side)

	# Steps 2-7 in one pass: neighbors are read from the copy in the grid, so positions can change in place.
	for i: int in range(positions.size()):
		var ground: Vector2 = positions[i]
		var goal: Vector2 = goals[i]
		var wanted: Vector2 = goal - ground
		var distance: float = wanted.length()
		if distance > 0.0:
			wanted = wanted / distance * preferred_speeds[i]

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

		var velocity: Vector2 = velocities[i]
		velocity += (wanted + push * Crowd.PUSH_STRENGTH - velocity) * Crowd.RESPONSE
		var speed: float = velocity.length()
		if speed > Crowd.MAX_SPEED:
			velocity = velocity / speed * Crowd.MAX_SPEED
		velocities[i] = velocity

		ground = (ground + velocity * Crowd.TIME_STEP).clamp(Vector2.ZERO, field_end)
		positions[i] = ground
		if (goal - ground).length() < Crowd.GOAL_RADIUS:
			var goal_count: int = goal_counts[i] + 1
			goal_counts[i] = goal_count
			goals[i] = Crowd.goal_of(i, goal_count, _side)

		var m: int = i * MATRIX_FLOATS
		speed = velocity.length()
		if speed >= Crowd.MIN_TURNING_SPEED:
			var forward: Vector2 = velocity / speed
			matrices[m] = forward.y
			matrices[m + 1] = 0.0
			matrices[m + 2] = forward.x
			matrices[m + 4] = 0.0
			matrices[m + 5] = 1.0
			matrices[m + 6] = 0.0
			matrices[m + 7] = 0.0
			matrices[m + 8] = -forward.x
			matrices[m + 9] = 0.0
			matrices[m + 10] = forward.y
		matrices[m + 3] = ground.x
		matrices[m + 11] = ground.y

	_positions = positions
	_velocities = velocities
	_goals = goals
	_goal_counts = goal_counts
	_matrices = matrices


func write_state(path: String) -> bool:
	var file: FileAccess = FileAccess.open(path, FileAccess.WRITE)
	if file == null:
		return false
	for i: int in range(_positions.size()):
		Crowd.store_agent(file, _positions[i], _goals[i], _goal_counts[i])
	var written: bool = file.get_error() == OK
	file.close()
	return written
