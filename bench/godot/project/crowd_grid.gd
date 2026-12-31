extends RefCounted
# A copy of the positions laid out in cell order, by agent number within a cell.

const Crowd := preload("res://crowd.gd")

var cells: int = 0 # per axis
var cell_starts: PackedInt32Array = PackedInt32Array() # one extra at the end
var sorted_positions: PackedVector2Array = PackedVector2Array()

var _agent_cells: PackedInt32Array = PackedInt32Array()


func setup(agent_count: int, side: float) -> void:
	cells = maxi(1, ceili(side / Crowd.RADIUS))
	cell_starts.resize(cells * cells + 1)
	sorted_positions.resize(agent_count)
	_agent_cells.resize(agent_count)


func build(positions: PackedVector2Array) -> void:
	# The member references of the arrays being written are dropped, otherwise they may be copied on the first write.
	var starts: PackedInt32Array = cell_starts
	cell_starts = PackedInt32Array()
	var sorted: PackedVector2Array = sorted_positions
	sorted_positions = PackedVector2Array()
	var agent_cells: PackedInt32Array = _agent_cells
	_agent_cells = PackedInt32Array()

	var agent_count: int = positions.size()
	var cell_count: int = cells * cells
	var row_cells: int = cells
	var last: int = cells - 1
	starts.fill(0)
	for i: int in range(agent_count):
		var ground: Vector2 = positions[i]
		var cell: int = mini(int(ground.y / Crowd.RADIUS), last) * row_cells + mini(int(ground.x / Crowd.RADIUS), last)
		agent_cells[i] = cell
		starts[cell] += 1

	var next: int = 0
	for cell: int in range(cell_count):
		next += starts[cell]
		starts[cell] = next
	starts[cell_count] = agent_count

	# Backwards from the cell ends: when done, each counter is at the start of its cell and agent number order is kept.
	for i: int in range(agent_count - 1, -1, -1):
		var cell: int = agent_cells[i]
		var slot: int = starts[cell] - 1
		starts[cell] = slot
		sorted[slot] = positions[i]

	cell_starts = starts
	sorted_positions = sorted
	_agent_cells = agent_cells
