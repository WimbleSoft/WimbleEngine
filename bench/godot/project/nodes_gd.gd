extends Node
# The nodes_gd version: one Node3D per agent. This node copies the positions and builds the grid at the start of the
# step.

const Crowd := preload("res://crowd.gd")
const CrowdGrid := preload("res://crowd_grid.gd")
const CrowdNode := preload("res://nodes_gd_agent.gd")

# After the start node of the measurement (-1000), before the agents (0).
const MANAGER_PRIORITY: int = -500

var _grid: CrowdGrid = CrowdGrid.new()
var _agents: Array[CrowdNode] = []
var _positions: PackedVector2Array = PackedVector2Array()


# Once, before it is added to the scene.
func setup(agent_count: int) -> void:
	process_physics_priority = MANAGER_PRIORITY
	var side: float = Crowd.side_of(agent_count)
	_grid.setup(agent_count, side)
	_positions.resize(agent_count)
	for i: int in range(agent_count):
		var agent: CrowdNode = CrowdNode.new()
		agent.setup(_grid, i, side)
		add_child(agent)
		_agents.append(agent)


func _physics_process(_delta: float) -> void:
	var positions: PackedVector2Array = _positions
	_positions = PackedVector2Array()
	var agents: Array[CrowdNode] = _agents
	for i: int in range(agents.size()):
		var agent_position: Vector3 = agents[i].position
		positions[i] = Vector2(agent_position.x, agent_position.z)
	_grid.build(positions)
	_positions = positions


func write_state(path: String) -> bool:
	var file: FileAccess = FileAccess.open(path, FileAccess.WRITE)
	if file == null:
		return false
	for agent: CrowdNode in _agents:
		Crowd.store_agent(file, Vector2(agent.position.x, agent.position.z), agent.goal, agent.goal_count)
	var written: bool = file.get_error() == OK
	file.close()
	return written
