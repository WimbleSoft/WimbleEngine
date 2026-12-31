extends Node
# Reads the arguments, sets up the version, measures the steps and writes the result in the format of
# docs/godot-comparison.md.
#
#   <exe> --headless --fixed-fps 60 -- --variant=<name> --agents=<n> --threads=<n> --out=<json> --state=<bin>
#
# Exit codes: 0 result written, 1 run error, 2 wrong usage.

const NodesGd := preload("res://nodes_gd.gd")
const ManagerGd := preload("res://manager_gd.gd")

const WARMUP_STEPS: int = 60
const LAST_STEP: int = 360
const TIME_LIMIT_NS: int = 60_000_000_000
const FIRST_PRIORITY: int = -1000
const LAST_PRIORITY: int = 1000


# Runs before all other nodes. The main node, which has the highest priority number, measures the end.
class StepStart:
	extends Node

	var meter: CrowdMeter = null
	var started_ns: int = 0

	func _physics_process(_delta: float) -> void:
		started_ns = meter.now_ns()


var _meter: CrowdMeter = CrowdMeter.new()
var _step_start: StepStart = StepStart.new()
var _write_state: Callable = Callable()
var _servers: CrowdServers = null # only servers_cpp

var _variant: String = ""
var _agents: int = 0
var _threads: int = 0
var _out_path: String = ""
var _state_path: String = ""

var _steps_done: int = 0
var _deadline_ns: int = 0
var _step_ns: PackedInt64Array = PackedInt64Array()
var _serial_ns: PackedInt64Array = PackedInt64Array()
var _cycles_per_second: int = 0
var _cycles_before: int = 0
var _private_base: int = 0


func _ready() -> void:
	# On the error paths the measurement has not started, steps count only once the setup is done.
	set_physics_process(false)
	if not _parse_arguments():
		printerr("usage: --variant=<name> --agents=<n> --threads=<n> --out=<json> --state=<bin>")
		get_tree().quit(2)
		return
	# The pool size comes from override.cfg. If the file was not read, the measurement would use the wrong thread count.
	var pool_threads: int = int(ProjectSettings.get_setting("threading/worker_pool/max_threads", -1))
	if pool_threads != _threads:
		_fail("worker pool has %d threads, expected %d" % [pool_threads, _threads])
		return

	process_physics_priority = LAST_PRIORITY
	_step_start.meter = _meter
	_step_start.process_physics_priority = FIRST_PRIORITY
	add_child(_step_start)
	_cycles_per_second = _meter.measure_cycles_per_second()

	_private_base = _meter.private_bytes()
	if not _create_crowd():
		_fail("unknown variant '%s'" % _variant)
		return
	set_physics_process(true)


func _physics_process(_delta: float) -> void:
	var now: int = _meter.now_ns()
	var started: int = _step_start.started_ns
	_steps_done += 1
	if _steps_done == 1:
		_deadline_ns = started + TIME_LIMIT_NS
	if _steps_done > WARMUP_STEPS:
		_step_ns.append(now - started)
		if _servers != null:
			_serial_ns.append(_servers.serial_ns())

	if _steps_done == LAST_STEP or now >= _deadline_ns:
		_finish()
	elif _steps_done == WARMUP_STEPS:
		if not bool(_write_state.call(_state_path)):
			_fail("cannot write %s" % _state_path)
			return
		_cycles_before = _meter.process_cycles()


func _parse_arguments() -> bool:
	for argument: String in OS.get_cmdline_user_args():
		var parts: PackedStringArray = argument.split("=", true, 1)
		if parts.size() != 2:
			return false
		var value: String = parts[1]
		match parts[0]:
			"--variant":
				_variant = value
			"--agents":
				_agents = value.to_int()
			"--threads":
				_threads = value.to_int()
			"--out":
				_out_path = value
			"--state":
				_state_path = value
			_:
				return false
	return _variant != "" and _agents > 0 and _threads > 0 and _out_path != "" and _state_path != ""


func _create_crowd() -> bool:
	match _variant:
		"nodes_gd":
			var nodes_gd: NodesGd = NodesGd.new()
			nodes_gd.setup(_agents)
			_write_state = nodes_gd.write_state
			add_child(nodes_gd)
		"manager_gd":
			var manager_gd: ManagerGd = ManagerGd.new()
			manager_gd.setup(_agents)
			_write_state = manager_gd.write_state
			add_child(manager_gd)
		"nodes_cpp":
			var nodes_cpp: CrowdNodes = CrowdNodes.new()
			nodes_cpp.setup(_agents)
			_write_state = nodes_cpp.write_state
			add_child(nodes_cpp)
		"servers_cpp":
			_servers = CrowdServers.new()
			_servers.setup(_agents, _threads)
			_write_state = _servers.write_state
			add_child(_servers)
		_:
			return false
	return true


func _finish() -> void:
	# If the warm-up hit the time limit there is no measured step.
	var measured: bool = _steps_done > WARMUP_STEPS
	var cycles_after: int = _meter.process_cycles()
	var private_end: int = _meter.private_bytes()
	var process_mask: int = _meter.process_mask()
	set_physics_process(false)
	if (
		_cycles_per_second == 0
		or cycles_after == 0
		or _private_base == 0
		or private_end == 0
		or process_mask == 0
		or (measured and _cycles_before == 0)
	):
		_fail("process measurements failed")
		return

	var result: Dictionary[String, Variant] = {
		"variant": _variant,
		"agents": _agents,
		"threads": _threads,
		"warmup_steps": WARMUP_STEPS,
		"steps_done": _steps_done,
		"cpu_cycles": cycles_after - _cycles_before if measured else 0,
		"cycles_per_second": _cycles_per_second,
		"private_base_bytes": _private_base,
		"private_end_bytes": private_end,
		"process_mask": "0x%X" % process_mask,
		"release_build": OS.has_feature("template_release") and not OS.is_debug_build(),
		"step_ns": _step_ns,
	}
	if _servers != null:
		result["serial_ns"] = _serial_ns
	var file: FileAccess = FileAccess.open(_out_path, FileAccess.WRITE)
	if file == null:
		_fail("cannot write %s" % _out_path)
		return
	file.store_string(JSON.stringify(result, "", false) + "\n")
	var written: bool = file.get_error() == OK
	file.close()
	if not written:
		_fail("cannot write %s" % _out_path)
		return
	get_tree().quit(0)


func _fail(message: String) -> void:
	printerr(message)
	set_physics_process(false)
	get_tree().quit(1)
