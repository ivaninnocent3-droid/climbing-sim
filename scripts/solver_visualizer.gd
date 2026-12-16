
extends Node2D

const ForceSolver = preload("res://solver/force_solver.gd")

const BODY_MASS := 70.0
const GRAVITY := 9.81
const BODYWEIGHT := BODY_MASS * GRAVITY

const PIXELS_PER_METRE := 180.0
const FORCE_ARROW_SCALE := 0.18
const DRAG_RADIUS := 28.0

var centre_of_mass := Vector2(0.0, 0.0)

# Left hand, right hand, and foot.
var holds := [
	Vector2(-0.35, 1.0),
	Vector2(0.35, 1.0),
	Vector2(0.0, -0.55)
]

var limb_forces: Array = []
var leftover_force := PackedFloat64Array([0.0, 0.0, 0.0])

var dragging := ""
var dragging_hold := -1


func _process(_delta: float) -> void:
	_update_solver()
	queue_redraw()


func _update_solver() -> void:
	var solver_holds: Array = []

	for hold in holds:
		solver_holds.append(
			PackedFloat64Array([hold.x, hold.y, 0.0])
		)

	var result := ForceSolver.solve(
		solver_holds,
		PackedFloat64Array([
			centre_of_mass.x,
			centre_of_mass.y,
			0.0
		]),
		PackedFloat64Array([0.0, BODYWEIGHT, 0.0]),
		PackedFloat64Array([0.0, 0.0, 0.0]),
		2000,
		0.0
	)

	limb_forces = result["limb_forces"]
	leftover_force = result["leftover_force"]


func _draw() -> void:
	var centre := _screen(centre_of_mass)

	_draw_wall()
	_draw_climber(centre)
	_draw_holds()
	_draw_force_arrows()
	_draw_information()


func _screen(world_position: Vector2) -> Vector2:
	var viewport_centre := get_viewport_rect().size * 0.5

	return viewport_centre + Vector2(
		world_position.x * PIXELS_PER_METRE,
		-world_position.y * PIXELS_PER_METRE
	)


func _world(screen_position: Vector2) -> Vector2:
	var viewport_centre := get_viewport_rect().size * 0.5
	var relative := screen_position - viewport_centre

	return Vector2(
		relative.x / PIXELS_PER_METRE,
		-relative.y / PIXELS_PER_METRE
	)


func _draw_wall() -> void:
	var viewport_size := get_viewport_rect().size
	var wall_x := viewport_size.x * 0.5 + 150.0

	draw_rect(
		Rect2(
			Vector2(wall_x, 0.0),
			Vector2(24.0, viewport_size.y)
		),
		Color(0.25, 0.27, 0.30)
	)

	for y in range(20, int(viewport_size.y), 40):
		draw_line(
			Vector2(wall_x, y),
			Vector2(wall_x + 24.0, y),
			Color(0.38, 0.40, 0.43),
			1.0
		)


func _draw_climber(centre: Vector2) -> void:
	var shoulder := _screen(centre_of_mass + Vector2(0.0, 0.48))
	var head := _screen(centre_of_mass + Vector2(0.0, 0.78))
	var pelvis := centre

	var left_hand := _screen(holds[0])
	var right_hand := _screen(holds[1])
	var foot := _screen(holds[2])

	var body_colour := Color(0.90, 0.88, 0.80)
	var body_width := 7.0

	# Torso and head.
	draw_line(shoulder, pelvis, body_colour, body_width)
	draw_circle(head, 17.0, body_colour)

	# Arms.
	draw_line(shoulder, left_hand, body_colour, body_width)
	draw_line(shoulder, right_hand, body_colour, body_width)

	# Legs.
	var left_hip := pelvis + Vector2(-12.0, 5.0)
	var right_hip := pelvis + Vector2(12.0, 5.0)

	draw_line(left_hip, foot, body_colour, body_width)
	draw_line(right_hip, foot, body_colour, body_width)

	# Pelvis marker.
	draw_circle(pelvis, 11.0, Color(0.95, 0.65, 0.25))
	draw_circle(pelvis, 5.0, Color(0.15, 0.15, 0.15))


func _draw_holds() -> void:
	var names := ["LEFT HAND", "RIGHT HAND", "FOOT"]

	for i in range(holds.size()):
		var position := _screen(holds[i])

		draw_circle(position, 13.0, Color(0.95, 0.55, 0.18))
		draw_circle(position, 6.0, Color(0.20, 0.16, 0.12))

		draw_string(
			ThemeDB.fallback_font,
			position + Vector2(18.0, 5.0),
			names[i],
			HORIZONTAL_ALIGNMENT_LEFT,
			-1,
			13,
			Color.WHITE
		)


func _draw_force_arrows() -> void:
	for i in range(limb_forces.size()):
		var force: PackedFloat64Array = limb_forces[i]

		var start := _screen(holds[i])
		var direction := Vector2(force[0], -force[1])
		var end := start + direction * FORCE_ARROW_SCALE

		_draw_arrow(start, end)

		var force_size := sqrt(
			force[0] * force[0] +
			force[1] * force[1] +
			force[2] * force[2]
		)

		draw_string(
			ThemeDB.fallback_font,
			end + Vector2(8.0, -8.0),
			"%.1f N" % force_size,
			HORIZONTAL_ALIGNMENT_LEFT,
			-1,
			15,
			Color(0.45, 0.95, 0.65)
		)


func _draw_arrow(start: Vector2, end: Vector2) -> void:
	var colour := Color(0.25, 0.95, 0.55)

	draw_line(start, end, colour, 4.0)

	var direction := (end - start).normalized()
	var perpendicular := Vector2(-direction.y, direction.x)

	draw_line(
		end,
		end - direction * 12.0 + perpendicular * 7.0,
		colour,
		4.0
	)

	draw_line(
		end,
		end - direction * 12.0 - perpendicular * 7.0,
		colour,
		4.0
	)


func _draw_information() -> void:
	var force_error := sqrt(
		leftover_force[0] * leftover_force[0] +
		leftover_force[1] * leftover_force[1] +
		leftover_force[2] * leftover_force[2]
	)

	var lines := [
		"PHASE 2 - FORCE VISUALISER",
		"Body mass: %.1f kg" % BODY_MASS,
		"Bodyweight: %.1f N" % BODYWEIGHT,
		"Remaining force error: %.4f N" % force_error,
		"",
		"Drag the orange pelvis or contact points.",
		"Force arrows show the solver's calculated loads."
	]

	for i in range(lines.size()):
		draw_string(
			ThemeDB.fallback_font,
			Vector2(24.0, 35.0 + i * 25.0),
			lines[i],
			HORIZONTAL_ALIGNMENT_LEFT,
			-1,
			17,
			Color.WHITE
		)


func _input(event: InputEvent) -> void:
	if event is InputEventMouseButton:
		if event.button_index == MOUSE_BUTTON_LEFT:
			if event.pressed:
				_start_drag(event.position)
			else:
				dragging = ""
				dragging_hold = -1

	if event is InputEventMouseMotion and dragging != "":
		var position := _world(event.position)

		if dragging == "pelvis":
			centre_of_mass = position
		elif dragging == "hold":
			holds[dragging_hold] = position


func _start_drag(mouse_position: Vector2) -> void:
	var pelvis_screen := _screen(centre_of_mass)

	if mouse_position.distance_to(pelvis_screen) < DRAG_RADIUS:
		dragging = "pelvis"
		return

	for i in range(holds.size()):
		var hold_screen := _screen(holds[i])

		if mouse_position.distance_to(hold_screen) < DRAG_RADIUS:
			dragging = "hold"
			dragging_hold = i
			return
