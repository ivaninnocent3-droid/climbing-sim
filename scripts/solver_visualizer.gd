
extends Node2D

const ForceSolver = preload("res://solver/force_solver.gd")

const BODY_MASS := 70.0
const GRAVITY := 9.81
const BODYWEIGHT := BODY_MASS * GRAVITY

const PIXELS_PER_METRE := 180.0
const FORCE_ARROW_SCALE := 0.18
const DRAG_RADIUS := 28.0

var centre_of_mass := Vector3(0.0, 0.0, 0.0)

# Left hand, right hand, and foot.
var holds := [
	Vector3(-0.35, 1.0, -0.25),
	Vector3(0.35, 1.0, 0.25),
	Vector3(0.0, -0.55, 0.0)
]

# Maximum force each contact can support, in Newtons.
var hold_max_strengths := [300.0, 300.0, 300.0]

# Temporary jug-like support directions.
# All three contacts initially support within a cone around upward.
# Left and right hands are jug-like holds.
# The foot uses a friction constraint instead.
var hold_directions := [
	PackedFloat64Array([0.0, 1.0, 0.0]),
	PackedFloat64Array([0.0, 1.0, 0.0]),
	PackedFloat64Array([0.0, 0.0, 0.0])
]

# Surface normals for friction-limited holds.
# Zero vectors mean that the contact does not use friction constraints.
var hold_surface_normals := [
	PackedFloat64Array([0.0, 0.0, 0.0]),
	PackedFloat64Array([0.0, 0.0, 0.0]),
	PackedFloat64Array([0.0, 0.0, 1.0])
]

# Friction coefficient for each contact.
# The hands ignore this value; the foot uses 0.8.
var friction_coefficients := [0.0, 0.0, 0.8]

var limb_forces: Array = []
var leftover_force := PackedFloat64Array([0.0, 0.0, 0.0])
var leftover_torque := PackedFloat64Array([0.0, 0.0, 0.0])

var dragging := ""
var dragging_hold := -1
var dragging_side_view := false


func _process(_delta: float) -> void:
	_update_solver()
	queue_redraw()


func _update_solver() -> void:
	var solver_holds: Array = []

	for hold in holds:
		solver_holds.append(
			PackedFloat64Array([hold.x, hold.y, hold.z])
		)

	var result := ForceSolver.solve(
		solver_holds,
		PackedFloat64Array([
			centre_of_mass.x,
			centre_of_mass.y,
			centre_of_mass.z
		]),
		PackedFloat64Array([0.0, BODYWEIGHT, 0.0]),
		PackedFloat64Array([0.0, 0.0, 0.0]),
		2000,
		0.0,
		hold_directions,
		hold_max_strengths,
		60.0,
		hold_surface_normals,
		friction_coefficients
	)

	limb_forces = result["limb_forces"]
	leftover_force = result["leftover_force"]
	leftover_torque = result["leftover_torque"]


func _draw() -> void:
	_draw_panel_backgrounds()
	_draw_wall(false)
	_draw_wall(true)

	_draw_climber(false)
	_draw_climber(true)

	_draw_holds(false)
	_draw_holds(true)

	_draw_force_arrows(false)
	_draw_force_arrows(true)

	_draw_information()


func _panel_width() -> float:
	return get_viewport_rect().size.x * 0.5


func _screen(position: Vector3, side_view: bool) -> Vector2:
	var viewport_size := get_viewport_rect().size
	var panel_width := _panel_width()

	var panel_centre_x := panel_width * 0.5
	if side_view:
		panel_centre_x += panel_width

	var viewport_centre_y := viewport_size.y * 0.5

	var horizontal_position := position.x
	if side_view:
		horizontal_position = position.z

	return Vector2(
		panel_centre_x + horizontal_position * PIXELS_PER_METRE,
		viewport_centre_y - position.y * PIXELS_PER_METRE
	)


func _world(screen_position: Vector2, side_view: bool) -> Vector3:
	var viewport_size := get_viewport_rect().size
	var panel_width := _panel_width()

	var panel_centre_x := panel_width * 0.5
	if side_view:
		panel_centre_x += panel_width

	var relative := screen_position - Vector2(
		panel_centre_x,
		viewport_size.y * 0.5
	)

	var result := Vector3.ZERO

	if side_view:
		result.z = relative.x / PIXELS_PER_METRE
	else:
		result.x = relative.x / PIXELS_PER_METRE

	result.y = -relative.y / PIXELS_PER_METRE

	return result


func _draw_panel_backgrounds() -> void:
	var viewport_size := get_viewport_rect().size
	var panel_width := _panel_width()

	draw_rect(
		Rect2(Vector2.ZERO, Vector2(panel_width, viewport_size.y)),
		Color(0.10, 0.12, 0.15)
	)

	draw_rect(
		Rect2(
			Vector2(panel_width, 0.0),
			Vector2(panel_width, viewport_size.y)
		),
		Color(0.13, 0.14, 0.17)
	)

	draw_line(
		Vector2(panel_width, 0.0),
		Vector2(panel_width, viewport_size.y),
		Color(0.55, 0.57, 0.62),
		3.0
	)

	draw_string(
		ThemeDB.fallback_font,
		Vector2(20.0, 30.0),
		"FRONT VIEW (X / Y)",
		HORIZONTAL_ALIGNMENT_LEFT,
		-1,
		18,
		Color.WHITE
	)

	draw_string(
		ThemeDB.fallback_font,
		Vector2(panel_width + 20.0, 30.0),
		"SIDE VIEW (Z / Y)",
		HORIZONTAL_ALIGNMENT_LEFT,
		-1,
		18,
		Color.WHITE
	)


func _draw_wall(side_view: bool) -> void:
	var viewport_size := get_viewport_rect().size
	var panel_width := _panel_width()

	var panel_offset := 0.0
	if side_view:
		panel_offset = panel_width

	var wall_x := panel_offset + panel_width * 0.5 + 150.0

	draw_rect(
		Rect2(
			Vector2(wall_x, 0.0),
			Vector2(24.0, viewport_size.y)
		),
		Color(0.25, 0.27, 0.30)
	)

	for y in range(50, int(viewport_size.y), 40):
		draw_line(
			Vector2(wall_x, y),
			Vector2(wall_x + 24.0, y),
			Color(0.38, 0.40, 0.43),
			1.0
		)


func _draw_climber(side_view: bool) -> void:
	var shoulder_position := centre_of_mass + Vector3(0.0, 0.48, 0.0)
	var head_position := centre_of_mass + Vector3(0.0, 0.78, 0.0)

	var shoulder := _screen(shoulder_position, side_view)
	var head := _screen(head_position, side_view)
	var pelvis := _screen(centre_of_mass, side_view)

	var left_hand := _screen(holds[0], side_view)
	var right_hand := _screen(holds[1], side_view)
	var foot := _screen(holds[2], side_view)

	var body_colour := Color(0.90, 0.88, 0.80)
	var body_width := 7.0

	draw_line(shoulder, pelvis, body_colour, body_width)
	draw_circle(head, 17.0, body_colour)

	draw_line(shoulder, left_hand, body_colour, body_width)
	draw_line(shoulder, right_hand, body_colour, body_width)

	var left_hip := _screen(
		centre_of_mass + Vector3(-0.07, -0.02, -0.07),
		side_view
	)
	var right_hip := _screen(
		centre_of_mass + Vector3(0.07, -0.02, 0.07),
		side_view
	)

	draw_line(left_hip, foot, body_colour, body_width)
	draw_line(right_hip, foot, body_colour, body_width)

	draw_circle(pelvis, 11.0, Color(0.95, 0.65, 0.25))
	draw_circle(pelvis, 5.0, Color(0.15, 0.15, 0.15))


func _draw_holds(side_view: bool) -> void:
	var names := [
		"LEFT HAND (JUG)",
		"RIGHT HAND (JUG)",
		"FOOT (FRICTION)"
	]

	for i in range(holds.size()):
		var position := _screen(holds[i], side_view)

		var force_size := 0.0
		if i < limb_forces.size():
			var force: PackedFloat64Array = limb_forces[i]
			force_size = sqrt(
				force[0] * force[0] +
				force[1] * force[1] +
				force[2] * force[2]
			)

		var limit: float = hold_max_strengths[i]
		var load_ratio := force_size / limit if limit > 0.0 else 0.0

		var hold_colour := Color(0.25, 0.85, 0.45)

		if load_ratio >= 0.999:
			hold_colour = Color(1.0, 0.2, 0.15)
		elif load_ratio >= 0.9:
			hold_colour = Color(1.0, 0.75, 0.15)

		draw_circle(position, 13.0, hold_colour)
		draw_circle(position, 6.0, Color(0.20, 0.16, 0.12))

		var label := "%s  %.0f / %.0f N" % [
			names[i],
			force_size,
			limit
		]

		draw_string(
			ThemeDB.fallback_font,
			position + Vector2(18.0, 5.0),
			label,
			HORIZONTAL_ALIGNMENT_LEFT,
			-1,
			12,
			Color.WHITE
		)

func _draw_force_arrows(side_view: bool) -> void:
	for i in range(limb_forces.size()):
		var force: PackedFloat64Array = limb_forces[i]

		var start := _screen(holds[i], side_view)

		var horizontal_force := force[0]
		if side_view:
			horizontal_force = force[2]

		var direction := Vector2(horizontal_force, -force[1])
		var end := start + direction * FORCE_ARROW_SCALE

		if direction.length() > 0.001:
			_draw_arrow(start, end)

		if not side_view:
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
				14,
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

	var torque_error := sqrt(
		leftover_torque[0] * leftover_torque[0] +
		leftover_torque[1] * leftover_torque[1] +
		leftover_torque[2] * leftover_torque[2]
	)

	var torque_equivalent_force := torque_error / 0.3
	var torque_error_percent := (
		torque_equivalent_force / BODYWEIGHT
	) * 100.0

	var lines := [
		"PHASE 2 - 3D FORCE VISUALISER",
		"Body mass: %.1f kg" % BODY_MASS,
		"Bodyweight: %.1f N" % BODYWEIGHT,
		"Pelvis height (Y): %.3f m" % centre_of_mass.y,
		"Remaining force error: %.4f N" % force_error,
		"Remaining torque error: %.4f Nm" % torque_error,
		"Torque error equivalent: %.4f%% bodyweight" % torque_error_percent,
		"",
		"Drag pelvis or holds in either view.",
		"Front view changes X. Side view changes Z.",
		"Both views share the same height (Y)."
	]

	for i in range(lines.size()):
		draw_string(
			ThemeDB.fallback_font,
			Vector2(20.0, 65.0 + i * 23.0),
			lines[i],
			HORIZONTAL_ALIGNMENT_LEFT,
			-1,
			15,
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
		var position := _world(
			event.position,
			dragging_side_view
		)

		if dragging == "pelvis":
			if dragging_side_view:
				centre_of_mass.z = position.z
			else:
				centre_of_mass.x = position.x

			centre_of_mass.y = position.y

		elif dragging == "hold":
			if dragging_side_view:
				holds[dragging_hold].z = position.z
			else:
				holds[dragging_hold].x = position.x

			holds[dragging_hold].y = position.y


func _start_drag(mouse_position: Vector2) -> void:
	dragging_side_view = mouse_position.x >= _panel_width()

	var pelvis_screen := _screen(
		centre_of_mass,
		dragging_side_view
	)

	if mouse_position.distance_to(pelvis_screen) < DRAG_RADIUS:
		dragging = "pelvis"
		return

	for i in range(holds.size()):
		var hold_screen := _screen(
			holds[i],
			dragging_side_view
		)

		if mouse_position.distance_to(hold_screen) < DRAG_RADIUS:
			dragging = "hold"
			dragging_hold = i
			return
