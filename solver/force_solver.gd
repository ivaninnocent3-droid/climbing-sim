
extends RefCounted
class_name ForceSolver

const TORQUE_SCALE := 0.3

# Solve force and torque balance, optionally restricting each hold
# to a cone of allowed force directions.
#
# hold_directions: optional array of preferred directions.
# max_strengths: optional maximum force for each hold. Zero = unlimited.
# cone_angle_degrees: allowed angle around each preferred direction.

static func solve(
	hold_positions: Array,
	centre_of_mass: PackedFloat64Array,
	wanted_force: PackedFloat64Array,
	wanted_torque: PackedFloat64Array,
	iterations: int = 2000,
	effort_weight: float = 0.0,
	hold_directions: Array = [],
	max_strengths: Array = [],
	cone_angle_degrees: float = 60.0
) -> Dictionary:

	var hold_count := hold_positions.size()
	var variable_count := hold_count * 3

	if hold_count == 0:
		return {
			"limb_forces": [],
			"leftover_force": wanted_force,
			"leftover_torque": wanted_torque
		}

	var matrix: Array = []

	for row in range(6):
		var values := PackedFloat64Array()
		values.resize(variable_count)
		matrix.append(values)

	var target := PackedFloat64Array([
		wanted_force[0],
		wanted_force[1],
		wanted_force[2],
		wanted_torque[0] / TORQUE_SCALE,
		wanted_torque[1] / TORQUE_SCALE,
		wanted_torque[2] / TORQUE_SCALE
	])

	for h in range(hold_count):
		var r := PackedFloat64Array([
			hold_positions[h][0] - centre_of_mass[0],
			hold_positions[h][1] - centre_of_mass[1],
			hold_positions[h][2] - centre_of_mass[2]
		])

		var col := h * 3

		matrix[0][col] = 1.0
		matrix[4][col] = r[2] / TORQUE_SCALE
		matrix[5][col] = -r[1] / TORQUE_SCALE

		matrix[1][col + 1] = 1.0
		matrix[3][col + 1] = -r[2] / TORQUE_SCALE
		matrix[5][col + 1] = r[0] / TORQUE_SCALE

		matrix[2][col + 2] = 1.0
		matrix[3][col + 2] = r[1] / TORQUE_SCALE
		matrix[4][col + 2] = -r[0] / TORQUE_SCALE

	var lipschitz := effort_weight

	for row in range(6):
		for col in range(variable_count):
			lipschitz += matrix[row][col] * matrix[row][col]

	if lipschitz <= 0.0:
		return {
			"limb_forces": [],
			"leftover_force": wanted_force,
			"leftover_torque": wanted_torque
		}

	var step_size := 0.9 / lipschitz

	var forces := PackedFloat64Array()
	forces.resize(variable_count)

	var cone_angle := clampf(cone_angle_degrees, 0.0, 89.9)

	for iteration in range(iterations):
		var residual := PackedFloat64Array()
		residual.resize(6)

		for row in range(6):
			var calculated := 0.0

			for col in range(variable_count):
				calculated += matrix[row][col] * forces[col]

			residual[row] = calculated - target[row]

		var gradient := PackedFloat64Array()
		gradient.resize(variable_count)

		for col in range(variable_count):
			var value := 0.0

			for row in range(6):
				value += matrix[row][col] * residual[row]

			value += effort_weight * forces[col]
			gradient[col] = value

		# Gradient descent step.
		for col in range(variable_count):
			forces[col] -= step_size * gradient[col]

		# Project each hold force into its allowed direction cone.
		for h in range(hold_count):
			if h >= hold_directions.size():
				continue

			var direction: PackedFloat64Array = hold_directions[h]

			var maximum_strength := 0.0
			if h < max_strengths.size():
				maximum_strength = float(max_strengths[h])

			var col := h * 3

			var current_force := PackedFloat64Array([
				forces[col],
				forces[col + 1],
				forces[col + 2]
			])

			var projected := _project_force_to_cone(
				current_force,
				direction,
				maximum_strength,
				cone_angle
			)

			forces[col] = projected[0]
			forces[col + 1] = projected[1]
			forces[col + 2] = projected[2]

	var limb_forces: Array = []

	for h in range(hold_count):
		var col := h * 3

		limb_forces.append(PackedFloat64Array([
			forces[col],
			forces[col + 1],
			forces[col + 2]
		]))

	var actual_force := PackedFloat64Array([0.0, 0.0, 0.0])
	var actual_torque := PackedFloat64Array([0.0, 0.0, 0.0])

	for h in range(hold_count):
		var f: PackedFloat64Array = limb_forces[h]

		for axis in range(3):
			actual_force[axis] += f[axis]

		var r := PackedFloat64Array([
			hold_positions[h][0] - centre_of_mass[0],
			hold_positions[h][1] - centre_of_mass[1],
			hold_positions[h][2] - centre_of_mass[2]
		])

		actual_torque[0] += r[1] * f[2] - r[2] * f[1]
		actual_torque[1] += r[2] * f[0] - r[0] * f[2]
		actual_torque[2] += r[0] * f[1] - r[1] * f[0]

	var leftover_force := PackedFloat64Array()
	var leftover_torque := PackedFloat64Array()

	for axis in range(3):
		leftover_force.append(actual_force[axis] - wanted_force[axis])
		leftover_torque.append(actual_torque[axis] - wanted_torque[axis])

	return {
		"limb_forces": limb_forces,
		"leftover_force": leftover_force,
		"leftover_torque": leftover_torque
	}


static func _project_force_to_cone(
	force: PackedFloat64Array,
	direction: PackedFloat64Array,
	maximum_strength: float,
	cone_angle_degrees: float
) -> PackedFloat64Array:

	var axis_length := sqrt(
		direction[0] * direction[0] +
		direction[1] * direction[1] +
		direction[2] * direction[2]
	)

	if axis_length < 0.000001:
		return force

	var axis := PackedFloat64Array([
		direction[0] / axis_length,
		direction[1] / axis_length,
		direction[2] / axis_length
	])

	var magnitude := sqrt(
		force[0] * force[0] +
		force[1] * force[1] +
		force[2] * force[2]
	)

	if magnitude < 0.000001:
		return force

	var axial := (
		force[0] * axis[0] +
		force[1] * axis[1] +
		force[2] * axis[2]
	)

	var tangent := PackedFloat64Array([
		force[0] - axis[0] * axial,
		force[1] - axis[1] * axial,
		force[2] - axis[2] * axial
	])

	var tangent_length := sqrt(
		tangent[0] * tangent[0] +
		tangent[1] * tangent[1] +
		tangent[2] * tangent[2]
	)

	var angle := deg_to_rad(cone_angle_degrees)
	var cone_cos := cos(angle)
	var cone_sin := sin(angle)

	# If the force is outside the cone, project it to the nearest edge.
	if axial < magnitude * cone_cos:
		if axial <= -magnitude * cone_sin or tangent_length < 0.000001:
			return PackedFloat64Array([0.0, 0.0, 0.0])

		var boundary_magnitude := (
			axial * cone_cos +
			tangent_length * cone_sin
		)

		if boundary_magnitude <= 0.0:
			return PackedFloat64Array([0.0, 0.0, 0.0])

		for axis_index in range(3):
			force[axis_index] = boundary_magnitude * (
				axis[axis_index] * cone_cos +
				(tangent[axis_index] / tangent_length) * cone_sin
			)

	# Apply the optional maximum strength.
	var projected_length := sqrt(
		force[0] * force[0] +
		force[1] * force[1] +
		force[2] * force[2]
	)

	if maximum_strength > 0.0 and projected_length > maximum_strength:
		var scale := maximum_strength / projected_length

		for axis_index in range(3):
			force[axis_index] *= scale

	return force
