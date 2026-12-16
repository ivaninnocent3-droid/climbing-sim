
extends RefCounted
class_name ForceSolver

const TORQUE_SCALE := 0.3


# Solve force and torque balance.
#
# hold_directions:
#   Optional preferred directions for positive holds such as jugs.
#
# max_strengths:
#   Optional maximum force for each hold. Zero means unlimited.
#
# cone_angle_degrees:
#   Allowed angle around each preferred direction.
#
# hold_surface_normals:
#   Optional surface normals for friction-limited holds.
#
# friction_coefficients:
#   Optional friction coefficient (mu) for each friction hold.
#
# If a hold has a surface normal, its friction constraint is used
# instead of its preferred-direction cone.


static func solve(
	hold_positions: Array,
	centre_of_mass: PackedFloat64Array,
	wanted_force: PackedFloat64Array,
	wanted_torque: PackedFloat64Array,
	iterations: int = 2000,
	effort_weight: float = 0.0,
	hold_directions: Array = [],
	max_strengths: Array = [],
	cone_angle_degrees: float = 60.0,
	hold_surface_normals: Array = [],
	friction_coefficients: Array = []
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

	# Build the force and torque matrix.
	for h in range(hold_count):
		var r := PackedFloat64Array([
			hold_positions[h][0] - centre_of_mass[0],
			hold_positions[h][1] - centre_of_mass[1],
			hold_positions[h][2] - centre_of_mass[2]
		])

		var col := h * 3

		# X force.
		matrix[0][col] = 1.0
		matrix[4][col] = r[2] / TORQUE_SCALE
		matrix[5][col] = -r[1] / TORQUE_SCALE

		# Y force.
		matrix[1][col + 1] = 1.0
		matrix[3][col + 1] = -r[2] / TORQUE_SCALE
		matrix[5][col + 1] = r[0] / TORQUE_SCALE

		# Z force.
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

	# Projected gradient descent.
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

		# Apply the physical constraints to each hold.
		for h in range(hold_count):
			var col := h * 3

			var current_force := PackedFloat64Array([
				forces[col],
				forces[col + 1],
				forces[col + 2]
			])

			# A friction hold uses its surface normal and coefficient.
			# Otherwise, use the preferred direction cone if supplied.
			# Use friction constraints when a valid surface normal exists.
			# A zero normal means this contact uses its direction cone instead.
			var has_friction_normal := false

			if h < hold_surface_normals.size():
				var normal: PackedFloat64Array = hold_surface_normals[h]

				if normal.size() == 3:
					var normal_length := sqrt(
						normal[0] * normal[0] +
						normal[1] * normal[1] +
						normal[2] * normal[2]
					)
					has_friction_normal = normal_length > 0.000001

					if has_friction_normal:
						var mu := 0.5
						if h < friction_coefficients.size():
							mu = maxf(float(friction_coefficients[h]), 0.0)

						current_force = _project_force_to_friction_cone(
							current_force,
							normal,
							mu
						)

			# If there is no valid friction normal, use the direction cone.
			if not has_friction_normal and h < hold_directions.size():
				var direction: PackedFloat64Array = hold_directions[h]

				current_force = _project_force_to_cone(
					current_force,
					direction,
					cone_angle
				)

			# Maximum strength applies to either type of hold.
			var maximum_strength := 0.0
			if h < max_strengths.size():
				maximum_strength = maxf(float(max_strengths[h]), 0.0)

			current_force = _limit_force_magnitude(
				current_force,
				maximum_strength
			)

			forces[col] = current_force[0]
			forces[col + 1] = current_force[1]
			forces[col + 2] = current_force[2]

	# Convert the flat force array into one vector per hold.
	var limb_forces: Array = []

	for h in range(hold_count):
		var col := h * 3

		limb_forces.append(PackedFloat64Array([
			forces[col],
			forces[col + 1],
			forces[col + 2]
		]))

	# Calculate the actual total force and torque.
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


# Project a force onto a circular friction cone.
#
# The normal component must be non-negative.
# The tangential component must be no greater than mu * normal.
static func _project_force_to_friction_cone(
	force: PackedFloat64Array,
	surface_normal: PackedFloat64Array,
	friction_coefficient: float
) -> PackedFloat64Array:

	var normal_length := sqrt(
		surface_normal[0] * surface_normal[0] +
		surface_normal[1] * surface_normal[1] +
		surface_normal[2] * surface_normal[2]
	)

	if normal_length < 0.000001:
		return PackedFloat64Array([0.0, 0.0, 0.0])

	var normal := PackedFloat64Array([
		surface_normal[0] / normal_length,
		surface_normal[1] / normal_length,
		surface_normal[2] / normal_length
	])

	var mu := maxf(friction_coefficient, 0.0)

	var axial := (
		force[0] * normal[0] +
		force[1] * normal[1] +
		force[2] * normal[2]
	)

	var tangent := PackedFloat64Array([
		force[0] - axial * normal[0],
		force[1] - axial * normal[1],
		force[2] - axial * normal[2]
	])

	var tangent_length := sqrt(
		tangent[0] * tangent[0] +
		tangent[1] * tangent[1] +
		tangent[2] * tangent[2]
	)

	# Already inside the friction cone.
	if axial >= 0.0 and tangent_length <= mu * axial:
		return force

	# The force points too far against the normal.
	# Its nearest point in the cone is zero.
	if axial + mu * tangent_length <= 0.0:
		return PackedFloat64Array([0.0, 0.0, 0.0])

	# Project onto the nearest point on the cone boundary.
	var projected_normal := (
		axial + mu * tangent_length
	) / (1.0 + mu * mu)

	var projected_tangent := mu * projected_normal

	var result := PackedFloat64Array([
		normal[0] * projected_normal,
		normal[1] * projected_normal,
		normal[2] * projected_normal
	])

	if tangent_length > 0.000001:
		for axis in range(3):
			result[axis] += (
				tangent[axis] / tangent_length
			) * projected_tangent

	return result


# Project a force into a preferred-direction cone.
static func _project_force_to_cone(
	force: PackedFloat64Array,
	direction: PackedFloat64Array,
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

	return force


# Apply a spherical maximum-force limit.
# A maximum of zero means unlimited.
static func _limit_force_magnitude(
	force: PackedFloat64Array,
	maximum_strength: float
) -> PackedFloat64Array:

	if maximum_strength <= 0.0:
		return force

	var magnitude := sqrt(
		force[0] * force[0] +
		force[1] * force[1] +
		force[2] * force[2]
	)

	if magnitude <= maximum_strength or magnitude < 0.000001:
		return force

	var scale := maximum_strength / magnitude

	return PackedFloat64Array([
		force[0] * scale,
		force[1] * scale,
		force[2] * scale
	])
