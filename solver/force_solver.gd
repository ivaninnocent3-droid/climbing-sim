
extends RefCounted
class_name ForceSolver

const TORQUE_SCALE := 0.3

# All solver calculations use 64-bit floating-point arrays.
#
# hold_positions: Array of 3-element PackedFloat64Arrays.
# centre_of_mass: 3-element PackedFloat64Array.
# wanted_force: Required total support force in Newtons.
# wanted_torque: Required torque in Newton-metres.
#
# Returns the force on each hold and the remaining balance errors.

static func solve(
	hold_positions: Array,
	centre_of_mass: PackedFloat64Array,
	wanted_force: PackedFloat64Array,
	wanted_torque: PackedFloat64Array,
	iterations: int = 2000,
	effort_weight: float = 0.0
) -> Dictionary:

	var hold_count := hold_positions.size()
	var variable_count := hold_count * 3

	if hold_count == 0:
		return {"limb_forces": [], "leftover_force": wanted_force}

	# Build the 6 x 3N balance matrix.
	var matrix: Array = []

	for row in range(6):
		var values := PackedFloat64Array()
		values.resize(variable_count)
		matrix.append(values)

	# Required wrench: force plus scaled torque.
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

		# Force in X.
		matrix[0][col] = 1.0
		matrix[4][col] = r[2] / TORQUE_SCALE
		matrix[5][col] = -r[1] / TORQUE_SCALE

		# Force in Y.
		matrix[1][col + 1] = 1.0
		matrix[3][col + 1] = -r[2] / TORQUE_SCALE
		matrix[5][col + 1] = r[0] / TORQUE_SCALE

		# Force in Z.
		matrix[2][col + 2] = 1.0
		matrix[3][col + 2] = r[1] / TORQUE_SCALE
		matrix[4][col + 2] = -r[0] / TORQUE_SCALE

	# Calculate a safe gradient-descent step size.
	var lipschitz := effort_weight

	for row in range(6):
		for col in range(variable_count):
			lipschitz += matrix[row][col] * matrix[row][col]

	if lipschitz <= 0.0:
		return {"limb_forces": [], "leftover_force": wanted_force}

	var step_size := 0.9 / lipschitz

	# Start with zero force on every hold.
	var forces := PackedFloat64Array()
	forces.resize(variable_count)

	# Minimise balance error plus a small effort cost.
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

		for col in range(variable_count):
			forces[col] -= step_size * gradient[col]

	# Separate forces belonging to each hold.
	var limb_forces: Array = []

	for h in range(hold_count):
		var col := h * 3

		limb_forces.append(PackedFloat64Array([
			forces[col],
			forces[col + 1],
			forces[col + 2]
		]))

	# Calculate final balance errors.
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
