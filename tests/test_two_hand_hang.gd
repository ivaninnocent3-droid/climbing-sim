
extends SceneTree

const ForceSolver = preload("res://solver/force_solver.gd")

var failures := 0

const BODY_MASS := 70.0
const GRAVITY := 9.81
const BODYWEIGHT := BODY_MASS * GRAVITY
const TOLERANCE := 0.02

func _init() -> void:
	test_two_hand_hang()
	test_hips_out_loading()
	test_constrained_hips_out_loading()
	test_three_point_support()
	test_hold_direction_cone()
	test_hold_strength_limit()
	test_friction_cone()
	print("Two-hand hang failures: ", failures)
	quit(1 if failures > 0 else 0)


func test_two_hand_hang() -> void:
	# Centre of mass at the origin.
	var centre_of_mass := PackedFloat64Array([0.0, 0.0, 0.0])

	# Two identical holds, symmetrically positioned overhead.
	var holds: Array = [
		PackedFloat64Array([-0.3, 1.0, 0.0]),
		PackedFloat64Array([0.3, 1.0, 0.0])
	]

	# Godot uses Y as the vertical axis.
	var wanted_force := PackedFloat64Array([
		0.0,
		BODYWEIGHT,
		0.0
	])

	var wanted_torque := PackedFloat64Array([
		0.0,
		0.0,
		0.0
	])

	# Run the actual solver.
	var result := ForceSolver.solve(
		holds,
		centre_of_mass,
		wanted_force,
		wanted_torque,
		2000,
		0.0
	)

	var forces: Array = result["limb_forces"]

	if forces.size() != 2:
		failures += 1
		printerr("FAIL: Expected two limb forces")
		return

	var left_force: PackedFloat64Array = forces[0]
	var right_force: PackedFloat64Array = forces[1]

	# Each hand should support approximately half the bodyweight.
	check(
		"Left hand supports half bodyweight",
		left_force[1],
		BODYWEIGHT * 0.5,
		BODYWEIGHT * TOLERANCE
	)

	check(
		"Right hand supports half bodyweight",
		right_force[1],
		BODYWEIGHT * 0.5,
		BODYWEIGHT * TOLERANCE
	)

	# Check the remaining force error.
	var leftover_force: PackedFloat64Array = result["leftover_force"]
	var force_error := vector_length(leftover_force)

	check(
		"Remaining force error below 0.01% bodyweight",
		force_error,
		0.0,
		BODYWEIGHT * 0.0001
	)

	# Check the remaining torque error.
	var leftover_torque: PackedFloat64Array = result["leftover_torque"]
	var torque_error := vector_length(leftover_torque)

	check(
		"Remaining torque error below 2% bodyweight equivalent",
		torque_error,
		0.0,
		BODYWEIGHT * 0.3 * TOLERANCE
	)

func test_hips_out_loading() -> void:
	var centre_of_mass := PackedFloat64Array([0.2, 0.0, 0.0])
	var holds: Array = [
		PackedFloat64Array([-0.3, 1.0, 0.0]),
		PackedFloat64Array([0.3, 1.0, 0.0])
	]
	var wanted_force := PackedFloat64Array([0.0, BODYWEIGHT, 0.0])
	var wanted_torque := PackedFloat64Array([0.0, 0.0, 0.0])

	var result := ForceSolver.solve(
		holds, centre_of_mass, wanted_force, wanted_torque, 10000, 0.0
	)

	var forces: Array = result["limb_forces"]
	if forces.size() != 2:
		failures += 1
		printerr("FAIL: Expected two limb forces in hips-out test")
		return

	var left_force: PackedFloat64Array = forces[0]
	var right_force: PackedFloat64Array = forces[1]

	if right_force[1] > left_force[1]:
		print("PASS: Right hand carries more load with hips shifted right")
	else:
		failures += 1
		printerr(
            "FAIL: Expected right hand to carry more load. Left: %f, Right: %f"
			% [left_force[1], right_force[1]]
		)

	var leftover_force: PackedFloat64Array = result["leftover_force"]
	var force_error := vector_length(leftover_force)
	check(
		"Hips-out remaining force error below 0.01% bodyweight",
		force_error, 0.0, BODYWEIGHT * 0.0001
	)

	var leftover_torque: PackedFloat64Array = result["leftover_torque"]
	var torque_error := vector_length(leftover_torque)
	check(
		"Hips-out remaining torque error below 2% bodyweight equivalent",
		torque_error, 0.0, BODYWEIGHT * 0.3 * TOLERANCE
	)


func test_constrained_hips_out_loading() -> void:
	# Move the centre of mass 20 cm to the right.
	var centre_of_mass := PackedFloat64Array([0.2, 0.0, 0.0])

	# Two overhead jug holds.
	var holds: Array = [
		PackedFloat64Array([-0.3, 1.0, 0.0]),
		PackedFloat64Array([0.3, 1.0, 0.0])
	]

	var wanted_force := PackedFloat64Array([
		0.0,
		BODYWEIGHT,
		0.0
	])

	var wanted_torque := PackedFloat64Array([0.0, 0.0, 0.0])

	# Both hands can pull within 60 degrees of upward.
	var hold_directions: Array = [
		PackedFloat64Array([0.0, 1.0, 0.0]),
		PackedFloat64Array([0.0, 1.0, 0.0])
	]

	# Match the increased visualiser strength limits.
	var max_strengths: Array = [600.0, 600.0]

	var result := ForceSolver.solve(
		holds,
		centre_of_mass,
		wanted_force,
		wanted_torque,
		10000,
		0.0,
		hold_directions,
		max_strengths,
		60.0
	)

	var forces: Array = result["limb_forces"]

	if forces.size() != 2:
		failures += 1
		printerr("FAIL: Expected two constrained hand forces")
		return

	var left_force: PackedFloat64Array = forces[0]
	var right_force: PackedFloat64Array = forces[1]

	# Moving the pelvis right should make the right hand carry more.
	if right_force[1] > left_force[1]:
		print("PASS: Constrained right hand carries more load with hips right")
	else:
		failures += 1
		printerr(
			"FAIL: Constrained load did not shift right. Left: %f, Right: %f"
			% [left_force[1], right_force[1]]
		)

	check(
		"Constrained left hand stays below 600 N",
		sqrt(left_force[0] * left_force[0] + left_force[1] * left_force[1] + left_force[2] * left_force[2]),
		0.0,
		600.0
	)

	check(
		"Constrained right hand stays below 600 N",
		sqrt(right_force[0] * right_force[0] + right_force[1] * right_force[1] + right_force[2] * right_force[2]),
		0.0,
		600.0
	)

	var leftover_force: PackedFloat64Array = result["leftover_force"]
	check(
		"Constrained hips-out force error below 0.01% bodyweight",
		vector_length(leftover_force),
		0.0,
		BODYWEIGHT * 0.0001
	)

	var leftover_torque: PackedFloat64Array = result["leftover_torque"]
	check(
		"Constrained hips-out torque error below 2% bodyweight equivalent",
		vector_length(leftover_torque),
		0.0,
		BODYWEIGHT * 0.3 * TOLERANCE
	)


func test_three_point_support() -> void:
	var centre_of_mass := PackedFloat64Array([0.0, 0.0, 0.0])

	# Two overhead handholds and one centred foothold.
	var holds: Array = [
		PackedFloat64Array([-0.3, 1.0, 0.0]),
		PackedFloat64Array([0.3, 1.0, 0.0]),
		PackedFloat64Array([0.0, -0.5, 0.0])
	]

	var wanted_force := PackedFloat64Array([
		0.0,
		BODYWEIGHT,
		0.0
	])

	var wanted_torque := PackedFloat64Array([0.0, 0.0, 0.0])

	var result := ForceSolver.solve(
		holds,
		centre_of_mass,
		wanted_force,
		wanted_torque,
		10000,
		0.0
	)

	var forces: Array = result["limb_forces"]

	if forces.size() != 3:
		failures += 1
		printerr("FAIL: Expected three contact forces")
		return

	var expected_load := BODYWEIGHT / 3.0

	check(
		"Left hand supports one-third bodyweight",
		forces[0][1],
		expected_load,
		BODYWEIGHT * TOLERANCE
	)

	check(
		"Right hand supports one-third bodyweight",
		forces[1][1],
		expected_load,
		BODYWEIGHT * TOLERANCE
	)

	check(
		"Foot supports one-third bodyweight",
		forces[2][1],
		expected_load,
		BODYWEIGHT * TOLERANCE
	)

	var leftover_force: PackedFloat64Array = result["leftover_force"]
	check(
		"Three-contact force error below 0.01% bodyweight",
		vector_length(leftover_force),
		0.0,
		BODYWEIGHT * 0.0001
	)

	var leftover_torque: PackedFloat64Array = result["leftover_torque"]
	check(
		"Three-contact torque error below 2% bodyweight equivalent",
		vector_length(leftover_torque),
		0.0,
		BODYWEIGHT * 0.3 * TOLERANCE
	)

func vector_length(v: PackedFloat64Array) -> float:
	return sqrt(
		v[0] * v[0] +
		v[1] * v[1] +
		v[2] * v[2]
	)


func check(
	label: String,
	got: float,
	want: float,
	tol: float = 0.0001
) -> void:
	if absf(got - want) > tol:
		failures += 1
		printerr(
			"FAIL %s: got %f, want %f (tolerance %f)" %
			[label, got, want, tol]
		)
	else:
		print("PASS: ", label)


func test_hold_direction_cone() -> void:
	var centre := PackedFloat64Array([0.0, 0.0, 0.0])

	var holds: Array = [
		PackedFloat64Array([0.0, 0.0, 0.0])
	]

	var directions: Array = [
		PackedFloat64Array([0.0, 1.0, 0.0])
	]

	# Request a force that points outside the allowed 30-degree cone.
	var wanted_force := PackedFloat64Array([
		500.0,
		600.0,
		0.0
	])

	var wanted_torque := PackedFloat64Array([0.0, 0.0, 0.0])

	var result := ForceSolver.solve(
		holds,
		centre,
		wanted_force,
		wanted_torque,
		2000,
		0.0,
		directions,
		[],
		30.0
	)

	var forces: Array = result["limb_forces"]
	var force: PackedFloat64Array = forces[0]

	var magnitude := vector_length(force)

	if magnitude < 0.0001:
		failures += 1
		printerr("FAIL: Direction-cone test produced zero force")
		return

	var cosine := clampf(force[1] / magnitude, -1.0, 1.0)
	var angle := rad_to_deg(acos(cosine))

	if angle <= 30.1:
		print("PASS: Hold force stays inside allowed direction cone")
	else:
		failures += 1
		printerr(
			"FAIL: Hold force outside direction cone. Angle: %f degrees"
			% angle
		)
		
func test_hold_strength_limit() -> void:
	var centre_of_mass := PackedFloat64Array([0.0, 0.0, 0.0])

	# One hold directly above the centre of mass.
	var holds: Array = [
		PackedFloat64Array([0.0, 0.0, 0.0])
	]

	# The climber needs 500 N of upward support.
	var wanted_force := PackedFloat64Array([0.0, 500.0, 0.0])
	var wanted_torque := PackedFloat64Array([0.0, 0.0, 0.0])

	var hold_directions: Array = [
		PackedFloat64Array([0.0, 1.0, 0.0])
	]

	# This hold can support at most 200 N.
	var max_strengths: Array = [200.0]

	var result := ForceSolver.solve(
		holds,
		centre_of_mass,
		wanted_force,
		wanted_torque,
		2000,
		0.0,
		hold_directions,
		max_strengths,
		60.0
	)

	var forces: Array = result["limb_forces"]
	var hold_force: PackedFloat64Array = forces[0]

	check(
		"Hold force does not exceed its 200 N strength limit",
		hold_force[1],
		200.0,
		0.1
	)

	var leftover_force: PackedFloat64Array = result["leftover_force"]

	check(
		"Strength limit leaves approximately 300 N unsupported",
		leftover_force[1],
		-300.0,
		0.1
	)


func test_friction_cone() -> void:
	var centre := PackedFloat64Array([0.0, 0.0, 0.0])

	# Put the hold at the centre of mass so it creates no torque.
	var holds: Array = [
		PackedFloat64Array([0.0, 0.0, 0.0])
	]

	# Request a force with a large sideways component.
	var wanted_force := PackedFloat64Array([
		500.0,
		600.0,
		0.0
	])

	var wanted_torque := PackedFloat64Array([0.0, 0.0, 0.0])

	# The hold surface normal points upward.
	var surface_normals: Array = [
		PackedFloat64Array([0.0, 1.0, 0.0])
	]

	# Friction coefficient: sideways force <= 0.5 * normal force.
	var friction_coefficients: Array = [0.5]

	var result := ForceSolver.solve(
		holds,
		centre,
		wanted_force,
		wanted_torque,
		2000,
		0.0,
		[],
		[],
		60.0,
		surface_normals,
		friction_coefficients
	)

	var forces: Array = result["limb_forces"]
	var force: PackedFloat64Array = forces[0]

	var normal_force := force[1]
	var sideways_force := sqrt(
		force[0] * force[0] +
		force[2] * force[2]
	)

	if normal_force >= -0.0001:
		print("PASS: Friction hold does not pull against its surface normal")
	else:
		failures += 1
		printerr("FAIL: Friction hold pulls against its surface normal")

	if sideways_force <= 0.5 * maxf(normal_force, 0.0) + 0.1:
		print("PASS: Sideways force stays within the friction limit")
	else:
		failures += 1
		printerr(
			"FAIL: Sideways force exceeds friction limit. Sideways: %f, allowed: %f"
			% [sideways_force, 0.5 * maxf(normal_force, 0.0)]
		)
