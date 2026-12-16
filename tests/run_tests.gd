extends SceneTree

var failures := 0

func _init() -> void:
	check("placeholder", 0.5 + 0.5, 1.0)
	print("failures: ", failures)
	quit(1 if failures > 0 else 0)

func check(label: String, got: float, want: float, tol := 1e-4) -> void:
	if absf(got - want) > tol:
		failures += 1
		printerr("FAIL %s: got %f, want %f" % [label, got, want])
