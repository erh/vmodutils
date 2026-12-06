package touch

import (
	"testing"

	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/utils"
	"go.viam.com/test"
)

func parseArmPositionSaverConfig(t *testing.T, attrs utils.AttributeMap) *ArmPositionSaverConfig {
	t.Helper()
	cfg, err := resource.TransformAttributeMap[*ArmPositionSaverConfig](attrs)
	test.That(t, err, test.ShouldBeNil)
	return cfg
}

func TestArmPositionSaverConfigSingleString(t *testing.T) {
	cfg := parseArmPositionSaverConfig(t, utils.AttributeMap{
		"arm":         "arm1",
		"motion":      "builtin",
		"joints":      []any{0.1, 0.2},
		"point":       map[string]any{"X": 1.0, "Y": 2.0, "Z": 3.0},
		"orientation": map[string]any{"x": 0.0, "y": 0.0, "z": 1.0, "th": 90.0},
	})
	names, err := cfg.armNames()
	test.That(t, err, test.ShouldBeNil)
	test.That(t, names, test.ShouldResemble, []string{"arm1"})
	test.That(t, cfg.Joints, test.ShouldResemble, []float64{0.1, 0.2})
	test.That(t, cfg.Point.Z, test.ShouldEqual, 3.0)
	test.That(t, cfg.Orientation.Theta, test.ShouldEqual, 90.0)

	deps, _, err := cfg.Validate("p")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, deps[0], test.ShouldEqual, "arm1")
}

func TestArmPositionSaverConfigList(t *testing.T) {
	cfg := parseArmPositionSaverConfig(t, utils.AttributeMap{
		"arm":        []any{"arm-left", "arm-right"},
		"sequential": true,
		"joints_by_arm": map[string]any{
			"arm-left":  []any{0.1, 0.2},
			"arm-right": []any{0.3, 0.4},
		},
		"poses_by_arm": map[string]any{
			"arm-left": map[string]any{
				"point":       map[string]any{"X": 1.0, "Y": 2.0, "Z": 3.0},
				"orientation": map[string]any{"x": 0.0, "y": 0.0, "z": 1.0, "th": 45.0},
			},
		},
	})
	names, err := cfg.armNames()
	test.That(t, err, test.ShouldBeNil)
	test.That(t, names, test.ShouldResemble, []string{"arm-left", "arm-right"})
	test.That(t, cfg.Sequential, test.ShouldBeTrue)
	test.That(t, cfg.JointsByArm["arm-right"], test.ShouldResemble, []float64{0.3, 0.4})
	test.That(t, cfg.PosesByArm["arm-left"].Point.Y, test.ShouldEqual, 2.0)
	test.That(t, cfg.PosesByArm["arm-left"].Orientation.Theta, test.ShouldEqual, 45.0)

	deps, _, err := cfg.Validate("p")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, deps[:2], test.ShouldResemble, []string{"arm-left", "arm-right"})

	// a one-element list behaves like a string
	cfg = parseArmPositionSaverConfig(t, utils.AttributeMap{"arm": []any{"arm1"}, "joints": []any{1.0}})
	_, _, err = cfg.Validate("p")
	test.That(t, err, test.ShouldBeNil)
}

func TestArmPositionSaverConfigInvalid(t *testing.T) {
	for _, attrs := range []utils.AttributeMap{
		{},
		{"arm": ""},
		{"arm": []any{}},
		{"arm": []any{"a", 5}},
		{"arm": []any{"a", "a"}},
		{"arm": 5},
		{"arm": []any{"a", "b"}, "joints": []any{1.0}},
		{"arm": []any{"a", "b"}, "joints_by_arm": map[string]any{"c": []any{1.0}}},
	} {
		cfg, err := resource.TransformAttributeMap[*ArmPositionSaverConfig](attrs)
		if err != nil {
			continue
		}
		_, _, err = cfg.Validate("p")
		test.That(t, err, test.ShouldNotBeNil)
	}
}
