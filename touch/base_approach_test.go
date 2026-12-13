package touch

import (
	"math"
	"testing"

	"github.com/golang/geo/r3"

	"go.viam.com/rdk/spatialmath"
	"go.viam.com/test"
)

var testFootprint = Footprint{Front: 300, Back: -300, Left: 300, Right: -300}

// wall returns points across the corridor at forward distance x.
func wall(x float64) []r3.Vector {
	out := []r3.Vector{}
	for y := -500.0; y <= 500; y += 20 {
		out = append(out, r3.Vector{X: x, Y: y, Z: 700})
	}
	return out
}

func TestPlanApproachStepMovesThenStops(t *testing.T) {
	cfg := &BaseApproachConfig{}

	// table 2m ahead: take a max step
	table := wall(2000)
	s := planApproachStep(cfg, testFootprint, nil, 0, table, table)
	test.That(t, s.Done, test.ShouldBeFalse)
	test.That(t, s.SpinDeg, test.ShouldEqual, 0)
	test.That(t, s.MoveMm, test.ShouldEqual, 300)
	test.That(t, s.SpeedMmPerSec, test.ShouldEqual, 0)
	test.That(t, s.ClearanceMm, test.ShouldAlmostEqual, 1700)

	// the incident on G2-Genie: 427 mm clear with a 200 mm stop is a short, slow step, not 227 mm
	s = planApproachStep(&BaseApproachConfig{StopDistanceMm: 200}, testFootprint, nil, 0, wall(727), wall(727))
	test.That(t, s.MoveMm, test.ShouldEqual, 80)
	test.That(t, s.SpeedMmPerSec, test.ShouldEqual, 40)

	// table 500mm ahead of origin = 200 clearance: move 50 to leave 150
	table = wall(500)
	s = planApproachStep(cfg, testFootprint, nil, 0, table, table)
	test.That(t, s.Done, test.ShouldBeFalse)
	test.That(t, s.MoveMm, test.ShouldEqual, 50)

	// already at the stop distance
	table = wall(460)
	s = planApproachStep(cfg, testFootprint, nil, 0, table, table)
	test.That(t, s.Done, test.ShouldBeTrue)
	test.That(t, s.Reason, test.ShouldEqual, "as close as safely possible")
}

func TestPlanApproachStepObstacleInWay(t *testing.T) {
	cfg := &BaseApproachConfig{}
	table := wall(3000)
	obstacles := append([]r3.Vector{{X: 700, Y: 100, Z: 400}}, table...)
	s := planApproachStep(cfg, testFootprint, nil, 0, table, obstacles)
	test.That(t, s.ClearanceMm, test.ShouldAlmostEqual, 400)
	test.That(t, s.MoveMm, test.ShouldEqual, 80)
	test.That(t, s.SpeedMmPerSec, test.ShouldEqual, 40)

	// an obstacle off to the side of the corridor doesn't limit forward motion
	obstacles = append([]r3.Vector{{X: 700, Y: 600, Z: 400}}, table...)
	s = planApproachStep(cfg, testFootprint, nil, 0, table, obstacles)
	test.That(t, s.MoveMm, test.ShouldEqual, 300)

	// points inside the footprint are the robot itself
	obstacles = append([]r3.Vector{{X: 100, Y: 0, Z: 400}}, table...)
	s = planApproachStep(cfg, testFootprint, nil, 0, table, obstacles)
	test.That(t, s.SpinSafe, test.ShouldBeTrue)
	test.That(t, s.MoveMm, test.ShouldEqual, 300)
}

func TestPlanApproachStepSpin(t *testing.T) {
	cfg := &BaseApproachConfig{}

	// target off to the left, nothing close: spin to it (counterclockwise is positive)
	target := []r3.Vector{{X: 2000, Y: 2000, Z: 700}}
	s := planApproachStep(cfg, testFootprint, nil, 0, target, target)
	test.That(t, s.Done, test.ShouldBeFalse)
	test.That(t, s.SpinDeg, test.ShouldAlmostEqual, 45)

	// something within the spin radius: refuse to spin, and give up since 45 deg off
	obstacles := append([]r3.Vector{{X: -350, Y: -350, Z: 400}}, target...)
	s = planApproachStep(cfg, testFootprint, nil, 0, target, obstacles)
	test.That(t, s.SpinSafe, test.ShouldBeFalse)
	test.That(t, s.Done, test.ShouldBeTrue)

	// slightly off and can't spin: drive anyway
	target = []r3.Vector{{X: 2000, Y: -175, Z: 700}} // ~5 deg right
	obstacles = append([]r3.Vector{{X: -350, Y: -350, Z: 400}}, target...)
	s = planApproachStep(cfg, testFootprint, nil, 0, target, obstacles)
	test.That(t, s.Done, test.ShouldBeFalse)
	test.That(t, s.SpinDeg, test.ShouldEqual, 0)
	test.That(t, s.MoveMm, test.ShouldEqual, 300)
}

func TestPlanApproachStepLostTarget(t *testing.T) {
	cfg := &BaseApproachConfig{}
	// lost the target but something is close ahead (probably the target): keep going
	s := planApproachStep(cfg, testFootprint, nil, 0, nil, wall(700))
	test.That(t, s.Done, test.ShouldBeFalse)
	test.That(t, s.MoveMm, test.ShouldEqual, 80)

	// lost the target and nothing ahead: stop
	s = planApproachStep(cfg, testFootprint, nil, 0, nil, nil)
	test.That(t, s.Done, test.ShouldBeTrue)
}

// tableEdge returns points along a table top's near edge at forward distance x and height z.
func tableEdge(x, z float64) []r3.Vector {
	out := []r3.Vector{}
	for y := -400.0; y <= 400; y += 20 {
		out = append(out, r3.Vector{X: x, Y: y, Z: z})
	}
	return out
}

func TestPlanApproachStepBodyProfile(t *testing.T) {
	cfg := &BaseApproachConfig{BodyProfile: true}
	fp := Footprint{Front: 300, Back: -300, Left: 300, Right: -300, Top: 330}
	base := columnSlab(fp)
	base.Top = fp.Top
	table := tableEdge(500, 600) // table top 200 mm past the base front, above the base

	// without a profile the base is a full-height column: 200 clearance, move 50
	s := planApproachStep(cfg, fp, nil, 0, table, table)
	test.That(t, s.ClearanceMm, test.ShouldAlmostEqual, 200)
	test.That(t, s.MoveMm, test.ShouldEqual, 50)

	// base only: the table top is above it, so nothing is in the way
	s = planApproachStep(cfg, fp, []bodySlab{base}, 0, table, table)
	test.That(t, math.IsInf(s.ClearanceMm, 1), test.ShouldBeTrue)
	test.That(t, s.MoveMm, test.ShouldEqual, 300)

	// a torso reaching to x=100 at table height limits it: 400 clearance
	torso := bodySlab{Name: "torso", Front: 100, Back: -100, Left: 100, Right: -100, Bottom: 330, Top: 1200}
	s = planApproachStep(cfg, fp, []bodySlab{base, torso}, 0, table, table)
	test.That(t, s.ClearanceMm, test.ShouldAlmostEqual, 400)
	test.That(t, s.LimitedBy, test.ShouldEqual, "torso")
	test.That(t, s.MoveMm, test.ShouldEqual, 80)

	// grippers hanging forward to x=450, just above the table: they set the limit (50 mm, so stop)
	grippers := bodySlab{Name: "gripper", Front: 450, Back: 350, Left: 250, Right: -250, Bottom: 640, Top: 800}
	s = planApproachStep(cfg, fp, []bodySlab{base, torso, grippers}, 0, table, table)
	test.That(t, s.ClearanceMm, test.ShouldAlmostEqual, 50)
	test.That(t, s.LimitedBy, test.ShouldEqual, "gripper")
	test.That(t, s.Done, test.ShouldBeTrue)

	// something low in front still stops the base
	low := append(tableEdge(500, 600), r3.Vector{X: 450, Y: 0, Z: 100})
	s = planApproachStep(cfg, fp, []bodySlab{base, torso}, 0, table, low)
	test.That(t, s.ClearanceMm, test.ShouldAlmostEqual, 150)
	test.That(t, s.LimitedBy, test.ShouldEqual, "base")

	// above the base and inside its outline, before driving: the robot itself (e.g. a part with no geometry)
	over := append(tableEdge(500, 600), r3.Vector{X: 250, Y: 0, Z: 600})
	s = planApproachStep(cfg, fp, []bodySlab{base, torso}, 0, table, over)
	test.That(t, s.ClearanceMm, test.ShouldAlmostEqual, 400)

	// the same point after driving 100 mm: it's in the strip the base front just slid under, so it's real
	s = planApproachStep(cfg, fp, []bodySlab{base, torso}, 100, table, over)
	test.That(t, s.ClearanceMm, test.ShouldAlmostEqual, 150)
	test.That(t, s.LimitedBy, test.ShouldEqual, "torso")
}

func TestSelfSlabs(t *testing.T) {
	box, err := spatialmath.NewBox(spatialmath.NewPoseFromPoint(r3.Vector{X: 400, Y: 0, Z: 700}), r3.Vector{X: 100, Y: 200, Z: 300}, "gripper")
	test.That(t, err, test.ShouldBeNil)
	slabs := selfSlabs([]spatialmath.Geometry{box}, func(p r3.Vector) r3.Vector { return p })
	test.That(t, len(slabs), test.ShouldEqual, 1)
	test.That(t, slabs[0].Name, test.ShouldEqual, "gripper")
	test.That(t, slabs[0].Front, test.ShouldAlmostEqual, 450)
	test.That(t, slabs[0].Back, test.ShouldAlmostEqual, 350)
	test.That(t, slabs[0].Bottom, test.ShouldAlmostEqual, 550)
	test.That(t, slabs[0].Top, test.ShouldAlmostEqual, 850)
}

func TestForwardTransform(t *testing.T) {
	f, err := forwardTransform("")
	test.That(t, err, test.ShouldBeNil)
	// +y forward: a point at +y is ahead, a point at -x is to the left
	test.That(t, f(r3.Vector{X: -1, Y: 2, Z: 3}), test.ShouldResemble, r3.Vector{X: 2, Y: 1, Z: 3})

	f, err = forwardTransform("+x")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, f(r3.Vector{X: 2, Y: 1, Z: 3}), test.ShouldResemble, r3.Vector{X: 2, Y: 1, Z: 3})

	_, err = forwardTransform("z")
	test.That(t, err, test.ShouldNotBeNil)
}

func TestFootprintFromGeometry(t *testing.T) {
	// G2 base box from the fragment
	g, err := spatialmath.NewBox(spatialmath.NewPoseFromPoint(r3.Vector{X: 11, Y: 5, Z: 163}), r3.Vector{X: 627, Y: 646, Z: 326}, "")
	test.That(t, err, test.ShouldBeNil)
	f, _ := forwardTransform("+x")
	fp, err := footprintFromGeometry(g, f)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, fp.Front, test.ShouldAlmostEqual, 11+313.5, 1)
	test.That(t, fp.Back, test.ShouldAlmostEqual, 11-313.5, 1)
	test.That(t, fp.Left, test.ShouldAlmostEqual, 5+323, 1)
	test.That(t, fp.Right, test.ShouldAlmostEqual, 5-323, 1)
	test.That(t, fp.spinRadius(), test.ShouldAlmostEqual, math.Hypot(324.5, 328), 1)
}

func TestBaseApproachValidate(t *testing.T) {
	cfg := &BaseApproachConfig{Base: "base", Camera: "cam", VisionService: "v", Label: "table"}
	_, _, err := cfg.Validate("x")
	test.That(t, err, test.ShouldNotBeNil) // no safety sensors

	cfg.SafetyLidars = []string{"lidar-front"}
	deps, _, err := cfg.Validate("x")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, deps, test.ShouldContain, "lidar-front")
	test.That(t, deps, test.ShouldContain, "base")
}

func TestIsSelfPoint(t *testing.T) {
	g, err := spatialmath.NewBox(spatialmath.NewPoseFromPoint(r3.Vector{X: 400, Z: 700}), r3.Vector{X: 100, Y: 100, Z: 100}, "gripper")
	test.That(t, err, test.ShouldBeNil)
	self := []spatialmath.Geometry{g}
	test.That(t, isSelfPoint(r3.Vector{X: 400, Z: 700}, self, 50), test.ShouldBeTrue)
	test.That(t, isSelfPoint(r3.Vector{X: 490, Z: 700}, self, 50), test.ShouldBeTrue)
	test.That(t, isSelfPoint(r3.Vector{X: 600, Z: 700}, self, 50), test.ShouldBeFalse)
	test.That(t, isSelfPoint(r3.Vector{X: 600, Z: 700}, nil, 50), test.ShouldBeFalse)
}
