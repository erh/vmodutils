package touch

import (
	"math"
	"testing"

	"github.com/golang/geo/r3"
	"go.viam.com/test"

	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/spatialmath"
)

// panTiltFS is world -> pan (about z) -> tilt (about y) -> camera, with the camera's +z (optical axis)
// along world +x at zero.
func panTiltFS(t *testing.T) *referenceframe.FrameSystem {
	fs := referenceframe.NewEmptyFrameSystem("test")
	pan, err := referenceframe.NewRotationalFrame("pan", spatialmath.R4AA{RZ: 1}, referenceframe.Limit{Min: -math.Pi / 2, Max: math.Pi / 2})
	test.That(t, err, test.ShouldBeNil)
	tilt, err := referenceframe.NewRotationalFrame("tilt", spatialmath.R4AA{RY: 1}, referenceframe.Limit{Min: -0.2, Max: 0.6})
	test.That(t, err, test.ShouldBeNil)
	cam, err := referenceframe.NewStaticFrame("cam", spatialmath.NewPose(
		r3.Vector{X: 50},
		&spatialmath.OrientationVectorDegrees{OX: 1, Theta: -90},
	))
	test.That(t, err, test.ShouldBeNil)
	test.That(t, fs.AddFrame(pan, fs.World()), test.ShouldBeNil)
	test.That(t, fs.AddFrame(tilt, pan), test.ShouldBeNil)
	test.That(t, fs.AddFrame(cam, tilt), test.ShouldBeNil)
	return fs
}

func panTiltProblem(t *testing.T, target r3.Vector, arms []CameraAimArm) *aimProblem {
	fs := panTiltFS(t)
	li := referenceframe.NewLinearInputs()
	li.Put("pan", []referenceframe.Input{0})
	li.Put("tilt", []referenceframe.Input{0})
	vars, err := aimVars(fs, li, arms, 0)
	test.That(t, err, test.ShouldBeNil)
	return &aimProblem{fs: fs, li: li, cameraFrame: "cam", target: target, ray: r3.Vector{Z: 1}, distanceWeight: 1, vars: vars}
}

func TestCameraAimSolvesPanTilt(t *testing.T) {
	// +y left, -z down: pan left and tilt down (positive y rotation points +x toward -z)
	p := panTiltProblem(t, r3.Vector{X: 1000, Y: 300, Z: -300}, []CameraAimArm{{Name: "pan"}, {Name: "tilt"}})
	plan, err := p.solve()
	test.That(t, err, test.ShouldBeNil)
	test.That(t, plan.CurrentErrDeg, test.ShouldBeGreaterThan, 10)
	test.That(t, plan.PlannedErrDeg, test.ShouldBeLessThan, 1)
	test.That(t, plan.Joints["pan"][0], test.ShouldBeGreaterThan, 0)
	test.That(t, plan.Joints["tilt"][0], test.ShouldBeGreaterThan, 0)
	test.That(t, plan.improves(), test.ShouldBeTrue)
}

func TestCameraAimRespectsLimitsAndJointChoice(t *testing.T) {
	// only pan may move: tilt error stays
	p := panTiltProblem(t, r3.Vector{X: 1000, Y: 300, Z: -300}, []CameraAimArm{{Name: "pan"}, {Name: "tilt", Joints: []int{}}})
	p.vars = p.vars[:1]
	plan, err := p.solve()
	test.That(t, err, test.ShouldBeNil)
	_, ok := plan.Joints["tilt"]
	test.That(t, ok, test.ShouldBeFalse)
	test.That(t, plan.PlannedErrDeg, test.ShouldBeGreaterThan, 10)

	// target far below: tilt stops at its 0.6 rad limit
	p = panTiltProblem(t, r3.Vector{X: 300, Z: -1000}, []CameraAimArm{{Name: "tilt"}})
	plan, err = p.solve()
	test.That(t, err, test.ShouldBeNil)
	test.That(t, plan.Joints["tilt"][0], test.ShouldAlmostEqual, 0.6, 1e-6)
}

func TestCameraAimAlreadyOnTarget(t *testing.T) {
	p := panTiltProblem(t, r3.Vector{X: 1000}, []CameraAimArm{{Name: "pan"}, {Name: "tilt"}})
	plan, err := p.solve()
	test.That(t, err, test.ShouldBeNil)
	test.That(t, plan.CurrentErrDeg, test.ShouldBeLessThan, 0.01)
	test.That(t, plan.improves(), test.ShouldBeFalse)
}

func TestCameraAimValidate(t *testing.T) {
	c := &CameraAimConfig{Camera: "c", VisionService: "v"}
	_, _, err := c.Validate("p")
	test.That(t, err, test.ShouldNotBeNil)
	c.Arms = []CameraAimArm{{Name: "head", Joints: []int{0, 2}}}
	deps, _, err := c.Validate("p")
	test.That(t, err, test.ShouldBeNil)
	test.That(t, deps, test.ShouldContain, "head")
	c.ImagePoint = []float64{0.5, 1.5}
	_, _, err = c.Validate("p")
	test.That(t, err, test.ShouldNotBeNil)
}

func TestCameraAimViewDirection(t *testing.T) {
	// target straight ahead and below; asking to look straight down tilts past the target
	p := panTiltProblem(t, r3.Vector{X: 1000, Z: -300}, []CameraAimArm{{Name: "pan"}, {Name: "tilt"}})
	plan, err := p.solve()
	test.That(t, err, test.ShouldBeNil)
	aimOnly := plan.Joints["tilt"][0]

	p = panTiltProblem(t, r3.Vector{X: 1000, Z: -300}, []CameraAimArm{{Name: "pan"}, {Name: "tilt"}})
	p.viewDir = r3.Vector{Z: -1}
	p.viewWeight = 1
	plan, err = p.solve()
	test.That(t, err, test.ShouldBeNil)
	test.That(t, plan.Joints["tilt"][0], test.ShouldBeGreaterThan, aimOnly)
	test.That(t, plan.PlannedViewDeg, test.ShouldBeLessThan, plan.CurrentViewDeg)
}

func TestCameraAimKeepClear(t *testing.T) {
	target := r3.Vector{X: 1000, Z: -300}
	mk := func() *aimProblem {
		p := panTiltProblem(t, target, []CameraAimArm{{Name: "pan"}, {Name: "tilt"}})
		// a long "hand" sticking forward from the tilt joint: tilting down to see the target dips it
		// into the target's box
		hand, err := referenceframe.NewStaticFrame("hand", spatialmath.NewPoseFromPoint(r3.Vector{X: 900}))
		test.That(t, err, test.ShouldBeNil)
		test.That(t, p.fs.AddFrame(hand, p.fs.Frame("tilt")), test.ShouldBeNil)
		p.box = &aimBox{min: r3.Vector{X: 700, Y: -200, Z: -400}, max: r3.Vector{X: 1200, Y: 200, Z: -280}}
		p.keep = []keepClearFrame{{name: "hand", local: []r3.Vector{{}}}}
		p.clearanceMm = 100
		return p
	}

	box := &aimBox{min: r3.Vector{X: 0, Y: 0, Z: 0}, max: r3.Vector{X: 10, Y: 10, Z: 10}}
	test.That(t, box.clearance(r3.Vector{X: 5, Y: 5, Z: 30}), test.ShouldAlmostEqual, 20)
	test.That(t, box.clearance(r3.Vector{X: 5, Y: 5, Z: 5}), test.ShouldAlmostEqual, -5)
	test.That(t, box.clearance(r3.Vector{X: 25, Y: 5, Z: 0}), test.ShouldAlmostEqual, 15)

	// without the penalty the aim alone would dip the hand: flagged unsafe
	p := mk()
	p.clearanceMm = 0
	plan, err := p.solve()
	test.That(t, err, test.ShouldBeNil)
	plan.NeedClearanceMm = 100
	test.That(t, plan.unsafe(), test.ShouldBeTrue)
	dipped := plan.PlannedClearanceMm

	// with it, the solver gives up some aim to keep the hand up
	plan, err = mk().solve()
	test.That(t, err, test.ShouldBeNil)
	test.That(t, plan.PlannedClearanceMm, test.ShouldBeGreaterThan, dipped)
	test.That(t, plan.PlannedClearanceMm, test.ShouldBeGreaterThan, 90)
}
