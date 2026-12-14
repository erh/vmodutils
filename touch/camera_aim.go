package touch

import (
	"context"
	"errors"
	"fmt"
	"math"
	"sort"
	"strings"
	"time"

	"github.com/golang/geo/r3"

	"go.viam.com/rdk/components/arm"
	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/pointcloud"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/services/task"
	"go.viam.com/rdk/services/vision"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/vision/objectdetection"

	"github.com/erh/vmodutils"
)

// CameraAimModel is a task that moves some joints (e.g. a robot's head and waist) so a detected object lands at a chosen
// spot in a camera's image, optionally at a chosen distance. Joint values are found numerically through the
// frame system, so nothing robot-specific is baked in.
var CameraAimModel = vmodutils.NamespaceFamily.WithModel("camera-aim")

// Outcomes of a camera-aim run, besides the shared task outcomes.
const (
	// OutcomeOutOfReach means the joints can't bring the view any closer to the goal within their limits.
	OutcomeOutOfReach = "out_of_reach"
	// OutcomeUnsafe means the only move that would help puts a keep_clear frame too close to the target,
	// so nothing moved.
	OutcomeUnsafe = "unsafe"
	// OutcomeNoTarget (shared with base-approach) means the target wasn't found, so nothing moved.
	// OutcomeMaxIterations (shared with base-approach) means max_iterations ran out before it was on target.
)

func init() {
	resource.RegisterService(
		task.API,
		CameraAimModel,
		resource.Registration[task.Service, *CameraAimConfig]{
			Constructor: newCameraAim,
		},
	)
}

// CameraAimArm is one arm the aim may move, and which of its joints (indexes, all if empty).
type CameraAimArm struct {
	Name   string `json:"name"`
	Joints []int  `json:"joints,omitempty"`
	// Weight is the cost of moving one of this arm's joints by one degree, in squared degrees of aim
	// error. Higher keeps this arm still unless it is needed. Default 0.001.
	Weight float64 `json:"weight,omitempty"`
}

type CameraAimConfig struct {
	Camera        string `json:"camera"`
	VisionService string `json:"vision_service"`
	// TargetCamera finds the target, if it isn't camera (e.g. the head camera finds the board, a hand
	// camera is aimed at it). Defaults to camera.
	TargetCamera string `json:"target_camera,omitempty"`
	// Label of the detection to aim at. Empty means the highest-scoring detection.
	Label string `json:"label,omitempty"`
	// Arms that may move, in the order they are moved.
	Arms []CameraAimArm `json:"arms"`

	// ImagePoint is where the target's center should land, as fractions of the image width and height.
	// Default [0.5, 0.5] (center).
	ImagePoint []float64 `json:"image_point,omitempty"`
	// DistanceMm, if set, asks for the camera to be this far from the target's center.
	DistanceMm float64 `json:"distance_mm,omitempty"`
	// DistanceWeight is the cost of 10 mm of distance error, in squared degrees. Default 1.
	DistanceWeight float64 `json:"distance_weight,omitempty"`
	// ViewDirection, if set, asks for the camera's optical axis to point this way in the world frame,
	// e.g. [0, 0, -1] to look straight down.
	ViewDirection []float64 `json:"view_direction,omitempty"`
	// ViewWeight is the cost of one degree of view direction error, in squared degrees of aim error. Default 1.
	ViewWeight float64 `json:"view_weight,omitempty"`

	// KeepClear lists frames (e.g. grippers) that must stay at least ClearanceMm above the target's 3D
	// box, and that far outside it sideways. Plans that break this are steered away from, and refused
	// if they still break it.
	KeepClear   []string `json:"keep_clear,omitempty"`
	ClearanceMm float64  `json:"clearance_mm,omitempty"` // default 100

	ToleranceDeg      float64 `json:"tolerance_deg,omitempty"`          // done when within this; default 2
	JointMarginDeg    float64 `json:"joint_limit_margin_deg,omitempty"` // stay this far inside joint limits; default 1
	MaxIterations     int     `json:"max_iterations,omitempty"`         // look/move rounds; default 3
	MinTargetPoints   int     `json:"min_target_points,omitempty"`      // default 20
	MaxTargetDistance float64 `json:"max_target_distance_mm,omitempty"` // ignore points farther than this from the camera; default 3000
}

func (c *CameraAimConfig) imagePoint() (float64, float64) {
	if len(c.ImagePoint) == 2 {
		return c.ImagePoint[0], c.ImagePoint[1]
	}
	return 0.5, 0.5
}
func (c *CameraAimConfig) distanceWeight() float64 { return defaultF(c.DistanceWeight, 1) }
func (c *CameraAimConfig) viewWeight() float64     { return defaultF(c.ViewWeight, 1) }
func (c *CameraAimConfig) clearance() float64      { return defaultF(c.ClearanceMm, 100) }
func (c *CameraAimConfig) targetCamera() string {
	if c.TargetCamera != "" {
		return c.TargetCamera
	}
	return c.Camera
}
func (c *CameraAimConfig) tolerance() float64   { return defaultF(c.ToleranceDeg, 2) }
func (c *CameraAimConfig) jointMargin() float64 { return defaultF(c.JointMarginDeg, 1) }
func (c *CameraAimConfig) maxTargetDistance() float64 {
	return defaultF(c.MaxTargetDistance, 3000)
}
func (c *CameraAimConfig) maxIterations() int {
	if c.MaxIterations > 0 {
		return c.MaxIterations
	}
	return 3
}
func (c *CameraAimConfig) minTargetPoints() int {
	if c.MinTargetPoints > 0 {
		return c.MinTargetPoints
	}
	return 20
}

func (c *CameraAimConfig) Validate(path string) ([]string, []string, error) {
	if c.Camera == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "camera")
	}
	if c.VisionService == "" {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "vision_service")
	}
	if len(c.Arms) == 0 {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "arms")
	}
	if len(c.ImagePoint) != 0 && len(c.ImagePoint) != 2 {
		return nil, nil, fmt.Errorf("%s: image_point must be [x, y]", path)
	}
	for _, v := range c.ImagePoint {
		if v < 0 || v > 1 {
			return nil, nil, fmt.Errorf("%s: image_point values must be between 0 and 1", path)
		}
	}
	if len(c.ViewDirection) != 0 && (len(c.ViewDirection) != 3 || r3.Vector{X: c.ViewDirection[0], Y: c.ViewDirection[1], Z: c.ViewDirection[2]}.Norm() == 0) {
		return nil, nil, fmt.Errorf("%s: view_direction must be a non-zero [x, y, z]", path)
	}
	deps := []string{c.Camera, c.VisionService, framesystem.PublicServiceName.String()}
	if c.TargetCamera != "" {
		deps = append(deps, c.TargetCamera)
	}
	for _, a := range c.Arms {
		if a.Name == "" {
			return nil, nil, fmt.Errorf("%s: every arm needs a name", path)
		}
		deps = append(deps, a.Name)
	}
	return deps, nil, nil
}

// CameraAim is the camera-aim task. Run aims; Stop (or cancelling Run) stops the arms.
type CameraAim struct {
	resource.AlwaysRebuild
	*task.Runner

	name   resource.Name
	cfg    *CameraAimConfig
	logger logging.Logger

	camera       camera.Camera
	targetCamera camera.Camera
	vision       vision.Service
	fsSvc        framesystem.Service
	arms         map[string]arm.Arm
}

func newCameraAim(ctx context.Context, deps resource.Dependencies, config resource.Config, logger logging.Logger) (task.Service, error) {
	conf, err := resource.NativeConfig[*CameraAimConfig](config)
	if err != nil {
		return nil, err
	}
	ca := &CameraAim{
		name:   config.ResourceName(),
		cfg:    conf,
		logger: logger,
		arms:   map[string]arm.Arm{},
	}
	ca.Runner = task.NewRunner(ca.run)
	ca.camera, err = camera.FromProvider(deps, conf.Camera)
	if err != nil {
		return nil, err
	}
	ca.targetCamera, err = camera.FromProvider(deps, conf.targetCamera())
	if err != nil {
		return nil, err
	}
	ca.vision, err = vision.FromProvider(deps, conf.VisionService)
	if err != nil {
		return nil, err
	}
	ca.fsSvc, err = framesystem.FromDependencies(deps)
	if err != nil {
		return nil, err
	}
	for _, a := range conf.Arms {
		ca.arms[a.Name], err = arm.FromProvider(deps, a.Name)
		if err != nil {
			return nil, err
		}
	}
	return ca, nil
}

func (ca *CameraAim) Name() resource.Name { return ca.name }

// Close stops a run in flight, which stops the arms.
func (ca *CameraAim) Close(ctx context.Context) error {
	ca.Cancel()
	return nil
}

// Status reports whether a run is in flight; GetTaskStatus has the details.
func (ca *CameraAim) Status(ctx context.Context) (map[string]interface{}, error) {
	return taskStatusMap(ctx, ca.Runner)
}

func (ca *CameraAim) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	switch {
	case cmd["plan"] == true:
		p, err := ca.plan(ctx)
		if err != nil {
			return nil, err
		}
		return p.toMap(), nil
	}
	return nil, fmt.Errorf("unknown command %v", cmd)
}

// run is the task body: look -> solve -> move until the target is within tolerance, it can't get any
// better, or max_iterations runs out. A cancelled run stops the arms.
func (ca *CameraAim) run(ctx context.Context, input map[string]interface{}, report task.ProgressFunc) (task.Result, error) {
	steps := []map[string]interface{}{}
	result := func(outcome, reason string) task.Result {
		return task.Result{Outcome: outcome, Output: map[string]interface{}{"reason": reason, "steps": steps}}
	}
	for i := 0; i < ca.cfg.maxIterations(); i++ {
		report(task.Progress{
			Message:  fmt.Sprintf("round %d of %d: looking", i+1, ca.cfg.maxIterations()),
			Fraction: task.Fraction(float64(i) / float64(ca.cfg.maxIterations())),
		})
		p, err := ca.plan(ctx)
		if errors.Is(err, errNoTarget) && ctx.Err() == nil {
			return result(OutcomeNoTarget, err.Error()), nil
		}
		if err != nil {
			return ca.endRun(ctx, result(task.OutcomeCancelled, "cancelled"), err)
		}
		steps = append(steps, p.toMap())
		if p.CurrentErrDeg <= ca.cfg.tolerance() && !p.distanceOff(ca.cfg) && p.CurrentViewDeg <= ca.cfg.tolerance() {
			return result(task.OutcomeDone, "on target"), nil
		}
		if p.unsafe() {
			return result(OutcomeUnsafe, fmt.Sprintf("planned pose puts %s %.0f mm from the target (need %.0f)",
				p.ClosestFrame, p.PlannedClearanceMm, ca.cfg.clearance())), nil
		}
		if !p.improves() {
			return result(OutcomeOutOfReach, "can't get closer to the target view within the joint limits"), nil
		}
		report(task.Progress{
			Message:  fmt.Sprintf("round %d of %d: moving, %.1f deg off target", i+1, ca.cfg.maxIterations(), p.CurrentErrDeg),
			Fraction: task.Fraction(float64(i) / float64(ca.cfg.maxIterations())),
		})
		if err := ca.move(ctx, p); err != nil {
			return ca.endRun(ctx, result(task.OutcomeCancelled, "cancelled"), err)
		}
	}
	return result(OutcomeMaxIterations, "max iterations"), nil
}

// endRun handles an error from a run: when the run was cancelled it stops the arms and returns the
// cancelled result, otherwise it passes err on.
func (ca *CameraAim) endRun(ctx context.Context, cancelled task.Result, err error) (task.Result, error) {
	if ctx.Err() == nil {
		return task.Result{}, err
	}
	stopCtx, cancel := context.WithTimeout(context.Background(), 5*time.Second)
	defer cancel()
	for name, a := range ca.arms {
		if stopErr := a.Stop(stopCtx, nil); stopErr != nil {
			ca.logger.Warnf("stopping %s after cancel: %v", name, stopErr)
		}
	}
	return cancelled, nil
}

// move moves each arm that changes, in config order.
func (ca *CameraAim) move(ctx context.Context, p *aimPlan) error {
	for _, a := range ca.cfg.Arms {
		j, ok := p.Joints[a.Name]
		if !ok {
			continue
		}
		if maxJointDeltaDeg(map[string][]float64{a.Name: p.CurrentJoints[a.Name]}, map[string][]float64{a.Name: j}) < 0.1 {
			continue
		}
		if err := ca.arms[a.Name].MoveToJointPositions(ctx, j, nil); err != nil {
			return fmt.Errorf("moving %s: %w", a.Name, err)
		}
	}
	return nil
}

type aimPlan struct {
	TargetWorld    r3.Vector
	TargetPoints   int
	Detection      map[string]interface{}
	CurrentErrDeg  float64
	CurrentDistMm  float64
	CurrentViewDeg float64
	PlannedViewDeg float64
	// clearance of the keep_clear frames from the target box (math.Inf(1) when not checked)
	CurrentClearanceMm float64
	PlannedClearanceMm float64
	ClosestFrame       string
	NeedClearanceMm    float64
	PlannedErrDeg      float64
	PlannedDistMm      float64
	CurrentJoints      map[string][]float64
	Joints             map[string][]float64
	CurrentCostVal     float64
	PlannedCostVal     float64
}

func (p *aimPlan) unsafe() bool {
	return p.PlannedClearanceMm < p.NeedClearanceMm
}

func (p *aimPlan) improves() bool {
	return p.PlannedCostVal < p.CurrentCostVal*0.9 && maxJointDeltaDeg(p.CurrentJoints, p.Joints) > 0.2
}

func (p *aimPlan) distanceOff(c *CameraAimConfig) bool {
	return c.DistanceMm > 0 && math.Abs(p.CurrentDistMm-c.DistanceMm) > 25
}

func maxJointDeltaDeg(a, b map[string][]float64) float64 {
	m := 0.0
	for k, bv := range b {
		av := a[k]
		for i := range bv {
			if i < len(av) {
				m = math.Max(m, math.Abs(bv[i]-av[i])*180/math.Pi)
			}
		}
	}
	return m
}

func degsMap(m map[string][]float64) map[string]interface{} {
	out := map[string]interface{}{}
	for k, v := range m {
		d := make([]float64, len(v))
		for i, x := range v {
			d[i] = math.Round(x*180/math.Pi*100) / 100
		}
		out[k] = d
	}
	return out
}

func (p *aimPlan) toMap() map[string]interface{} {
	return map[string]interface{}{
		"target_world":         []float64{p.TargetWorld.X, p.TargetWorld.Y, p.TargetWorld.Z},
		"target_points":        p.TargetPoints,
		"detection":            p.Detection,
		"current_error_deg":    p.CurrentErrDeg,
		"current_distance_mm":  p.CurrentDistMm,
		"planned_error_deg":    p.PlannedErrDeg,
		"planned_distance_mm":  p.PlannedDistMm,
		"current_joints_deg":   degsMap(p.CurrentJoints),
		"planned_joints_deg":   degsMap(p.Joints),
		"current_view_deg":     p.CurrentViewDeg,
		"current_clearance_mm": finiteOrNil(p.CurrentClearanceMm),
		"planned_clearance_mm": finiteOrNil(p.PlannedClearanceMm),
		"closest_frame":        p.ClosestFrame,
		"safe":                 !p.unsafe(),
		"planned_view_deg":     p.PlannedViewDeg,
	}
}

// plan looks once and solves for joints, without moving anything.
func (ca *CameraAim) plan(ctx context.Context) (*aimPlan, error) {
	props, err := ca.targetCamera.Properties(ctx)
	if err != nil {
		return nil, err
	}
	if props.IntrinsicParams == nil {
		return nil, errors.New("target camera has no intrinsics, so detections can't be turned into 3d points")
	}

	dets, err := ca.vision.DetectionsFromCamera(ctx, ca.cfg.targetCamera(), nil)
	if err != nil {
		return nil, err
	}
	best := bestDetection(dets, ca.cfg.Label)
	if best == nil {
		return nil, fmt.Errorf("%w: no %q detection from %s", errNoTarget, ca.cfg.Label, ca.cfg.VisionService)
	}

	pc, err := ca.targetCamera.NextPointCloud(ctx, nil)
	if err != nil {
		return nil, err
	}
	cropped, err := PCDetectCrop(pc, []objectdetection.Detection{best}, props)
	if err != nil {
		return nil, err
	}
	targetCam, n := robustCenter(cropped, ca.cfg.maxTargetDistance())
	if n < ca.cfg.minTargetPoints() {
		return nil, fmt.Errorf("%w: only %d 3d points in the %q box (need %d)", errNoTarget, n, best.Label(), ca.cfg.minTargetPoints())
	}

	fs, err := framesystem.NewFromService(ctx, ca.fsSvc, nil)
	if err != nil {
		return nil, err
	}
	inputs, err := ca.fsSvc.CurrentInputs(ctx)
	if err != nil {
		return nil, err
	}
	li := inputs.ToLinearInputs()

	pcFrame := ca.cfg.targetCamera()
	if props.DefaultReferenceFrame != "" {
		pcFrame = props.DefaultReferenceFrame
	}
	tw, err := fs.Transform(li, referenceframe.NewPoseInFrame(pcFrame, spatialmath.NewPoseFromPoint(targetCam)), referenceframe.World)
	if err != nil {
		return nil, err
	}
	target := tw.(*referenceframe.PoseInFrame).Pose().Point()

	var box *aimBox
	var keep []keepClearFrame
	if len(ca.cfg.KeepClear) > 0 {
		box, err = targetBox(fs, li, cropped, pcFrame, targetCam, ca.cfg.maxTargetDistance())
		if err != nil {
			return nil, err
		}
		keep, err = keepClearFrames(fs, li, ca.cfg.KeepClear)
		if err != nil {
			return nil, err
		}
	}

	// the ray through image_point of the aimed camera (its optical axis if it has no intrinsics)
	ray := r3.Vector{Z: 1}
	aimProps := props
	if ca.cfg.TargetCamera != "" {
		aimProps, err = ca.camera.Properties(ctx)
		if err != nil {
			return nil, err
		}
	}
	if ip := aimProps.IntrinsicParams; ip != nil {
		u, v := ca.cfg.imagePoint()
		ray = r3.Vector{
			X: (u*float64(ip.Width) - ip.Ppx) / ip.Fx,
			Y: (v*float64(ip.Height) - ip.Ppy) / ip.Fy,
			Z: 1,
		}.Normalize()
	}
	var viewDir r3.Vector
	if len(ca.cfg.ViewDirection) == 3 {
		viewDir = r3.Vector{X: ca.cfg.ViewDirection[0], Y: ca.cfg.ViewDirection[1], Z: ca.cfg.ViewDirection[2]}.Normalize()
	}

	vars, err := aimVars(fs, li, ca.cfg.Arms, ca.cfg.jointMargin())
	if err != nil {
		return nil, err
	}
	prob := &aimProblem{
		fs: fs, li: li, cameraFrame: ca.cfg.Camera, target: target, ray: ray,
		distanceMm: ca.cfg.DistanceMm, distanceWeight: ca.cfg.distanceWeight(), vars: vars,
		viewDir: viewDir, viewWeight: ca.cfg.viewWeight(),
		box: box, keep: keep, clearanceMm: ca.cfg.clearance(),
	}
	sol, err := prob.solve()
	if err != nil {
		return nil, err
	}

	bb := best.BoundingBox()
	sol.TargetPoints = n
	sol.Detection = map[string]interface{}{
		"label": best.Label(), "score": best.Score(),
		"box": []int{bb.Min.X, bb.Min.Y, bb.Max.X, bb.Max.Y},
	}
	return sol, nil
}

func bestDetection(dets []objectdetection.Detection, label string) objectdetection.Detection {
	var best objectdetection.Detection
	for _, d := range dets {
		if label != "" && !strings.EqualFold(d.Label(), label) {
			continue
		}
		if best == nil || d.Score() > best.Score() {
			best = d
		}
	}
	return best
}

// robustCenter is the per-axis median of the points within maxDist of the origin (the camera), which
// ignores the background that leaks into a detection box better than a mean does.
func robustCenter(pc pointcloud.PointCloud, maxDist float64) (r3.Vector, int) {
	xs, ys, zs := []float64{}, []float64{}, []float64{}
	if pc != nil {
		pc.Iterate(0, 0, func(p r3.Vector, _ pointcloud.Data) bool {
			if p.Norm() <= maxDist && p.Norm() > 0 {
				xs, ys, zs = append(xs, p.X), append(ys, p.Y), append(zs, p.Z)
			}
			return true
		})
	}
	if len(xs) == 0 {
		return r3.Vector{}, 0
	}
	return r3.Vector{X: median(xs), Y: median(ys), Z: median(zs)}, len(xs)
}

func median(v []float64) float64 {
	sort.Float64s(v)
	n := len(v)
	if n%2 == 1 {
		return v[n/2]
	}
	return (v[n/2-1] + v[n/2]) / 2
}

// aimVar is one joint the solver may change.
type aimVar struct {
	arm      string
	idx      int
	min, max float64
	weight   float64 // cost per degree² of change
	start    float64
}

func aimVars(fs *referenceframe.FrameSystem, li *referenceframe.LinearInputs, arms []CameraAimArm, marginDeg float64) ([]aimVar, error) {
	margin := marginDeg * math.Pi / 180
	out := []aimVar{}
	for _, a := range arms {
		f := fs.Frame(a.Name)
		if f == nil {
			return nil, fmt.Errorf("%s isn't in the frame system", a.Name)
		}
		limits := f.DoF()
		cur := li.Get(a.Name)
		if len(cur) != len(limits) {
			return nil, fmt.Errorf("%s has %d inputs but %d joints", a.Name, len(cur), len(limits))
		}
		idxs := a.Joints
		if len(idxs) == 0 {
			for i := range limits {
				idxs = append(idxs, i)
			}
		}
		for _, i := range idxs {
			if i < 0 || i >= len(limits) {
				return nil, fmt.Errorf("%s has no joint %d", a.Name, i)
			}
			lo, hi := limits[i].Min+margin, limits[i].Max-margin
			if lo > hi {
				lo, hi = limits[i].Min, limits[i].Max
			}
			out = append(out, aimVar{arm: a.Name, idx: i, min: lo, max: hi, weight: defaultF(a.Weight, 0.001), start: cur[i]})
		}
	}
	return out, nil
}

type aimProblem struct {
	fs             *referenceframe.FrameSystem
	li             *referenceframe.LinearInputs
	cameraFrame    string
	target         r3.Vector // world
	ray            r3.Vector // unit, in the camera frame: where the target should be
	distanceMm     float64
	distanceWeight float64
	viewDir        r3.Vector // world; zero means don't care
	viewWeight     float64
	vars           []aimVar

	box         *aimBox // target box in world; nil means no keep-clear check
	keep        []keepClearFrame
	clearanceMm float64
}

// aimBox is an axis-aligned box in the world frame.
type aimBox struct{ min, max r3.Vector }

// clearance is how far p is outside the box: the distance above its top when p is over it, else the
// horizontal distance to it (so a point beside the box but below its top still counts as clear only
// that far).
func (b *aimBox) clearance(p r3.Vector) float64 {
	dx := math.Max(0, math.Max(b.min.X-p.X, p.X-b.max.X))
	dy := math.Max(0, math.Max(b.min.Y-p.Y, p.Y-b.max.Y))
	side := math.Hypot(dx, dy)
	above := p.Z - b.max.Z
	if side == 0 {
		return above
	}
	if above > 0 {
		return math.Hypot(side, above)
	}
	return side
}

type keepClearFrame struct {
	name  string
	local []r3.Vector // points of its geometry (and its origin) in its own frame
}

// targetBox is the world box of the target points, extended up to cover pieces etc. sitting on it.
func targetBox(fs *referenceframe.FrameSystem, li *referenceframe.LinearInputs, pc pointcloud.PointCloud, frame string, center r3.Vector, maxDist float64) (*aimBox, error) {
	tf, err := fs.Transform(li, referenceframe.NewPoseInFrame(frame, spatialmath.NewZeroPose()), referenceframe.World)
	if err != nil {
		return nil, err
	}
	camPose := tf.(*referenceframe.PoseInFrame).Pose()
	box := &aimBox{
		min: r3.Vector{X: math.Inf(1), Y: math.Inf(1), Z: math.Inf(1)},
		max: r3.Vector{X: math.Inf(-1), Y: math.Inf(-1), Z: math.Inf(-1)},
	}
	n := 0
	pc.Iterate(0, 0, func(p r3.Vector, _ pointcloud.Data) bool {
		// skip background far behind the target's center
		if p.Norm() == 0 || p.Norm() > maxDist || p.Norm() > center.Norm()+500 {
			return true
		}
		w := spatialmath.Compose(camPose, spatialmath.NewPoseFromPoint(p)).Point()
		box.min = r3.Vector{X: math.Min(box.min.X, w.X), Y: math.Min(box.min.Y, w.Y), Z: math.Min(box.min.Z, w.Z)}
		box.max = r3.Vector{X: math.Max(box.max.X, w.X), Y: math.Max(box.max.Y, w.Y), Z: math.Max(box.max.Z, w.Z)}
		n++
		return true
	})
	if n == 0 {
		return nil, errors.New("no target points for the keep-clear box")
	}
	return box, nil
}

func keepClearFrames(fs *referenceframe.FrameSystem, li *referenceframe.LinearInputs, names []string) ([]keepClearFrame, error) {
	gifs, err := referenceframe.FrameSystemGeometriesLinearInputs(fs, li)
	if err != nil {
		return nil, err
	}
	out := []keepClearFrame{}
	for _, name := range names {
		if fs.Frame(name) == nil {
			return nil, fmt.Errorf("keep_clear frame %q isn't in the frame system", name)
		}
		k := keepClearFrame{name: name, local: []r3.Vector{{}}}
		for gname, gif := range gifs {
			if gif == nil || (gname != name && !strings.HasPrefix(gname, name+"_") && !strings.HasPrefix(gname, name+":")) {
				continue
			}
			tf, err := fs.Transform(li, gif, name)
			if err != nil {
				return nil, err
			}
			for _, g := range tf.(*referenceframe.GeometriesInFrame).Geometries() {
				k.local = append(k.local, g.ToPoints(20)...)
			}
		}
		out = append(out, k)
	}
	return out, nil
}

// clearance is the smallest clearance of any keep-clear point from the target box, and whose it is.
func (p *aimProblem) clearance(li *referenceframe.LinearInputs) (float64, string, error) {
	best, who := math.Inf(1), ""
	if p.box == nil {
		return best, who, nil
	}
	for _, k := range p.keep {
		tf, err := p.fs.Transform(li, referenceframe.NewPoseInFrame(k.name, spatialmath.NewZeroPose()), referenceframe.World)
		if err != nil {
			return 0, "", err
		}
		pose := tf.(*referenceframe.PoseInFrame).Pose()
		for _, l := range k.local {
			c := p.box.clearance(spatialmath.Compose(pose, spatialmath.NewPoseFromPoint(l)).Point())
			if c < best {
				best, who = c, k.name
			}
		}
	}
	return best, who, nil
}

func (p *aimProblem) inputsFor(x []float64) *referenceframe.LinearInputs {
	li := p.li.Copy()
	changed := map[string][]referenceframe.Input{}
	for i, v := range p.vars {
		if _, ok := changed[v.arm]; !ok {
			changed[v.arm] = append([]referenceframe.Input{}, li.Get(v.arm)...)
		}
		changed[v.arm][v.idx] = x[i]
	}
	for k, v := range changed {
		li.Put(k, v)
	}
	return li
}

// errors returns the angle (degrees) between the wanted ray and the target, the camera-target distance,
// and the angle (degrees) between the optical axis and viewDir (0 if viewDir is unset).
func (p *aimProblem) errors(x []float64) (float64, float64, float64, error) {
	tf, err := p.fs.Transform(p.inputsFor(x), referenceframe.NewPoseInFrame(p.cameraFrame, spatialmath.NewZeroPose()), referenceframe.World)
	if err != nil {
		return 0, 0, 0, err
	}
	cam := tf.(*referenceframe.PoseInFrame).Pose()
	rayEnd := spatialmath.Compose(cam, spatialmath.NewPoseFromPoint(p.ray.Mul(1000))).Point()
	want := rayEnd.Sub(cam.Point())
	have := p.target.Sub(cam.Point())
	view := 0.0
	if p.viewDir.Norm() > 0 {
		axis := spatialmath.Compose(cam, spatialmath.NewPoseFromPoint(r3.Vector{Z: 1000})).Point().Sub(cam.Point())
		view = axis.Angle(p.viewDir).Degrees()
	}
	return want.Angle(have).Degrees(), have.Norm(), view, nil
}

func (p *aimProblem) cost(x []float64) (float64, error) {
	ang, dist, view, err := p.errors(x)
	if err != nil {
		return 0, err
	}
	c := ang*ang + p.viewWeight*view*view
	if p.box != nil {
		cl, _, err := p.clearance(p.inputsFor(x))
		if err != nil {
			return 0, err
		}
		if short := p.clearanceMm - cl; short > 0 {
			c += 10 * short * short // 10 mm short costs as much as 31.6 degrees of aim error
		}
	}
	if p.distanceMm > 0 {
		d := (dist - p.distanceMm) / 10
		c += p.distanceWeight * d * d
	}
	for i, v := range p.vars {
		d := (x[i] - v.start) * 180 / math.Pi
		c += v.weight * d * d
	}
	return c, nil
}

// solve runs a bounded pattern search from the current joints.
func (p *aimProblem) solve() (*aimPlan, error) {
	x := make([]float64, len(p.vars))
	for i, v := range p.vars {
		x[i] = math.Max(v.min, math.Min(v.max, v.start))
	}
	start := append([]float64{}, x...)
	startNoClamp := make([]float64, len(p.vars))
	for i, v := range p.vars {
		startNoClamp[i] = v.start
	}

	best, err := p.cost(x)
	if err != nil {
		return nil, err
	}
	for step := 10 * math.Pi / 180; step > 0.02*math.Pi/180; step /= 2 {
		for improved := true; improved; {
			improved = false
			for i, v := range p.vars {
				for _, dir := range []float64{1, -1} {
					old := x[i]
					x[i] = math.Max(v.min, math.Min(v.max, old+dir*step))
					if x[i] == old {
						continue
					}
					c, err := p.cost(x)
					if err != nil {
						return nil, err
					}
					if c < best-1e-9 {
						best = c
						improved = true
					} else {
						x[i] = old
					}
				}
			}
		}
	}

	plan := &aimPlan{TargetWorld: p.target, PlannedCostVal: best, NeedClearanceMm: math.Inf(-1)}
	if p.box != nil {
		plan.NeedClearanceMm = p.clearanceMm
	}
	plan.CurrentErrDeg, plan.CurrentDistMm, plan.CurrentViewDeg, err = p.errors(startNoClamp)
	if err != nil {
		return nil, err
	}
	plan.CurrentCostVal, err = p.cost(start)
	if err != nil {
		return nil, err
	}
	plan.PlannedErrDeg, plan.PlannedDistMm, plan.PlannedViewDeg, err = p.errors(x)
	if err != nil {
		return nil, err
	}
	plan.CurrentClearanceMm, _, err = p.clearance(p.inputsFor(startNoClamp))
	if err != nil {
		return nil, err
	}
	plan.PlannedClearanceMm, plan.ClosestFrame, err = p.clearance(p.inputsFor(x))
	if err != nil {
		return nil, err
	}
	plan.CurrentJoints = map[string][]float64{}
	plan.Joints = map[string][]float64{}
	planned := p.inputsFor(x)
	for _, v := range p.vars {
		if _, ok := plan.Joints[v.arm]; ok {
			continue
		}
		plan.CurrentJoints[v.arm] = append([]float64{}, p.li.Get(v.arm)...)
		plan.Joints[v.arm] = append([]float64{}, planned.Get(v.arm)...)
	}
	return plan, nil
}
