package touch

import (
	"context"
	"errors"
	"fmt"
	"math"
	"strings"
	"sync"
	"time"

	"github.com/golang/geo/r3"

	"go.viam.com/rdk/components/base"
	"go.viam.com/rdk/components/camera"
	toggleswitch "go.viam.com/rdk/components/switch"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/pointcloud"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/services/vision"
	"go.viam.com/rdk/spatialmath"

	"github.com/erh/vmodutils"
)

// BaseApproachModel drives a base toward a detected object (e.g. a table) until it is as close as it can
// safely get, using a list of lidars and cameras to watch for obstacles.
var BaseApproachModel = vmodutils.NamespaceFamily.WithModel("base-approach")

func init() {
	resource.RegisterComponent(
		toggleswitch.API,
		BaseApproachModel,
		resource.Registration[toggleswitch.Switch, *BaseApproachConfig]{
			Constructor: newBaseApproach,
		})
}

// Footprint is the base's outline in its own frame, as distances in mm from the base origin.
// Front and Left are positive, Back and Right are negative.
type Footprint struct {
	Front float64 `json:"front"`
	Back  float64 `json:"back"`
	Left  float64 `json:"left"`
	Right float64 `json:"right"`
	// Top is the base's height in mm. It only matters with body_profile; 0 means unknown, and the base
	// is then treated as reaching all the way up.
	Top float64 `json:"top,omitempty"`
}

func (f Footprint) contains(p r3.Vector) bool {
	return p.X >= f.Back && p.X <= f.Front && p.Y >= f.Right && p.Y <= f.Left
}

// spinRadius is how far the footprint reaches from the origin, i.e. what it sweeps when spinning in place.
func (f Footprint) spinRadius() float64 {
	r := 0.0
	for _, x := range []float64{f.Front, f.Back} {
		for _, y := range []float64{f.Left, f.Right} {
			r = math.Max(r, math.Hypot(x, y))
		}
	}
	return r
}

type BaseApproachConfig struct {
	Base          string `json:"base"`
	Camera        string `json:"camera"`
	VisionService string `json:"vision_service"`
	// TargetFrame is the frame the vision service's object point clouds are in. Defaults to the camera's frame.
	TargetFrame string `json:"target_frame,omitempty"`
	// Label of the target. Empty means every object the vision service returns is the target.
	Label string `json:"label,omitempty"`

	SafetyLidars  []string `json:"safety_lidars,omitempty"`
	SafetyCameras []string `json:"safety_cameras,omitempty"`

	// ForwardAxis is the axis of the base frame that points forward: +y (Viam default), +x, -x or -y.
	ForwardAxis string `json:"forward_axis,omitempty"`
	// Footprint overrides the footprint read from the base's frame geometry.
	Footprint *Footprint `json:"footprint,omitempty"`

	// SelfMarginMm: safety-sensor points within this distance of the robot's own geometries (from the
	// frame system, e.g. arms and grippers) are ignored. Negative disables the self filter.
	SelfMarginMm        float64 `json:"self_margin_mm,omitempty"`
	StopDistanceMm      float64 `json:"stop_distance_mm,omitempty"`
	SideMarginMm        float64 `json:"side_margin_mm,omitempty"`
	MinObstacleHeightMm float64 `json:"min_obstacle_height_mm,omitempty"`
	MaxObstacleHeightMm float64 `json:"max_obstacle_height_mm,omitempty"`
	// TargetMaxHeightMm drops target points higher than this (e.g. a table top is below ~900mm, while the
	// robot's own arms can show up inside the detection box). Defaults to max_obstacle_height_mm.
	TargetMaxHeightMm float64 `json:"target_max_height_mm,omitempty"`
	MaxStepMm         float64 `json:"max_step_mm,omitempty"`
	MinStepMm         float64 `json:"min_step_mm,omitempty"`
	SpeedMmPerSec     float64 `json:"speed_mm_per_sec,omitempty"`
	SpinDegsPerSec    float64 `json:"spin_degs_per_sec,omitempty"`
	AlignToleranceDeg float64 `json:"align_tolerance_deg,omitempty"`
	MaxUnalignedDeg   float64 `json:"max_unaligned_deg,omitempty"`
	MinTargetPoints   int     `json:"min_target_points,omitempty"`
	MaxIterations     int     `json:"max_iterations,omitempty"`

	// BodyProfile checks each obstacle only against the parts of the robot at its height: the base up to
	// its top, plus every other geometry in the frame system (arms, grippers, head...) where it currently
	// is. This lets the base slide under a table top while the arms still keep their distance from it.
	// Off by default: then the base footprint is treated as a column reaching all the way up, which is
	// the safe choice when the robot's upper body has no geometries.
	BodyProfile    bool    `json:"body_profile,omitempty"`
	HeightMarginMm float64 `json:"height_margin_mm,omitempty"`
}

func defaultF(v, d float64) float64 {
	if v == 0 {
		return d
	}
	return v
}

func (c *BaseApproachConfig) stopDistance() float64 { return defaultF(c.StopDistanceMm, 150) }
func (c *BaseApproachConfig) selfMargin() float64   { return defaultF(c.SelfMarginMm, 50) }
func (c *BaseApproachConfig) sideMargin() float64   { return defaultF(c.SideMarginMm, 75) }
func (c *BaseApproachConfig) minHeight() float64    { return defaultF(c.MinObstacleHeightMm, 50) }
func (c *BaseApproachConfig) maxHeight() float64    { return defaultF(c.MaxObstacleHeightMm, 2000) }
func (c *BaseApproachConfig) targetMaxHeight() float64 {
	return defaultF(c.TargetMaxHeightMm, c.maxHeight())
}
func (c *BaseApproachConfig) heightMargin() float64 { return defaultF(c.HeightMarginMm, 50) }
func (c *BaseApproachConfig) maxStep() float64      { return defaultF(c.MaxStepMm, 300) }
func (c *BaseApproachConfig) minStep() float64      { return defaultF(c.MinStepMm, 20) }
func (c *BaseApproachConfig) speed() float64        { return defaultF(c.SpeedMmPerSec, 100) }
func (c *BaseApproachConfig) spinSpeed() float64    { return defaultF(c.SpinDegsPerSec, 20) }
func (c *BaseApproachConfig) alignTol() float64     { return defaultF(c.AlignToleranceDeg, 3) }
func (c *BaseApproachConfig) maxUnaligned() float64 { return defaultF(c.MaxUnalignedDeg, 10) }

func (c *BaseApproachConfig) minTargetPoints() int {
	if c.MinTargetPoints <= 0 {
		return 20
	}
	return c.MinTargetPoints
}

func (c *BaseApproachConfig) maxIterations() int {
	if c.MaxIterations <= 0 {
		return 40
	}
	return c.MaxIterations
}

func (c *BaseApproachConfig) Validate(path string) ([]string, []string, error) {
	if c.Base == "" {
		return nil, nil, fmt.Errorf("%s: need a base", path)
	}
	if c.Camera == "" {
		return nil, nil, fmt.Errorf("%s: need a camera", path)
	}
	if c.VisionService == "" {
		return nil, nil, fmt.Errorf("%s: need a vision_service", path)
	}
	if len(c.SafetyLidars)+len(c.SafetyCameras) == 0 {
		return nil, nil, fmt.Errorf("%s: need at least one of safety_lidars or safety_cameras", path)
	}
	if _, err := forwardTransform(c.ForwardAxis); err != nil {
		return nil, nil, fmt.Errorf("%s: %w", path, err)
	}
	if f := c.Footprint; f != nil && (f.Front <= f.Back || f.Left <= f.Right) {
		return nil, nil, fmt.Errorf("%s: footprint needs front > back and left > right", path)
	}

	deps := []string{c.Base, c.Camera, c.VisionService, framesystem.PublicServiceName.String()}
	deps = append(deps, c.SafetyLidars...)
	deps = append(deps, c.SafetyCameras...)
	return deps, nil, nil
}

// forwardTransform returns a function mapping a point in the base frame to (forward, left, up).
func forwardTransform(axis string) (func(r3.Vector) r3.Vector, error) {
	switch strings.ToLower(strings.TrimSpace(axis)) {
	case "", "+y", "y":
		return func(p r3.Vector) r3.Vector { return r3.Vector{X: p.Y, Y: -p.X, Z: p.Z} }, nil
	case "+x", "x":
		return func(p r3.Vector) r3.Vector { return r3.Vector{X: p.X, Y: p.Y, Z: p.Z} }, nil
	case "-y":
		return func(p r3.Vector) r3.Vector { return r3.Vector{X: -p.Y, Y: p.X, Z: p.Z} }, nil
	case "-x":
		return func(p r3.Vector) r3.Vector { return r3.Vector{X: -p.X, Y: -p.Y, Z: p.Z} }, nil
	default:
		return nil, fmt.Errorf("forward_axis must be one of +y, +x, -y, -x, got %q", axis)
	}
}

type namedCamera struct {
	name string
	cam  camera.Camera
}

type BaseApproach struct {
	resource.AlwaysRebuild

	name   resource.Name
	cfg    *BaseApproachConfig
	logger logging.Logger

	base    base.Base
	camera  camera.Camera
	vision  vision.Service
	fsSvc   framesystem.Service
	sensors []namedCamera
	toLocal func(r3.Vector) r3.Vector

	mu      sync.Mutex
	running bool
	cancel  context.CancelFunc
	done    chan struct{}
	last    map[string]interface{}
}

func newBaseApproach(ctx context.Context, deps resource.Dependencies, config resource.Config, logger logging.Logger) (toggleswitch.Switch, error) {
	conf, err := resource.NativeConfig[*BaseApproachConfig](config)
	if err != nil {
		return nil, err
	}

	ba := &BaseApproach{
		name:   config.ResourceName(),
		cfg:    conf,
		logger: logger,
		last:   map[string]interface{}{"state": "idle"},
	}

	ba.toLocal, err = forwardTransform(conf.ForwardAxis)
	if err != nil {
		return nil, err
	}

	ba.base, err = base.FromProvider(deps, conf.Base)
	if err != nil {
		return nil, err
	}
	ba.camera, err = camera.FromProvider(deps, conf.Camera)
	if err != nil {
		return nil, err
	}
	ba.vision, err = vision.FromProvider(deps, conf.VisionService)
	if err != nil {
		return nil, err
	}
	ba.fsSvc, err = framesystem.FromDependencies(deps)
	if err != nil {
		return nil, err
	}

	for _, n := range append(append([]string{}, conf.SafetyLidars...), conf.SafetyCameras...) {
		c, err := camera.FromProvider(deps, n)
		if err != nil {
			return nil, err
		}
		ba.sensors = append(ba.sensors, namedCamera{n, c})
	}

	return ba, nil
}

func (ba *BaseApproach) Name() resource.Name {
	return ba.name
}

func (ba *BaseApproach) Status(ctx context.Context) (map[string]interface{}, error) {
	return ba.lastStatus(), nil
}

func (ba *BaseApproach) lastStatus() map[string]interface{} {
	ba.mu.Lock()
	defer ba.mu.Unlock()
	out := map[string]interface{}{}
	for k, v := range ba.last {
		out[k] = v
	}
	out["running"] = ba.running
	return out
}

func (ba *BaseApproach) setStatus(m map[string]interface{}) {
	ba.mu.Lock()
	defer ba.mu.Unlock()
	ba.last = m
}

func (ba *BaseApproach) GetPosition(ctx context.Context, extra map[string]interface{}) (uint32, error) {
	ba.mu.Lock()
	defer ba.mu.Unlock()
	if ba.running {
		return 1, nil
	}
	return 0, nil
}

func (ba *BaseApproach) GetNumberOfPositions(ctx context.Context, extra map[string]interface{}) (uint32, []string, error) {
	return 2, []string{"stop", "approach"}, nil
}

// SetPosition 1 starts an approach in the background, 0 stops it.
func (ba *BaseApproach) SetPosition(ctx context.Context, position uint32, extra map[string]interface{}) error {
	switch position {
	case 0:
		return ba.stop(ctx)
	case 1:
		return ba.start()
	default:
		return fmt.Errorf("bad position: %d", position)
	}
}

func (ba *BaseApproach) start() error {
	ba.mu.Lock()
	defer ba.mu.Unlock()
	if ba.running {
		return errors.New("approach already running")
	}
	runCtx, cancel := context.WithCancel(context.Background())
	ba.running = true
	ba.cancel = cancel
	ba.done = make(chan struct{})
	ba.last = map[string]interface{}{"state": "running"}
	go func() {
		defer close(ba.done)
		res, err := ba.approach(runCtx)
		if err != nil {
			ba.logger.Warnf("approach failed: %v", err)
			res["state"] = "error"
			res["error"] = err.Error()
		}
		ba.mu.Lock()
		ba.running = false
		ba.last = res
		ba.mu.Unlock()
	}()
	return nil
}

func (ba *BaseApproach) stop(ctx context.Context) error {
	ba.mu.Lock()
	cancel, done := ba.cancel, ba.done
	ba.mu.Unlock()
	if cancel != nil {
		cancel()
	}
	err := ba.base.Stop(ctx, nil)
	if done != nil {
		select {
		case <-done:
		case <-ctx.Done():
		}
	}
	return err
}

func (ba *BaseApproach) Close(ctx context.Context) error {
	ba.mu.Lock()
	running := ba.running
	ba.mu.Unlock()
	if running {
		return ba.stop(ctx)
	}
	return nil
}

func (ba *BaseApproach) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	switch {
	case cmd["plan"] == true:
		// look and decide, but don't move
		fp, err := ba.footprint(ctx)
		if err != nil {
			return nil, err
		}
		step, _, err := ba.look(ctx, fp, false, 0)
		if err != nil {
			return nil, err
		}
		return step.toMap(), nil
	case cmd["approach"] == true:
		// run synchronously
		return ba.approach(ctx)
	case cmd["start"] == true:
		return nil, ba.start()
	case cmd["stop"] == true:
		return nil, ba.stop(ctx)
	case cmd["status"] == true:
		return ba.lastStatus(), nil
	}
	return nil, fmt.Errorf("unknown command %v", cmd)
}

// approach loops look -> spin or move until it can't safely get any closer.
func (ba *BaseApproach) approach(ctx context.Context) (map[string]interface{}, error) {
	start := time.Now()
	fp, err := ba.footprint(ctx)
	if err != nil {
		return map[string]interface{}{}, err
	}

	movedMm, spunDeg := 0.0, 0.0
	sweptMm := 0.0 // straight distance driven since the last spin; see planApproachStep
	seenTarget := false
	var step approachStep
	for i := 0; i < ba.cfg.maxIterations(); i++ {
		if err := ctx.Err(); err != nil {
			return map[string]interface{}{"moved_mm": movedMm, "spun_deg": spunDeg}, err
		}

		var seen bool
		step, seen, err = ba.look(ctx, fp, seenTarget, sweptMm)
		if err != nil {
			return map[string]interface{}{"moved_mm": movedMm, "spun_deg": spunDeg}, err
		}
		seenTarget = seenTarget || seen
		ba.logger.Infof("approach step %d: %s", i, step)

		if step.Done {
			break
		}
		if step.SpinDeg != 0 {
			if err := ba.base.Spin(ctx, step.SpinDeg, ba.cfg.spinSpeed(), nil); err != nil {
				return map[string]interface{}{"moved_mm": movedMm, "spun_deg": spunDeg}, err
			}
			spunDeg += step.SpinDeg
			sweptMm = 0
			continue
		}
		if step.MoveMm > 0 {
			speed := ba.cfg.speed()
			if step.SpeedMmPerSec > 0 {
				speed = step.SpeedMmPerSec
			}
			if err := ba.base.MoveStraight(ctx, int(step.MoveMm), speed, nil); err != nil {
				return map[string]interface{}{"moved_mm": movedMm, "spun_deg": spunDeg}, err
			}
			movedMm += step.MoveMm
			sweptMm += step.MoveMm
		}
	}

	res := step.toMap()
	res["state"] = "done"
	res["moved_mm"] = movedMm
	res["spun_deg"] = spunDeg
	res["seconds"] = time.Since(start).Seconds()
	if !step.Done {
		res["state"] = "max_iterations"
	}
	return res, nil
}

// look gathers the target and obstacle points and decides on the next step.
func (ba *BaseApproach) look(ctx context.Context, fp Footprint, seenBefore bool, sweptMm float64) (approachStep, bool, error) {
	self, err := ba.selfGeometries(ctx)
	if err != nil {
		ba.logger.Warnf("not filtering robot self points: %v", err)
	}

	target, targetDebug, err := ba.targetPoints(ctx, self)
	if err != nil {
		return approachStep{}, false, err
	}
	target = filterMaxHeight(target, ba.cfg.targetMaxHeight())

	body := ba.bodyProfile(fp, self)

	obstacles := append([]r3.Vector{}, target...)
	perSource := map[string]interface{}{"target": sourceSummary(ba.cfg, body, target)}
	for _, s := range ba.sensors {
		pts, err := ba.cameraPointsInBase(ctx, s.name, s.cam, self)
		if err != nil {
			return approachStep{}, false, fmt.Errorf("safety sensor %s: %w", s.name, err)
		}
		perSource[s.name] = sourceSummary(ba.cfg, body, pts)
		obstacles = append(obstacles, pts...)
	}

	seen := len(target) >= ba.cfg.minTargetPoints()
	if !seen {
		target = nil
		if !seenBefore {
			return approachStep{}, false, fmt.Errorf("cannot see a %q from %s", ba.cfg.Label, ba.cfg.Camera)
		}
	}

	step := planApproachStep(ba.cfg, fp, body, sweptMm, target, obstacles)
	step.ClearanceBySource = perSource
	step.Footprint = fp
	step.Body = body
	step.SelfGeometries = len(self)
	step.TargetObjects = targetDebug
	return step, seen, nil
}

// targetPoints returns the points of objects labeled cfg.Label, in (forward, left, up) base coordinates,
// height filtered.
func (ba *BaseApproach) targetPoints(ctx context.Context, self []spatialmath.Geometry) ([]r3.Vector, []map[string]interface{}, error) {
	debug := []map[string]interface{}{}
	frame := ba.frameFor(ctx, ba.cfg.Camera, ba.camera)
	objFrame := frame
	if ba.cfg.TargetFrame != "" {
		objFrame = ba.cfg.TargetFrame
	}

	objs, err := ba.vision.GetObjectPointClouds(ctx, ba.cfg.Camera, nil)
	if err == nil {
		out := []r3.Vector{}
		for _, o := range objs {
			if o == nil || o.PointCloud == nil || (o.Geometry != nil && !ba.labelMatches(o.Geometry.Label())) || (o.Geometry == nil && ba.cfg.Label != "") {
				continue
			}
			pts, err := ba.toBaseFiltered(ctx, o.PointCloud, objFrame, self)
			if err != nil {
				return nil, nil, err
			}
			if len(debug) < 8 {
				label := ""
				if o.Geometry != nil {
					label = o.Geometry.Label()
				}
				d := pcStats(o.PointCloud)
				d["label"] = label
				d["frame"] = objFrame
				d["kept_points_in_base"] = len(pts)
				debug = append(debug, d)
			}
			out = append(out, pts...)
		}
		if len(out) > 0 {
			return out, debug, nil
		}
	} else {
		ba.logger.Debugf("GetObjectPointClouds failed (%v), falling back to 2d detections", err)
	}

	// fall back to 2d detections + the camera's point cloud
	props, err := ba.camera.Properties(ctx)
	if err != nil {
		return nil, nil, err
	}
	if props.IntrinsicParams == nil {
		return []r3.Vector{}, debug, nil
	}
	dets, err := ba.vision.DetectionsFromCamera(ctx, ba.cfg.Camera, nil)
	if err != nil {
		return nil, nil, err
	}
	matching := dets[:0]
	for _, d := range dets {
		if ba.labelMatches(d.Label()) {
			matching = append(matching, d)
		}
	}
	if len(matching) == 0 {
		return []r3.Vector{}, debug, nil
	}
	pc, err := ba.camera.NextPointCloud(ctx, nil)
	if err != nil {
		return nil, nil, err
	}
	cropped, err := PCDetectCrop(pc, matching, props)
	if err != nil {
		return nil, nil, err
	}
	pts, err := ba.toBaseFiltered(ctx, cropped, frame, self)
	return pts, debug, err
}

// pcStats summarizes a point cloud in its own frame, for debugging frames.
func pcStats(pc pointcloud.PointCloud) map[string]interface{} {
	n := 0
	var sum r3.Vector
	mn := r3.Vector{X: math.Inf(1), Y: math.Inf(1), Z: math.Inf(1)}
	mx := r3.Vector{X: math.Inf(-1), Y: math.Inf(-1), Z: math.Inf(-1)}
	pc.Iterate(0, 0, func(p r3.Vector, _ pointcloud.Data) bool {
		n++
		sum = sum.Add(p)
		mn = r3.Vector{X: math.Min(mn.X, p.X), Y: math.Min(mn.Y, p.Y), Z: math.Min(mn.Z, p.Z)}
		mx = r3.Vector{X: math.Max(mx.X, p.X), Y: math.Max(mx.Y, p.Y), Z: math.Max(mx.Z, p.Z)}
		return true
	})
	out := map[string]interface{}{"points": n}
	if n > 0 {
		c := sum.Mul(1 / float64(n))
		out["raw_centroid"] = []float64{c.X, c.Y, c.Z}
		out["raw_min"] = []float64{mn.X, mn.Y, mn.Z}
		out["raw_max"] = []float64{mx.X, mx.Y, mx.Z}
	}
	return out
}

func (ba *BaseApproach) labelMatches(l string) bool {
	return ba.cfg.Label == "" || strings.EqualFold(l, ba.cfg.Label)
}

func (ba *BaseApproach) frameFor(ctx context.Context, name string, c camera.Camera) string {
	props, err := c.Properties(ctx)
	if err == nil && props.DefaultReferenceFrame != "" {
		return props.DefaultReferenceFrame
	}
	return name
}

func (ba *BaseApproach) cameraPointsInBase(ctx context.Context, name string, c camera.Camera, self []spatialmath.Geometry) ([]r3.Vector, error) {
	pc, err := c.NextPointCloud(ctx, nil)
	if err != nil {
		return nil, err
	}
	return ba.toBaseFiltered(ctx, pc, ba.frameFor(ctx, name, c), self)
}

// selfGeometries returns the robot's own geometries (everything in the frame system except the base,
// which the footprint covers) in the base frame.
func (ba *BaseApproach) selfGeometries(ctx context.Context) ([]spatialmath.Geometry, error) {
	if ba.cfg.selfMargin() < 0 {
		return nil, nil
	}
	fs, err := framesystem.NewFromService(ctx, ba.fsSvc, nil)
	if err != nil {
		return nil, err
	}
	inputs, err := ba.fsSvc.CurrentInputs(ctx)
	if err != nil {
		return nil, err
	}
	li := inputs.ToLinearInputs()
	gifs, err := referenceframe.FrameSystemGeometriesLinearInputs(fs, li)
	if err != nil {
		return nil, err
	}
	out := []spatialmath.Geometry{}
	for name, gif := range gifs {
		if name == ba.cfg.Base || gif == nil || len(gif.Geometries()) == 0 {
			continue
		}
		tf, err := fs.Transform(li, gif, ba.cfg.Base)
		if err != nil {
			return nil, err
		}
		inBase, ok := tf.(*referenceframe.GeometriesInFrame)
		if !ok {
			return nil, fmt.Errorf("unexpected transform result %T", tf)
		}
		out = append(out, inBase.Geometries()...)
	}
	return out, nil
}

// toBase transforms pc from frame into the base frame and returns height-filtered (forward, left, up) points.
func (ba *BaseApproach) toBase(ctx context.Context, pc pointcloud.PointCloud, frame string) ([]r3.Vector, error) {
	return ba.toBaseFiltered(ctx, pc, frame, nil)
}

// toBaseFiltered is toBase, also dropping points within self_margin_mm of any of the self geometries.
func (ba *BaseApproach) toBaseFiltered(ctx context.Context, pc pointcloud.PointCloud, frame string, self []spatialmath.Geometry) ([]r3.Vector, error) {
	if pc == nil || pc.Size() == 0 {
		return []r3.Vector{}, nil
	}
	inBase, err := ba.fsSvc.TransformPointCloud(ctx, pc, frame, ba.cfg.Base)
	if err != nil {
		return nil, err
	}
	out := make([]r3.Vector, 0, inBase.Size())
	minH, maxH := ba.cfg.minHeight(), ba.cfg.maxHeight()
	inBase.Iterate(0, 0, func(p r3.Vector, _ pointcloud.Data) bool {
		l := ba.toLocal(p)
		if l.Z < minH || l.Z > maxH {
			return true
		}
		if isSelfPoint(p, self, ba.cfg.selfMargin()) {
			return true
		}
		out = append(out, l)
		return true
	})
	return out, nil
}

func filterMaxHeight(pts []r3.Vector, max float64) []r3.Vector {
	out := pts[:0]
	for _, p := range pts {
		if p.Z <= max {
			out = append(out, p)
		}
	}
	return out
}

func isSelfPoint(p r3.Vector, self []spatialmath.Geometry, margin float64) bool {
	if len(self) == 0 {
		return false
	}
	pt := spatialmath.NewPoint(p, "")
	for _, g := range self {
		if hit, _, err := g.CollidesWith(pt, margin); err == nil && hit {
			return true
		}
	}
	return false
}

// footprint returns the configured footprint, or one computed from the base's frame geometry.
func (ba *BaseApproach) footprint(ctx context.Context) (Footprint, error) {
	if ba.cfg.Footprint != nil {
		return *ba.cfg.Footprint, nil
	}
	fsc, err := ba.fsSvc.FrameSystemConfig(ctx)
	if err != nil {
		return Footprint{}, err
	}
	part := FindPart(fsc, ba.cfg.Base)
	if part == nil || part.FrameConfig == nil || part.FrameConfig.Geometry() == nil {
		return Footprint{}, fmt.Errorf("base %s has no frame geometry; set footprint in the config", ba.cfg.Base)
	}
	return footprintFromGeometry(part.FrameConfig.Geometry(), ba.toLocal)
}

func footprintFromGeometry(g spatialmath.Geometry, toLocal func(r3.Vector) r3.Vector) (Footprint, error) {
	pts := g.ToPoints(10)
	if len(pts) == 0 {
		return Footprint{}, errors.New("base geometry has no points")
	}
	fp := Footprint{Front: math.Inf(-1), Back: math.Inf(1), Left: math.Inf(-1), Right: math.Inf(1)}
	for _, p := range pts {
		l := toLocal(p)
		fp.Top = math.Max(fp.Top, l.Z)
		fp.Front = math.Max(fp.Front, l.X)
		fp.Back = math.Min(fp.Back, l.X)
		fp.Left = math.Max(fp.Left, l.Y)
		fp.Right = math.Min(fp.Right, l.Y)
	}
	return fp, nil
}

type approachStep struct {
	Done   bool
	Reason string

	SpinDeg       float64
	MoveMm        float64
	SpeedMmPerSec float64 // 0 means the configured speed

	TargetSeen       bool
	TargetBearingDeg float64
	TargetDistMm     float64 // closest target point ahead of the footprint front
	ClearanceMm      float64 // free distance ahead of the footprint front, in the swept corridor
	SpinSafe         bool

	TargetCentroid    r3.Vector // (forward, left, up) in the base frame
	NearestObstacle   r3.Vector // the corridor point that set ClearanceMm
	ClearanceBySource map[string]interface{}
	Footprint         Footprint
	Body              []bodySlab
	LimitedBy         string // the body part that set ClearanceMm
	SelfGeometries    int
	TargetObjects     []map[string]interface{}
}

// bodySlab is a box-shaped part of the robot, in (forward, left, up) base coordinates, that has to stay
// clear of obstacles as the base drives forward.
type bodySlab struct {
	Name                     string
	Front, Back, Left, Right float64
	Bottom, Top              float64
}

func bodyMaps(body []bodySlab) []interface{} {
	out := make([]interface{}, 0, len(body))
	for _, b := range body {
		out = append(out, b.toMap())
	}
	return out
}

// toMap reports a slab for status, with the infinities of a full-height column as nil.
func (b bodySlab) toMap() map[string]interface{} {
	return map[string]interface{}{
		"name": b.Name, "front": b.Front, "back": b.Back, "left": b.Left, "right": b.Right,
		"bottom": finiteOrNil(b.Bottom), "top": finiteOrNil(b.Top),
	}
}

// atHeight reports whether an obstacle at height z can hit this slab.
func (b bodySlab) atHeight(z, margin float64) bool {
	return z >= b.Bottom-margin && z <= b.Top+margin
}

// clearance is how far the slab can move forward before it reaches p, or +Inf if p is not in its way.
func (b bodySlab) clearance(p r3.Vector, sideMargin, heightMargin float64) float64 {
	if !b.atHeight(p.Z, heightMargin) || p.X <= b.Front || p.Y < b.Right-sideMargin || p.Y > b.Left+sideMargin {
		return math.Inf(1)
	}
	return p.X - b.Front
}

// spinRadius is how far the slab reaches from the base origin, i.e. what it sweeps when spinning in place.
func (b bodySlab) spinRadius() float64 {
	r := 0.0
	for _, x := range []float64{b.Front, b.Back} {
		for _, y := range []float64{b.Left, b.Right} {
			r = math.Max(r, math.Hypot(x, y))
		}
	}
	return r
}

// columnSlab is the footprint as a column reaching all the way up: the behavior without body_profile.
func columnSlab(fp Footprint) bodySlab {
	return bodySlab{Name: "base", Front: fp.Front, Back: fp.Back, Left: fp.Left, Right: fp.Right,
		Bottom: math.Inf(-1), Top: math.Inf(1)}
}

// bodyProfile returns the slabs to check obstacles against. Without body_profile (or without a known
// base height) that is just the footprint as a full-height column.
func (ba *BaseApproach) bodyProfile(fp Footprint, self []spatialmath.Geometry) []bodySlab {
	if !ba.cfg.BodyProfile || fp.Top <= 0 {
		return []bodySlab{columnSlab(fp)}
	}
	base := columnSlab(fp)
	base.Top = fp.Top
	return append([]bodySlab{base}, selfSlabs(self, ba.toLocal)...)
}

// selfSlabs turns the robot's own geometries (in the base frame) into slabs.
func selfSlabs(self []spatialmath.Geometry, toLocal func(r3.Vector) r3.Vector) []bodySlab {
	out := []bodySlab{}
	for _, g := range self {
		pts := g.ToPoints(10)
		if len(pts) == 0 {
			continue
		}
		s := bodySlab{Name: g.Label(), Front: math.Inf(-1), Back: math.Inf(1), Left: math.Inf(-1), Right: math.Inf(1),
			Bottom: math.Inf(1), Top: math.Inf(-1)}
		for _, p := range pts {
			l := toLocal(p)
			s.Front, s.Back = math.Max(s.Front, l.X), math.Min(s.Back, l.X)
			s.Left, s.Right = math.Max(s.Left, l.Y), math.Min(s.Right, l.Y)
			s.Top, s.Bottom = math.Max(s.Top, l.Z), math.Min(s.Bottom, l.Z)
		}
		out = append(out, s)
	}
	return out
}

// bodyClearance is the free distance ahead of the body for one point, and the slab that sets it.
func bodyClearance(cfg *BaseApproachConfig, body []bodySlab, p r3.Vector) (float64, string) {
	c, name := math.Inf(1), ""
	for _, b := range body {
		if d := b.clearance(p, cfg.sideMargin(), cfg.heightMargin()); d < c {
			c, name = d, b.Name
		}
	}
	return c, name
}

// sourceSummary reports one source's corridor clearance and the point that sets it.
func sourceSummary(cfg *BaseApproachConfig, body []bodySlab, pts []r3.Vector) map[string]interface{} {
	c := math.Inf(1)
	var nearest r3.Vector
	var by string
	for _, p := range pts {
		if d, name := bodyClearance(cfg, body, p); d < c {
			c, nearest, by = d, p, name
		}
	}
	out := map[string]interface{}{"points": len(pts), "clearance_mm": finiteOrNil(c)}
	if !math.IsInf(c, 1) {
		out["nearest"] = []float64{nearest.X, nearest.Y, nearest.Z}
		out["limited_by"] = by
	}
	return out
}

func (s approachStep) String() string {
	return fmt.Sprintf("done=%v reason=%q spin=%.1f move=%.0f target_seen=%v bearing=%.1f target_dist=%.0f clearance=%.0f spin_safe=%v",
		s.Done, s.Reason, s.SpinDeg, s.MoveMm, s.TargetSeen, s.TargetBearingDeg, s.TargetDistMm, s.ClearanceMm, s.SpinSafe)
}

func finiteOrNil(v float64) interface{} {
	if math.IsInf(v, 0) || math.IsNaN(v) {
		return nil
	}
	return v
}

func (s approachStep) toMap() map[string]interface{} {
	return map[string]interface{}{
		"done":                s.Done,
		"reason":              s.Reason,
		"spin_deg":            s.SpinDeg,
		"move_mm":             s.MoveMm,
		"target_seen":         s.TargetSeen,
		"target_bearing_deg":  s.TargetBearingDeg,
		"target_dist_mm":      finiteOrNil(s.TargetDistMm),
		"clearance_mm":        finiteOrNil(s.ClearanceMm),
		"spin_safe":           s.SpinSafe,
		"target_centroid":     map[string]float64{"forward": s.TargetCentroid.X, "left": s.TargetCentroid.Y, "up": s.TargetCentroid.Z},
		"nearest_obstacle":    map[string]float64{"forward": s.NearestObstacle.X, "left": s.NearestObstacle.Y, "up": s.NearestObstacle.Z},
		"clearance_by_source": s.ClearanceBySource,
		"self_geometries":     s.SelfGeometries,
		"limited_by":          s.LimitedBy,
		"body":                bodyMaps(s.Body),
		"target_objects":      s.TargetObjects,
		"footprint":           map[string]float64{"front": s.Footprint.Front, "back": s.Footprint.Back, "left": s.Footprint.Left, "right": s.Footprint.Right, "top": s.Footprint.Top},
	}
}

// planApproachStep decides what to do next. All points are (forward, left, up) in the base frame, already
// height filtered. target may be empty if the target isn't currently visible; obstacles should include it.
// planApproachStep decides the next step from the target and obstacle points (forward, left, up in the base
// frame). sweptMm is how far the base has driven straight ahead since the approach started or last spun.
//
// Points inside the footprint's outline are the robot seeing itself, with one exception under body_profile:
// above the base, a point in the strip the base front has just driven into (the last sweptMm of the
// footprint) can be something real the base slid under, such as a table top, and still counts against
// the parts of the robot above the base. Farther back over the base it can only be the robot, including
// parts that have no frame geometry.
func planApproachStep(cfg *BaseApproachConfig, fp Footprint, body []bodySlab, sweptMm float64, target, obstacles []r3.Vector) approachStep {
	if len(body) == 0 {
		body = []bodySlab{columnSlab(fp)}
	}
	step := approachStep{TargetDistMm: math.Inf(1), ClearanceMm: math.Inf(1), SpinSafe: true}
	margin := cfg.sideMargin()
	hMargin := cfg.heightMargin()

	for _, p := range obstacles {
		if fp.contains(p) && (body[0].atHeight(p.Z, hMargin) || p.X <= fp.Front-sweptMm) {
			continue // the robot seeing itself
		}
		for _, b := range body {
			if b.atHeight(p.Z, hMargin) && math.Hypot(p.X, p.Y) < b.spinRadius()+margin {
				step.SpinSafe = false
			}
		}
		if d, name := bodyClearance(cfg, body, p); d < step.ClearanceMm {
			step.ClearanceMm = d
			step.NearestObstacle = p
			step.LimitedBy = name
		}
	}

	if len(target) > 0 {
		step.TargetSeen = true
		var c r3.Vector
		for _, p := range target {
			c = c.Add(p)
			if p.X > fp.Front {
				step.TargetDistMm = math.Min(step.TargetDistMm, p.X-fp.Front)
			}
		}
		c = c.Mul(1 / float64(len(target)))
		step.TargetCentroid = c
		step.TargetBearingDeg = math.Atan2(c.Y, c.X) * 180 / math.Pi

		if math.Abs(step.TargetBearingDeg) > cfg.alignTol() {
			if step.SpinSafe {
				step.SpinDeg = step.TargetBearingDeg
				step.Reason = "turning to face target"
				return step
			}
			if math.Abs(step.TargetBearingDeg) > cfg.maxUnaligned() {
				step.Done = true
				step.Reason = fmt.Sprintf("target is %.1f deg off but too close to obstacles to spin", step.TargetBearingDeg)
				return step
			}
		}
	} else if math.IsInf(step.ClearanceMm, 1) || step.ClearanceMm > 2*cfg.maxStep() {
		step.Done = true
		step.Reason = "lost sight of target and nothing close ahead"
		return step
	}

	allowed := step.ClearanceMm - cfg.stopDistance()
	if allowed < cfg.minStep() {
		step.Done = true
		step.Reason = "as close as safely possible"
		return step
	}
	step.MoveMm = math.Floor(math.Min(allowed, cfg.maxStep()))
	step.Reason = "moving toward target"
	if allowed <= finalApproachMm {
		// A base keeps rolling for a bit after it is told to stop, so near the stop point take short,
		// slow steps and look again after each one.
		step.MoveMm = math.Floor(math.Min(allowed, finalStepMm))
		step.SpeedMmPerSec = math.Min(cfg.speed(), finalSpeedMmPerSec)
		step.Reason = "creeping toward target"
	}
	return step
}

const (
	// finalApproachMm is how close to the stop point the base starts taking short, slow steps.
	finalApproachMm = 400
	// finalStepMm is the longest forward step within finalApproachMm of the stop point.
	finalStepMm = 80
	// finalSpeedMmPerSec is the fastest forward speed within finalApproachMm of the stop point.
	finalSpeedMmPerSec = 40
)
