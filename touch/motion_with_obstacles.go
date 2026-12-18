package touch

import (
	"context"
	"fmt"
	"math"
	"sort"
	"strings"

	"github.com/golang/geo/r3"

	"go.viam.com/rdk/components/camera"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/pointcloud"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/services/worldstatestore"
	"go.viam.com/rdk/spatialmath"

	"github.com/erh/vmodutils"
)

// MotionWithObstaclesModel is a motion service that forwards everything to another motion service, and on
// each Move adds what its cameras currently see as obstacles. Points on the robot itself, and points in a
// column around where the moving component starts and ends (the thing it is picking up or putting down),
// are left out.
var MotionWithObstaclesModel = vmodutils.NamespaceFamily.WithModel("motion-with-obstacles")

func init() {
	resource.RegisterService(
		motion.API,
		MotionWithObstaclesModel,
		resource.Registration[motion.Service, *MotionWithObstaclesConfig]{
			Constructor: newMotionWithObstacles,
		},
	)
}

// MotionWithObstaclesConfig configures motion-with-obstacles.
type MotionWithObstaclesConfig struct {
	// Motion is the motion service that does the planning; default "builtin".
	Motion string `json:"motion,omitempty"`
	// Cameras whose point clouds become obstacles.
	Cameras []string `json:"cameras"`

	VoxelMm         float64 `json:"voxel_mm,omitempty"`           // obstacle box size, default 40
	MinPoints       int     `json:"min_points,omitempty"`         // points a voxel needs to count, default 5
	MinZMm          float64 `json:"min_z_mm,omitempty"`           // ignore points below this world z (the floor), default 30
	SelfMarginMm    float64 `json:"self_margin_mm,omitempty"`     // drop points this close to the robot's own geometry, default 50
	KeepOutRadiusMm float64 `json:"keep_out_radius_mm,omitempty"` // column radius around start and goal, default 50
	MaxDistanceMm   float64 `json:"max_distance_mm,omitempty"`    // ignore points farther than this from the component, default 1200
	MaxObstacles    int     `json:"max_obstacles,omitempty"`      // keep the fullest voxels, default 400
	// ObstacleShape is "voxels" (default: one box per voxel) or "segments" (the table plane split off, then
	// one box per connected group of voxels: one per object).
	ObstacleShape   string  `json:"obstacle_shape,omitempty"`
	PlaneDistanceMm float64 `json:"plane_distance_mm,omitempty"` // segments: points this close to the table plane are on it, default 10
}

func (c *MotionWithObstaclesConfig) motionName() string {
	if c.Motion == "" {
		return "builtin"
	}
	return c.Motion
}

func (c *MotionWithObstaclesConfig) voxel() float64      { return defaultF(c.VoxelMm, 40) }
func (c *MotionWithObstaclesConfig) minZ() float64       { return defaultF(c.MinZMm, 30) }
func (c *MotionWithObstaclesConfig) selfMargin() float64 { return defaultF(c.SelfMarginMm, 50) }
func (c *MotionWithObstaclesConfig) keepOut() float64    { return defaultF(c.KeepOutRadiusMm, 50) }
func (c *MotionWithObstaclesConfig) maxDist() float64    { return defaultF(c.MaxDistanceMm, 1200) }

func (c *MotionWithObstaclesConfig) segments() bool     { return c.ObstacleShape == obstaclesSegments }
func (c *MotionWithObstaclesConfig) planeDist() float64 { return defaultF(c.PlaneDistanceMm, 10) }

func (c *MotionWithObstaclesConfig) minPoints() int {
	if c.MinPoints <= 0 {
		return 5
	}
	return c.MinPoints
}

func (c *MotionWithObstaclesConfig) maxObstacles() int {
	if c.MaxObstacles <= 0 {
		return 400
	}
	return c.MaxObstacles
}

// Validate checks the config and returns its dependencies.
func (c *MotionWithObstaclesConfig) Validate(path string) ([]string, []string, error) {
	if len(c.Cameras) == 0 {
		return nil, nil, resource.NewConfigValidationFieldRequiredError(path, "cameras")
	}
	if c.VoxelMm < 0 || c.KeepOutRadiusMm < 0 || c.MaxDistanceMm < 0 {
		return nil, nil, fmt.Errorf("%s: voxel_mm, keep_out_radius_mm and max_distance_mm can't be negative", path)
	}
	if c.ObstacleShape != "" && c.ObstacleShape != obstaclesVoxels && c.ObstacleShape != obstaclesSegments {
		return nil, nil, fmt.Errorf("%s: obstacle_shape must be %q or %q, not %q", path, obstaclesVoxels, obstaclesSegments, c.ObstacleShape)
	}
	if c.PlaneDistanceMm < 0 {
		return nil, nil, fmt.Errorf("%s: plane_distance_mm can't be negative", path)
	}
	deps := []string{motion.Named(c.motionName()).String(), framesystem.PublicServiceName.String()}
	deps = append(deps, c.Cameras...)
	return deps, []string{worldstatestore.Named(defaultWorldStateStore).String()}, nil
}

type motionWithObstacles struct {
	motion.Service // the wrapped service; everything but Move, DoCommand, Name, Reconfigure and Close goes straight to it

	name    resource.Name
	cfg     *MotionWithObstaclesConfig
	fsSvc   framesystem.Service
	cameras map[string]camera.Camera
	logger  logging.Logger

	store *obstacleStore // the machine's world state store, if it has one
}

func newMotionWithObstacles(ctx context.Context, deps resource.Dependencies, config resource.Config, logger logging.Logger) (motion.Service, error) {
	cfg, err := resource.NativeConfig[*MotionWithObstaclesConfig](config)
	if err != nil {
		return nil, err
	}
	inner, err := motion.FromDependencies(deps, cfg.motionName())
	if err != nil {
		return nil, err
	}
	m := &motionWithObstacles{
		Service: inner,
		name:    config.ResourceName(),
		cfg:     cfg,
		cameras: map[string]camera.Camera{},
		logger:  logger,
	}
	m.fsSvc, err = framesystem.FromDependencies(deps)
	if err != nil {
		return nil, err
	}
	if store, err := worldstatestore.FromDependencies(deps, defaultWorldStateStore); err == nil {
		m.store = newObstacleStore(store, config.ResourceName().Name, logger)
	}
	for _, n := range cfg.Cameras {
		c, err := camera.FromDependencies(deps, n)
		if err != nil {
			return nil, err
		}
		m.cameras[n] = c
	}
	return m, nil
}

func (m *motionWithObstacles) Name() resource.Name { return m.name }

// Reconfigure always asks for a rebuild; it must not reach the wrapped service.
func (m *motionWithObstacles) Reconfigure(ctx context.Context, deps resource.Dependencies, conf resource.Config) error {
	return resource.NewMustRebuildError(m.name)
}

// Close doesn't close the wrapped service; the robot owns it.
func (m *motionWithObstacles) Close(ctx context.Context) error {
	if m.store != nil {
		m.store.close()
	}
	return nil
}

// Move adds the camera obstacles to the request's world state, plans it with the wrapped service, and
// runs the plan with all moving components in lockstep (see planAndExecute). Pass extra
// {"camera_obstacles": false} to skip the obstacles for one move.
func (m *motionWithObstacles) Move(ctx context.Context, req motion.MoveReq) (bool, error) {
	if skip, ok := req.Extra["camera_obstacles"].(bool); ok && !skip {
		return m.planAndExecute(ctx, req)
	}
	var goal *r3.Vector
	if req.Destination != nil {
		g, err := m.fsSvc.TransformPose(ctx, req.Destination, referenceframe.World, nil)
		if err != nil {
			return false, fmt.Errorf("motion-with-obstacles: destination to world: %w", err)
		}
		p := g.Pose().Point()
		goal = &p
	}
	obs, _, err := m.obstacles(ctx, req.ComponentName, goal)
	if err != nil {
		return false, fmt.Errorf("motion-with-obstacles: %w", err)
	}
	ws, err := mergeWorldState(req.WorldState, obs)
	if err != nil {
		return false, err
	}
	req.WorldState = ws
	return m.planAndExecute(ctx, req)
}

// DoCommand {"obstacles": "<component>"} returns what a move of that component would avoid right now, with the
// keep-out column at its current position only. Anything else goes to the wrapped service.
func (m *motionWithObstacles) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	comp, ok := cmd["obstacles"].(string)
	if !ok {
		return m.Service.DoCommand(ctx, cmd)
	}
	obs, stats, err := m.obstacles(ctx, comp, nil)
	if err != nil {
		return nil, err
	}
	centers := make([][]float64, 0, len(obs))
	for _, g := range obs {
		p := g.Pose().Point()
		centers = append(centers, []float64{math.Round(p.X), math.Round(p.Y), math.Round(p.Z)})
	}
	out := stats.toMap()
	out["voxel_mm"] = m.cfg.voxel()
	out["centers"] = centers
	return out, nil
}

// obstacles returns voxel boxes in the world frame for what the cameras see, minus the robot and the
// keep-out columns at the component's current position and at goal (if given).
func (m *motionWithObstacles) obstacles(ctx context.Context, component string, goal *r3.Vector) ([]spatialmath.Geometry, voxelStats, error) {
	var columns []r3.Vector
	var near *r3.Vector
	if component != "" {
		cur, err := m.fsSvc.GetPose(ctx, component, referenceframe.World, nil, nil)
		if err != nil {
			return nil, voxelStats{}, fmt.Errorf("pose of %s: %w", component, err)
		}
		p := cur.Pose().Point()
		columns = append(columns, p)
		near = &p
	}
	if goal != nil {
		columns = append(columns, *goal)
	}

	self, err := worldSelfGeometries(ctx, m.fsSvc)
	if err != nil {
		return nil, voxelStats{}, fmt.Errorf("robot geometry: %w", err)
	}

	var pts []r3.Vector
	var views []camView
	for _, name := range m.cfg.Cameras {
		pc, err := m.cameras[name].NextPointCloud(ctx, nil)
		if err != nil {
			return nil, voxelStats{}, fmt.Errorf("point cloud from %s: %w", name, err)
		}
		if pc == nil || pc.Size() == 0 {
			continue
		}
		inWorld, err := m.fsSvc.TransformPointCloud(ctx, pc, name, referenceframe.World)
		if err != nil {
			return nil, voxelStats{}, fmt.Errorf("point cloud from %s to world: %w", name, err)
		}
		inWorld.Iterate(0, 0, func(p r3.Vector, _ pointcloud.Data) bool {
			pts = append(pts, p)
			return true
		})
		if v, ok := m.view(ctx, name, pc); ok {
			views = append(views, v)
		}
	}

	opts := voxelOptions{
		voxel:         m.cfg.voxel(),
		minPoints:     m.cfg.minPoints(),
		minZ:          m.cfg.minZ(),
		keepOutRadius: m.cfg.keepOut(),
		columns:       columns,
		maxObstacles:  m.cfg.maxObstacles(),
		isSelf:        func(p r3.Vector) bool { return isSelfPoint(p, self, m.cfg.selfMargin()) },
	}
	if near != nil {
		opts.near, opts.maxDist = *near, m.cfg.maxDist()
	}
	var planeCells, cells []*voxelCell
	var stats voxelStats
	var seen map[voxelKey]*voxelCell
	if m.cfg.segments() {
		planeCells, cells, stats, seen, err = voxelizeSegments(ctx, pts, opts, m.cfg.planeDist())
		if err != nil {
			return nil, voxelStats{}, fmt.Errorf("segmenting: %w", err)
		}
	} else {
		cells, stats, seen = voxelize(pts, opts)
	}
	var remembered []*voxelCell
	var others []spatialmath.Geometry
	if m.store != nil {
		// Only store what's within reach of a move: not the far side of the room.
		var keep func(r3.Vector) bool
		if opts.maxDist > 0 {
			keep = func(p r3.Vector) bool { return p.Sub(opts.near).Norm() <= 2*opts.maxDist }
		}
		stored, err := m.store.rememberObstacles(ctx, seen, opts.minPoints, opts.voxel, views, keep)
		if err != nil {
			// Planning without what the store holds could sweep through a table the cameras can't see now.
			return nil, voxelStats{}, err
		}
		remembered = rememberedCells(stored, opts)
		others = m.store.others(ctx, m.fsSvc)
	}
	var obs []spatialmath.Geometry
	var dropped int
	if m.cfg.segments() {
		// One box per object. Voxels of objects at a keep-out column, and what the memory holds (it isn't
		// seen as a whole), stay voxels; segment boxes count first toward max_obstacles, voxels get what's left.
		segs, loose, err := segmentBoxes(planeCells, cells, opts)
		if err != nil {
			return nil, stats, err
		}
		voxOpts := opts
		voxOpts.maxObstacles = max(0, opts.maxObstacles-len(segs))
		vox, d, err := cellsToBoxes(loose, remembered, voxOpts)
		if err != nil {
			return nil, stats, err
		}
		if opts.maxObstacles > 0 && voxOpts.maxObstacles == 0 {
			d = len(loose) + len(remembered) // cellsToBoxes treats 0 as no cap
			vox = nil
		}
		obs, dropped = append(segs, vox...), d
	} else {
		obs, dropped, err = cellsToBoxes(cells, remembered, opts)
		if err != nil {
			return nil, stats, err
		}
	}
	obs = append(obs, others...)
	stats.Stored = len(others)
	stats.Dropped, stats.Obstacles = dropped, len(obs)
	for _, g := range obs {
		if strings.HasPrefix(g.Label(), "camera-memory-") {
			stats.Remembered++
		}
	}
	return obs, stats, nil
}

// view returns camera name's pose and depth grid for the memory's see-through check. Without intrinsics
// or a pose, remembered voxels near that camera just age out.
func (m *motionWithObstacles) view(ctx context.Context, name string, pc pointcloud.PointCloud) (camView, bool) {
	props, err := m.cameras[name].Properties(ctx)
	if err != nil || props.IntrinsicParams == nil || props.IntrinsicParams.Width <= 0 || props.IntrinsicParams.Height <= 0 {
		return camView{}, false
	}
	pose, err := m.fsSvc.GetPose(ctx, name, referenceframe.World, nil, nil)
	if err != nil {
		return camView{}, false
	}
	camPts := make([]r3.Vector, 0, pc.Size())
	pc.Iterate(0, 0, func(p r3.Vector, _ pointcloud.Data) bool {
		camPts = append(camPts, p)
		return true
	})
	return camView{
		worldToCam: spatialmath.PoseInverse(pose.Pose()),
		intr:       props.IntrinsicParams,
		depth:      newDepthGrid(props.IntrinsicParams, camPts),
	}, true
}

// worldSelfGeometries returns every geometry in the frame system at the current inputs, in the world frame.
func worldSelfGeometries(ctx context.Context, fsSvc framesystem.Service) ([]spatialmath.Geometry, error) {
	fs, err := framesystem.NewFromService(ctx, fsSvc, nil)
	if err != nil {
		return nil, err
	}
	inputs, err := fsSvc.CurrentInputs(ctx)
	if err != nil {
		return nil, err
	}
	li := inputs.ToLinearInputs()
	gifs, err := referenceframe.FrameSystemGeometriesLinearInputs(fs, li)
	if err != nil {
		return nil, err
	}
	out := []spatialmath.Geometry{}
	for _, gif := range gifs {
		if gif == nil || len(gif.Geometries()) == 0 {
			continue
		}
		tf, err := fs.Transform(li, gif, referenceframe.World)
		if err != nil {
			return nil, err
		}
		inWorld, ok := tf.(*referenceframe.GeometriesInFrame)
		if !ok {
			return nil, fmt.Errorf("unexpected transform result %T", tf)
		}
		out = append(out, inWorld.Geometries()...)
	}
	return out, nil
}

type voxelOptions struct {
	voxel         float64
	minPoints     int
	minZ          float64
	keepOutRadius float64
	columns       []r3.Vector // vertical keep-out columns (x, y used)
	near          r3.Vector
	maxDist       float64 // 0 = no limit
	maxObstacles  int
	isSelf        func(r3.Vector) bool
	keepPoints    bool // keep each obstacle cell's points (for fitting segment boxes)
}

type voxelStats struct {
	Points, Floor, Far, Self, KeepOut, Sparse, Dropped, Obstacles, Remembered, Stored int
}

func (s voxelStats) toMap() map[string]interface{} {
	return map[string]interface{}{
		"points": s.Points, "below_min_z": s.Floor, "too_far": s.Far, "self": s.Self,
		"keep_out": s.KeepOut, "sparse_voxels": s.Sparse, "dropped_over_max": s.Dropped, "count": s.Obstacles,
		"remembered": s.Remembered, "store_objects": s.Stored,
	}
}

type voxelKey struct{ x, y, z int64 }

type voxelCell struct {
	k          voxelKey
	n          int
	minZ, maxZ float64
	pts        []r3.Vector // the cell's points, only with voxelOptions.keepPoints
}

// voxelZPadMm is added above and below the points in a voxel.
const voxelZPadMm = 15.0

// voxelObstacles bins points into voxel boxes, skipping the floor, far points, the robot itself and the
// keep-out columns. Voxels with fewer than minPoints are noise; past maxObstacles the fullest are kept.
func voxelObstacles(pts []r3.Vector, o voxelOptions) ([]spatialmath.Geometry, voxelStats, error) {
	cells, st, _ := voxelize(pts, o)
	obs, dropped, err := cellsToBoxes(cells, nil, o)
	st.Dropped, st.Obstacles = dropped, len(obs)
	return obs, st, err
}

// voxelize returns the obstacle voxels (enough points, past all the filters), and every voxel of points
// that are above the floor and not on the robot, whatever their distance or keep-out column: what the
// cameras see right now, for the memory.
func voxelize(pts []r3.Vector, o voxelOptions) ([]*voxelCell, voxelStats, map[voxelKey]*voxelCell) {
	st := voxelStats{Points: len(pts)}
	counts := map[voxelKey]*voxelCell{}
	seen := map[voxelKey]*voxelCell{}
	r2 := o.keepOutRadius * o.keepOutRadius
	selfCache := map[voxelKey]bool{}
	add := func(m map[voxelKey]*voxelCell, k voxelKey, p r3.Vector) {
		c := m[k]
		if c == nil {
			c = &voxelCell{k: k, minZ: p.Z, maxZ: p.Z}
			m[k] = c
		}
		c.n++
		c.minZ = math.Min(c.minZ, p.Z)
		c.maxZ = math.Max(c.maxZ, p.Z)
	}
	for _, p := range pts {
		if p.Z < o.minZ {
			st.Floor++
			continue
		}
		if o.isSelf != nil {
			// Checking every point against every geometry is slow; points in the same small cell share a result.
			ck := voxelKey{int64(math.Floor(p.X / 10)), int64(math.Floor(p.Y / 10)), int64(math.Floor(p.Z / 10))}
			s, ok := selfCache[ck]
			if !ok {
				s = o.isSelf(p)
				selfCache[ck] = s
			}
			if s {
				st.Self++
				continue
			}
		}
		k := voxelKey{int64(math.Floor(p.X / o.voxel)), int64(math.Floor(p.Y / o.voxel)), int64(math.Floor(p.Z / o.voxel))}
		add(seen, k, p)
		if o.maxDist > 0 && p.Sub(o.near).Norm() > o.maxDist {
			st.Far++
			continue
		}
		kept := false
		for _, c := range o.columns {
			dx, dy := p.X-c.X, p.Y-c.Y
			if dx*dx+dy*dy <= r2 {
				kept = true
				break
			}
		}
		if kept {
			st.KeepOut++
			continue
		}
		add(counts, k, p)
		if o.keepPoints {
			counts[k].pts = append(counts[k].pts, p)
		}
	}

	cells := make([]*voxelCell, 0, len(counts))
	for _, c := range counts {
		if c.n < o.minPoints {
			st.Sparse++
			continue
		}
		cells = append(cells, c)
	}
	return cells, st, seen
}

// cellsToBoxes turns current and remembered obstacle voxels into boxes. Past maxObstacles it keeps the
// ones nearest the moving component (or the fullest, with no component), from both lists alike, so a busy
// view can't crowd out a remembered table next to the arm. Returns the boxes and how many were dropped.
func cellsToBoxes(current []*voxelCell, remembered []*voxelCell, o voxelOptions) ([]spatialmath.Geometry, int, error) {
	type cand struct {
		c   *voxelCell
		mem bool
	}
	all := make([]cand, 0, len(current)+len(remembered))
	for _, c := range current {
		all = append(all, cand{c, false})
	}
	for _, c := range remembered {
		all = append(all, cand{c, true})
	}
	useNear := o.maxDist > 0
	sort.SliceStable(all, func(i, j int) bool {
		if useNear {
			di := cellCenter(*all[i].c, o.voxel).Sub(o.near).Norm()
			dj := cellCenter(*all[j].c, o.voxel).Sub(o.near).Norm()
			if di != dj {
				return di < dj
			}
		}
		return cellLess(all[i].c, all[j].c)
	})
	dropped := 0
	if o.maxObstacles > 0 && len(all) > o.maxObstacles {
		dropped = len(all) - o.maxObstacles
		all = all[:o.maxObstacles]
	}
	out := make([]spatialmath.Geometry, 0, len(all))
	nCur, nMem := 0, 0
	for _, a := range all {
		name := fmt.Sprintf("camera-obstacle-%d", nCur)
		if a.mem {
			name = fmt.Sprintf("camera-memory-%d", nMem)
			nMem++
		} else {
			nCur++
		}
		b, err := cellBox(a.c, o.voxel, name)
		if err != nil {
			return nil, 0, err
		}
		out = append(out, b)
	}
	return out, dropped, nil
}

// mergeWorldState returns ws with obs added as world-frame obstacles.
func mergeWorldState(ws *referenceframe.WorldState, obs []spatialmath.Geometry) (*referenceframe.WorldState, error) {
	var gifs []*referenceframe.GeometriesInFrame
	var tfs []*referenceframe.LinkInFrame
	if ws != nil {
		gifs = append(gifs, ws.Obstacles()...)
		tfs = ws.Transforms()
	}
	if len(obs) > 0 {
		gifs = append(gifs, referenceframe.NewGeometriesInFrame(referenceframe.World, obs))
	}
	return referenceframe.NewWorldState(gifs, tfs)
}
