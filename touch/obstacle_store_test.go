package touch

import (
	"context"
	"testing"
	"time"

	commonpb "go.viam.com/api/common/v1"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/services/worldstatestore"
	wssbuiltin "go.viam.com/rdk/services/worldstatestore/builtin"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/rimage/transform"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/test"
)

func tableCells(t *testing.T) map[voxelKey]*voxelCell {
	t.Helper()
	_, _, seen := voxelize(grid(0, 400, 0, 400, 600, 10), voxelOptions{voxel: 40, minPoints: 5, minZ: 30})
	test.That(t, len(seen), test.ShouldBeGreaterThan, 0)
	return seen
}

// full counts the cells with enough points to be remembered.
func full(seen map[voxelKey]*voxelCell, minPoints int) int {
	n := 0
	for _, c := range seen {
		if c.n >= minPoints {
			n++
		}
	}
	return n
}

func testStore(t *testing.T) (*obstacleStore, worldstatestore.Service) {
	t.Helper()
	logger := logging.NewTestLogger(t)
	svc, err := wssbuiltin.NewBuiltIn(worldstatestore.Named(defaultWorldStateStore), logger)
	test.That(t, err, test.ShouldBeNil)
	s := newObstacleStore(svc, "motion-safe", logger)
	t.Cleanup(func() {
		s.close()
		test.That(t, svc.Close(context.Background()), test.ShouldBeNil)
	})
	return s, svc
}

func TestObstacleStoreKeepsWhatCameraLooksAwayFrom(t *testing.T) {
	ctx := context.Background()
	s, svc := testStore(t)
	seen := tableCells(t)

	// Seen now: written to the store, nothing extra to remember.
	test.That(t, len(s.rememberObstacles(ctx, seen, 5, 40, nil)), test.ShouldEqual, 0)
	uuids, err := svc.ListUUIDs(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(uuids), test.ShouldEqual, full(seen, 5))

	// The camera looked away: the table comes back from the store, however long it has been.
	rem := s.rememberObstacles(ctx, map[voxelKey]*voxelCell{}, 5, 40, nil)
	test.That(t, len(rem), test.ShouldEqual, full(seen, 5))

	// Seen again unchanged: nothing is rewritten.
	test.That(t, len(s.rememberObstacles(ctx, seen, 5, 40, nil)), test.ShouldEqual, 0)
	uuids, err = svc.ListUUIDs(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(uuids), test.ShouldEqual, full(seen, 5))
}

func TestObstacleStoreForgetsWhatCameraSeesPast(t *testing.T) {
	ctx := context.Background()
	s, svc := testStore(t)
	seen := tableCells(t)
	s.rememberObstacles(ctx, seen, 5, 40, nil)

	// A camera 1 m above the table, looking straight down (camera z = world -z).
	intr := &transform.PinholeCameraIntrinsics{Width: 640, Height: 480, Fx: 300, Fy: 300, Ppx: 320, Ppy: 240}
	camPose := spatialmath.NewPose(r3.Vector{X: 200, Y: 200, Z: 1600}, &spatialmath.OrientationVectorDegrees{OZ: -1})
	worldToCam := spatialmath.PoseInverse(camPose)
	view := func(z float64) camView {
		var pts []r3.Vector
		for _, p := range grid(-200, 600, -200, 600, z, 5) {
			pts = append(pts, spatialmath.Compose(worldToCam, spatialmath.NewPoseFromPoint(p)).Point())
		}
		return camView{worldToCam: worldToCam, intr: intr, depth: newDepthGrid(intr, pts)}
	}

	// Something in front of the table (the arm, say) only hides it: still remembered.
	rem := s.rememberObstacles(ctx, map[voxelKey]*voxelCell{}, 5, 40, []camView{view(900)})
	test.That(t, len(rem), test.ShouldEqual, full(seen, 5))

	// It sees the floor far below where the table was: the table is gone, from the store too.
	rem = s.rememberObstacles(ctx, map[voxelKey]*voxelCell{}, 5, 40, []camView{view(0)})
	test.That(t, len(rem), test.ShouldEqual, 0)
	uuids, err := svc.ListUUIDs(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(uuids), test.ShouldEqual, 0)
}

func TestObstacleStoreOthers(t *testing.T) {
	ctx := context.Background()
	s, svc := testStore(t)
	// Someone else adds a table to the store.
	box, err := spatialmath.NewBox(spatialmath.NewZeroPose(), r3.Vector{X: 800, Y: 600, Z: 20}, "")
	test.That(t, err, test.ShouldBeNil)
	tf := &commonpb.Transform{
		ReferenceFrame: "table",
		PoseInObserverFrame: referenceframe.PoseInFrameToProtobuf(
			referenceframe.NewPoseInFrame(referenceframe.World, spatialmath.NewPoseFromPoint(r3.Vector{Y: 700, Z: 610}))),
		PhysicalObject: box.ToProtobuf(),
		Uuid:           []byte("table"),
	}
	item, err := protoToMap(tf)
	test.That(t, err, test.ShouldBeNil)
	_, err = svc.DoCommand(ctx, map[string]interface{}{"add": []interface{}{item}})
	test.That(t, err, test.ShouldBeNil)

	var others []spatialmath.Geometry
	for i := 0; i < 100 && len(others) == 0; i++ {
		time.Sleep(10 * time.Millisecond)
		others = s.others(ctx, nil)
	}
	test.That(t, len(others), test.ShouldEqual, 1)
	test.That(t, others[0].Pose().Point().Y, test.ShouldAlmostEqual, 700)
	test.That(t, others[0].Pose().Point().Z, test.ShouldAlmostEqual, 610)
	test.That(t, others[0].Label(), test.ShouldEqual, "table")
	// And it isn't mistaken for one of our voxels.
	test.That(t, len(s.ours()), test.ShouldEqual, 0)
}

func TestRememberedCellsFilters(t *testing.T) {
	cells := []voxelCell{
		{k: voxelKey{0, 0, 15}, n: 10, minZ: 600, maxZ: 610},   // center (20, 20)
		{k: voxelKey{10, 0, 15}, n: 10, minZ: 600, maxZ: 610},  // center (420, 20)
		{k: voxelKey{100, 0, 15}, n: 10, minZ: 600, maxZ: 610}, // 4 m away
	}
	o := voxelOptions{voxel: 40, keepOutRadius: 50, columns: []r3.Vector{{X: 20, Y: 20}}, near: r3.Vector{}, maxDist: 1200}
	kept := rememberedCells(cells, o)
	test.That(t, len(kept), test.ShouldEqual, 1)
	test.That(t, cellCenter(*kept[0], 40).X, test.ShouldAlmostEqual, 420)
}

func TestCellsToBoxesKeepsNearestOfBoth(t *testing.T) {
	// A busy view far from the arm, and a remembered table right next to it.
	var current []*voxelCell
	for i := 0; i < 10; i++ {
		current = append(current, &voxelCell{k: voxelKey{int64(20 + i), 0, 15}, n: 100, minZ: 600, maxZ: 610})
	}
	remembered := []*voxelCell{{k: voxelKey{1, 0, 15}, n: 6, minZ: 600, maxZ: 610}}
	o := voxelOptions{voxel: 40, maxObstacles: 5, near: r3.Vector{X: 60, Y: 20, Z: 700}, maxDist: 1200}
	obs, dropped, err := cellsToBoxes(current, remembered, o)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(obs), test.ShouldEqual, 5)
	test.That(t, dropped, test.ShouldEqual, 6)
	test.That(t, obs[0].Label(), test.ShouldEqual, "camera-memory-0")
}
