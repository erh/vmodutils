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

func remember(t *testing.T, s *obstacleStore, seen map[voxelKey]*voxelCell, minPoints int, voxel float64, views []camView) []voxelCell {
	t.Helper()
	rem, err := s.rememberObstacles(context.Background(), seen, minPoints, voxel, views, nil)
	test.That(t, err, test.ShouldBeNil)
	return rem
}

// lookAt is a camera at from, looking at to (camera z along the line of sight).
func lookAt(from, to r3.Vector) spatialmath.Pose {
	d := to.Sub(from).Normalize()
	return spatialmath.NewPose(from, &spatialmath.OrientationVectorDegrees{OX: d.X, OY: d.Y, OZ: d.Z})
}

func TestObstacleStoreKeepsWhatCameraLooksAwayFrom(t *testing.T) {
	ctx := context.Background()
	s, svc := testStore(t)
	seen := tableCells(t)

	// Seen now: written to the store, nothing extra to remember.
	test.That(t, len(remember(t, s, seen, 5, 40, nil)), test.ShouldEqual, 0)
	uuids, err := svc.ListUUIDs(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(uuids), test.ShouldEqual, full(seen, 5))

	// The camera looked away: the table comes back from the store, however long it has been.
	rem := remember(t, s, map[voxelKey]*voxelCell{}, 5, 40, nil)
	test.That(t, len(rem), test.ShouldEqual, full(seen, 5))

	// Seen again unchanged: nothing is rewritten.
	test.That(t, len(remember(t, s, seen, 5, 40, nil)), test.ShouldEqual, 0)
	uuids, err = svc.ListUUIDs(ctx, nil)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(uuids), test.ShouldEqual, full(seen, 5))
}

func TestObstacleStoreForgetsWhatCameraSeesPast(t *testing.T) {
	ctx := context.Background()
	s, svc := testStore(t)
	seen := tableCells(t)
	remember(t, s, seen, 5, 40, nil)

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
	rem := remember(t, s, map[voxelKey]*voxelCell{}, 5, 40, []camView{view(900)})
	test.That(t, len(rem), test.ShouldEqual, full(seen, 5))

	// It sees the floor far below where the table was: the table is gone, from the store too.
	rem = remember(t, s, map[voxelKey]*voxelCell{}, 5, 40, []camView{view(0)})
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

func TestObstacleStoreClearsMovedPawn(t *testing.T) {
	// The G2's head camera looks down at the board at about 50 degrees. A pawn was on a square; it has
	// been moved, and now the camera sees the board where it stood.
	s, _ := testStore(t)
	const boardZ = 622.0
	pawn := grid(0, 30, 700, 730, 0, 3)
	var pawnPts []r3.Vector
	for z := boardZ + 20; z <= boardZ+55; z += 5 {
		for _, p := range pawn {
			pawnPts = append(pawnPts, r3.Vector{X: p.X, Y: p.Y, Z: z})
		}
	}
	_, _, seen := voxelize(pawnPts, voxelOptions{voxel: 40, minPoints: 5, minZ: 30})
	remember(t, s, seen, 5, 40, nil)
	test.That(t, len(s.ours()), test.ShouldBeGreaterThan, 0)

	intr := &transform.PinholeCameraIntrinsics{Width: 640, Height: 480, Fx: 310, Fy: 310, Ppx: 320, Ppy: 240}
	camPose := lookAt(r3.Vector{X: 0, Y: 150, Z: 1300}, r3.Vector{X: 15, Y: 715, Z: boardZ})
	worldToCam := spatialmath.PoseInverse(camPose)
	var boardPts []r3.Vector
	for _, p := range grid(-200, 200, 500, 950, boardZ, 4) {
		boardPts = append(boardPts, spatialmath.Compose(worldToCam, spatialmath.NewPoseFromPoint(p)).Point())
	}
	view := camView{worldToCam: worldToCam, intr: intr, depth: newDepthGrid(intr, boardPts)}
	// The board's own voxels are seen now; the pawn's are seen past.
	_, _, boardSeen := voxelize(grid(-200, 200, 500, 950, boardZ, 4), voxelOptions{voxel: 40, minPoints: 5, minZ: 30})
	for k := range boardSeen {
		delete(seen, k)
	}
	rem := remember(t, s, boardSeen, 5, 40, []camView{view})
	test.That(t, len(rem), test.ShouldEqual, 0)
}

func TestObstacleStoreLoadsBeforeFirstUse(t *testing.T) {
	// A restarted motion-with-obstacles must see what the store already holds on its very first move.
	s, svc := testStore(t)
	seen := tableCells(t)
	remember(t, s, seen, 5, 40, nil)

	s2 := newObstacleStore(svc, "motion-safe", logging.NewTestLogger(t))
	defer s2.close()
	rem := remember(t, s2, map[voxelKey]*voxelCell{}, 5, 40, nil)
	test.That(t, len(rem), test.ShouldEqual, full(seen, 5))
}

func TestObstacleStoreSparseViewKeepsStored(t *testing.T) {
	s, _ := testStore(t)
	seen := tableCells(t)
	remember(t, s, seen, 5, 40, nil)
	// Now each of those spots shows only a stray point: the table is still remembered.
	sparse := map[voxelKey]*voxelCell{}
	for k, c := range seen {
		sparse[k] = &voxelCell{k: k, n: 1, minZ: c.minZ, maxZ: c.minZ}
	}
	rem := remember(t, s, sparse, 5, 40, nil)
	test.That(t, len(rem), test.ShouldEqual, full(seen, 5))
}
