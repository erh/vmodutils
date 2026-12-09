package touch

import (
	"testing"
	"time"

	"github.com/golang/geo/r3"
	"go.viam.com/rdk/rimage/transform"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/test"
)

func tableCells(t *testing.T) map[voxelKey]*voxelCell {
	t.Helper()
	_, _, seen, err := voxelize(grid(0, 400, 0, 400, 600, 10), voxelOptions{voxel: 40, minPoints: 5, minZ: 30})
	test.That(t, err, test.ShouldBeNil)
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

func TestObstacleMemoryKeepsWhatCameraLooksAwayFrom(t *testing.T) {
	var mem obstacleMemory
	t0 := time.Unix(1000, 0)
	seen := tableCells(t)

	// Seen now: nothing to remember on top.
	test.That(t, len(mem.update(t0, seen, 5, 40, nil)), test.ShouldEqual, 0)

	// The camera looked away: the table is remembered.
	rem := mem.update(t0.Add(time.Minute), map[voxelKey]*voxelCell{}, 5, 40, nil)
	test.That(t, len(rem), test.ShouldEqual, full(seen, 5))

	// Too old: forgotten.
	rem = mem.update(t0.Add(obstacleMemoryTTL+2*time.Minute), map[voxelKey]*voxelCell{}, 5, 40, nil)
	test.That(t, len(rem), test.ShouldEqual, 0)
	test.That(t, len(mem.cells), test.ShouldEqual, 0)
}

func TestObstacleMemoryForgetsWhatCameraSeesPast(t *testing.T) {
	var mem obstacleMemory
	t0 := time.Unix(1000, 0)
	seen := tableCells(t)
	mem.update(t0, seen, 5, 40, nil)

	// A camera 1 m above the table, looking straight down (camera z = world -z).
	intr := &transform.PinholeCameraIntrinsics{Width: 640, Height: 480, Fx: 300, Fy: 300, Ppx: 320, Ppy: 240}
	camPose := spatialmath.NewPose(r3.Vector{X: 200, Y: 200, Z: 1600}, &spatialmath.OrientationVectorDegrees{OZ: -1})
	worldToCam := spatialmath.PoseInverse(camPose)
	toCam := func(p r3.Vector) r3.Vector {
		return spatialmath.Compose(worldToCam, spatialmath.NewPoseFromPoint(p)).Point()
	}

	// It sees the floor far below where the table was: the table is gone.
	var floor []r3.Vector
	for _, p := range grid(-200, 600, -200, 600, 0, 5) {
		floor = append(floor, toCam(p))
	}
	view := camView{worldToCam: worldToCam, intr: intr, depth: newDepthGrid(intr, floor)}
	rem := mem.update(t0.Add(time.Second), map[voxelKey]*voxelCell{}, 5, 40, []camView{view})
	test.That(t, len(rem), test.ShouldEqual, 0)

	// But something in front of the table (the arm, say) only hides it: still remembered.
	mem.update(t0, seen, 5, 40, nil)
	var arm []r3.Vector
	for _, p := range grid(-200, 600, -200, 600, 900, 5) {
		arm = append(arm, toCam(p))
	}
	view = camView{worldToCam: worldToCam, intr: intr, depth: newDepthGrid(intr, arm)}
	rem = mem.update(t0.Add(time.Second), map[voxelKey]*voxelCell{}, 5, 40, []camView{view})
	test.That(t, len(rem), test.ShouldEqual, full(seen, 5))
}

func TestRememberedObstaclesFilters(t *testing.T) {
	cells := []voxelCell{
		{k: voxelKey{0, 0, 15}, n: 10, minZ: 600, maxZ: 610},   // center (20, 20)
		{k: voxelKey{10, 0, 15}, n: 10, minZ: 600, maxZ: 610},  // center (420, 20)
		{k: voxelKey{100, 0, 15}, n: 10, minZ: 600, maxZ: 610}, // 4 m away
	}
	o := voxelOptions{voxel: 40, keepOutRadius: 50, columns: []r3.Vector{{X: 20, Y: 20}}, near: r3.Vector{}, maxDist: 1200}
	obs, err := rememberedObstacles(cells, o, -1)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(obs), test.ShouldEqual, 1)
	test.That(t, obs[0].Pose().Point().X, test.ShouldAlmostEqual, 420)

	obs, err = rememberedObstacles(cells, voxelOptions{voxel: 40}, 2)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, len(obs), test.ShouldEqual, 2)
}
