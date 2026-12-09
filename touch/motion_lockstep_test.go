package touch

import (
	"context"
	"math"
	"sync"
	"testing"
	"time"

	"github.com/go-viper/mapstructure/v2"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/motionplan"
	"go.viam.com/rdk/services/motion"
	injectmotion "go.viam.com/rdk/testutils/inject/motion"
	"go.viam.com/test"
	vprotoutils "go.viam.com/utils/protoutils"
)

func TestDensify(t *testing.T) {
	traj := motionplan.Trajectory{
		{"arm": {0, 0}, "body": {0}, "head": {1}},
		{"arm": {1, 0.5}, "body": {-0.2}, "head": {1}},
	}
	moving := movingComponents(traj)
	test.That(t, moving, test.ShouldResemble, []string{"arm", "body"})

	steps := densify(traj, moving, 0.1)
	test.That(t, len(steps), test.ShouldEqual, 11) // 1 rad at 0.1 per sub-step
	for i := 1; i < len(steps); i++ {
		test.That(t, maxDelta(steps[i-1]["arm"], steps[i]["arm"]), test.ShouldBeLessThanOrEqualTo, 0.1+1e-9)
		_, hasHead := steps[i]["head"]
		test.That(t, hasHead, test.ShouldBeFalse)
	}
	// Components stay in proportion: half way along the arm, the body is half way too.
	test.That(t, steps[5]["arm"][0], test.ShouldAlmostEqual, 0.5)
	test.That(t, steps[5]["body"][0], test.ShouldAlmostEqual, -0.1)
	test.That(t, steps[10]["body"][0], test.ShouldAlmostEqual, -0.2)
}

// viaStruct sends v through a protobuf Struct, as DoCommand over gRPC does.
func viaStruct(t *testing.T, m map[string]interface{}) map[string]interface{} {
	s, err := vprotoutils.StructToStructPb(m)
	test.That(t, err, test.ShouldBeNil)
	return s.AsMap()
}

func TestPlanAndExecuteLockstep(t *testing.T) {
	plan := motionplan.Trajectory{
		{"arm-right": {0, 0, 0}, "body": {0, 0}},
		{"arm-right": {0.3, 0, -0.3}, "body": {0, 0.2}},
	}

	var mu sync.Mutex
	type event struct {
		name  string
		start bool
		to    float64
	}
	var events []event
	inner := injectmotion.NewMotionService("builtin")
	inner.DoCommandFunc = func(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
		cmd = viaStruct(t, cmd)
		if _, ok := cmd[builtinDoPlan].(string); ok {
			return viaStruct(t, map[string]interface{}{builtinDoPlan: trajectoryToCommand(plan)}), nil
		}
		var traj motionplan.Trajectory
		test.That(t, mapstructure.Decode(cmd[builtinDoExecute], &traj), test.ShouldBeNil)
		test.That(t, len(traj), test.ShouldEqual, 2)
		test.That(t, len(traj[1]), test.ShouldEqual, 1)
		for name, in := range traj[1] {
			mu.Lock()
			events = append(events, event{name, true, in[0] + in[len(in)-1]})
			mu.Unlock()
			time.Sleep(5 * time.Millisecond)
			mu.Lock()
			events = append(events, event{name, false, in[0] + in[len(in)-1]})
			mu.Unlock()
		}
		return map[string]interface{}{builtinDoExecute: true}, nil
	}

	m := &motionWithObstacles{Service: inner, cfg: &MotionWithObstaclesConfig{}, logger: logging.NewTestLogger(t)}
	ok, err := m.planAndExecute(context.Background(), motion.MoveReq{ComponentName: "gripper-right"})
	test.That(t, err, test.ShouldBeNil)
	test.That(t, ok, test.ShouldBeTrue)

	// 0.3 rad at 5 degrees per sub-step is 4 sub-steps; each has both components start before either ends.
	subSteps := int(math.Ceil(0.3 / lockstepMaxStepRad))
	test.That(t, len(events), test.ShouldEqual, subSteps*4)
	for i := 0; i < subSteps; i++ {
		e := events[i*4 : i*4+4]
		test.That(t, e[0].start && e[1].start, test.ShouldBeTrue)
		test.That(t, e[2].start || e[3].start, test.ShouldBeFalse)
		test.That(t, e[0].name, test.ShouldNotEqual, e[1].name)
	}
}

func TestPlanAndExecuteSingleComponent(t *testing.T) {
	plan := motionplan.Trajectory{
		{"arm-right": {0, 0}, "body": {0}},
		{"arm-right": {1, 0}, "body": {0}},
		{"arm-right": {1, 1}, "body": {0}},
	}
	var executed []motionplan.Trajectory
	inner := injectmotion.NewMotionService("builtin")
	inner.DoCommandFunc = func(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
		cmd = viaStruct(t, cmd)
		if _, ok := cmd[builtinDoPlan]; ok {
			return viaStruct(t, map[string]interface{}{builtinDoPlan: trajectoryToCommand(plan)}), nil
		}
		var traj motionplan.Trajectory
		test.That(t, mapstructure.Decode(cmd[builtinDoExecute], &traj), test.ShouldBeNil)
		executed = append(executed, traj)
		return nil, nil
	}
	m := &motionWithObstacles{Service: inner, cfg: &MotionWithObstaclesConfig{}, logger: logging.NewTestLogger(t)}
	_, err := m.planAndExecute(context.Background(), motion.MoveReq{ComponentName: "gripper-right"})
	test.That(t, err, test.ShouldBeNil)
	// One moving component: the plan goes to execute unchanged, in one call.
	test.That(t, len(executed), test.ShouldEqual, 1)
	test.That(t, executed[0], test.ShouldResemble, plan)
}
