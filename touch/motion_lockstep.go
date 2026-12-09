package touch

import (
	"context"
	"fmt"
	"math"
	"sort"
	"sync"

	"github.com/go-viper/mapstructure/v2"
	"google.golang.org/protobuf/encoding/protojson"

	"go.viam.com/rdk/motionplan"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/services/motion"
)

// The builtin motion service's execute moves the components of a step one after another (each
// GoToInputs blocks), in map order. The planner checked them moving together, so a plan that moves the
// G2's body and arm can sweep the hand through the table when the arm goes first, or drag it down when
// the body does. lockstepMaxStepRad is the largest joint change of one lockstep sub-step; within a
// sub-step all components move at once.
const lockstepMaxStepRad = 5 * math.Pi / 180

const (
	builtinDoPlan    = "plan"
	builtinDoExecute = "execute"
)

// planAndExecute plans req through the wrapped service's "plan" DoCommand and runs the result. A plan that
// moves one component goes to "execute" as is. A plan that moves several is cut into small sub-steps, and
// each sub-step is sent as one "execute" per component, all at once, waiting for all before the next.
func (m *motionWithObstacles) planAndExecute(ctx context.Context, req motion.MoveReq) (bool, error) {
	traj, err := m.plan(ctx, req)
	if err != nil {
		return false, err
	}
	moving := movingComponents(traj)
	if len(moving) <= 1 {
		if _, err := m.Service.DoCommand(ctx, map[string]interface{}{builtinDoExecute: trajectoryToCommand(traj)}); err != nil {
			return false, err
		}
		return true, nil
	}
	steps := densify(traj, moving, lockstepMaxStepRad)
	m.logger.Debugf("lockstep: %d components %v, %d waypoints -> %d sub-steps", len(moving), moving, len(traj), len(steps)-1)
	for i := 1; i < len(steps); i++ {
		if err := m.executeTogether(ctx, steps[i-1], steps[i], moving); err != nil {
			return false, fmt.Errorf("lockstep sub-step %d/%d: %w", i, len(steps)-1, err)
		}
	}
	return true, nil
}

func (m *motionWithObstacles) plan(ctx context.Context, req motion.MoveReq) (motionplan.Trajectory, error) {
	pb, err := req.ToProto(m.cfg.motionName())
	if err != nil {
		return nil, err
	}
	js, err := protojson.Marshal(pb)
	if err != nil {
		return nil, err
	}
	resp, err := m.Service.DoCommand(ctx, map[string]interface{}{builtinDoPlan: string(js)})
	if err != nil {
		return nil, err
	}
	if _, partial := resp[builtinDoPlan+"_partialwp"]; partial {
		return nil, fmt.Errorf("planner only reached part of the way (%v)", resp[builtinDoPlan+"_partialwp"])
	}
	var traj motionplan.Trajectory
	if err := mapstructure.Decode(resp[builtinDoPlan], &traj); err != nil {
		return nil, fmt.Errorf("decoding plan: %w", err)
	}
	if len(traj) == 0 {
		return nil, fmt.Errorf("planner returned an empty trajectory")
	}
	return traj, nil
}

// executeTogether moves every component from its inputs in a to those in b, all at the same time.
func (m *motionWithObstacles) executeTogether(ctx context.Context, a, b referenceframe.FrameSystemInputs, names []string) error {
	ctx, cancel := context.WithCancel(ctx)
	defer cancel()
	var wg sync.WaitGroup
	errs := make([]error, len(names))
	for i, n := range names {
		wg.Add(1)
		go func(i int, n string) {
			defer wg.Done()
			one := motionplan.Trajectory{{n: a[n]}, {n: b[n]}}
			if _, err := m.Service.DoCommand(ctx, map[string]interface{}{builtinDoExecute: trajectoryToCommand(one)}); err != nil {
				errs[i] = fmt.Errorf("%s: %w", n, err)
				cancel() // stop the others too
			}
		}(i, n)
	}
	wg.Wait()
	for _, err := range errs {
		if err != nil {
			return err
		}
	}
	return nil
}

// movingComponents returns, sorted, the components whose inputs change anywhere in traj.
func movingComponents(traj motionplan.Trajectory) []string {
	out := []string{}
	if len(traj) == 0 {
		return out
	}
	for name, first := range traj[0] {
		for _, step := range traj[1:] {
			if maxDelta(first, step[name]) > 1e-9 {
				out = append(out, name)
				break
			}
		}
	}
	sort.Strings(out)
	return out
}

// densify returns traj's waypoints with the moving components' inputs cut into sub-steps no bigger than
// maxStep (all components share the sub-step count of each segment, so they stay in proportion). Only the
// moving components are kept.
func densify(traj motionplan.Trajectory, moving []string, maxStep float64) []referenceframe.FrameSystemInputs {
	pick := func(s referenceframe.FrameSystemInputs) referenceframe.FrameSystemInputs {
		o := referenceframe.FrameSystemInputs{}
		for _, n := range moving {
			o[n] = append([]referenceframe.Input(nil), s[n]...)
		}
		return o
	}
	out := []referenceframe.FrameSystemInputs{pick(traj[0])}
	for i := 1; i < len(traj); i++ {
		a, b := traj[i-1], traj[i]
		worst := 0.0
		for _, n := range moving {
			worst = math.Max(worst, maxDelta(a[n], b[n]))
		}
		k := int(math.Ceil(worst / maxStep))
		if k < 1 {
			k = 1
		}
		for j := 1; j <= k; j++ {
			f := float64(j) / float64(k)
			s := referenceframe.FrameSystemInputs{}
			for _, n := range moving {
				in := make([]referenceframe.Input, len(a[n]))
				for q := range in {
					in[q] = a[n][q] + f*(b[n][q]-a[n][q])
				}
				s[n] = in
			}
			out = append(out, s)
		}
	}
	return out
}

func maxDelta(a, b []referenceframe.Input) float64 {
	d := 0.0
	for i := range a {
		if i < len(b) {
			d = math.Max(d, math.Abs(a[i]-b[i]))
		}
	}
	return d
}

// trajectoryToCommand turns traj into plain lists and maps, which DoCommand can carry.
func trajectoryToCommand(traj motionplan.Trajectory) []interface{} {
	out := make([]interface{}, 0, len(traj))
	for _, step := range traj {
		m := map[string]interface{}{}
		for n, in := range step {
			l := make([]interface{}, len(in))
			for i, v := range in {
				l[i] = v
			}
			m[n] = l
		}
		out = append(out, m)
	}
	return out
}
