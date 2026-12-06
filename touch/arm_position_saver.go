package touch

import (
	"context"
	"encoding/json"
	"errors"
	"fmt"
	"math"
	"slices"
	"sync"

	"github.com/golang/geo/r3"

	"go.viam.com/rdk/components/arm"
	toggleswitch "go.viam.com/rdk/components/switch"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/motionplan"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/services/motion"
	"go.viam.com/rdk/services/vision"
	"go.viam.com/rdk/spatialmath"
	"go.viam.com/rdk/utils"

	"github.com/erh/vmodutils"
)

var ArmPositionSaverModel = vmodutils.NamespaceFamily.WithModel("arm-position-saver")

func init() {
	resource.RegisterComponent(
		toggleswitch.API,
		ArmPositionSaverModel,
		resource.Registration[toggleswitch.Switch, *ArmPositionSaverConfig]{
			Constructor: newArmPositionSaver,
		})
}

// ArmPose is a saved cartesian pose for one arm, in the world frame.
type ArmPose struct {
	Point       r3.Vector                            `json:"point"`
	Orientation spatialmath.OrientationVectorDegrees `json:"orientation"`
}

type ArmPositionSaverConfig struct {
	// Arm is either a single arm name (string) or a list of arm names.
	// With one arm, the saved pose lives in joints / point+orientation.
	// With more than one, it lives in joints_by_arm / poses_by_arm.
	Arm            any                                  `json:"arm,omitempty"`
	Joints         []float64                            `json:"joints,omitempty"`
	Motion         string                               `json:"motion,omitempty"`
	Point          r3.Vector                            `json:"point,omitzero"`
	Orientation    spatialmath.OrientationVectorDegrees `json:"orientation,omitzero"`
	JointsByArm    map[string][]float64                 `json:"joints_by_arm,omitempty"`
	PosesByArm     map[string]ArmPose                   `json:"poses_by_arm,omitempty"`
	// Sequential moves the arms one at a time, in the order listed in arm, instead of all at once.
	// Only used for joints_by_arm without a motion service.
	Sequential bool `json:"sequential,omitempty"`
	VisionServices []string                             `json:"vision_services,omitempty"`
	Constraints    *motionplan.Constraints              `json:"constraints,omitempty"`
	Extra          map[string]interface{}               `json:"extra,omitempty"`

	MaxSpeedDegsPerSec         float64 `json:"max_speed_degs_per_sec,omitempty"`
	MaxAccelerationDegsPerSec2 float64 `json:"max_acceleration_degs_per_sec2,omitempty"`
}

func (c *ArmPositionSaverConfig) moveOptions() *arm.MoveOptions {
	if c.MaxSpeedDegsPerSec <= 0 && c.MaxAccelerationDegsPerSec2 <= 0 {
		return nil
	}
	opts := &arm.MoveOptions{}
	if c.MaxSpeedDegsPerSec > 0 {
		opts.MaxVelRads = c.MaxSpeedDegsPerSec * math.Pi / 180.0
	}
	if c.MaxAccelerationDegsPerSec2 > 0 {
		opts.MaxAccRads = c.MaxAccelerationDegsPerSec2 * math.Pi / 180.0
	}
	return opts
}

// armNames returns the configured arm names, accepting either a string or a list of strings.
func (c *ArmPositionSaverConfig) armNames() ([]string, error) {
	var names []string
	switch v := c.Arm.(type) {
	case nil:
	case string:
		if v != "" {
			names = []string{v}
		}
	case []string:
		names = v
	case []any:
		for i, x := range v {
			s, ok := x.(string)
			if !ok || s == "" {
				return nil, fmt.Errorf("arm[%d] must be a non-empty string, got %v", i, x)
			}
			names = append(names, s)
		}
	default:
		return nil, fmt.Errorf("arm must be a string or a list of strings, got %T", c.Arm)
	}
	if len(names) == 0 {
		return nil, fmt.Errorf("no arm specificed")
	}
	seen := map[string]bool{}
	for _, n := range names {
		if seen[n] {
			return nil, fmt.Errorf("arm %q listed more than once", n)
		}
		seen[n] = true
	}
	return names, nil
}

func (c *ArmPositionSaverConfig) Validate(path string) ([]string, []string, error) {
	arms, err := c.armNames()
	if err != nil {
		return nil, nil, fmt.Errorf("%s: %w", path, err)
	}

	if len(arms) > 1 {
		if len(c.Joints) > 0 || c.Point != (r3.Vector{}) {
			return nil, nil, fmt.Errorf("%s: with more than one arm, use joints_by_arm / poses_by_arm instead of joints / point", path)
		}
		for name := range c.JointsByArm {
			if !slices.Contains(arms, name) {
				return nil, nil, fmt.Errorf("%s.joints_by_arm has %q which is not in arm", path, name)
			}
		}
		for name := range c.PosesByArm {
			if !slices.Contains(arms, name) {
				return nil, nil, fmt.Errorf("%s.poses_by_arm has %q which is not in arm", path, name)
			}
		}
	}

	deps := append([]string{}, arms...)

	if c.Motion != "" {
		if c.Motion == "builtin" {
			deps = append(deps, motion.Named("builtin").String())
		} else {
			deps = append(deps, c.Motion)
		}
	}

	deps = append(deps, c.VisionServices...)

	if c.Extra != nil && c.Extra[extraParamsKeyGoalState] != nil {
		return nil, nil, ErrCannotSpecifyGoalStateInExtra
	}

	if c.MaxSpeedDegsPerSec < 0 {
		return nil, nil, fmt.Errorf("%s.max_speed_degs_per_sec must be non-negative, got %v", path, c.MaxSpeedDegsPerSec)
	}
	if c.MaxAccelerationDegsPerSec2 < 0 {
		return nil, nil, fmt.Errorf("%s.max_acceleration_degs_per_sec2 must be non-negative, got %v", path, c.MaxAccelerationDegsPerSec2)
	}

	return deps, nil, nil
}

func newArmPositionSaver(ctx context.Context, deps resource.Dependencies, config resource.Config, logger logging.Logger) (toggleswitch.Switch, error) {
	newConf, err := resource.NativeConfig[*ArmPositionSaverConfig](config)
	if err != nil {
		return nil, err
	}

	armNames, err := newConf.armNames()
	if err != nil {
		return nil, err
	}

	arms := make([]arm.Arm, 0, len(armNames))
	for _, n := range armNames {
		a, err := arm.FromProvider(deps, n)
		if err != nil {
			return nil, err
		}
		arms = append(arms, a)
	}
	logger.Infof("config: %#v", newConf)

	aps := &ArmPositionSaver{
		name:           config.ResourceName(),
		switchPosition: 0,
		cfg:            newConf,
		logger:         logger,
		armNames:       armNames,
		arms:           arms,
	}

	if newConf.Motion != "" {
		aps.motion, err = motion.FromProvider(deps, newConf.Motion)
		if err != nil {
			return nil, err
		}
	}

	if len(newConf.VisionServices) > 0 {
		for _, name := range newConf.VisionServices {
			v, err := vision.FromProvider(deps, name)
			if err != nil {
				return nil, err
			}
			aps.visionServices = append(aps.visionServices, v)
		}
	}

	aps.fsSvc, err = framesystem.FromDependencies(deps)
	if err != nil {
		return nil, err
	}

	return aps, nil
}

type ArmPositionSaver struct {
	resource.AlwaysRebuild
	resource.TriviallyCloseable

	name   resource.Name
	cfg    *ArmPositionSaverConfig
	logger logging.Logger

	switchPosition uint32
	armNames       []string
	arms           []arm.Arm
	motion         motion.Service
	visionServices []vision.Service
	fsSvc          framesystem.Service
}

func (aps *ArmPositionSaver) Name() resource.Name {
	return aps.name
}

func (aps *ArmPositionSaver) Status(ctx context.Context) (map[string]interface{}, error) {
	return map[string]interface{}{}, nil
}

func (aps *ArmPositionSaver) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	if cmd["cfg"] == true {
		jsonData, err := json.Marshal(aps.cfg)
		if err != nil {
			return nil, err
		}

		return map[string]interface{}{
			"joints":        aps.cfg.Joints,
			"point":         aps.cfg.Point,
			"orientation":   aps.cfg.Orientation,
			"joints_by_arm": aps.cfg.JointsByArm,
			"poses_by_arm":  aps.cfg.PosesByArm,
			"as_json":       string(jsonData),
		}, nil
	}
	return nil, fmt.Errorf("unknown command %v", cmd)
}

func (aps *ArmPositionSaver) SetPosition(ctx context.Context, position uint32, extra map[string]interface{}) error {
	switch position {
	case 0:
		aps.switchPosition = position
		return nil
	case 1:
		aps.switchPosition = position
		err := aps.saveCurrentPosition(ctx)
		// go back to idle once done
		aps.switchPosition = 0
		return err
	case 2:
		aps.switchPosition = position
		err := aps.goToSavePosition(ctx)
		// go back to idle once done
		aps.switchPosition = 0
		return err
	default:
		return fmt.Errorf("bad position: %d", position)
	}
}

func (aps *ArmPositionSaver) GetPosition(ctx context.Context, extra map[string]interface{}) (uint32, error) {
	return aps.switchPosition, nil
}

func (aps *ArmPositionSaver) GetNumberOfPositions(ctx context.Context, extra map[string]interface{}) (uint32, []string, error) {
	return 3, []string{"idle", "update config", "go to"}, nil
}

func (aps *ArmPositionSaver) multiArm() bool {
	return len(aps.arms) > 1
}

func (aps *ArmPositionSaver) saveCurrentPosition(ctx context.Context) error {
	newConfig := utils.AttributeMap{
		"arm":             aps.cfg.Arm, // written back in the same form (string or list) it was configured
		"motion":          aps.cfg.Motion,
		"vision_services": aps.cfg.VisionServices,
		"constraints":     aps.cfg.Constraints,
		"extra":           aps.cfg.Extra,
	}
	if aps.cfg.Sequential {
		newConfig["sequential"] = true
	}
	if aps.cfg.MaxSpeedDegsPerSec > 0 {
		newConfig["max_speed_degs_per_sec"] = aps.cfg.MaxSpeedDegsPerSec
	}
	if aps.cfg.MaxAccelerationDegsPerSec2 > 0 {
		newConfig["max_acceleration_degs_per_sec2"] = aps.cfg.MaxAccelerationDegsPerSec2
	}

	if !aps.multiArm() {
		if aps.cfg.Motion == "" {
			inputs, err := aps.arms[0].JointPositions(ctx, nil)
			if err != nil {
				return err
			}

			newConfig["joints"] = inputs
		} else {
			p, err := aps.fsSvc.GetPose(ctx, aps.armNames[0], "world", nil, nil)
			if err != nil {
				return err
			}
			newConfig["point"] = p.Pose().Point()
			newConfig["orientation"] = p.Pose().Orientation().OrientationVectorDegrees()
		}
		return vmodutils.UpdateComponentCloudAttributesFromModuleEnv(ctx, aps.name, newConfig, aps.logger)
	}

	if aps.cfg.Motion == "" {
		jointsByArm := map[string]any{}
		for i, a := range aps.arms {
			inputs, err := a.JointPositions(ctx, nil)
			if err != nil {
				return fmt.Errorf("arm %s: %w", aps.armNames[i], err)
			}
			jointsByArm[aps.armNames[i]] = inputs
		}
		newConfig["joints_by_arm"] = jointsByArm
	} else {
		posesByArm := map[string]any{}
		for _, n := range aps.armNames {
			p, err := aps.fsSvc.GetPose(ctx, n, "world", nil, nil)
			if err != nil {
				return fmt.Errorf("arm %s: %w", n, err)
			}
			posesByArm[n] = map[string]any{
				"point":       p.Pose().Point(),
				"orientation": p.Pose().Orientation().OrientationVectorDegrees(),
			}
		}
		newConfig["poses_by_arm"] = posesByArm
	}

	return vmodutils.UpdateComponentCloudAttributesFromModuleEnv(ctx, aps.name, newConfig, aps.logger)
}

func (aps *ArmPositionSaver) goToSavePosition(ctx context.Context) error {
	if aps.multiArm() {
		return aps.goToSavePositionMulti(ctx)
	}

	armName := aps.armNames[0]
	if len(aps.cfg.Joints) > 0 {
		if aps.motion != nil {
			goal := referenceframe.FrameSystemInputs{armName: floatsToInputs(aps.cfg.Joints)}
			return goToPositionUsingJointToJointMotion(ctx, goal, armName, aps.motion, aps.visionServices, aps.fsSvc, aps.cfg.Extra, aps.cfg.Constraints, aps.logger)
		} else {
			return goToPositionUsingMoveToJointPositions(ctx, aps.cfg.Joints, aps.arms[0], aps.cfg.moveOptions(), aps.cfg.Extra, aps.logger)
		}
	}

	if aps.motion != nil {
		return goToPositionUsingCartesianMotion(ctx, aps.cfg.Point, aps.cfg.Orientation, aps.motion, aps.visionServices, aps.fsSvc, armName, aps.cfg.Extra, aps.cfg.Constraints, aps.logger)
	}

	return fmt.Errorf("need to configure where to go")
}

func (aps *ArmPositionSaver) goToSavePositionMulti(ctx context.Context) error {
	if len(aps.cfg.JointsByArm) > 0 {
		if aps.motion != nil {
			// one plan that moves every arm together
			goal := referenceframe.FrameSystemInputs{}
			for name, joints := range aps.cfg.JointsByArm {
				goal[name] = floatsToInputs(joints)
			}
			return goToPositionUsingJointToJointMotion(ctx, goal, aps.armNames[0], aps.motion, aps.visionServices, aps.fsSvc, aps.cfg.Extra, aps.cfg.Constraints, aps.logger)
		}

		if aps.cfg.Sequential {
			for i, a := range aps.arms {
				joints, ok := aps.cfg.JointsByArm[aps.armNames[i]]
				if !ok {
					continue
				}
				if err := goToPositionUsingMoveToJointPositions(ctx, joints, a, aps.cfg.moveOptions(), aps.cfg.Extra, aps.logger); err != nil {
					return fmt.Errorf("arm %s: %w", aps.armNames[i], err)
				}
			}
			return nil
		}

		// no motion service: move every arm at the same time
		var wg sync.WaitGroup
		errs := make([]error, len(aps.arms))
		for i, a := range aps.arms {
			joints, ok := aps.cfg.JointsByArm[aps.armNames[i]]
			if !ok {
				continue
			}
			wg.Add(1)
			go func(i int, a arm.Arm, joints []float64) {
				defer wg.Done()
				if err := goToPositionUsingMoveToJointPositions(ctx, joints, a, aps.cfg.moveOptions(), aps.cfg.Extra, aps.logger); err != nil {
					errs[i] = fmt.Errorf("arm %s: %w", aps.armNames[i], err)
				}
			}(i, a, joints)
		}
		wg.Wait()
		return errors.Join(errs...)
	}

	if len(aps.cfg.PosesByArm) > 0 && aps.motion != nil {
		return aps.goToPosesUsingCartesianMotion(ctx)
	}

	return fmt.Errorf("need to configure where to go")
}

// goToPosesUsingCartesianMotion plans one motion that brings every arm in poses_by_arm to its saved pose.
func (aps *ArmPositionSaver) goToPosesUsingCartesianMotion(ctx context.Context) error {
	allClose := true
	poses := map[string]any{}
	for name, ap := range aps.cfg.PosesByArm {
		current, err := aps.fsSvc.GetPose(ctx, name, referenceframe.World, nil, nil)
		if err != nil {
			return err
		}
		o := ap.Orientation
		linearDelta := current.Pose().Point().Distance(ap.Point)
		orientationDelta := spatialmath.QuatToR3AA(spatialmath.OrientationBetween(current.Pose().Orientation(), &o).Quaternion()).Norm2()
		if linearDelta >= .1 || orientationDelta >= .01 {
			allClose = false
		}

		pif := referenceframe.NewPoseInFrame(referenceframe.World, spatialmath.NewPose(ap.Point, &o))
		poseMap, err := toJSONMap(referenceframe.PoseInFrameToProtobuf(pif))
		if err != nil {
			return err
		}
		poses[name] = poseMap
	}
	if allClose {
		aps.logger.Debugf("all arms close enough, not moving")
		return nil
	}

	if aps.cfg.Extra[extraParamsKeyGoalState] != nil {
		return ErrCannotSpecifyGoalStateInExtra
	}

	worldState, err := buildWorldStateWithObstacles(ctx, aps.visionServices)
	if err != nil {
		return err
	}

	extra := make(map[string]any, len(aps.cfg.Extra)+1)
	for k, v := range aps.cfg.Extra {
		extra[k] = v
	}
	extra[extraParamsKeyGoalState] = map[string]any{"poses": poses}

	done, err := aps.motion.Move(ctx, motion.MoveReq{
		ComponentName: aps.armNames[0],
		WorldState:    worldState,
		Constraints:   aps.cfg.Constraints,
		Extra:         extra,
	})
	if err != nil {
		return err
	}
	if !done {
		return fmt.Errorf("move didn't finish")
	}
	return nil
}

func toJSONMap(v any) (map[string]any, error) {
	b, err := json.Marshal(v)
	if err != nil {
		return nil, err
	}
	m := map[string]any{}
	if err := json.Unmarshal(b, &m); err != nil {
		return nil, err
	}
	return m, nil
}
