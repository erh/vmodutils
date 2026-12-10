package touch

import (
	"context"
	"encoding/base64"
	"fmt"
	"math"
	"strconv"
	"strings"
	"sync"
	"time"

	"github.com/golang/geo/r3"
	commonpb "go.viam.com/api/common/v1"
	pb "go.viam.com/api/service/worldstatestore/v1"
	"google.golang.org/protobuf/encoding/protojson"
	"google.golang.org/protobuf/types/known/structpb"

	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/services/worldstatestore"
	"go.viam.com/rdk/spatialmath"
)

// defaultWorldStateStore is the name a world state store gets when it is left unnamed. When the machine
// has one, motion-with-obstacles keeps what its cameras saw there and plans around everything in it.
const defaultWorldStateStore = "world_state_store"

// The cameras only see part of the world at a time, and on the G2 the head turns with the waist, so a move
// can leave the camera looking away from the table it is about to sweep over. With a world state store, each
// voxel the cameras see is written to the store, and stays there while no camera can see that spot. It is
// removed once a camera sees well past it (the thing is gone). Everything else in the store with a shape
// (a table someone added, say) is an obstacle too. The store's world frame is fixed to the base, so if the
// base drives, the stored voxels are off by that much until the cameras look at those spots again.

// obstacleStore keeps a mirror of a world state store, fed by its change stream, and writes this
// service's camera voxels to it.
type obstacleStore struct {
	svc    worldstatestore.Service
	prefix string // uuid prefix of this service's voxels
	logger logging.Logger

	mu     sync.Mutex
	mirror map[string]*commonpb.Transform // by uuid
	ready  bool                           // mirror loaded since the stream last (re)started

	cancel context.CancelFunc
	done   chan struct{}
}

func newObstacleStore(svc worldstatestore.Service, owner string, logger logging.Logger) *obstacleStore {
	ctx, cancel := context.WithCancel(context.Background())
	s := &obstacleStore{
		svc:    svc,
		prefix: "motion-with-obstacles/" + owner + "/",
		logger: logger,
		mirror: map[string]*commonpb.Transform{},
		cancel: cancel,
		done:   make(chan struct{}),
	}
	go s.follow(ctx)
	return s
}

func (s *obstacleStore) close() {
	s.cancel()
	<-s.done
}

// follow keeps the mirror up to date. A stream starts with everything in the store, so each new stream
// starts the mirror over.
func (s *obstacleStore) follow(ctx context.Context) {
	defer close(s.done)
	for ctx.Err() == nil {
		stream, err := s.svc.StreamTransformChanges(ctx, nil)
		if err != nil {
			s.logger.Debugf("world state store stream: %v", err)
			select {
			case <-ctx.Done():
				return
			case <-time.After(time.Second):
			}
			continue
		}
		// Changes may have been missed while there was no stream: load the whole store again before the
		// next use (see load).
		s.mu.Lock()
		s.ready = false
		s.mu.Unlock()
		for {
			ch, err := stream.Next()
			if err != nil {
				break
			}
			if ch.Transform == nil {
				continue
			}
			key := string(ch.Transform.GetUuid())
			switch ch.ChangeType {
			case pb.TransformChangeType_TRANSFORM_CHANGE_TYPE_ADDED:
				s.mu.Lock()
				s.mirror[key] = ch.Transform
				s.mu.Unlock()
			case pb.TransformChangeType_TRANSFORM_CHANGE_TYPE_REMOVED:
				s.mu.Lock()
				delete(s.mirror, key)
				s.mu.Unlock()
			case pb.TransformChangeType_TRANSFORM_CHANGE_TYPE_UPDATED:
				// An update only carries the changed fields; fetch the whole transform.
				t, err := s.svc.GetTransform(ctx, ch.Transform.GetUuid(), nil)
				s.mu.Lock()
				if err == nil && t != nil {
					s.mirror[key] = t
				} else {
					delete(s.mirror, key)
				}
				s.mu.Unlock()
			case pb.TransformChangeType_TRANSFORM_CHANGE_TYPE_UNSPECIFIED:
			}
		}
		select {
		case <-ctx.Done():
			return
		case <-time.After(time.Second):
		}
	}
}

// load reads the whole store into the mirror unless that has been done since the stream (re)started, so a
// move right after a restart or a dropped stream doesn't plan without what the store holds. The stream
// keeps the mirror current after that.
func (s *obstacleStore) load(ctx context.Context) error {
	s.mu.Lock()
	ready := s.ready
	s.mu.Unlock()
	if ready {
		return nil
	}
	uuids, err := s.svc.ListUUIDs(ctx, nil)
	if err != nil {
		return fmt.Errorf("world state store: %w", err)
	}
	fresh := make(map[string]*commonpb.Transform, len(uuids))
	var failed [][]byte
	var lastErr error
	for _, u := range uuids {
		t, err := s.svc.GetTransform(ctx, u, nil)
		if err != nil {
			failed = append(failed, u)
			lastErr = err
			continue
		}
		fresh[string(u)] = t
	}
	if len(failed) > 0 {
		// Fine if they were removed since the list; otherwise the mirror would be missing them.
		now, err := s.svc.ListUUIDs(ctx, nil)
		if err != nil {
			return fmt.Errorf("world state store: %w", err)
		}
		still := map[string]bool{}
		for _, u := range now {
			still[string(u)] = true
		}
		for _, u := range failed {
			if still[string(u)] {
				return fmt.Errorf("world state store: reading %q: %w", u, lastErr)
			}
		}
	}
	s.mu.Lock()
	s.mirror = fresh
	s.ready = true
	s.mu.Unlock()
	return nil
}

func (s *obstacleStore) uuid(k voxelKey) string {
	return fmt.Sprintf("%s%d,%d,%d", s.prefix, k.x, k.y, k.z)
}

func (s *obstacleStore) parseKey(uuid string) (voxelKey, bool) {
	rest, ok := strings.CutPrefix(uuid, s.prefix)
	if !ok {
		return voxelKey{}, false
	}
	parts := strings.Split(rest, ",")
	if len(parts) != 3 {
		return voxelKey{}, false
	}
	var v [3]int64
	for i, p := range parts {
		n, err := strconv.ParseInt(p, 10, 64)
		if err != nil {
			return voxelKey{}, false
		}
		v[i] = n
	}
	return voxelKey{v[0], v[1], v[2]}, true
}

// ours returns this service's voxels in the store.
func (s *obstacleStore) ours() map[voxelKey]voxelCell {
	s.mu.Lock()
	defer s.mu.Unlock()
	out := map[voxelKey]voxelCell{}
	for uuid, t := range s.mirror {
		k, ok := s.parseKey(uuid)
		if !ok {
			continue
		}
		md := t.GetMetadata().AsMap()
		minZ, ok1 := md["min_z"].(float64)
		maxZ, ok2 := md["max_z"].(float64)
		n, _ := md["points"].(float64)
		if !ok1 || !ok2 {
			continue
		}
		out[k] = voxelCell{k: k, n: int(n), minZ: minZ, maxZ: maxZ}
	}
	return out
}

// others returns, in the world frame, the shapes of everything in the store that isn't one of this
// service's voxels.
func (s *obstacleStore) others(ctx context.Context, fsSvc framesystem.Service) []spatialmath.Geometry {
	s.mu.Lock()
	var ts []*commonpb.Transform
	for uuid, t := range s.mirror {
		if strings.HasPrefix(uuid, s.prefix) || t.GetPhysicalObject() == nil {
			continue
		}
		ts = append(ts, t)
	}
	s.mu.Unlock()

	out := []spatialmath.Geometry{}
	for _, t := range ts {
		g, err := referenceframe.NewGeometryFromProto(t.GetPhysicalObject())
		if err != nil {
			s.logger.Debugf("world state store %q: %v", t.GetReferenceFrame(), err)
			continue
		}
		pif := t.GetPoseInObserverFrame()
		frame := pif.GetReferenceFrame()
		if frame == "" {
			frame = referenceframe.World
		}
		pose := spatialmath.NewZeroPose()
		if pif.GetPose() != nil {
			pose = spatialmath.NewPoseFromProtobuf(pif.GetPose())
		}
		if frame != referenceframe.World {
			w, err := fsSvc.TransformPose(ctx, referenceframe.NewPoseInFrame(frame, pose), referenceframe.World, nil)
			if err != nil {
				s.logger.Debugf("world state store %q: %v", t.GetReferenceFrame(), err)
				continue
			}
			pose = w.Pose()
		}
		g = g.Transform(pose)
		if g.Label() == "" {
			g.SetLabel(t.GetReferenceFrame())
		}
		out = append(out, g)
	}
	return out
}

// voxelChanged reports whether a stored voxel no longer matches what the cameras see there.
func voxelChanged(stored voxelCell, now *voxelCell) bool {
	return math.Abs(stored.minZ-now.minZ) > 5 || math.Abs(stored.maxZ-now.maxZ) > 5
}

// sync writes the voxels the cameras see now and removes the ones they see past, in one store call.
func (s *obstacleStore) sync(ctx context.Context, ours map[voxelKey]voxelCell, fresh map[voxelKey]*voxelCell, gone []voxelKey, voxel float64) error {
	var add, remove []interface{}
	var added []*commonpb.Transform
	// uuids go as base64, as in a transform's proto JSON form.
	removeItem := func(k voxelKey) map[string]interface{} {
		return map[string]interface{}{"uuid": base64.StdEncoding.EncodeToString([]byte(s.uuid(k)))}
	}
	for _, k := range gone {
		remove = append(remove, removeItem(k))
	}
	for k, c := range fresh {
		stored, have := ours[k]
		if have && !voxelChanged(stored, c) {
			continue
		}
		if have {
			remove = append(remove, removeItem(k))
		}
		t, err := s.transform(c, voxel)
		if err != nil {
			return err
		}
		item, err := protoToMap(t)
		if err != nil {
			return err
		}
		add = append(add, item)
		added = append(added, t)
	}
	if len(add) == 0 && len(remove) == 0 {
		return nil
	}
	cmd := map[string]interface{}{}
	if len(remove) > 0 {
		cmd["remove"] = remove
	}
	if len(add) > 0 {
		cmd["add"] = add
	}
	if _, err := s.svc.DoCommand(ctx, cmd); err != nil {
		return err
	}
	// Don't wait for the stream to see our own writes.
	s.mu.Lock()
	for _, k := range gone {
		delete(s.mirror, s.uuid(k))
	}
	for _, t := range added {
		s.mirror[string(t.GetUuid())] = t
	}
	s.mu.Unlock()
	return nil
}

func (s *obstacleStore) transform(c *voxelCell, voxel float64) (*commonpb.Transform, error) {
	b, err := cellBox(c, voxel, "")
	if err != nil {
		return nil, err
	}
	center := b.Pose().Point()
	shape := b.Transform(spatialmath.PoseInverse(b.Pose())) // the same box about the origin
	md, err := structpb.NewStruct(map[string]interface{}{"min_z": c.minZ, "max_z": c.maxZ, "points": float64(c.n)})
	if err != nil {
		return nil, err
	}
	name := s.uuid(c.k)
	return &commonpb.Transform{
		ReferenceFrame: name,
		PoseInObserverFrame: referenceframe.PoseInFrameToProtobuf(
			referenceframe.NewPoseInFrame(referenceframe.World, spatialmath.NewPoseFromPoint(center))),
		PhysicalObject: shape.ToProtobuf(),
		Uuid:           []byte(name),
		Metadata:       md,
	}, nil
}

func protoToMap(t *commonpb.Transform) (map[string]interface{}, error) {
	b, err := protojson.Marshal(t)
	if err != nil {
		return nil, err
	}
	st := &structpb.Struct{}
	if err := protojson.Unmarshal(b, st); err != nil {
		return nil, err
	}
	return st.AsMap(), nil
}

// rememberObstacles updates the store with what the cameras see now (only the voxels keep accepts, if
// given) and returns the stored voxels to plan around that the cameras can't see now.
func (s *obstacleStore) rememberObstacles(
	ctx context.Context, seen map[voxelKey]*voxelCell, minPoints int, voxel float64, views []camView, keep func(r3.Vector) bool,
) ([]voxelCell, error) {
	if err := s.load(ctx); err != nil {
		return nil, err
	}
	ours := s.ours()
	var remembered []voxelCell
	var gone []voxelKey
	for k, c := range ours {
		// Seen now with enough points: the fresh voxel replaces it below. A spot with only a stray
		// point or two now still counts as unseen.
		if now, ok := seen[k]; ok && now.n >= minPoints {
			continue
		}
		center := cellCenter(c, voxel)
		past := false
		for _, v := range views {
			if v.seesThrough(center) {
				past = true
				break
			}
		}
		if past {
			gone = append(gone, k)
			continue
		}
		remembered = append(remembered, c)
	}
	fresh := map[voxelKey]*voxelCell{}
	for k, c := range seen {
		if c.n >= minPoints && (keep == nil || keep(cellCenter(*c, voxel))) {
			fresh[k] = c
		}
	}
	if err := s.sync(ctx, ours, fresh, gone, voxel); err != nil {
		// What was read is still right to plan around; the next move tries the write again.
		s.logger.Warnf("couldn't update the world state store: %v", err)
		s.mu.Lock()
		s.ready = false
		s.mu.Unlock()
	}
	return remembered, nil
}
