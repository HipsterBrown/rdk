package jointgroup

import (
	"context"
	"sync"

	commonpb "go.viam.com/api/common/v1"
	pb "go.viam.com/api/component/jointgroup/v1"
	"go.viam.com/utils/protoutils"
	"go.viam.com/utils/rpc"

	"go.viam.com/rdk/logging"
	rprotoutils "go.viam.com/rdk/protoutils"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

// client implements JointGroupServiceClient.
type client struct {
	resource.Named
	resource.TriviallyCloseable
	name   string
	client pb.JointGroupServiceClient
	logger logging.Logger

	mu    sync.Mutex
	model referenceframe.Model
}

// NewClientFromConn constructs a new Client from connection passed in.
func NewClientFromConn(
	ctx context.Context,
	conn rpc.ClientConn,
	remoteName string,
	name resource.Name,
	logger logging.Logger,
) (JointGroup, error) {
	return &client{
		Named:  name.PrependRemote(remoteName).AsNamed(),
		name:   name.Name,
		client: pb.NewJointGroupServiceClient(conn),
		logger: logger,
	}, nil
}

// Reconfigure invalidates the cached model, for when a modular group rebuilds.
func (c *client) Reconfigure(ctx context.Context, deps resource.Dependencies, conf resource.Config) error {
	c.mu.Lock()
	c.model = nil
	c.mu.Unlock()
	return nil
}

// kinematicsOrWarn returns the group's model, or nil after a warning, in which case every joint is
// treated as revolute, as arm's client does.
func (c *client) kinematicsOrWarn(ctx context.Context) referenceframe.Model {
	m, err := c.Kinematics(ctx)
	if err != nil {
		c.logger.CWarnw(ctx,
			"error getting model for joint group; making the assumption that joints are revolute and that their positions are in degrees",
			"err", err)
		return nil
	}
	return m
}

func (c *client) JointPositions(ctx context.Context, extra map[string]interface{}) ([]referenceframe.Input, error) {
	ext, err := protoutils.StructToStructPb(extra)
	if err != nil {
		return nil, err
	}
	resp, err := c.client.GetJointPositions(ctx, &pb.GetJointPositionsRequest{Name: c.name, Extra: ext})
	if err != nil {
		return nil, err
	}
	return inputsFromPositions(c.kinematicsOrWarn(ctx), resp.GetPositions())
}

// prototype: unlike arm, the client does not check joint limits before moving.
func (c *client) MoveToJointPositions(
	ctx context.Context, positions []referenceframe.Input, options *MoveOptions, extra map[string]interface{},
) error {
	ext, err := protoutils.StructToStructPb(extra)
	if err != nil {
		return err
	}
	jp, err := positionsFromInputs(c.kinematicsOrWarn(ctx), positions)
	if err != nil {
		return err
	}
	_, err = c.client.MoveToJointPositions(ctx, &pb.MoveToJointPositionsRequest{
		Name:      c.name,
		Positions: jp,
		Options:   options.ToProtobuf(),
		Extra:     ext,
	})
	return err
}

func (c *client) MoveThroughJointPositions(
	ctx context.Context, positions [][]referenceframe.Input, options *MoveOptions, extra map[string]interface{},
) error {
	ext, err := protoutils.StructToStructPb(extra)
	if err != nil {
		return err
	}
	m := c.kinematicsOrWarn(ctx)
	all := make([]*pb.JointPositions, 0, len(positions))
	for _, position := range positions {
		jp, err := positionsFromInputs(m, position)
		if err != nil {
			return err
		}
		all = append(all, jp)
	}
	_, err = c.client.MoveThroughJointPositions(ctx, &pb.MoveThroughJointPositionsRequest{
		Name:      c.name,
		Positions: all,
		Options:   options.ToProtobuf(),
		Extra:     ext,
	})
	return err
}

func (c *client) Stop(ctx context.Context, extra map[string]interface{}) error {
	ext, err := protoutils.StructToStructPb(extra)
	if err != nil {
		return err
	}
	_, err = c.client.Stop(ctx, &pb.StopRequest{Name: c.name, Extra: ext})
	return err
}

func (c *client) IsMoving(ctx context.Context) (bool, error) {
	resp, err := c.client.IsMoving(ctx, &pb.IsMovingRequest{Name: c.name})
	if err != nil {
		return false, err
	}
	return resp.IsMoving, nil
}

func (c *client) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	c.mu.Lock()
	defer c.mu.Unlock()

	// Cache the model after building it once.
	if c.model == nil {
		resp, err := c.client.GetKinematics(ctx, referenceframe.KinematicsRequest(c.name))
		if err != nil {
			return nil, err
		}
		model, err := referenceframe.KinematicModelFromProtobuf(c.name, resp)
		if err != nil {
			return nil, err
		}
		c.model = model
	}
	return c.model, nil
}

func (c *client) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return c.JointPositions(ctx, nil)
}

func (c *client) GoToInputs(ctx context.Context, inputSteps ...[]referenceframe.Input) error {
	return c.MoveThroughJointPositions(ctx, inputSteps, nil, nil)
}

func (c *client) Geometries(ctx context.Context, extra map[string]interface{}) ([]spatialmath.Geometry, error) {
	ext, err := protoutils.StructToStructPb(extra)
	if err != nil {
		return nil, err
	}
	resp, err := c.client.GetGeometries(ctx, &commonpb.GetGeometriesRequest{Name: c.name, Extra: ext})
	if err != nil {
		return nil, err
	}
	return referenceframe.NewGeometriesFromProto(resp.GetGeometries())
}

func (c *client) Get3DModels(ctx context.Context, extra map[string]interface{}) (map[string]*commonpb.Mesh, error) {
	ext, err := protoutils.StructToStructPb(extra)
	if err != nil {
		return nil, err
	}
	resp, err := c.client.Get3DModels(ctx, &commonpb.Get3DModelsRequest{Name: c.name, Extra: ext})
	if err != nil {
		return nil, err
	}
	return resp.Models, nil
}

func (c *client) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	return rprotoutils.DoFromResourceClient(ctx, c.client, c.name, cmd)
}

func (c *client) Status(ctx context.Context) (map[string]interface{}, error) {
	return rprotoutils.GetStatusFromResourceClient(ctx, c.client, c.name)
}
