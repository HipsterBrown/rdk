package jointgroup

import (
	"context"

	commonpb "go.viam.com/api/common/v1"
	pb "go.viam.com/api/component/jointgroup/v1"

	rdkgrpc "go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/operation"
	"go.viam.com/rdk/protoutils"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/robot/framesystem"
)

// serviceServer implements the JointGroupService from joint_group.proto. The embedded
// UnimplementedJointGroupServiceServer answers MoveThroughJointPositionsStreamed with Unimplemented.
type serviceServer struct {
	pb.UnimplementedJointGroupServiceServer
	coll   resource.APIResourceGetter[JointGroup]
	logger logging.Logger
}

// NewRPCServiceServer constructs a joint group gRPC service server.
// It is intentionally untyped to prevent use outside of tests.
func NewRPCServiceServer(coll resource.APIResourceGetter[JointGroup], logger logging.Logger) interface{} {
	return &serviceServer{coll: coll, logger: logger.Sublogger("joint_group_server")}
}

// GetJointPositions returns the position of every joint in the group.
func (s *serviceServer) GetJointPositions(
	ctx context.Context, req *pb.GetJointPositionsRequest,
) (*pb.GetJointPositionsResponse, error) {
	jg, err := s.coll.Resource(req.GetName())
	if err != nil {
		return nil, err
	}
	pos, err := jg.JointPositions(ctx, req.Extra.AsMap())
	if err != nil {
		return nil, err
	}
	// A nil model treats every joint as revolute, as the arm server does.
	//nolint:errcheck
	m, _ := jg.Kinematics(ctx)
	jp, err := positionsFromInputs(m, pos)
	if err != nil {
		return nil, err
	}
	return &pb.GetJointPositionsResponse{Positions: jp}, nil
}

// MoveToJointPositions moves every joint in the group to the requested positions.
func (s *serviceServer) MoveToJointPositions(
	ctx context.Context, req *pb.MoveToJointPositionsRequest,
) (*pb.MoveToJointPositionsResponse, error) {
	operation.CancelOtherWithLabel(ctx, req.GetName())
	jg, err := s.coll.Resource(req.GetName())
	if err != nil {
		return nil, err
	}
	//nolint:errcheck
	m, _ := jg.Kinematics(ctx)
	inputs, err := inputsFromPositions(m, req.GetPositions())
	if err != nil {
		return nil, err
	}
	return &pb.MoveToJointPositionsResponse{},
		jg.MoveToJointPositions(ctx, inputs, MoveOptionsFromProtobuf(req.Options), req.Extra.AsMap())
}

// MoveThroughJointPositions moves the group through the requested positions in order.
func (s *serviceServer) MoveThroughJointPositions(
	ctx context.Context, req *pb.MoveThroughJointPositionsRequest,
) (*pb.MoveThroughJointPositionsResponse, error) {
	operation.CancelOtherWithLabel(ctx, req.GetName())
	jg, err := s.coll.Resource(req.GetName())
	if err != nil {
		return nil, err
	}
	//nolint:errcheck
	m, _ := jg.Kinematics(ctx)
	all := make([][]referenceframe.Input, 0, len(req.GetPositions()))
	for _, position := range req.GetPositions() {
		inputs, err := inputsFromPositions(m, position)
		if err != nil {
			return nil, err
		}
		all = append(all, inputs)
	}
	return &pb.MoveThroughJointPositionsResponse{},
		jg.MoveThroughJointPositions(ctx, all, MoveOptionsFromProtobuf(req.Options), req.Extra.AsMap())
}

// Stop stops the group.
func (s *serviceServer) Stop(ctx context.Context, req *pb.StopRequest) (*pb.StopResponse, error) {
	operation.CancelOtherWithLabel(ctx, req.GetName())
	jg, err := s.coll.Resource(req.GetName())
	if err != nil {
		return nil, err
	}
	return &pb.StopResponse{}, jg.Stop(ctx, req.Extra.AsMap())
}

// IsMoving reports whether the group is in motion.
func (s *serviceServer) IsMoving(ctx context.Context, req *pb.IsMovingRequest) (*pb.IsMovingResponse, error) {
	jg, err := s.coll.Resource(req.GetName())
	if err != nil {
		return nil, err
	}
	moving, err := jg.IsMoving(ctx)
	if err != nil {
		return nil, err
	}
	return &pb.IsMovingResponse{IsMoving: moving}, nil
}

// GetKinematics returns the group's kinematics.
func (s *serviceServer) GetKinematics(ctx context.Context, req *commonpb.GetKinematicsRequest) (*commonpb.GetKinematicsResponse, error) {
	jg, err := s.coll.Resource(req.GetName())
	if err != nil {
		return nil, err
	}
	model, err := jg.Kinematics(ctx)
	if err != nil {
		return nil, err
	}
	return referenceframe.KinematicsResponse(model, req), nil
}

// GetGeometries returns the group's geometries in their current configuration.
func (s *serviceServer) GetGeometries(ctx context.Context, req *commonpb.GetGeometriesRequest) (*commonpb.GetGeometriesResponse, error) {
	jg, err := s.coll.Resource(req.GetName())
	if err != nil {
		return nil, err
	}
	geometries, err := framesystem.GeometriesWithFallback(ctx, jg, req.Extra.AsMap())
	if err != nil {
		return nil, err
	}
	return &commonpb.GetGeometriesResponse{Geometries: referenceframe.NewGeometriesToProto(geometries)}, nil
}

// Get3DModels returns the group's 3D models.
func (s *serviceServer) Get3DModels(ctx context.Context, req *commonpb.Get3DModelsRequest) (*commonpb.Get3DModelsResponse, error) {
	jg, err := s.coll.Resource(req.GetName())
	if err != nil {
		return nil, err
	}
	models, err := jg.Get3DModels(ctx, req.Extra.AsMap())
	if err != nil && !rdkgrpc.IsUnimplementedError(err) {
		return nil, err
	}
	if len(models) == 0 {
		// a group with no table of its own serves the visual meshes its model carries
		if model, kerr := jg.Kinematics(ctx); kerr == nil {
			if fromModel := referenceframe.VisualMeshes(model); len(fromModel) > 0 {
				return &commonpb.Get3DModelsResponse{Models: fromModel}, nil
			}
		}
		if err != nil {
			return nil, err
		}
	}
	return &commonpb.Get3DModelsResponse{Models: models}, nil
}

// DoCommand receives arbitrary commands.
func (s *serviceServer) DoCommand(ctx context.Context, req *commonpb.DoCommandRequest) (*commonpb.DoCommandResponse, error) {
	jg, err := s.coll.Resource(req.GetName())
	if err != nil {
		return nil, err
	}
	return protoutils.DoFromResourceServer(ctx, jg, req)
}

// GetStatus returns the status of the group.
func (s *serviceServer) GetStatus(ctx context.Context, req *commonpb.GetStatusRequest) (*commonpb.GetStatusResponse, error) {
	jg, err := s.coll.Resource(req.GetName())
	if err != nil {
		return nil, err
	}
	return protoutils.GetStatusFromResourceServer(ctx, jg, req)
}
