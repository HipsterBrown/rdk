// Package jointgroup defines a joint group: a jointed chain with no end effector of its own, such as a
// humanoid's head, torso or legs, or a pan-tilt camera mount. Joints are addressed by position, in the
// order the group's kinematic model lists them. This is a prototype of rdk:component:joint_group.
package jointgroup

import (
	"context"

	commonpb "go.viam.com/api/common/v1"
	armpb "go.viam.com/api/component/arm/v1"
	pb "go.viam.com/api/component/jointgroup/v1"

	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/robot/framesystem"
	"go.viam.com/rdk/utils"
)

func init() {
	resource.RegisterAPI(API, resource.APIRegistration[JointGroup]{
		RPCServiceServerConstructor: NewRPCServiceServer,
		RPCServiceHandler:           pb.RegisterJointGroupServiceHandlerFromEndpoint,
		RPCServiceDesc:              &pb.JointGroupService_ServiceDesc,
		RPCClient:                   NewClientFromConn,
	})
	resource.RegisterKinematicAPI(API)
}

// SubtypeName is a constant that identifies the component resource API string "joint_group".
const SubtypeName = "joint_group"

// API is a variable that identifies the component resource API.
var API = resource.APINamespaceRDK.WithComponentType(SubtypeName)

// Named is a helper for getting the named JointGroup's typed resource name.
func Named(name string) resource.Name {
	return resource.NewName(API, name)
}

// A JointGroup is a jointed chain that is moved in joint space only. Positions are one input per
// joint, in the order of the group's kinematic model: radians for revolute joints, mm for prismatic.
type JointGroup interface {
	resource.Resource
	resource.Shaped
	resource.Actuator
	framesystem.InputEnabled

	// JointPositions returns the current position of every joint.
	JointPositions(ctx context.Context, extra map[string]interface{}) ([]referenceframe.Input, error)

	// MoveToJointPositions moves every joint to the given positions, obeying options when given.
	// This will block until done or a new operation cancels this one.
	MoveToJointPositions(
		ctx context.Context, positions []referenceframe.Input, options *MoveOptions, extra map[string]interface{},
	) error

	// MoveThroughJointPositions moves the group through the given positions in order, obeying options
	// when given. This will block until done or a new operation cancels this one.
	MoveThroughJointPositions(
		ctx context.Context, positions [][]referenceframe.Input, options *MoveOptions, extra map[string]interface{},
	) error

	// Get3DModels returns the 3D models of the group.
	Get3DModels(ctx context.Context, extra map[string]interface{}) (map[string]*commonpb.Mesh, error)
}

// FromProvider is a helper for getting the named joint group from a resource Provider (collection of
// Dependencies or a Robot).
func FromProvider(provider resource.Provider, name string) (JointGroup, error) {
	return resource.FromProvider[JointGroup](provider, Named(name))
}

// inputsFromPositions converts wire positions (degrees for revolute joints, mm for prismatic) to
// inputs. Both messages are a list of values, so arm's conversion does the per-joint work; a nil
// model treats every joint as revolute.
func inputsFromPositions(m referenceframe.Model, jp *pb.JointPositions) ([]referenceframe.Input, error) {
	return referenceframe.InputsFromJointPositions(m, &armpb.JointPositions{Values: jp.GetValues()})
}

// positionsFromInputs converts inputs to wire positions; see inputsFromPositions.
func positionsFromInputs(m referenceframe.Model, inputs []referenceframe.Input) (*pb.JointPositions, error) {
	jp, err := referenceframe.JointPositionsFromInputs(m, inputs)
	if err != nil {
		return nil, err
	}
	return &pb.JointPositions{Values: jp.GetValues()}, nil
}

// MoveOptions sets limits for a joint group motion. It mirrors arm's MoveOptions without the TCP speed
// limit, which the joint group proto does not have. Like arm's, it holds radians and converts every
// value as degrees on the wire, prismatic joints included.
type MoveOptions struct {
	// MaxVelRads and MaxAccRads cap every joint. Zero means unset.
	MaxVelRads, MaxAccRads float64
	// MaxVelRadsJoints contains per-joint maximum velocity in radians per second.
	MaxVelRadsJoints []float64
	// MaxAccRadsJoints contains per-joint maximum acceleration in radians per second squared.
	MaxAccRadsJoints []float64
}

// MoveOptionsFromProtobuf converts a pb.MoveOptions (degrees) to a MoveOptions (radians). It returns
// nil for nil.
func MoveOptionsFromProtobuf(protobuf *pb.MoveOptions) *MoveOptions {
	if protobuf == nil {
		return nil
	}
	// The proto says the scalars are ignored when the per-joint lists are set. This layer only
	// translates; enforcing that is up to the implementation, as for arm.
	return &MoveOptions{
		MaxVelRads:       utils.DegToRad(protobuf.GetMaxVelDegsPerSec()),
		MaxAccRads:       utils.DegToRad(protobuf.GetMaxAccDegsPerSec2()),
		MaxVelRadsJoints: degsToRads(protobuf.MaxVelDegsPerSecJoints),
		MaxAccRadsJoints: degsToRads(protobuf.MaxAccDegsPerSec2Joints),
	}
}

// ToProtobuf converts a MoveOptions (radians) to a pb.MoveOptions (degrees). It returns nil for a nil
// receiver, so callers can pass optional options straight through.
func (opts *MoveOptions) ToProtobuf() *pb.MoveOptions {
	if opts == nil {
		return nil
	}
	vel := utils.RadToDeg(opts.MaxVelRads)
	acc := utils.RadToDeg(opts.MaxAccRads)
	return &pb.MoveOptions{
		MaxVelDegsPerSec:        &vel,
		MaxAccDegsPerSec2:       &acc,
		MaxVelDegsPerSecJoints:  radsToDegs(opts.MaxVelRadsJoints),
		MaxAccDegsPerSec2Joints: radsToDegs(opts.MaxAccRadsJoints),
	}
}

// degsToRads converts each value; an empty list stays nil, as in arm's MoveOptionsFromProtobuf.
func degsToRads(degs []float64) []float64 {
	if len(degs) == 0 {
		return nil
	}
	out := make([]float64, len(degs))
	for i, d := range degs {
		out[i] = utils.DegToRad(d)
	}
	return out
}

// radsToDegs converts each value; an empty list stays nil, as in arm's ToProtobuf.
func radsToDegs(rads []float64) []float64 {
	if len(rads) == 0 {
		return nil
	}
	out := make([]float64, len(rads))
	for i, r := range rads {
		out[i] = utils.RadToDeg(r)
	}
	return out
}
