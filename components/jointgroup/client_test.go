package jointgroup_test

import (
	"context"
	"math"
	"net"
	"os"
	"path/filepath"
	"testing"

	pb "go.viam.com/api/component/jointgroup/v1"
	"go.viam.com/test"
	"go.viam.com/utils/rpc"

	"go.viam.com/rdk/components/jointgroup"
	"go.viam.com/rdk/components/jointgroup/fake"
	viamgrpc "go.viam.com/rdk/grpc"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/testutils"
	"go.viam.com/rdk/utils"
)

// panSlideJSON is a pan joint (revolute, degrees on the wire) then a slide (prismatic, mm on the wire).
const panSlideJSON = `{
  "name": "pan_slide",
  "kinematic_param_type": "SVA",
  "links": [
    {"id": "base", "parent": "world"},
    {"id": "carriage", "parent": "pan"},
    {"id": "end", "parent": "slide"}
  ],
  "joints": [
    {"id": "pan", "type": "revolute", "parent": "base", "axis": {"x": 0, "y": 0, "z": 1}, "min": -360, "max": 360},
    {"id": "slide", "type": "prismatic", "parent": "carriage", "axis": {"x": 1, "y": 0, "z": 0}, "min": -200, "max": 200}
  ]
}`

// recordingGroup wraps a fake to capture what the server hands the implementation.
type recordingGroup struct {
	jointgroup.JointGroup
	options *jointgroup.MoveOptions
	extra   map[string]interface{}
}

func (r *recordingGroup) MoveToJointPositions(
	ctx context.Context, positions []referenceframe.Input, options *jointgroup.MoveOptions, extra map[string]interface{},
) error {
	r.options, r.extra = options, extra
	return r.JointGroup.MoveToJointPositions(ctx, positions, options, extra)
}

func (r *recordingGroup) MoveThroughJointPositions(
	ctx context.Context, positions [][]referenceframe.Input, options *jointgroup.MoveOptions, extra map[string]interface{},
) error {
	r.options, r.extra = options, extra
	return r.JointGroup.MoveThroughJointPositions(ctx, positions, options, extra)
}

func (r *recordingGroup) DoCommand(ctx context.Context, cmd map[string]interface{}) (map[string]interface{}, error) {
	return testutils.EchoFunc(ctx, cmd)
}

func TestClient(t *testing.T) {
	ctx := context.Background()
	logger := logging.NewTestLogger(t)

	modelPath := filepath.Join(t.TempDir(), "pan_slide.json")
	test.That(t, os.WriteFile(modelPath, []byte(panSlideJSON), 0o600), test.ShouldBeNil)
	g, err := fake.NewJointGroup(ctx, nil, resource.Config{
		Name:                "pt",
		API:                 jointgroup.API,
		Model:               fake.Model,
		ConvertedAttributes: &fake.Config{ModelFilePath: modelPath},
	}, logger)
	test.That(t, err, test.ShouldBeNil)
	group := &recordingGroup{JointGroup: g}

	//nolint: noctx
	listener, err := net.Listen("tcp", "localhost:0")
	test.That(t, err, test.ShouldBeNil)
	rpcServer, err := rpc.NewServer(logger, rpc.WithUnauthenticated())
	test.That(t, err, test.ShouldBeNil)
	coll, err := resource.NewAPIResourceCollection(jointgroup.API, map[resource.Name]jointgroup.JointGroup{
		jointgroup.Named("pt"): group,
	})
	test.That(t, err, test.ShouldBeNil)
	resourceAPI, ok, err := resource.LookupAPIRegistration[jointgroup.JointGroup](jointgroup.API)
	test.That(t, err, test.ShouldBeNil)
	test.That(t, ok, test.ShouldBeTrue)
	test.That(t, resourceAPI.RegisterRPCService(ctx, rpcServer, coll, logger), test.ShouldBeNil)
	go rpcServer.Serve(listener)
	defer rpcServer.Stop()

	conn, err := viamgrpc.Dial(ctx, listener.Addr().String(), logger)
	test.That(t, err, test.ShouldBeNil)
	defer conn.Close()
	client, err := jointgroup.NewClientFromConn(ctx, conn, "", jointgroup.Named("pt"), logger)
	test.That(t, err, test.ShouldBeNil)

	t.Run("positions convert by joint type", func(t *testing.T) {
		err := client.MoveToJointPositions(ctx, []referenceframe.Input{math.Pi / 2, 100}, nil, map[string]interface{}{"foo": "bar"})
		test.That(t, err, test.ShouldBeNil)
		test.That(t, group.extra, test.ShouldResemble, map[string]interface{}{"foo": "bar"})

		raw, err := pb.NewJointGroupServiceClient(conn).GetJointPositions(ctx, &pb.GetJointPositionsRequest{Name: "pt"})
		test.That(t, err, test.ShouldBeNil)
		test.That(t, raw.GetPositions().GetValues()[0], test.ShouldAlmostEqual, 90)
		test.That(t, raw.GetPositions().GetValues()[1], test.ShouldAlmostEqual, 100)

		inputs, err := client.CurrentInputs(ctx)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, inputs[0], test.ShouldAlmostEqual, math.Pi/2)
		test.That(t, inputs[1], test.ShouldAlmostEqual, 100)
	})

	t.Run("GoToInputs moves through every step", func(t *testing.T) {
		test.That(t, client.GoToInputs(ctx, []referenceframe.Input{0, 10}, []referenceframe.Input{0.1, 20}), test.ShouldBeNil)
		got, err := g.JointPositions(ctx, nil)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, got[0], test.ShouldAlmostEqual, 0.1)
		test.That(t, got[1], test.ShouldAlmostEqual, 20)
	})

	t.Run("move options round trip", func(t *testing.T) {
		opts := jointgroup.MoveOptions{
			MaxVelRads:       1,
			MaxAccRads:       2,
			MaxVelRadsJoints: []float64{utils.DegToRad(10), utils.DegToRad(20)},
			MaxAccRadsJoints: []float64{utils.DegToRad(40), utils.DegToRad(50)},
		}
		err := client.MoveThroughJointPositions(ctx, [][]referenceframe.Input{{0, 0}}, &opts, nil)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, *group.options, test.ShouldResemble, opts)

		test.That(t, client.MoveToJointPositions(ctx, []referenceframe.Input{0, 0}, nil, nil), test.ShouldBeNil)
		test.That(t, group.options, test.ShouldBeNil)
	})

	t.Run("pass-through RPCs", func(t *testing.T) {
		m, err := client.Kinematics(ctx)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, m.DoF(), test.ShouldHaveLength, 2)

		_, err = client.Geometries(ctx, nil)
		test.That(t, err, test.ShouldBeNil)
		_, err = client.Get3DModels(ctx, nil)
		test.That(t, err, test.ShouldBeNil)

		moving, err := client.IsMoving(ctx)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, moving, test.ShouldBeFalse)
		test.That(t, client.Stop(ctx, nil), test.ShouldBeNil)

		resp, err := client.DoCommand(ctx, testutils.TestCommand)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, resp["command"], test.ShouldEqual, testutils.TestCommand["command"])

		status, err := client.Status(ctx)
		test.That(t, err, test.ShouldBeNil)
		test.That(t, status, test.ShouldBeEmpty)
	})

	t.Run("streamed move is unimplemented", func(t *testing.T) {
		stream, err := pb.NewJointGroupServiceClient(conn).MoveThroughJointPositionsStreamed(ctx)
		test.That(t, err, test.ShouldBeNil)
		_, err = stream.Recv()
		test.That(t, err, test.ShouldNotBeNil)
		test.That(t, err.Error(), test.ShouldContainSubstring, "Unimplemented")
	})
}

// TestMoveOptionsProtobuf checks the MoveOptions conversion both ways: radians in Go, degrees on the
// wire, nil kept as nil.
func TestMoveOptionsProtobuf(t *testing.T) {
	opts := jointgroup.MoveOptions{
		MaxVelRads:       utils.DegToRad(90),
		MaxAccRads:       utils.DegToRad(180),
		MaxVelRadsJoints: []float64{utils.DegToRad(10), utils.DegToRad(20)},
		MaxAccRadsJoints: []float64{utils.DegToRad(40), utils.DegToRad(50)},
	}
	wire := opts.ToProtobuf()
	test.That(t, wire.GetMaxVelDegsPerSec(), test.ShouldAlmostEqual, 90)
	test.That(t, wire.GetMaxAccDegsPerSec2(), test.ShouldAlmostEqual, 180)
	test.That(t, wire.GetMaxVelDegsPerSecJoints()[1], test.ShouldAlmostEqual, 20)
	test.That(t, wire.GetMaxAccDegsPerSec2Joints()[0], test.ShouldAlmostEqual, 40)

	back := jointgroup.MoveOptionsFromProtobuf(wire)
	test.That(t, back.MaxVelRads, test.ShouldAlmostEqual, opts.MaxVelRads)
	test.That(t, back.MaxAccRads, test.ShouldAlmostEqual, opts.MaxAccRads)
	test.That(t, back.MaxVelRadsJoints, test.ShouldHaveLength, 2)
	test.That(t, back.MaxVelRadsJoints[1], test.ShouldAlmostEqual, opts.MaxVelRadsJoints[1])
	test.That(t, back.MaxAccRadsJoints[0], test.ShouldAlmostEqual, opts.MaxAccRadsJoints[0])

	// Unset per-joint lists stay unset, and nil stays nil both ways.
	test.That(t, (&jointgroup.MoveOptions{MaxVelRads: 1}).ToProtobuf().MaxVelDegsPerSecJoints, test.ShouldBeNil)
	var none *jointgroup.MoveOptions
	test.That(t, none.ToProtobuf(), test.ShouldBeNil)
	test.That(t, jointgroup.MoveOptionsFromProtobuf(nil), test.ShouldBeNil)
}
