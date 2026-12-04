// Package fake implements a fake joint group.
package fake

import (
	"context"
	"sync"

	commonpb "go.viam.com/api/common/v1"

	"go.viam.com/rdk/components/arm/kinematics"
	"go.viam.com/rdk/components/jointgroup"
	"go.viam.com/rdk/logging"
	"go.viam.com/rdk/referenceframe"
	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/spatialmath"
)

// Model is the name used to refer to the fake joint group model.
var Model = resource.DefaultModelFamily.WithModel("fake")

// Config is used for converting config attributes.
type Config struct {
	ModelFilePath string `json:"model-path,omitempty"`
}

// Validate accepts any config. A model-path that does not load fails construction instead, which
// leaves the group unavailable.
func (conf *Config) Validate(path string) ([]string, []string, error) {
	return nil, nil, nil
}

func init() {
	resource.RegisterComponent(jointgroup.API, Model, resource.Registration[jointgroup.JointGroup, *Config]{
		Constructor: NewJointGroup,
	})
}

// JointGroup is a fake joint group that moves instantly to whatever it is told.
type JointGroup struct {
	resource.Named
	resource.TriviallyCloseable

	mu     sync.RWMutex
	model  referenceframe.Model
	joints []referenceframe.Input
}

// NewJointGroup returns a fake joint group built from model-path, or from arm's 1-DoF fake kinematics.
func NewJointGroup(
	ctx context.Context, deps resource.Dependencies, conf resource.Config, logger logging.Logger,
) (jointgroup.JointGroup, error) {
	newConf, err := resource.NativeConfig[*Config](conf)
	if err != nil {
		return nil, err
	}
	var model referenceframe.Model
	if newConf.ModelFilePath != "" {
		model, err = referenceframe.KinematicModelFromFile(newConf.ModelFilePath, conf.Name)
	} else {
		model, err = kinematics.ModelFromName(kinematics.Fake, conf.Name)
	}
	if err != nil {
		return nil, err
	}
	return &JointGroup{
		Named:  conf.ResourceName().AsNamed(),
		model:  model,
		joints: make([]referenceframe.Input, len(model.DoF())),
	}, nil
}

// JointPositions returns the joints.
func (g *JointGroup) JointPositions(ctx context.Context, extra map[string]interface{}) ([]referenceframe.Input, error) {
	g.mu.RLock()
	defer g.mu.RUnlock()
	return append([]referenceframe.Input(nil), g.joints...), nil
}

// MoveToJointPositions sets the joints after checking them against the model.
func (g *JointGroup) MoveToJointPositions(
	ctx context.Context, joints []referenceframe.Input, _ *jointgroup.MoveOptions, _ map[string]interface{},
) error {
	g.mu.Lock()
	defer g.mu.Unlock()
	if _, err := g.model.Transform(joints); err != nil {
		return err
	}
	copy(g.joints, joints)
	return nil
}

// MoveThroughJointPositions sets the joints to each position in turn.
func (g *JointGroup) MoveThroughJointPositions(
	ctx context.Context, positions [][]referenceframe.Input, options *jointgroup.MoveOptions, extra map[string]interface{},
) error {
	for _, goal := range positions {
		if err := g.MoveToJointPositions(ctx, goal, options, extra); err != nil {
			return err
		}
	}
	return nil
}

// Stop does nothing.
func (g *JointGroup) Stop(ctx context.Context, extra map[string]interface{}) error {
	return nil
}

// IsMoving is always false.
func (g *JointGroup) IsMoving(ctx context.Context) (bool, error) {
	return false, nil
}

// Kinematics returns the model.
func (g *JointGroup) Kinematics(ctx context.Context) (referenceframe.Model, error) {
	g.mu.RLock()
	defer g.mu.RUnlock()
	return g.model, nil
}

// CurrentInputs returns the joints.
func (g *JointGroup) CurrentInputs(ctx context.Context) ([]referenceframe.Input, error) {
	return g.JointPositions(ctx, nil)
}

// GoToInputs moves through the given inputs.
func (g *JointGroup) GoToInputs(ctx context.Context, inputSteps ...[]referenceframe.Input) error {
	return g.MoveThroughJointPositions(ctx, inputSteps, nil, nil)
}

// Geometries returns the model's geometries at the current joints.
func (g *JointGroup) Geometries(ctx context.Context, extra map[string]interface{}) ([]spatialmath.Geometry, error) {
	g.mu.RLock()
	defer g.mu.RUnlock()
	gif, err := g.model.Geometries(g.joints)
	if err != nil {
		return nil, err
	}
	return gif.Geometries(), nil
}

// Get3DModels returns no models.
func (g *JointGroup) Get3DModels(ctx context.Context, extra map[string]interface{}) (map[string]*commonpb.Mesh, error) {
	return map[string]*commonpb.Mesh{}, nil
}
