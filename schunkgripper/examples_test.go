package schunkgripper

import (
	"encoding/json"
	"os"
	"path/filepath"
	"testing"

	"go.viam.com/rdk/resource"
	"go.viam.com/rdk/utils"
)

// TestExamplesParseAndValidate reads each config in examples/ the way
// viam-server does, so the README's examples stay valid.
func TestExamplesParseAndValidate(t *testing.T) {
	files, err := filepath.Glob("../examples/*.json")
	if err != nil || len(files) == 0 {
		t.Fatalf("no examples found: %v", err)
	}
	for _, file := range files {
		t.Run(filepath.Base(file), func(t *testing.T) {
			raw, err := os.ReadFile(file)
			if err != nil {
				t.Fatal(err)
			}
			var component struct {
				Model      string             `json:"model"`
				Attributes utils.AttributeMap `json:"attributes"`
			}
			if err := json.Unmarshal(raw, &component); err != nil {
				t.Fatal(err)
			}
			if component.Model != Model.String() {
				t.Fatalf("model %q; want %q", component.Model, Model)
			}
			c, err := resource.TransformAttributeMap[*Config](component.Attributes)
			if err != nil {
				t.Fatal(err)
			}
			if _, _, err := c.Validate("gripper"); err != nil {
				t.Fatal(err)
			}
			if _, err := buildDriver(nil, c, nil); err != nil && c.DigitalIO != nil && c.DigitalIO.IO == "ur" {
				t.Fatal(err)
			}
			if c.Geometry != nil {
				geoms, err := c.geometries("gripper")
				if err != nil || len(geoms) != 3 || c.Geometry.BodyMM.Z != 123 {
					t.Fatalf("geometry %v, %v from %+v", geoms, err, c.Geometry)
				}
			}
		})
	}
}
