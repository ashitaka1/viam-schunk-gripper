// Command module serves the SCHUNK gripper model to viam-server.
package main

import (
	"go.viam.com/rdk/components/gripper"
	"go.viam.com/rdk/module"
	"go.viam.com/rdk/resource"

	"github.com/ashitaka1/viam-schunk-gripper/schunkgripper"
)

func main() {
	module.ModularMain(resource.APIModel{API: gripper.API, Model: schunkgripper.Model})
}
