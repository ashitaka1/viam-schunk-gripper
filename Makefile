# The module uses no cgo; no_cgo drops RDK's cgo-only drivers so the binary is static and cross-compiles.
GOOS ?= linux
GOARCH ?= amd64

.PHONY: test lint clean

bin/schunk-gripper: go.mod go.sum $(shell find . -name "*.go")
	CGO_ENABLED=0 GOOS=$(GOOS) GOARCH=$(GOARCH) go build -tags no_cgo -o $@ ./cmd/module

module.tar.gz: meta.json bin/schunk-gripper
	tar czf $@ meta.json bin/schunk-gripper

test:
	go test -race ./...

lint:
	go vet ./...

clean:
	rm -rf bin module.tar.gz
