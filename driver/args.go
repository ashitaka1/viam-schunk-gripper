package driver

import (
	"fmt"
	"strconv"
	"strings"
)

// Number reads a numeric DoCommand argument. A string such as "0x0040" is read
// as a hexadecimal integer, so a parameter instance can be written the way
// SCHUNK's documents write it.
func Number(args map[string]interface{}, key string) (float64, error) {
	v, ok := args[key]
	if !ok {
		return 0, fmt.Errorf("the command needs %q", key)
	}
	switch n := v.(type) {
	case float64:
		return n, nil
	case float32:
		return float64(n), nil
	case int:
		return float64(n), nil
	case int32:
		return float64(n), nil
	case int64:
		return float64(n), nil
	case string:
		if i, err := strconv.ParseInt(strings.TrimSpace(n), 0, 64); err == nil {
			return float64(i), nil
		}
		if f, err := strconv.ParseFloat(strings.TrimSpace(n), 64); err == nil {
			return f, nil
		}
	}
	return 0, fmt.Errorf("%q is not a number: %v", key, v)
}

// OptionalNumber is Number with a default for an argument that is absent.
func OptionalNumber(args map[string]interface{}, key string, def float64) (float64, error) {
	if _, ok := args[key]; !ok {
		return def, nil
	}
	return Number(args, key)
}

// Bool reads a boolean DoCommand argument. An absent argument is false.
func Bool(args map[string]interface{}, key string) bool {
	b, _ := args[key].(bool)
	return b
}
