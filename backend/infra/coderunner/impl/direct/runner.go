/*
 * Copyright 2025 coze-dev Authors
 *
 * Licensed under the Apache License, Version 2.0 (the "License");
 * you may not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 *     http://www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an "AS IS" BASIS,
 * WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

package direct

import (
	"bytes"
	"context"
	"fmt"
	"os/exec"
	"strings"

	"github.com/coze-dev/coze-studio/backend/bizpkg/fileutil"
	"github.com/coze-dev/coze-studio/backend/infra/coderunner"
	"github.com/coze-dev/coze-studio/backend/pkg/sonic"
)

var pythonCode = `
import asyncio
import json
import sys

class Args:
    def __init__(self, params):
        self.params = params

class Output(dict):
    pass

%s

try:
    result = asyncio.run(main( Args(json.loads(sys.argv[1]))))
    print(json.dumps(result))
except Exception as  e:
    print(f"{type(e).__name__}: {str(e)}", file=sys.stderr)
    sys.exit(1)

`

var javaScriptCode = `
const __cozeParams = JSON.parse(process.argv[1] ?? "null");
const __cozeStdout = [];
const __cozeStderr = [];

const __cozeFormatValue = (value) => {
  if (typeof value === "string") {
    return value;
  }
  try {
    return JSON.stringify(value);
  } catch {
    return String(value);
  }
};

const __cozeCapture = (bucket, values) => {
  bucket.push(values.map(__cozeFormatValue).join(" "));
};

console.log = (...values) => __cozeCapture(__cozeStdout, values);
console.info = (...values) => __cozeCapture(__cozeStdout, values);
console.debug = (...values) => __cozeCapture(__cozeStdout, values);
console.warn = (...values) => __cozeCapture(__cozeStderr, values);
console.error = (...values) => __cozeCapture(__cozeStderr, values);

const __cozeLoadMain = async () => {
%s
  return typeof main === "function" ? main : undefined;
};

(async () => {
  try {
    const __cozeMain = await __cozeLoadMain();
    if (typeof __cozeMain !== "function") {
      throw new Error("main is not defined");
    }
    const __cozeResult = await __cozeMain({ params: __cozeParams });
    process.stdout.write(JSON.stringify({
      success: true,
      stdout: __cozeStdout.length ? __cozeStdout.join("\n") : null,
      stderr: __cozeStderr.length ? __cozeStderr.join("\n") : null,
      result: __cozeResult,
    }));
  } catch (error) {
    const __cozeError = error instanceof Error ? (error.stack || error.message) : String(error);
    process.stdout.write(JSON.stringify({
      success: false,
      stdout: __cozeStdout.length ? __cozeStdout.join("\n") : null,
      stderr: [...__cozeStderr, __cozeError].filter(Boolean).join("\n") || null,
      result: null,
    }));
  }
})();
`

type javaScriptRunResult struct {
	Result  map[string]any `json:"result"`
	Stdout  string         `json:"stdout"`
	Stderr  string         `json:"stderr"`
	Success bool           `json:"success"`
}

func NewRunner() coderunner.Runner {
	return &runner{}
}

type runner struct{}

func (r *runner) Run(ctx context.Context, request *coderunner.RunRequest) (*coderunner.RunResponse, error) {
	var (
		params = request.Params
		c      = request.Code
	)
	if request.Language == coderunner.Python {
		ret, err := r.pythonCmdRun(ctx, c, params)
		if err != nil {
			return nil, err
		}
		return &coderunner.RunResponse{
			Result: ret,
		}, nil
	}
	if request.Language == coderunner.JavaScript {
		ret, err := r.javaScriptCmdRun(ctx, c, params)
		if err != nil {
			return nil, err
		}
		return &coderunner.RunResponse{
			Result: ret,
		}, nil
	}
	return nil, fmt.Errorf("unsupported language: %s", request.Language)
}

func (r *runner) pythonCmdRun(_ context.Context, code string, params map[string]any) (map[string]any, error) {
	bs, err := sonic.Marshal(params)
	if err != nil {
		return nil, fmt.Errorf("failed to marshal params to json, err: %w", err)
	}
	cmd := fileutil.PythonCmd("-c", fmt.Sprintf(pythonCode, code), string(bs)) // ignore_security_alert RCE
	stdout := new(bytes.Buffer)
	stderr := new(bytes.Buffer)
	cmd.Stdout = stdout
	cmd.Stderr = stderr
	err = cmd.Run()
	if err != nil {
		return nil, fmt.Errorf("failed to run python script err: %s, std err: %s", err.Error(), stderr.String())
	}

	ret := make(map[string]any)
	err = unmarshalLastJSONLine(stdout.Bytes(), &ret)
	if err != nil {
		return nil, fmt.Errorf("failed to parse python output as json, raw stdout: %s, err: %w", strings.TrimSpace(stdout.String()), err)
	}
	return ret, nil
}

func (r *runner) javaScriptCmdRun(_ context.Context, code string, params map[string]any) (map[string]any, error) {
	bs, err := sonic.Marshal(params)
	if err != nil {
		return nil, fmt.Errorf("failed to marshal params to json, err: %w", err)
	}
	cmd := exec.Command(
		"node",
		"--disable-warning=ExperimentalWarning",
		"--experimental-transform-types",
		"-e",
		fmt.Sprintf(javaScriptCode, indentJavaScriptCode(code, "  ")),
		string(bs),
	)
	stdout := new(bytes.Buffer)
	stderr := new(bytes.Buffer)
	cmd.Stdout = stdout
	cmd.Stderr = stderr
	if err = cmd.Run(); err != nil {
		return nil, fmt.Errorf("failed to run javascript script err: %s, std err: %s", err.Error(), stderr.String())
	}

	result := &javaScriptRunResult{}
	if err = sonic.Unmarshal(stdout.Bytes(), result); err != nil {
		return nil, err
	}
	if !result.Success {
		return nil, fmt.Errorf("failed to run javascript script, std err: %s", strings.TrimSpace(result.Stderr))
	}

	return result.Result, nil
}

func indentJavaScriptCode(code, indent string) string {
	if code == "" {
		return ""
	}

	lines := strings.Split(code, "\n")
	for i, line := range lines {
		if strings.TrimSpace(line) == "" {
			lines[i] = ""
			continue
		}
		lines[i] = indent + line
	}

	return strings.Join(lines, "\n")
}

func unmarshalLastJSONLine(raw []byte, target any) error {
	text := strings.TrimSpace(string(raw))
	if text == "" {
		return fmt.Errorf("empty stdout")
	}

	lines := strings.Split(text, "\n")
	for i := len(lines) - 1; i >= 0; i-- {
		line := strings.TrimSpace(lines[i])
		if line == "" {
			continue
		}
		return sonic.UnmarshalString(line, target)
	}

	return fmt.Errorf("no non-empty lines in stdout")
}
