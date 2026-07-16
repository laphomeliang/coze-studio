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
	"os/exec"
	"testing"

	"github.com/stretchr/testify/assert"
	"github.com/stretchr/testify/require"

	"github.com/coze-dev/coze-studio/backend/infra/coderunner"
)

func TestRunnerRun_JavaScript(t *testing.T) {
	if _, err := exec.LookPath("node"); err != nil {
		t.Skip("node is not available")
	}

	r := NewRunner()
	resp, err := r.Run(t.Context(), &coderunner.RunRequest{
		Language: coderunner.JavaScript,
		Code: `
async function main({ params }: Args): Promise<Output> {
	console.log("processing", params.input);
	return {
		key0: params.input + params.input,
		key1: ["hello", "world"],
	};
}
`,
		Params: map[string]any{
			"input": "1123",
		},
	})
	require.NoError(t, err)
	require.NotNil(t, resp)
	assert.Equal(t, "11231123", resp.Result["key0"])
	assert.Equal(t, []any{"hello", "world"}, resp.Result["key1"])
}

func TestUnmarshalLastJSONLine(t *testing.T) {
	var got map[string]any
	err := unmarshalLastJSONLine([]byte("PallasSDK_V2.0.4\n{\"ok\":true,\"name\":\"pallas\"}\n"), &got)
	require.NoError(t, err)
	assert.Equal(t, true, got["ok"])
	assert.Equal(t, "pallas", got["name"])
}
