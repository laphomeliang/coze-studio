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

package fileutil

import (
	"os"
	"os/exec"
	"path/filepath"
	"runtime"
	"strings"

	"github.com/coze-dev/coze-studio/backend/pkg/logs"
)

func GetPythonFilePath(fileName string) string {
	cwd, err := os.Getwd()
	if err != nil {
		logs.Warnf("[GetPythonFilePath] Failed to get current working directory: %v", err)
		return fileName
	}

	return filepath.Join(cwd, fileName)
}

func GetPython3Path() string {
	cwd, err := os.Getwd()
	if err != nil {
		logs.Warnf("[GetPython3Path] Failed to get current working directory: %v", err)
		return ".venv/bin/python3"
	}

	if runtime.GOOS == "windows" {
		venvPath := filepath.Join(cwd, ".venv", "Scripts", "python.exe")
		if _, err := os.Stat(venvPath); err == nil {
			return venvPath
		}
		// msys64 / Git Bash 等 Unix 风格 Python 创建的 venv 使用 bin/ 而非 Scripts/
		venvBinPath := filepath.Join(cwd, ".venv", "bin", "python.exe")
		if _, err := os.Stat(venvBinPath); err == nil {
			return venvBinPath
		}
		for _, command := range []string{"python3.exe", "python.exe", "python3", "python"} {
			if filePath, err := findWindowsPythonExecutable(command); err == nil {
				return filePath
			}
		}
		return "python"
	}

	filePath := filepath.Join(cwd, ".venv/bin/python3")
	if _, err := os.Stat(filePath); err == nil {
		return filePath
	}

	return "python3" // use system python3
}

func PythonCmd(args ...string) *exec.Cmd {
	pyPath := GetPython3Path()
	if runtime.GOOS == "windows" && isBatchShim(pyPath) {
		cmdArgs := append([]string{"/c", pyPath}, args...)
		return exec.Command("cmd", cmdArgs...)
	}
	return exec.Command(pyPath, args...)
}

func findWindowsPythonExecutable(command string) (string, error) {
	out, err := exec.Command("where.exe", command).Output()
	if err != nil {
		return "", err
	}

	lines := strings.Split(strings.ReplaceAll(string(out), "\r\n", "\n"), "\n")
	var pyenvShimPath string
	for _, line := range lines {
		line = strings.TrimSpace(line)
		if line == "" {
			continue
		}
		lower := strings.ToLower(line)
		if strings.Contains(lower, `\pyenv-win\shims\`) {
			pyenvShimPath = line
			continue
		}
		if strings.HasSuffix(lower, ".exe") && !strings.Contains(lower, `windowsapps\python`) {
			return line, nil
		}
	}
	if pyenvShimPath != "" {
		if filePath, err := resolvePyenvWindowsExecutable(pyenvShimPath, command); err == nil {
			return filePath, nil
		}
	}
	for _, line := range lines {
		line = strings.TrimSpace(line)
		if strings.HasSuffix(strings.ToLower(line), ".exe") {
			return line, nil
		}
	}

	return "", os.ErrNotExist
}

func isBatchShim(path string) bool {
	lower := strings.ToLower(path)
	return strings.HasSuffix(lower, ".bat") || strings.HasSuffix(lower, ".cmd")
}

func resolvePyenvWindowsExecutable(shimPath, command string) (string, error) {
	lowerShimPath := strings.ToLower(shimPath)
	idx := strings.Index(lowerShimPath, `\pyenv-win\shims\`)
	if idx < 0 {
		return "", os.ErrNotExist
	}

	pyenvRoot := shimPath[:idx+len(`\pyenv-win`)]
	versionFile := filepath.Join(pyenvRoot, "version")
	versionBytes, err := os.ReadFile(versionFile)
	if err != nil {
		return "", err
	}

	version := strings.TrimSpace(string(versionBytes))
	if version == "" {
		return "", os.ErrNotExist
	}

	baseName := strings.TrimSuffix(strings.ToLower(filepath.Base(command)), ".exe")
	candidates := []string{
		filepath.Join(pyenvRoot, "versions", version, baseName+".exe"),
		filepath.Join(pyenvRoot, "versions", version, "python3.exe"),
		filepath.Join(pyenvRoot, "versions", version, "python.exe"),
	}

	for _, candidate := range candidates {
		if _, err := os.Stat(candidate); err == nil {
			return candidate, nil
		}
	}

	return "", os.ErrNotExist
}
