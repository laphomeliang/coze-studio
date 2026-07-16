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

// debugger_service.go
// Debugger 测试用例相关 API handler。
// 当前仅实现 CheckCaseDuplicate 存根：由于 testcase 功能尚未完全就绪，始终返回校验通过。

package coze

import (
	"context"

	"github.com/cloudwego/hertz/pkg/app"
	"github.com/cloudwego/hertz/pkg/protocol/consts"

	"github.com/coze-dev/coze-studio/backend/api/model/base"
)

// CheckCaseDuplicateRequest 校验测试用例名称是否重复的请求体。
type CheckCaseDuplicateRequest struct {
	CaseName             string     `json:"caseName"`             // 待校验的用例名称
	BizCtx               string     `json:"bizCtx"`               // 业务上下文
	BizComponentSubject  string     `json:"bizComponentSubject"`  // 业务组件信息
	Base                 *base.Base `json:"Base"`                 // 请求元数据（LogID 等）
}

// CheckCaseDuplicateResponse 校验测试用例名称是否重复的响应体。
type CheckCaseDuplicateResponse struct {
	IsPass     bool            `json:"isPass"`     // 是否通过校验（true=无重复）
	FailReason string          `json:"failReason"` // 不通过时的原因描述
	FailCode   string          `json:"failCode"`   // 不通过时的错误码
	Code       int64           `json:"code"`       // 业务状态码
	Msg        string          `json:"msg"`        // 业务消息
	BaseResp   *base.BaseResp  `json:"BaseResp"`   // 响应元数据
}

// CheckCaseDuplicate 校验测试用例名称是否重复。
//
// 当前 testcase/casedata 持久化尚未实现，因此始终返回 isPass=true，
// 允许前端正常创建测试用例而不被名称校验阻塞。
//
// 参数:
//   - ctx context.Context: 请求上下文。
//   - c *app.RequestContext: Hertz 请求上下文。
//
// 返回:
//   - 无返回值，直接写入 c.JSON(HTTP 200, resp)。
func CheckCaseDuplicate(ctx context.Context, c *app.RequestContext) {
	var req CheckCaseDuplicateRequest
	if err := c.BindAndValidate(&req); err != nil {
		c.JSON(consts.StatusOK, &CheckCaseDuplicateResponse{
			IsPass:   true,
			Code:     0,
			Msg:      "ok",
			BaseResp: base.NewBaseResp(),
		})
		return
	}

	// TODO: 当 testcase 持久化完成后，在此处通过 req.CaseName 查询数据库判断重名
	c.JSON(consts.StatusOK, &CheckCaseDuplicateResponse{
		IsPass:   true,
		Code:     0,
		Msg:      "ok",
		BaseResp: base.NewBaseResp(),
	})
}
