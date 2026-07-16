# Coze Studio 用户登录系统分析

## 概述

Coze Studio 用户登录系统采用 **Session + Cookie** 机制实现认证，基于领域驱动设计（DDD）的三层架构（API → Application → Domain）构建，支持邮箱注册、登录、登出等核心功能。

---

## 整体架构

```
HTTP请求 → Handler → Application Service → Domain Service → Repository → MySQL/Redis
```

---

## 登录流程详解

### 1. 入口：HTTP Handler

**文件**: `api/handler/coze/passport_service.go`

| 路由 | HTTP方法 | 功能描述 |
|------|---------|---------|
| `/api/passport/web/email/login/` | POST | 邮箱登录 |
| `/api/passport/web/email/register/v2/` | POST | 邮箱注册（自动登录） |
| `/api/passport/web/logout/` | GET | 用户登出 |
| `/api/passport/web/email/password/reset/` | GET | 密码重置 |

#### 登录 Handler 核心逻辑

```go
func PassportWebEmailLoginPost(ctx context.Context, c *app.RequestContext) {
    // 1. 参数绑定与校验
    var req passport.PassportWebEmailLoginPostRequest
    err = c.BindAndValidate(&req)
    
    // 2. 调用应用服务层
    resp, sessionKey, err := user.UserApplicationSVC.PassportWebEmailLoginPost(ctx, &req)
    
    // 3. 设置 Session Cookie（HttpOnly）
    c.SetCookie(entity.SessionKey, sessionKey, consts.SessionMaxAgeSecond, "/", ...)
    
    // 4. 返回响应
    c.JSON(http.StatusOK, resp)
}
```

### 2. 应用服务层

**文件**: `application/user/user.go`

`UserApplicationService` 负责业务编排和权限检查：

```go
type UserApplicationService struct {
    oss       storage.Storage
    DomainSVC user.User  // 领域服务接口
}
```

#### 登录方法

```go
func (u *UserApplicationService) PassportWebEmailLoginPost(...) (
    resp *passport.PassportWebEmailLoginPostResponse, 
    sessionKey string, 
    err error,
) {
    // 委托给领域服务处理核心逻辑
    userInfo, err := u.DomainSVC.Login(ctx, req.GetEmail(), req.GetPassword())
    return &passport.PassportWebEmailLoginPostResponse{
        Data: userDo2PassportTo(userInfo),
        Code: 0,
    }, userInfo.SessionKey, nil
}
```

#### 注册方法（含权限控制）

```go
func (u *UserApplicationService) PassportWebEmailRegisterV2(...) {
    // 1. 邮箱格式校验
    if !isValidEmail(req.GetEmail()) {
        return errorx.New(errno.ErrUserInvalidParamCode, errorx.KV("msg", "Invalid email"))
    }
    
    // 2. 注册权限检查
    if !u.allowRegisterChecker(req.GetEmail(), baseConf) {
        return errorx.New(errno.ErrNotAllowedRegisterCode)
    }
    
    // 3. 创建用户
    _, err = u.DomainSVC.Create(ctx, &user.CreateUserRequest{...})
    
    // 4. 自动登录
    userInfo, err := u.DomainSVC.Login(ctx, req.GetEmail(), req.GetPassword())
}
```

**注册权限控制逻辑**：

```go
func (u *UserApplicationService) allowRegisterChecker(email string, baseConf *config.BasicConfiguration) bool {
    // 未禁用注册时，允许所有邮箱
    if !baseConf.DisableUserRegistration {
        return true
    }
    
    // 检查白名单邮箱列表
    allowedEmails := baseConf.AllowRegistrationEmail
    if allowedEmails == "" {
        return false
    }
    
    return slices.Contains(strings.Split(allowedEmails, ","), strings.ToLower(email))
}
```

### 3. 领域服务层

**文件**: `domain/user/service/user.go`

`User` 接口定义核心用户管理能力：

```go
type User interface {
    Create(ctx context.Context, req *CreateUserRequest) (user *entity.User, err error)
    Login(ctx context.Context, email, password string) (user *entity.User, err error)
    Logout(ctx context.Context, userID int64) (err error)
    ResetPassword(ctx context.Context, email, password string) (err error)
    ValidateSession(ctx context.Context, sessionKey string) (session *entity.Session, exist bool, err error)
    GetUserInfo(ctx context.Context, userID int64) (user *entity.User, err error)
    UpdateProfile(ctx context.Context, req *UpdateProfileRequest) (err error)
    // ... 其他方法
}
```

### 4. 核心实体

#### User 实体

**文件**: `domain/user/entity/user.go`

```go
type User struct {
    UserID       int64
    Name         string      // 昵称
    UniqueName   string      // 唯一名称
    Email        string      // 邮箱（登录账号）
    Description  string      // 用户描述
    IconURI      string      // 头像URI（存储路径）
    IconURL      string      // 头像URL（访问地址）
    UserVerified bool        // 是否已认证
    Locale       string      // 语言设置
    SessionKey   string      // 当前会话Key
    CreatedAt    int64
    UpdatedAt    int64
}
```

#### Session 实体

**文件**: `domain/user/entity/session.go`

```go
const SessionKey = "session_key"  // Cookie键名

type Session struct {
    UserID    int64
    Locale    string
    UserEmail string
    CreatedAt time.Time
    ExpiresAt time.Time
}
```

---

## Session 认证中间件

**文件**: `api/middleware/session.go`

### 认证流程

```go
func SessionAuthMW() app.HandlerFunc {
    return func(c context.Context, ctx *app.RequestContext) {
        // 1. 检查请求类型（仅Web API需要Session认证）
        requestAuthType := ctx.GetInt32(RequestAuthTypeStr)
        if requestAuthType != int32(RequestAuthTypeWebAPI) {
            ctx.Next(c)
            return
        }
        
        // 2. 跳过特定路径（登录/注册接口）
        if noNeedSessionCheckPath[string(ctx.GetRequest().URI().Path())] {
            ctx.Next(c)
            return
        }
        
        // 3. 从Cookie获取SessionKey
        s := ctx.Cookie(entity.SessionKey)
        if len(s) == 0 {
            httputil.Unauthorized(ctx, "missing session_key in cookie")
            return
        }
        
        // 4. 验证Session有效性
        session, err := user.UserApplicationSVC.ValidateSession(c, string(s))
        if err != nil {
            httputil.InternalError(c, ctx, err)
            return
        }
        
        // 5. 将Session存入上下文（供后续中间件/handler使用）
        if session != nil {
            ctxcache.Store(c, consts.SessionDataKeyInCtx, session)
        }
        
        ctx.Next(c)
    }
}
```

### 免认证路径列表

```go
var noNeedSessionCheckPath = map[string]bool{
    "/api/passport/web/email/login/":       true,  // 登录
    "/api/passport/web/email/register/v2/": true,  // 注册
}
```

---

## 上下文工具函数

**文件**: `application/base/ctxutil/session.go`

| 函数 | 作用 |
|------|------|
| `GetUserSessionFromCtx(ctx)` | 从上下文获取完整Session信息 |
| `MustGetUIDFromCtx(ctx)` | 强制获取用户ID（无Session时panic） |
| `GetUIDFromCtx(ctx)` | 安全获取用户ID（无Session时返回nil） |

```go
func GetUserSessionFromCtx(ctx context.Context) *entity.Session {
    data, ok := ctxcache.Get[*entity.Session](ctx, consts.SessionDataKeyInCtx)
    if !ok {
        return nil
    }
    return data
}
```

---

## 完整登录时序图

```
[前端]        [Handler]           [Application]          [Domain]          [Repository]
  |              |                    |                     |                  |
  | POST /login  |                    |                     |                  |
  |------------->|                    |                     |                  |
  |              | BindAndValidate    |                     |                  |
  |              |--------------------|                     |                  |
  |              |                    | DomainSVC.Login     |                  |
  |              |------------------->|-------------------->|                  |
  |              |                    |                     | 查询用户         |
  |              |                    |                     |----------------->|
  |              |                    |                     | 校验密码(哈希)   |
  |              |                    |                     |<-----------------|
  |              |                    |                     | 创建Session      |
  |              |                    |                     |----------------->|
  |              |<-------------------|<--------------------|                  |
  |              | SetCookie(sessionKey, HttpOnly)         |                  |
  |<-------------| JSON Response {userInfo}                 |                  |
```

---

## 安全机制

### 1. 密码处理
- 密码采用 **bcrypt** 算法加密存储
- 登录时对比哈希值，不存储明文密码
- 支持密码重置功能

### 2. Session管理
- SessionKey 存储在 Cookie 中，设置 **HttpOnly** 标记（防止XSS攻击）
- Session 有效期可配置（通过 `consts.SessionMaxAgeSecond`）
- Session 存储在 Redis/MySQL 中，支持过期自动清理

### 3. 注册限制
- `DisableUserRegistration`：全局禁用公开注册
- `AllowRegistrationEmail`：允许注册的邮箱白名单（逗号分隔）

### 4. CSRF防护
- Cookie 设置 `SameSite=Default` 属性
- 支持跨域配置

---

## 错误码定义

| 错误码常量 | 含义 |
|-----------|------|
| `ErrUserInvalidParamCode` | 参数无效（如邮箱格式错误） |
| `ErrNotAllowedRegisterCode` | 不允许注册（不在白名单） |
| `ErrUserAuthenticationFailed` | 用户认证失败 |
| `ErrUserPermissionCode` | 用户权限不足 |

---

## 配置项

| 配置项 | 说明 | 默认值 |
|--------|------|--------|
| `DisableUserRegistration` | 是否禁用公开注册 | false |
| `AllowRegistrationEmail` | 允许注册的邮箱列表 | 空 |
| `SessionMaxAgeSecond` | Session有效期（秒） | 需查看常量定义 |

---

## 文件职责清单

| 层级 | 文件路径 | 职责 |
|------|---------|------|
| **API层** | `api/handler/coze/passport_service.go` | 接收HTTP请求，参数校验，设置Cookie |
| **Middleware层** | `api/middleware/session.go` | Session认证中间件，上下文注入 |
| **Application层** | `application/user/user.go` | 业务编排、注册权限检查 |
| **Domain层** | `domain/user/service/user.go` | 用户管理核心逻辑接口 |
| **Entity层** | `domain/user/entity/user.go` | User实体定义 |
| **Entity层** | `domain/user/entity/session.go` | Session实体定义 |
| **Util层** | `application/base/ctxutil/session.go` | 上下文工具函数 |

---

**Generated by Coze Studio Analysis**