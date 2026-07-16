# Coze Studio 后端架构分析

## 概述

Coze Studio 后端采用 **领域驱动设计（DDD）** 架构模式，基于 Go 语言和 Hertz HTTP 框架构建。整体分为多个层次，实现了业务逻辑与技术实现的解耦。

---

## 架构总览

```
请求入口 (main.go)
    ↓
HTTP Server (Hertz)
    ↓
Middleware (认证、日志、Session、CORS 等)
    ↓
Router → Handler
    ↓
Application Service (业务编排)
    ↓
Domain Service (核心业务逻辑)
    ↓
Repository (数据访问接口)
    ↓
Infrastructure (MySQL/Redis/ES/向量库/存储/消息队列)
```

---

## 目录结构详解

### 1. 入口文件

| 文件 | 作用 |
|------|------|
| `main.go` | 程序入口，启动 Hertz HTTP 服务器，注册中间件和路由 |
| `.hz` | Hertz 代码生成器配置 |

### 2. API 层 — `api/`

负责 HTTP 请求的接收、路由、响应。是 DDD 的 **Interface Layer**（接口层）。

#### `api/router/` — 路由注册

| 文件 | 作用 |
|------|------|
| `register.go` | 总路由注册器，聚合所有子路由，配置静态文件（前端页面） |
| `coze/api.go` | 基于 Thrift IDL 自动生成的路由注册代码 |
| `coze/middleware.go` | 路由组中间件定义 |

#### `api/middleware/` — HTTP 中间件

| 文件 | 作用 |
|------|------|
| `ctx_cache.go` | 上下文缓存中间件 |
| `host.go` | Host 解析中间件 |
| `i18n.go` | 国际化中间件 |
| `log.go` | 访问日志中间件 |
| `openapi_auth.go` | OpenAPI 认证（PAT Token） |
| `request_inspector.go` | 请求检查/安全过滤 |
| `session.go` | Session 会话中间件 |

#### `api/handler/` — 请求处理器

| Handler 文件 | 对应服务 | 功能 |
|--------------|---------|------|
| `intelligence_service.go` | IntelligenceService | 智能体/项目管理 |
| `conversation_service.go` | ConversationService | 会话管理 |
| `message_service.go` | MessageService | 消息管理 |
| `agent_run_service.go` | AgentRunService | Agent 执行 |
| `workflow_service.go` | WorkflowService | 工作流管理 |
| `knowledge_service.go` | KnowledgeService | 知识库管理 |
| `database_service.go` | DatabaseService | 数据库管理 |
| `plugin_develop_service.go` | PluginDevelopService | 插件开发 |
| `resource_service.go` | ResourceService | 资源管理 |
| `passport_service.go` | PassportService | 用户认证 |
| `bot_open_api_service.go` | BotOpenApiService | 对外 API |
| `upload_service.go` | UploadService | 文件上传 |
| `config_service.go` | ConfigService | 系统配置 |
| `memory_service.go` | MemoryService | 变量管理 |

#### `api/model/` — 请求/响应数据结构

| 目录 | 作用 |
|------|------|
| `admin/config/` | 管理后台配置 |
| `app/` | 应用相关（bot_common, bot_open_api, intelligence） |
| `base/` | 基础公共结构 |
| `conversation/` | 会话领域（agentrun, conversation, message） |
| `data/` | 数据领域（database, knowledge, variable） |
| `workflow/` | 工作流 |

### 3. Application 层 — `application/`

应用服务层，编排业务流程，协调多个 Domain Service 和 Infra 组件。

| 目录 | 核心文件 | 作用 |
|------|---------|------|
| `app/` | `app.go` | 应用编排服务 |
| `singleagent/` | `create.go`, `publish.go` | 智能体创建、发布 |
| `workflow/` | `workflow.go`, `chatflow.go` | 工作流执行 |
| `conversation/` | `agent_run.go`, `message.go` | 对话执行 |
| `knowledge/` | `knowledge.go` | 知识库管理 |
| `memory/` | `database.go`, `variables.go` | 数据库和变量 |
| `plugin/` | `plugin.go`, `auth.go` | 插件生命周期 |
| `modelmgr/` | `modelmgr.go` | LLM 模型管理 |

#### 聚合入口

| 文件 | 作用 |
|------|------|
| `application.go` | 总聚合器，组合所有应用服务 |

### 4. Domain 层 — `domain/`

领域层，核心业务逻辑、实体定义、仓储接口。

#### 领域模块

| 目录 | 核心实体 | 作用 |
|------|---------|------|
| `agent/singleagent/` | `SingleAgent`, `Publish` | 智能体实体、AgentFlow 执行引擎 |
| `app/` | `App`, `Connector` | 应用实体 |
| `conversation/agentrun/` | `RunRecord` | Agent 运行记录 |
| `knowledge/` | `Knowledge`, `Document`, `Slice` | 知识库、文档、切片 |
| `memory/database/` | `Database` | 数据库实体 |
| `memory/variables/` | `VariableMeta`, `VariableInstance` | 变量管理 |
| `plugin/` | `Plugin`, `Tool` | 插件实体 |

#### 领域内部结构

```
entity/         # 领域实体
internal/dal/   # 数据访问层
repository/     # 仓储接口
service/        # 领域服务实现
```

### 5. Crossdomain 层 — `crossdomain/`

跨域防腐层，隔离外部调用和内部领域模型。

| 目录 | 作用 |
|------|------|
| `contract.go` | 接口契约定义 |
| `model/` | 外部传输模型 |
| `impl/` | 契约实现 |
| `*mock/` | Mock 实现（测试用） |

### 6. Infrastructure 层 — `infra/`

基础设施层，实现仓储接口、技术服务。

| 子目录 | 作用 | 支持实现 |
|--------|------|---------|
| `cache/` | 缓存抽象 | Redis |
| `coderunner/` | Python 代码执行 | 本地、沙箱 |
| `document/parser/` | 文档解析 | PDF/DOCX/XLSX/CSV/MD |
| `document/searchstore/` | 向量检索 | ES、Milvus、OceanBase |
| `embedding/` | 向量化 | Ark、OpenAI、Gemini、Ollama |
| `es/` | ES 客户端 | ES 7.x、8.x |
| `eventbus/` | 消息总线 | NSQ、Kafka、NATS、Pulsar、RocketMQ |
| `storage/` | 对象存储 | MinIO、AWS S3、TOS |

### 7. Pkg 层 — `pkg/`

通用工具包，不涉及业务逻辑。

| 目录 | 作用 |
|------|------|
| `errorx/` | 统一错误处理 |
| `logs/` | 日志封装 |
| `safego/` | 安全 Goroutine |
| `i18n/` | 国际化 |
| `lang/` | 基础类型工具（conv、maps、slices） |

### 8. Bizpkg 层 — `bizpkg/`

业务包，封装业务相关配置。

| 目录 | 作用 |
|------|------|
| `config/modelmgr/` | 模型管理配置 |
| `llm/modelbuilder/` | LLM 模型构建器 |

### 9. Types 层 — `types/`

类型定义。

| 目录 | 作用 |
|------|------|
| `consts/` | 全局常量 |
| `errno/` | 错误码定义 |

---

## 服务启动流程

```
main.go
  ├── loadEnv()                    # 加载环境变量
  ├── setLogLevel()                # 设置日志级别
  ├── application.Init(ctx)        # 初始化所有应用服务
  │     ├── 初始化 infra 层
  │     ├── 初始化 crossdomain 层
  │     └── 创建服务层次结构
  └── startHttpServer()            # 启动 Hertz
        ├── 注册中间件
        ├── GeneratedRegister()    # 注册路由
        └── staticFileRegister()   # 静态文件路由
```

---

## 层级职责总结

| 层级 | 核心职责 | 特点 |
|------|---------|------|
| **API** | 接收 HTTP 请求 | 调用 Application Service |
| **Application** | 编排业务流程 | 协调多个领域服务 |
| **Domain** | 核心业务逻辑 | 无外部依赖，独立可测 |
| **Crossdomain** | 防腐层、协议转换 | 适配外部调用 |
| **Infra** | 技术实现 | 实现仓储接口 |
| **Pkg** | 通用工具 | 被所有层复用 |
| **Bizpkg** | 业务配置 | LLM 模型构建 |

---

## 技术栈

- **语言**: Go 1.24+
- **框架**: CloudWeGo Hertz
- **ORM**: GORM（代码生成）
- **LLM 框架**: CloudWeGo Eino
- **数据库**: MySQL、OceanBase（可选）
- **缓存**: Redis
- **搜索**: Elasticsearch
- **向量库**: Milvus、Elasticsearch、OceanBase、VikingDB
- **消息队列**: NSQ、Kafka、NATS、Pulsar、RocketMQ
- **存储**: MinIO、AWS S3、TOS

---

## 代码生成

项目使用 Thrift IDL 定义 API 接口，通过 Hertz 代码生成器自动生成：
- 路由注册代码
- Handler 骨架代码
- 请求/响应 DTO 结构体

---

**Generated by Coze Studio Analysis**