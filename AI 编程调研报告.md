### 一、核心概念与定义 
---

#### AI 技术体系全景

```text
(DB、ERP、CRM、GitHub、飞书等)
                    用户
                      │
                      ▼
                 Prompt（指令）
                      │
                      ▼
                LLM（大脑）
                      │
         ┌────────────┼────────────┐
         ▼            ▼            ▼
      Tool         Knowledge      Memory
     （工具）      （知识库）      （记忆）
         │            │
         └───────RAG──┘
                 │
                 ▼
           Agent（智能体）
                 │
         编排（Orchestration）
                 │
      ┌──────────┴──────────┐
      ▼                     ▼
 Workflow             Chatflow
（工作流）            （对话流）
                 │
                 ▼
            Bot（聊天机器人）
```

---

#### 1. LLM（Large Language Model）

LLM 是基于 Transformer 架构训练的大规模参数模型，通过预测下一个 Token 来学习语言规律和知识表示。

其核心能力包括：

* Natural Language Understanding（NLU）
* Natural Language Generation（NLG）
* Reasoning（推理）
* Code Generation（代码生成）
* Tool Calling（工具调用）

---

##### 技术本质

训练目标：

```text
P(Token_n | Token_1 ... Token_n-1)
```

即：

预测下一个最可能出现的 Token。

---

## 企业视角

LLM 主要承担：

```text
理解
推理
规划
生成
```

不负责：

```text
数据存储
业务执行
权限控制
```

---

## 常见模型

* OpenAI GPT 系列
* Anthropic Claude 系列
* Google Gemini 系列
* DeepSeek DeepSeek 系列
* Meta Llama 系列

---

# 2. Skill（技能）

## 专业定义

Skill 是面向特定业务场景封装的可复用能力单元。

通常包含：

```text
输入
处理逻辑
工具调用
输出
```

---

## 本质

Skill 是 Agent 的能力模块。

例如：

```text
订单查询Skill

输入：
订单号

执行：
查询数据库

输出：
订单详情
```

---

## 与 Tool 区别

Tool：

```text
查询数据库
```

Skill：

```text
订单查询
```

Skill 通常会组合多个 Tool。

---

# 3. MCP（Model Context Protocol）

## 专业定义

MCP 是一个开放协议标准。

用于实现：

```text
AI Model
↔
External Resources
```

之间的统一通信。

---

## MCP核心目标

统一：

* Tool Discovery
* Tool Invocation
* Context Injection
* Resource Access

---

## 类似于

互联网：

```text
HTTP
```

数据库：

```text
JDBC
```

AI：

```text
MCP
```

---

## MCP架构

```text
MCP Client
      │
      ▼
MCP Server
      │
      ▼
数据库
GitHub
Jira
Slack
飞书
```

---

# 4. Tool / Plugin

## 专业定义

Tool 是供 LLM 调用的外部能力接口。

通常表现为：

```text
Function
API
Service
SDK
```

---

## Tool Calling流程

```text
用户问题
    │
    ▼
LLM判断需要工具
    │
    ▼
生成调用参数
    │
    ▼
执行Tool
    │
    ▼
结果返回LLM
    │
    ▼
生成最终回答
```

---

## Tool本质

解决 LLM 三大限制：

```text
无法获取实时数据
无法访问企业系统
无法执行操作
```

---

# 5. Prompt

## 专业定义

Prompt 是向模型提供任务描述、上下文和约束条件的输入。

---

## Prompt组成

### Role

```text
你是一位资深架构师
```

### Task

```text
设计支付系统
```

### Context

```text
用户规模1000万
```

### Constraint

```text
使用微服务架构
```

### Output Format

```text
Markdown格式输出
```

---

## Prompt Engineering

即：

提示工程。

目标：

```text
提升模型输出质量
```

---

# 6. AI Agent

## 专业定义

Agent 是具备自主规划、决策、执行和反馈能力的 AI 系统。

---

## 学术定义

Agent具备：

### Perception

感知

### Planning

规划

### Action

行动

### Reflection

反思

---

## Agent循环

```text
Observe
   ↓
Think
   ↓
Plan
   ↓
Act
   ↓
Observe
```

---

## ReAct框架

行业最经典模式：

```text
Reasoning + Acting
```

```text
思考
↓
调用工具
↓
观察结果
↓
继续思考
↓
继续行动
```

---

## Agent ≠ ChatBot

Agent强调：

```text
自主完成任务
```

而不是：

```text
单纯聊天
```

---

# 7. Bot

## 专业定义

Bot 是基于规则或模型驱动的人机交互程序。

---

## 分类

### Rule-based Bot

规则机器人

```text
if A
then B
```

---

### AI Bot

基于LLM

```text
理解语义
生成回答
```

---

## 本质

Bot重点在：

```text
交互
```

Agent重点在：

```text
执行
```

---

# 8. Knowledge（知识库）

## 专业定义

Knowledge Base 是存储领域知识并支持检索的数据集合。

---

## 数据来源

### Structured

结构化

```text
MySQL
Oracle
```

---

### Unstructured

非结构化

```text
PDF
Word
Excel
网页
```

---

## AI时代知识库

通常转化为：

```text
Embedding
+
Vector Database
```

---

## 常见向量数据库

* Pinecone
* Zilliz Milvus
* Qdrant
* Weaviate

---

# 9. Workflow

## 专业定义

Workflow 是预定义的任务执行流程。

---

## 特征

流程固定：

```text
A → B → C → D
```

---

## 适用于

确定性业务：

* OA审批
* 财务报销
* 工单流转

---

## 优势

稳定

可控

可审计

---

## 缺点

灵活性差

---

# 10. Chatflow

## 专业定义

Chatflow 是以对话状态驱动的流程编排模型。

---

## 本质

```text
Workflow
+
Conversation State
```

---

## 增加了

### Context Management

上下文管理

### Slot Filling

信息槽位填充

例如：

```text
出发地？
目的地？
日期？
```

---

## 应用

* 客服机器人
* 订票机器人
* 智能问诊

---

# 11. RAG

## 专业定义

Retrieval-Augmented Generation

一种结合：

```text
信息检索
+
大模型生成
```

的架构模式。

---

## 流程

```text
问题
 ↓
Embedding
 ↓
向量检索
 ↓
召回文档
 ↓
Context Augmentation
 ↓
LLM回答
```

---

## 核心目标

解决：

### Knowledge Cutoff

知识截止

### Hallucination

幻觉

### 企业私有知识

无法训练进模型

---

## 当前主流形态

### Naive RAG

简单检索

---

### Hybrid RAG

关键词+向量

---

### Graph RAG

知识图谱增强

---

### Agentic RAG

Agent自主检索

---

# 12. 编排（Orchestration）

## 专业定义

Orchestration 是协调多个模型、工具、工作流和系统资源协同完成任务的控制层。

---

## 职责

### 路由

```text
调用哪个模型
```

---

### 调度

```text
调用哪个工具
```

---

### 状态管理

```text
维护上下文
```

---

### 容错

```text
失败重试
```

---

### 监控

```text
日志
指标
追踪
```

---

## Agent时代的编排

现代系统：

```text
用户
 │
 ▼
Agent Orchestrator
 │
 ├── GPT
 ├── Claude
 ├── DeepSeek
 ├── RAG
 ├── Search
 ├── Database
 └── Workflow
```

---

# 最容易混淆的几个概念

| 概念            | 核心作用   | 类比     |
| ------------- | ------ | ------ |
| LLM           | 思考和推理  | 大脑     |
| Prompt        | 指令     | 任务书    |
| Tool          | 外部能力   | 工具箱    |
| Skill         | 业务能力封装 | 专业技能   |
| Knowledge     | 企业知识   | 图书馆    |
| RAG           | 检索增强   | 查资料再回答 |
| Workflow      | 固定流程   | 流水线    |
| Chatflow      | 对话流程   | 客服话术树  |
| MCP           | AI连接标准 | USB接口  |
| Agent         | 自主执行者  | 员工     |
| Orchestration | 总调度    | 项目经理   |
| Bot           | 对话机器人  | 前台客服   |

从当前行业发展趋势看，可以浓缩成一句话：

**Agent = LLM + Prompt + Memory + RAG + Tools + Workflow + Orchestration，而 MCP 正在成为连接这些能力与外部系统的统一标准。**
