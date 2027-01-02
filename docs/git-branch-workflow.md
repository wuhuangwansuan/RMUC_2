# Git 分支协作命令手册（导航 / 决策 / 整车发布）

本文档说明四条长期分支（`main`、`integration`、`dev/nav`、`dev/decision`）以及模块/整车标签的常用命令，并逐条注释语法与作用。

## 分支与标签约定

| 名称 | 作用 |
|---|---|
| `main` | 整车可应用版本的唯一主干，只接受 `integration` 的合并 |
| `integration` | 联调集成分支，合入导航、决策稳定版本做整车测试 |
| `dev/nav` | 导航长期开发线，稳定后打 `nav-vX.Y` 标签 |
| `dev/decision` | 决策长期开发线，稳定后打 `decision-vX.Y` 标签 |
| `vehicle-vX.Y.Z` | 整车版本标签，指向 `main` 上发布提交 |

---

## 0. 首次创建并推送四条长期分支（已存在可跳过）

```bash
# git checkout -b <新分支> [<起点>]
# 作用：以 <起点> 为基准创建新分支并立即切换过去；省略 <起点> 时从当前 HEAD 创建。
git checkout -b main

# git push -u origin <分支>
# 作用：把本地分支推送到远程 origin；-u（--set-upstream）同时设置跟踪关系，
# 之后在该分支上可直接使用 git pull / git push，无需再写 origin <分支>。
git push -u origin main

# 以 main 为起点创建 integration 分支
git checkout -b integration main
git push -u origin integration

# 以 main 为起点创建导航开发线
git checkout -b dev/nav main
git push -u origin dev/nav

# 以 main 为起点创建决策开发线
git checkout -b dev/decision main
git push -u origin dev/decision
```

> 说明：若本地已有 `main` 且需要从远端最新状态开始，可先执行 `git fetch origin`，再以 `origin/main` 为起点创建分支。

---

## 1. 各自日常迭代

### 导航开发线

```bash
# git checkout <分支>
# 作用：切换到指定分支。
git checkout dev/nav

# git pull --ff-only origin dev/nav
# 作用：先从 origin 抓取 dev/nav 的最新提交，再仅以“快进（fast-forward）”方式更新本地。
# --ff-only 表示如果本地与远端已分叉，则拒绝自动生成合并提交，避免产生意外的 merge。
git pull --ff-only origin dev/nav

# ... 进行代码修改与测试 ...

# git add -A
# 作用：把所有变更加入暂存区（包括新增、修改、删除的文件）。
git add -A

# git commit -m "..."
# 作用：把暂存区内容提交为一次新提交，-m 指定提交说明。
git commit -m "nav: ..."

# git push origin dev/nav
# 作用：把本地 dev/nav 的新提交推送到远端 origin/dev/nav。
git push origin dev/nav
```

### 决策开发线

```bash
git checkout dev/decision
git pull --ff-only origin dev/decision
# ... 进行代码修改与测试 ...
git add -A
git commit -m "decision: ..."
git push origin dev/decision
```

---

## 2. 开发线同步主干（接口更新后）

```bash
# git fetch origin --tags
# 作用：只下载远端的分支引用和标签到本地，不改动当前工作区，也不自动合并；
# --tags 同时获取远端所有标签，便于随后直接引用模块稳定版 tag。
git fetch origin --tags

# 把 main 的最新内容合入导航开发线
git checkout dev/nav
# git merge --no-ff origin/main
# 作用：将远端 main 合并到当前分支。
# --no-ff 表示即使可以快进，也强制生成一个合并提交，保留清晰的合并边界。
git merge --no-ff origin/main
git push origin dev/nav

# 把 main 的最新内容合入决策开发线
git checkout dev/decision
git merge --no-ff origin/main
git push origin dev/decision
```

---

## 3. 模块稳定版打标签

### 导航稳定版

```bash
git checkout dev/nav
git pull --ff-only origin dev/nav

# git tag -a <标签名> -m "<说明>"
# 作用：在当前提交上创建附注标签（annotated tag），会记录打标签者、时间和说明；
# 标签固定住该提交，即使分支后续前移或删除，标签指向的代码仍可恢复。
git tag -a nav-v1.2.0 -m "nav stable v1.2.0"

# git push origin <分支> <标签>
# 作用：同时推送指定分支和指定标签。普通 git push 默认不会推送标签，必须显式指定。
git push origin dev/nav nav-v1.2.0
```

### 决策稳定版

```bash
git checkout dev/decision
git pull --ff-only origin dev/decision

git tag -a decision-v0.9.0 -m "decision stable v0.9.0"
git push origin dev/decision decision-v0.9.0
```

---

## 4. integration 联调

```bash
# 先同步远端分支引用与全部标签
git fetch origin --tags

git checkout integration
git pull --ff-only origin integration

# 同步主干最新状态（例如接口变更或上一版发布提交）
git merge --no-ff origin/main

# git merge --no-ff <tag>
# 作用：把标签所指向的提交合并进当前分支；标签名可直接作为 commit-ish 使用。
# --no-ff 保留合并提交，记录“本次引入了哪个稳定版本”。
git merge --no-ff nav-v1.2.0
git merge --no-ff decision-v0.9.0

# ... 整车联调测试 ...

# 仅当测试期间有修复时执行下面两条；无修改则直接跳到 push
git add -A
git commit -m "integration: ..."

git push origin integration
```

---

## 5. 测通后合入 main 并发布整车版本

```bash
git checkout main
git pull --ff-only origin main

# 让 main 仅通过 integration 的合并前进
git merge --no-ff integration

# 在当前 main 的发布提交上打整车标签，消息中记录组成版本
git tag -a vehicle-v1.0.0 -m "vehicle v1.0.0: nav-v1.2.0 + decision-v0.9.0"

# 推送 main 分支与整车标签
git push origin main
git push origin vehicle-v1.0.0
```

---

## 6. 查看与恢复任意版本

```bash
# 获取远端最新分支与标签
git fetch origin --tags

# git branch -a
# 作用：列出所有本地分支和远程跟踪分支。
git branch -a

# git tag -l '<模式>'
# 作用：按通配模式列出标签，可一次传入多个模式。
git tag -l 'nav-v*' 'decision-v*' 'vehicle-v*'

# 恢复整车版本（会进入 detached HEAD 状态，仅用于查看/编译/测试）
git checkout vehicle-v1.0.0

# 单独取出导航或决策的稳定版本
git checkout nav-v1.2.0
git checkout decision-v0.9.0

# 从 detached HEAD 回到正常开发分支
git checkout main
```

> detached HEAD 状态下不要直接长期提交；若要基于旧版本修改，请新建分支，例如 `git checkout -b fix/xxx vehicle-v1.0.0`。

---

## 7. 旧整车版本热修（可选）

```bash
# git checkout -b <新分支> <起点>
# 作用：从旧版本标签创建并切换到热修分支，避免改动历史版本标签本身。
git checkout -b hotfix/vehicle-v1.0.1 vehicle-v1.0.0

# ... 修复并测试 ...

# git commit -am "<说明>"
# 作用：自动暂存所有已跟踪文件的修改并提交（-a）；注意不会包含未跟踪的新文件。
git commit -am "fix: ..."

git tag -a vehicle-v1.0.1 -m "vehicle v1.0.1"

# 推送热修分支与标签
git push origin hotfix/vehicle-v1.0.1 vehicle-v1.0.1

# 将修复合并回 main
git checkout main
git merge --no-ff hotfix/vehicle-v1.0.1
git push origin main

# 将修复合并回对应开发线
git checkout dev/nav
git merge --no-ff hotfix/vehicle-v1.0.1
git push origin dev/nav
```

---

## 8. 远端保护规则说明

“`main` 禁止直接 push、禁止 force push”属于远端仓库的分支保护规则，需要在 GitHub / GitLab 仓库设置或 API 中配置，git 本地命令无法强制限制。建议至少保护：

- `main`：禁止直接 push、禁止 force push、禁止删除；
- `integration`、`dev/nav`、`dev/decision`：禁止 force push 与删除；
- 标签 `nav-v*`、`decision-v*`、`vehicle-v*`：禁止覆盖与删除。
