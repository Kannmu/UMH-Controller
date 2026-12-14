# Git 工作流与发布隔离

## 写入任务

- 每个写入任务先 `git fetch origin`，再基于 `origin/master` 执行 `git worktree add --no-track -b task/<ID> <系统 TEMP 目录> origin/master`，并把 DSH 工作目录切到该任务工作树。
- 主工作树只用于发布；共享文件同一时间只交给一个 Agent 修改。
- 同一任务只用一个分支和 worktree。中断时先提交可恢复的进度并标明未发布，续做用原分支。
- 不 stash 或清理他人的工作树；不要覆盖未提交的用户内容。

## 交付

- 按路径暂存，检查 `git diff --cached --name-status`，测试后提交。
- 就绪即排队，已就绪可合批，不等其他任务。
- 验证通过即合并发布。确认已合入且无未保存文件后删除本任务分支和 worktree。
- Git 只跟踪发布所需文件，以及可复现发布所需的维护、构建和验收脚本。独立源码、依赖、密钥和中间产物不加入站点仓库。

