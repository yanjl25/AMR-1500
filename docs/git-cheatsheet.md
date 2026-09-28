# Git 速查 —— 本项目的日常操作

> 本仓库根目录：`E:\200 project\45 AMR\firmware`
> 所有命令默认在**仓库根**执行。

## 一、每天用的五步

```powershell
cd "E:\200 project\45 AMR\firmware"

git status           # ① 现在有什么改动（最常用，不确定就先敲它）
git diff             # ② 具体改了什么（未暂存部分）
git add -A           # ③ 全部放进暂存区
git commit -m "说明"  # ④ 提交
git push             # ⑤ 推到 GitHub
```

`git status` 会告诉你三件事：哪些改动已暂存、哪些没暂存、哪些文件还没被跟踪。

### 提交前跑一遍验证三件套

本项目把架构禁令和单测都挂进了构建，这三条就是"能不能提交"的判据：

```powershell
cmake --build build/target
ctest --test-dir build/host
python tests/layering_check.py
```

### 提交信息怎么写

```
范围：简短结论

现象
- 观察到什么

原因
- 为什么

修法
- 怎么改的
```

**格式：`范围：简短结论` + 空行 + 现象／原因／修法。**

半年后回来看，只有这种提交信息能救你。`git log` 就是这个项目的工程日志 ——
本仓库已有的 5 个提交（gitlink 缺陷、可复现性两次调查）都是按这个格式写的，
可以直接参考。

## 二、看历史与改动

```powershell
git log --oneline                          # 一行一条，最常用
git log --oneline --graph --all            # 带分支图
git log -5                                 # 最近 5 条
git show <hash>                            # 某次提交具体改了什么
git log --stat -1                          # 最近一次动了哪些文件
git log --oneline -- platform/ethernetif.c # 单个文件的历史
git blame platform/ethernetif.c            # 每行是谁在哪次提交改的
git log --oneline -1 p3                    # 标签指向哪个提交
git diff --cached                          # 已暂存但未提交的改动
git diff main origin/main                  # 本地与远端的差异
```

`git blame` 在排查"这行奇怪的代码为什么这么写"时特别有用 ——
直接定位到当时的提交和理由。

## 三、撤销

**判据只有一个：这个提交推到远端了吗？**

### 还没推送 → 可以改历史

```powershell
git restore <文件>            # 丢弃某文件的未暂存修改（不可恢复）
git restore --staged <文件>   # 从暂存区撤出，但保留改动
git restore .                 # 丢弃所有未暂存修改（危险）
git commit --amend            # 修改最近一次提交（补文件 / 改说明）
git reset --soft HEAD~1       # 撤销最近一次提交，改动回到暂存区
```

### 已经推送 → **不要改历史**，改用反向提交

```powershell
git revert <hash>   # 生成一个"反着来"的新提交，抵消某次改动
```

**为什么必须区分**：别人可能已经拉取了那个提交。改写历史
（`--amend` / `reset` / `--force`）会让别人的仓库与你的分叉，制造出极难收拾的烂摊子。
`revert` 是安全的，因为它只是**新增**一个提交。

### 改到一半要切去别处

```powershell
git stash          # 把当前改动收起来，工作区变干净
git stash list     # 看收了几份
git stash pop      # 放回来
```

## 四、分支与标签

```powershell
git switch -c fix/wd-timeout   # 新建分支并切过去（做实验性改动时用）
git switch main                # 切回主分支
git branch -vv                 # 本地分支 + 跟踪关系
git merge fix/wd-timeout       # 合并
git branch -d fix/wd-timeout   # 删掉已合并的分支

git tag                        # 看所有标签
git tag -a v1.0 -m "说明"       # 打标签（-a 是带说明的"附注标签"）
git push origin v1.0           # ⚠️ 标签要单独推，git push 不会带上它
git push origin --tags         # 一次推所有标签
```

**标签的作用**：把"某个可用版本"钉在历史上。目前的 `p3` 就是这样一个点
（以太网 + 一级看门狗完成，未上板）。上板验证通过后可以再打 `p3-verified`，
出问题时能精确回到那个状态。

## 五、远程

```powershell
git remote -v          # 看远程地址
git fetch              # 拉取远端信息，但不改工作区（安全）
git pull               # fetch + merge
git push               # 推送当前分支
git push -u origin main  # 首次推送并建立跟踪关系
```

本仓库的远程：`https://github.com/yanjl25/AMR-1500`（私有）。

## 六、本项目特有的注意事项

### ① 慎用 `--force`

`git push --force` 会覆盖远端。**只有在自己独占这个仓库、且明确知道要丢弃远端改动时才用。**
`AMR-1500` 目前是私有的，风险小，但习惯要从一开始就养好。

### ② `.gitignore` 有个反直觉的坑

文件**一旦被跟踪，再写进 `.gitignore` 也不会停止跟踪**。要让它真正生效：

```powershell
git rm --cached <文件>    # 从索引移除，但保留磁盘上的文件
```

### ③ 加文件前先 `git status` 看一眼

工作区里有 15 GB 的厂商资料 `Documents/`。它已经在仓库之外，但
**养成 `git add` 之后立刻 `git status` 确认的习惯**能避免这类事故 ——
真把大文件推进历史，清理起来相当麻烦。

### ④ 不要手动改文本文件的换行符

`.gitattributes` 已把仓库钉死为 LF。某些编辑器会自动转成 CRLF，
那会产生整文件级的假 diff，把真实改动淹没在噪声里。
VS Code 已配好 `files.eol: "\n"`。

### ⑤ 仓库里有 1646 个厂商文件，搜索时注意排除

`vendor/`（478）与 `Middlewares/`（1168）是第三方代码，我们自己的只有约 55 个文件。
VS Code 的 `settings.json` 已经把这两个目录排除出搜索范围。

> `vendor/` 原名 `Drivers/`，2026-09-28 改名。原因：它与指南 5.3 规定的、
> 我们自己的 L2 层 `drivers/` 只差大小写，Windows 下曾是同一个目录，
> 到 Linux/CI 就会变成两个目录 —— 详见 `cmake/sources.cmake` 的说明。

## 七、代理（中国大陆网络）

本机 git 走本地代理访问 GitHub：

```powershell
git config --global http.proxy  http://127.0.0.1:7897
git config --global https.proxy http://127.0.0.1:7897
```

**端口要跟代理软件（Clash Verge）实际监听的端口一致。**
曾经出现过配置写着 `7890` 而软件实际监听 `7897` 的情况 ——
报错是 `Failed to connect to 127.0.0.1 port 7890`，看起来像"网络不通"，
实际是**配置指向了一个不存在的监听端口**。

排查方法：

```powershell
git config --global --get-regexp proxy              # 看配置
Test-NetConnection 127.0.0.1 -Port 7897             # 看端口是否真的在监听
```

只影响需要访问 GitHub 的操作，本地操作全都正常 —— 这一点很容易造成误判。
