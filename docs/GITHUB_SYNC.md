# GitHub 同步与实验室迁移

GitHub 同步部署代码、测试和脱敏模板。个人配置、已验收的感知 YAML、权重、数据、
Policy artifact、结果和运行环境由实验室工作区保管。训练项目和私人 FoundationPose
checkout 有各自的来源和授权。 [Panda Deployment](https://github.com/yikai-he/panda-deployment)

## 个人电脑开发

开发电脑通过已认证的 GitHub SSH 连接推送。已在开发副本工作时，从测试命令开始。

```bash
git clone git@github.com:yikai-he/panda-deployment.git panda-deployment-github
cd panda-deployment-github
python3 -m pytest -ra
git status --short
git add -- path/to/reviewed-file
git diff --cached --check
git diff --cached
git commit -m "Describe the deployment change"
git push
```

公开同步前审阅暂存内容。NVIDIA 补丁含上游源码上下文，Docker 构建文件组保留在
原工作副本。 [FoundationPose 许可证](https://github.com/NVlabs/FoundationPose/blob/a1b694b83e633c2cb6115b9063d940a687759392/LICENSE) · [NVDiffRast 许可证](https://github.com/NVlabs/nvdiffrast/blob/729261dc64c4241ea36efda84fbf532cc8b425b8/LICENSE.txt)

## 实验室首次迁移

从当前实验室项目根目录执行。新副本先在旁边准备，旧目录继续运行和留存。
实验室通过公开 HTTPS 地址匿名 clone 和 pull，无需保存个人 GitHub 凭据。

```bash
set -e
old_project=$(pwd -P)
test "${old_project##*/}" = panda-deployment
lab_parent=${old_project%/*}
new_project=$(mktemp -d "$lab_parent/.panda-deployment-new.XXXXXXXX")
git clone --branch main --single-branch https://github.com/yikai-he/panda-deployment.git "$new_project"
git -C "$new_project" config --local branch.main.mergeOptions --no-overwrite-ignore
test -z "$(git -C "$new_project" ls-files -- configs/local artifacts)"
for path in configs/local artifacts; do
  if [[ -e $old_project/$path || -L $old_project/$path ]]; then
    test ! -e "$new_project/$path" && test ! -L "$new_project/$path" || exit 1
    mkdir -p -- "$(dirname -- "$new_project/$path")"
    cp -a -- "$old_project/$path" "$new_project/$path"
  fi
done
git -C "$new_project" status --short --branch
printf '待切换工作副本 %s\n' "$new_project"
```

若 `lab.env` 引用了项目内 `configs/local/` 和 `artifacts/` 之外的自定义文件，
切换前将这些文件保留到新副本的对应位置。项目外的 Conda、ROS、私人 FoundationPose、
权重、数据、结果、缓存与 IPC 通过原配置引用。此前尚无 `lab.env` 时，切换后按日常启动
指南配置。

停止你自己的 Reader 和在线推理，再在**同一个终端**切换。命令在原路径比较切换前后
的配置、资产和符号链接目标，检查失败时恢复旧项目。检查使用现有 Conda 环境读取本地
配置，适用于已配置的完整 ROS 模式。

```bash
(
  set -e
  check_inputs() (
    set -e
    cd -- "$old_project"
    if [[ ! -f configs/local/lab.env ]]; then exit 0; fi
    source configs/local/lab.env || exit 1
    realpath -e -- "$LAB_ROOT" "$CONDA_SH" "$ROS_SETUP" || exit 1
    unset PYTHONPATH PYTHONHOME
    source "$CONDA_SH" >&2 || exit 1
    conda activate "$CONDA_ENV" >&2 || exit 1
    unset PYTHONPATH PYTHONHOME
    PYTHONNOUSERSITE=1 PYTHONDONTWRITEBYTECODE=1 "$CONDA_PREFIX/bin/python" - \
      "$LIVE_CFG" "$POLICY_CFG" "$FOUNDATIONPOSE_REPO" <<'PY'
import hashlib
import sys
from pathlib import Path

import yaml

sys.path.insert(0, str(Path.cwd() / "src"))
from panda_deployment.perception.foundationpose import foundationpose_model_files

live, policy, expected_fp = (Path(arg).resolve(strict=True) for arg in sys.argv[1:])
for path in (live, policy):
    print(path, hashlib.sha256(path.read_bytes()).hexdigest())
models = yaml.safe_load(live.read_bytes())["models"]
repository = Path(models["foundationpose_repository"]).expanduser().resolve(strict=True)
if repository != expected_fp:
    raise SystemExit(f"Configured FoundationPose differs from the validated checkout: {repository}")
weights = Path(models["foundationpose_weights"]).expanduser().resolve(strict=True)
artifact = policy.parent / Path(yaml.safe_load(policy.read_bytes())["artifact"]).expanduser()
assets = [repository / "estimater.py", Path(models["yolo_weights"]), Path(models["mesh"])]
assets.extend(foundationpose_model_files(repository, weights))
assets.extend(artifact / name for name in ("manifest.json", "model.npz", "parity.npz"))
for path in assets:
    resolved = path.resolve(strict=True)
    if not resolved.is_file():
        raise SystemExit(f"Expected a regular asset file: {resolved}")
    print(resolved, resolved.stat().st_size)
PY
  )

  expected=$(check_inputs)
  backup=$(mktemp -d "$lab_parent/.panda-deployment-backup.XXXXXXXX")
  printf '旧项目备份路径 %s\n' "$backup/panda-deployment"
  cd -- "$lab_parent"
  mv -T -- "$old_project" "$backup/panda-deployment"
  if ! mv -T -- "$new_project" "$old_project"; then
    mv -T -- "$backup/panda-deployment" "$old_project"
    exit 1
  fi
  if ! actual=$(check_inputs) || [[ $actual != "$expected" ]]; then
    printf '配置或资产路径校验未通过，恢复旧项目\n' >&2
    mv -T -- "$old_project" "$new_project"
    mv -T -- "$backup/panda-deployment" "$old_project"
    exit 1
  fi
)
cd "$old_project"
git status --short --branch
```

先做 200 帧验收，再恢复连续运行。 [日常启动和首次配置](DAILY_STARTUP.md)

## 实验室日常更新

在实验室工作副本查看本地状态后拉取。该工作副本的 `main` 配置为发现同名
被忽略文件时中止合并，`--ff-only` 要求更新能够快进。若拉取中止，先查明涉及的路径
或现场改动，并从旧备份核对源文件。

```bash
git status --short --branch
git pull --ff-only
```
