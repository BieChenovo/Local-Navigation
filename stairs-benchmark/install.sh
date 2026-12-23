#!/usr/bin/env bash
# Linux x86_64 / NVIDIA. Install into a NEW directory, never a pre-existing environment.
set -euo pipefail
: "${1:?usage: bash install.sh /absolute/new/runtime}"
[[ "$1" = /* && "$1" != *' '* ]] || { echo "Need an absolute path without spaces"; exit 1; }
git lfs version
python3.12 --version
mkdir -m 700 "$1"
cd "$1"
root=$PWD
export UV_CACHE_DIR="$root/cache/uv"
python3.12 -m venv .venv
source .venv/bin/activate
python -m pip install uv==0.14.0
export GO2_LAB="$root/src/go2_rl_lab"
GIT_LFS_SKIP_SMUDGE=1 git clone --single-branch --branch lab3.0 https://github.com/wty-yy/go2_rl_lab.git "$GO2_LAB"
cd "$GO2_LAB"
git lfs install --local --skip-repo
GIT_LFS_SKIP_SMUDGE=1 git checkout --detach 6c95d9feef4814c25eb6536e61bb38e1d1d718d4
git lfs pull
git lfs fsck
policy=deploy/deploy_mujoco/exported/mixed1.3.2resume_82.5k_0.6929.pt
printf '%s  %s\n' bde5210a8114aa08bb0c611e49def1482faa1b2441673e5681374c30b935e32e "$policy" | sha256sum -c -
uv pip install --index-url https://download.pytorch.org/whl/cu128 torch==2.11.0+cu128 torchvision==0.26.0+cu128
# The Go2 fork vendors RSL-RL; don't replace it with the Isaac Lab PyPI default.
uv pip install --index https://pypi.org/simple --default-index https://pypi.nvidia.com \
    --index-strategy first-index --prerelease if-necessary-or-explicit \
    --overrides <(printf 'rsl-rl-lib @ file://%s/source/rsl_rl\n' "$GO2_LAB") \
    -e 'source/go2_rl_lab[video]' isaaclab==3.0.0 torch==2.11.0+cu128 torchvision==0.26.0+cu128 \
    newton==1.6.1 warp-lang==1.17.0 mujoco==3.12.0 trimesh==5.2.6 numpy==2.5.5 \
    scipy==1.18.1 imageio-ffmpeg==0.8.2 pillow==13.0.0
uv pip install --no-deps --reinstall-package rsl-rl-lib -e source/rsl_rl
python -c 'import rsl_rl; assert "/source/rsl_rl/" in rsl_rl.__file__'
