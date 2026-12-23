# source env.sh /absolute/runtime
export GO2_STAIRS_ROOT="${1:?provide a runtime directory}"
source "$GO2_STAIRS_ROOT/.venv/bin/activate" || return 1
export GO2_LAB="$GO2_STAIRS_ROOT/src/go2_rl_lab"
export GO2_POLICY="$GO2_LAB/deploy/deploy_mujoco/exported/mixed1.3.2resume_82.5k_0.6929.pt"
export PYTHONNOUSERSITE=1 OMP_NUM_THREADS=4 OPENBLAS_NUM_THREADS=2 MKL_NUM_THREADS=2
export MUJOCO_GL=egl
