#!/bin/bash
# Installs the whole RACP framework (README steps 2-5) on Ubuntu 22.04/24.04, written for
# a GPU Docker container but also fine on a workstation. Safe to run again: the conda env and
# Miniforge are reused when they already exist, the C++ libraries are rebuilt from scratch.
#
#   cd ~/RACP && ./install_docker.sh 2>&1 | tee install.log
#
# Options (environment variables):
#   SKIP_APT=1      do not apt-get install (no sudo available, packages already there)
#   SKIP_PYTHON=1   do not touch Miniforge / the pyrite env
#   SKIP_CPP=1      do not build the C++ libraries
#   RECREATE_ENV=1  delete and recreate the pyrite env
#   JOBS=N          parallel make jobs (default: min(nproc, 16))
set -eo pipefail

RACP_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
MINIFORGE="$HOME/miniforge3"
ENV_NAME=pyrite
NPROC=$(nproc)
JOBS=${JOBS:-$(( NPROC > 16 ? 16 : NPROC ))}
LOCAL=$HOME/.local

step() { echo; echo "===== [$(date +%H:%M:%S)] $* ====="; }
in_docker() { [ -f /.dockerenv ] || grep -qa -E "docker|containerd|kubepods" /proc/1/cgroup 2>/dev/null; }
SUDO=""; [ "$(id -u)" -ne 0 ] && SUDO=sudo

export PATH=$LOCAL/bin:$PATH
export C_INCLUDE_PATH=$LOCAL/include/:${C_INCLUDE_PATH:-}
export CPLUS_INCLUDE_PATH=$LOCAL/include/:${CPLUS_INCLUDE_PATH:-}
export LD_LIBRARY_PATH=$LOCAL/lib/:${LD_LIBRARY_PATH:-}

# ---------------------------------------------------------------------------
# 1. Submodules
# ---------------------------------------------------------------------------
step "1. submodules"
if [ -d "$RACP_DIR/.git" ]; then
  git -C "$RACP_DIR" submodule update --init --recursive
else
  echo "not a git checkout, skipping (submodule folders must already be filled)"
fi

# ---------------------------------------------------------------------------
# 2. System packages, ~/.local and ~/.bashrc
# ---------------------------------------------------------------------------
if [ -z "$SKIP_APT" ]; then
  step "2. apt packages"
  $SUDO apt-get update
  $SUDO DEBIAN_FRONTEND=noninteractive apt-get install -y \
      build-essential cmake git wget curl unzip pkg-config \
      libpoco-dev libeigen3-dev libhidapi-dev \
      libssl-dev libusb-1.0-0-dev libudev-dev libgtk-3-dev \
      libglfw3-dev libgl1-mesa-dev libglu1-mesa-dev at v4l-utils
fi
mkdir -p $LOCAL/bin $LOCAL/include $LOCAL/lib

step "2. ~/.bashrc"
if ! grep -q "PYRITE_DATASET_FOLDERS" ~/.bashrc 2>/dev/null; then
  cat >> ~/.bashrc <<'EOF'

# Home installations (RACP)
export PATH=$HOME/.local/bin:$PATH
export C_INCLUDE_PATH=$HOME/.local/include/:$C_INCLUDE_PATH
export CPLUS_INCLUDE_PATH=$HOME/.local/include/:$CPLUS_INCLUDE_PATH
export LD_LIBRARY_PATH=$HOME/.local/lib/:$LD_LIBRARY_PATH

# Pyrite folders
export PYRITE_RAW_DATASET_FOLDERS=$HOME/data/real               # raw recordings
export PYRITE_DATASET_FOLDERS=$HOME/data/real_processed         # processed zarr datasets
export PYRITE_CHECKPOINT_FOLDERS=$HOME/training_outputs         # one folder per training run
export PYRITE_HARDWARE_CONFIG_FOLDERS=$HOME/RACP/hardware_interfaces/workcell/table_top_manip/config
export PYRITE_CONTROL_LOG_FOLDERS=$HOME/data/inference_log      # inference logs
EOF
  echo "added the RACP exports to ~/.bashrc"
else
  echo "~/.bashrc already has the RACP exports"
fi
mkdir -p ~/data/real ~/data/real_processed ~/training_outputs ~/data/inference_log

# ---------------------------------------------------------------------------
# 3. Python environment
# ---------------------------------------------------------------------------
activate_env() {
  eval "$("$MINIFORGE/bin/mamba" shell hook --shell bash)"
  mamba activate $ENV_NAME
}

if [ -z "$SKIP_PYTHON" ]; then
  step "3. Miniforge"
  if [ ! -x "$MINIFORGE/bin/mamba" ]; then
    installer=/tmp/Miniforge3-$(uname)-$(uname -m).sh
    curl -L -o "$installer" "https://github.com/conda-forge/miniforge/releases/latest/download/Miniforge3-$(uname)-$(uname -m).sh"
    rm -rf "$MINIFORGE"   # a half-finished install leaves the folder without bin/
    bash "$installer" -b -p "$MINIFORGE"
    rm -f "$installer"
  else
    echo "Miniforge already in $MINIFORGE"
  fi
  grep -q "mamba initialize" ~/.bashrc || "$MINIFORGE/bin/mamba" shell init --shell bash --root-prefix "$MINIFORGE"

  step "3. conda env $ENV_NAME"
  eval "$("$MINIFORGE/bin/mamba" shell hook --shell bash)"
  if [ -n "$RECREATE_ENV" ] && [ -d "$MINIFORGE/envs/$ENV_NAME" ]; then
    mamba env remove -y -n $ENV_NAME
  fi
  if [ ! -d "$MINIFORGE/envs/$ENV_NAME" ]; then
    # conda-forge only (nodefaults): mixing in the defaults channel makes the solve never end
    mamba env create -y -f "$RACP_DIR/racp/conda_environment.yaml"
  else
    echo "env $ENV_NAME already exists (RECREATE_ENV=1 to rebuild it)"
  fi
  activate_env

  step "3. pip packages (versions of the Franka workstation)"
  # conda installs the latest diffusers/accelerate/timm/...; newer diffusers breaks
  # diffusion_policy/model/common/lr_scheduler.py, so pin what the workstation runs
  pip install --index-url https://download.pytorch.org/whl/cu128 \
      torch==2.9.0 torchvision==0.24.0 torchaudio==2.9.0
  pip install diffusers==0.35.2 accelerate==1.11.0 huggingface_hub==1.0.1 timm==1.0.26 \
      wandb==0.22.3 vit-pytorch==1.15.2 imagecodecs==2025.8.2 \
      v4l2py==3.0.0 toppra==0.6.3 atomics==1.0.3 \
      hydra-optuna-sweeper==1.2.0 optuna==2.10.1
  pip install -e "$RACP_DIR/racp/PyriteML/dual-attention-encoder"

  mkdir -p "$CONDA_PREFIX/etc/conda/activate.d"
  echo 'export LD_LIBRARY_PATH=$CONDA_PREFIX/lib/:$LD_LIBRARY_PATH' > "$CONDA_PREFIX/etc/conda/activate.d/linker.sh"
fi

# ---------------------------------------------------------------------------
# 4-5. C++ libraries
# ---------------------------------------------------------------------------
build() {  # build <dir> <cmake args...>   (fresh build/ every time)
  local d=$1; shift
  step "4. $d"
  rm -rf "$RACP_DIR/$d/build"
  mkdir -p "$RACP_DIR/$d/build" && cd "$RACP_DIR/$d/build"
  cmake .. "$@"
  make -j"$JOBS"
  make install
}
build_no_conda() {  # OpenCV/librealsense: system libraries only (conda headers + system libs fail on 22.04)
  ( export PATH=$LOCAL/bin:/usr/local/bin:/usr/bin:/bin
    unset CONDA_PREFIX CONDA_DEFAULT_ENV CONDA_SHLVL PKG_CONFIG_PATH CMAKE_PREFIX_PATH
    export LD_LIBRARY_PATH=$LOCAL/lib/
    build "$@" )
}

if [ -z "$SKIP_CPP" ]; then
  activate_env
  echo "building with JOBS=$JOBS, CONDA_PREFIX=$CONDA_PREFIX"

  build yaml-cpp -DCMAKE_CXX_STANDARD=17 -DCMAKE_INSTALL_PREFIX=$LOCAL

  if [ ! -f "$RACP_DIR/eigen-3.4.0/CMakeLists.txt" ]; then
    step "4. download Eigen 3.4"
    cd "$RACP_DIR"
    wget -q https://gitlab.com/libeigen/eigen/-/archive/3.4.0/eigen-3.4.0.tar.gz
    tar xzf eigen-3.4.0.tar.gz && rm eigen-3.4.0.tar.gz
  fi
  build eigen-3.4.0 -DCMAKE_INSTALL_PREFIX=$LOCAL

  build cpplibrary -DCMAKE_INSTALL_PREFIX=$LOCAL -DCMAKE_CXX_FLAGS="-I$LOCAL/include"

  # needed even without a UR robot: hardware_interfaces always builds its UR driver
  build ur_rtde -DCMAKE_INSTALL_PREFIX=$LOCAL -DPYTHON_EXECUTABLE="$(which python3)" \
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5

  build_no_conda opencv -DCMAKE_INSTALL_PREFIX=$LOCAL -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
        -DCMAKE_BUILD_TYPE=Release -DBUILD_EXAMPLES=OFF -DBUILD_TESTS=OFF -DBUILD_PERF_TESTS=OFF \
        -DWITH_PNG=OFF -DBUILD_PNG=OFF -DWITH_VA=OFF -DWITH_VA_INTEL=OFF

  if in_docker; then
    echo "in a container: skipping the librealsense udev rules and kernel patch (they act on the host)"
  else
    ( cd "$RACP_DIR/librealsense" && ./scripts/setup_udev_rules.sh ) || echo "WARNING: udev rules not installed"
    echo "NOTE: the kernel patch (scripts/patch-realsense-ubuntu-lts-hwe.sh) is not run automatically, see README"
  fi
  build_no_conda librealsense -DCMAKE_INSTALL_PREFIX=$LOCAL -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
        -DBUILD_EXAMPLES=true

  build libfranka-0.9.2 -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTS=OFF -DBUILD_EXAMPLES=ON \
        -DCMAKE_INSTALL_PREFIX=$LOCAL -DCMAKE_POLICY_VERSION_MINIMUM=3.5

  step "4. DynamixelSDK"
  cd "$RACP_DIR/DynamixelSDK/c++/build/linux64"
  make clean && make -j"$JOBS"
  make install INSTALL_ROOT=$LOCAL LD_CONFIG=true   # symlink "File exists" errors are ignored by the Makefile

  build controllers -DCMAKE_INSTALL_PREFIX=$LOCAL -DCMAKE_POLICY_VERSION_MINIMUM=3.5 \
        -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON

  # OpenCV_DIR: use the OpenCV built above, not the conda one (newer GCC, does not link on 22.04)
  build hardware_interfaces -DCMAKE_INSTALL_PREFIX=$LOCAL -DCMAKE_PREFIX_PATH="$CONDA_PREFIX;$LOCAL" \
        -DCMAKE_POLICY_VERSION_MINIMUM=3.5 -DCMAKE_BUILD_TYPE=Release -DCMAKE_EXPORT_COMPILE_COMMANDS=ON \
        -DOpenCV_DIR=$LOCAL/lib/cmake/opencv4
fi

# ---------------------------------------------------------------------------
# Check
# ---------------------------------------------------------------------------
step "check"
activate_env
cd "$RACP_DIR/racp"
python - <<EOF
import torch, diffusers, timm, zarr, hydra, vit_pytorch, imagecodecs, dual_attention, cv2
print("torch", torch.__version__, "| cuda:", torch.cuda.is_available(), "| GPUs:", torch.cuda.device_count())
print("diffusers", diffusers.__version__, "| timm", timm.__version__, "| zarr", zarr.__version__)
EOF
if [ -z "$SKIP_CPP" ]; then
  python -c "import sys; sys.path.insert(0, '$RACP_DIR/hardware_interfaces/workcell/table_top_manip/python'); import manip_server_pybind; print('manip_server_pybind OK')"
  ls "$RACP_DIR/hardware_interfaces/build/applications/manipulation_data_collection/main_teleop"
fi

shm_gb=$(df -BG --output=size /dev/shm | tail -1 | tr -dc 0-9)
if [ "${shm_gb:-0}" -lt 16 ]; then
  echo
  echo "NOTE: /dev/shm is only ${shm_gb} GB. With the default 32 dataloader workers training dies with"
  echo "      'DataLoader worker ... Bus error'; train with dataloader.num_workers=8 val_dataloader.num_workers=8"
  echo "      (or start the container with a larger --shm-size)."
fi

step "ALL DONE"
echo "Open a new terminal (or 'source ~/.bashrc') and run: mamba activate $ENV_NAME"
