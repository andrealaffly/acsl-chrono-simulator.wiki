# 📦 ACSL Chrono Simulator - Setup Guide

The [`acsl-chrono-simulator`](https://github.com/andrealaffly/acsl-chrono-simulator) is a modular simulation framework built to support *Hardware-in-the-Loop* (HIL), *Software-in-the-Loop* (SIL), and *Model-in-the-Loop* (MIL) simulations. It is developed and maintained by the members of ACSL (Advanced Control Systems Lab) and leverages [Project Chrono](https://github.com/projectchrono) as its physics engine.

Before building the simulator, the project's dependencies must be set up. The graphical installer `scripts/installer.py` installs every dependency, then configures and compiles Project Chrono. This page walks you through it step by step.

- [📦 ACSL Chrono Simulator - Setup Guide](#-acsl-chrono-simulator---setup-guide)
  - [Installation Workflow](#installation-workflow)
    - [0. Operating System Primer](#0-operating-system-primer)
      - [WSL2 Specific setup](#wsl2-specific-setup)
    - [1. Clone the repository](#1-clone-the-repository)
    - [2. Set Up the Required Packages with `installer.py`](#2-set-up-the-required-packages-with-installerpy)
    - [3. Build and Run from the Control Panel](#3-build-and-run-from-the-control-panel)
  - [🛠️ Troubleshooting](#️-troubleshooting)
    - [installer.py reported an error?](#installerpy-reported-an-error)
    - [Compiling Project Chrono manually](#compiling-project-chrono-manually)
    - [Chrono build issues?](#chrono-build-issues)
    - [VSG-specific build issues?](#vsg-specific-build-issues)

## Installation Workflow

The installation is divided into **four steps** and **requires access to the internet**:

### 0. Operating System Primer

> [!CAUTION]
> `installer.py` supports **only Ubuntu 22.04 LTS and Ubuntu 24.04 LTS**. It checks the version at startup and refuses to run on anything else. **Ubuntu 24.04 LTS is recommended.** On WSL2 or a virtual machine, install one of these two versions.

`acsl-chrono-simulator` can be compiled and run on all popular operating systems: Windows via WSL2, macOS via UTM, and natively on Ubuntu.

> [!NOTE]
> For **Ubuntu**, you can skip the rest of the contents in this section.

> [!NOTE]
> For **macOS**, the instructions for setting up UTM with GPU passthrough are not written here for brevity, but resources are readily available online. Once set up, Ubuntu running as a virtual machine on UTM can be treated as a native install workflow, and the rest of the contents in this section can be ignored.

> [!NOTE]
> If you are developing on **Windows via WSL2**, a few platform-specific quirks apply. These do not affect native Linux installs. The initial WSL2 installation and Ubuntu 24.04 LTS setup are omitted here, and the instructions below assume that WSL2 is already installed and that you are familiar with the basic setup and with using WSL2 on Windows.

> [!WARNING]
> macOS on UTM has some known render issues for visualizing rendered lines in Irrlicht and Vulkan. A fix is currently not known, but it will be included in the [Troubleshooting](#️-troubleshooting) section when available. All other functionalities are present.

#### WSL2 Specific setup

WSL2 can open and render windows for visualization, but a few configuration steps may be needed to make this reliable.

- <u>**Configure `.wslconfig` for memory, swap, vsyscall, and GUI applications**</u>

  WSL2 runs Linux inside a lightweight VM with its own resource limits and kernel command line, separate from Windows itself, and you might run into two potential problems:

  WSL2 defaults to allocating only about 50% of your total RAM to the Linux VM, with no swap file. Compiling the full codebase is a memory-hungry process, and sometimes the default allocation is not enough, causing the VM to OOM mid-build with cascading, confusing errors.

  Modern WSL2 kernels disable the legacy `vsyscall` syscall mechanism by default (`vsyscall=none`) for security. Some tools are old statically linked binaries that still rely on `vsyscall`. Without emulation enabled, they segfault instantly on launch.

  To fix this, open PowerShell (not WSL) and create or edit the file directly:

  ```powershell
  notepad $env:UserProfile\.wslconfig
  ```

  Note that `%UserProfile%` is the Windows equivalent of `$HOME`; it expands to `C:\Users\<you>`. This command opens or creates `C:\Users\<you>\.wslconfig` in Notepad.

  Paste in:

  ```ini
  [wsl2]
  guiApplications=true
  memory=28GB
  processors=20
  swap=16GB
  kernelCommandLine=vsyscall=emulate
  ```

  Adjust memory and processors to leave some headroom for Windows itself; do not allocate 100% of your system RAM or cores.

  Save and close Notepad, then restart the WSL2 VM so the new config takes effect:

  ```powershell
  wsl --shutdown
  ```

  Reopen your Ubuntu terminal and verify the kernel picked up the `vsyscall` setting:

  ```bash
  cat /proc/cmdline
  ```

  You should see `vsyscall=emulate` in the output.

- <u>**Install the locales package if missing and generate the locale**</u>

  ```bash
  sudo apt update
  sudo apt install -y locales
  sudo locale-gen en_US.UTF-8
  ```

  Set it as the system default:

  ```bash
  sudo update-locale LANG=en_US.UTF-8 LC_ALL=en_US.UTF-8
  ```

  Optionally run `sudo dpkg-reconfigure locales` for the interactive picker if you want to double-check `en_US.UTF-8 UTF-8` is selected.

  Shut down the Ubuntu machine:

  ```bash
  sudo shutdown -h now
  ```

  Restart WSL2 so the environment reloads cleanly. In PowerShell (not in Ubuntu), run:

  ```powershell
  wsl --shutdown
  ```

  Reopen your Ubuntu terminal and verify:

  ```bash
  locale
  ```

  All fields should show `en_US.UTF-8` with no "cannot open" errors.

- <u>**Fix GUI windows not showing**</u>

  Minimal rootfs images often lack:

  ```bash
  sudo apt install -y dbus-x11 mesa-utils libgl1-mesa-glx
  ```

  Install `gedit` to test:

  ```bash
  sudo apt install -y gedit
  ```

  Shut down WSL:

  ```bash
  sudo shutdown -h now
  ```

  It is important that you shut down WSL itself after this, so in PowerShell (not in Ubuntu), run:

  ```powershell
  wsl --shutdown
  ```

  Restart WSL and try launching `gedit`; it should now show on screen.

  ```bash
  gedit
  ```

- <u>**Hardware-accelerated Vulkan (VSG) requires a newer Mesa than Ubuntu 22.04/24.04 ships by default**</u>

  Ubuntu 22.04/24.04's stock `mesa-vulkan-drivers` package does not include the `dzn` (Vulkan-over-D3D12) driver needed for WSL2 GPU acceleration. To get it:

  ```bash
  sudo add-apt-repository ppa:kisak/turtle
  sudo apt update
  sudo apt upgrade
  ```

  Verify with:

  ```bash
  vulkaninfo --summary | grep -i deviceName
  ```

  You should see your actual GPU listed, for example `Microsoft Direct3D12 (NVIDIA GeForce ...)`, rather than only `llvmpipe`.

  > [!CAUTION]
  > This adds a third-party PPA and upgrades system-wide Mesa packages, which also affects your OpenGL/Irrlicht rendering path. This is not done by `installer.py` — it's a deliberate, manual system change. Review the PPA before adding it, and consider testing your Irrlicht-based build still works correctly afterward.

- **On laptops with both an integrated and discrete GPU**, Mesa's `dzn` driver may default to the integrated GPU. Force the discrete GPU explicitly:

  ```bash
  export MESA_D3D12_DEFAULT_ADAPTER_NAME=NVIDIA
  ```

  Replace `NVIDIA` with `AMD` or the appropriate vendor name for your discrete GPU. Add this to `~/.bashrc` to make it persistent once confirmed working.

> [!NOTE]
> Even with all of the above, VSG performance on WSL2 may still be slightly lower than on native Linux or native Windows, but the difference is often negligible in practice. The `dzn` driver still introduces some CPU-side translation overhead per Vulkan call, so the impact is present if you are trying to squeeze out the smallest possible performance gains. For most use cases this is not a major issue, but native Linux or native Windows will still offer the best peak VSG/Vulkan performance.

### 1. Clone the repository

This repository uses Git LFS (Large File Storage) for large binary assets such as meshes and textures, so it must be set up correctly before running the installer.

```bash
# Install Git LFS
sudo apt-get update
sudo apt-get install git-lfs
```

Next, fork the repository and clone your fork.

> [!NOTE]
> We assume the user has a GitHub account and knows how to create and maintain forks.

> [!WARNING]
> You are strongly encouraged to fork this repository and work from your fork. This helps us maintain the main repository and makes it easier for you to contribute changes back to the project.

```bash
# Clone your fork
git clone --recurse-submodules https://github.com/<your-username>/acsl-chrono-simulator.git
```

After cloning, make sure the Git LFS objects are downloaded:

```bash
# Navigate to the repository
cd <path-to-acsl-chrono-simulator>/

# Pull the LFS objects
git lfs pull
```

> [!NOTE]
> Replace the clone URL with your own fork or the lab’s canonical repository as appropriate. The `--recurse-submodules` flag is required because it pulls in Project Chrono (`libraries/chrono`), the ROS 2 message packages inside `libraries/chrono-ros-messages/src/`, and the third-party libraries in `libraries/third-party/` that later steps depend on.


### 2. Set Up the Required Packages with `installer.py`

> [!CAUTION]
> This python script requires **root access** and installs packages directly on your system. **Never run scripts from the internet without reviewing them first.**
>
> By executing `installer.py`, you acknowledge that you do so at your own discretion and risk. The **Advanced Control Systems Lab (ACSL)** is not responsible for any damage, misconfiguration, or data loss resulting from the use of this script.
>
> We strongly recommend opening `scripts/installer.py` in a text editor and inspecting its contents before running it.

This step installs all dependencies required for both Project Chrono and `acsl-chrono-simulator`. The script also sets up environment variables and system configuration. Finally, it installs ROS2, sets up the required ROS2 environment and compiles the libraries for Project Chrono.

**Instructions:**

```bash
# Navigate to the scripts folder in the project root directory
cd <path-to-acsl-chrono-simulator>/scripts/

# Run the installer as root
sudo python3 installer.py
```

> [!NOTE]
> - This script installs common build tools (`cmake`, `g++`, `python3`, etc.), graphics dependencies (OpenGL, Vulkan, GLFW), and third-party libraries required by Chrono, including VulkanSceneGraph (VSG), which is built from source.
> - Installation may take a while depending on your system and internet speed; the VSG dependency chain in particular can take a significant amount of time.
> - It also installs what the Control Panel GUI needs: `python3-tk`, plus `numpy` and `pymoo` (user-level `pip` install) for the Genetic Algorithm tuner.
> - After the script finishes, run it again to verify that all dependencies are detected as installed. For more information, refer to the [Troubleshooting](#️-troubleshooting) section.

### 3. Build and Run from the Control Panel

Once `installer.py` has finished, everything else is done from the Control Panel GUI. There is no need to run `cmake` or `make` yourself:

```bash
cd <path-to-acsl-chrono-simulator>
python3 scripts/gui.py
```

Click **Build** on the Simulator page (the first build runs `cmake` for you), then **Run**. See [How to Use the Simulator](How-to-Use-the-Simulator) for a tour of the GUI.

## 🛠️ Troubleshooting

### installer.py reported an error?

`installer.py` shows each error in its window and prints the details in the terminal you launched it from. Re-run the installer to retry: it detects what is already installed and skips it. If the problem persists, open an issue on the [main repository](https://github.com/andrealaffly/acsl-chrono-simulator/issues) with the terminal output attached.

### Compiling Project Chrono manually

`installer.py` configures and compiles Project Chrono for you. If you need to (re)build Chrono yourself, for example after the installer finished installing packages but the Chrono build failed, run:

```bash
# Navigate to the libraries folder
cd <path-to-acsl-chrono-simulator>/libraries/

# Source the local ROS 2 setup
source chrono-ros-messages/install/local_setup.bash

# Navigate into the build directory
cd chrono-build/

# Run CMake configuration
ccmake ../chrono/
```

Set these values in the `ccmake` configuration (the same ones `installer.py` uses):

| CMake Option                | Value   |
|-----------------------------|---------|
| `CMAKE_BUILD_TYPE`          | Release |
| `ENABLE_MODULE_CASCADE`     | ON      |
| `ENABLE_MODULE_IRRLICHT`    | ON      |
| `ENABLE_MODULE_MULTICORE`   | ON      |
| `ENABLE_MODULE_OPENGL`      | ON      |
| `ENABLE_MODULE_POSTPROCESS` | ON      |
| `ENABLE_MODULE_VEHICLE`     | ON      |
| `ENABLE_MODULE_VSG`         | ON      |

> [!TIP]
> Set any options that are not already populated one at a time. Press `Space` to toggle a setting, then `c` to reconfigure. Repeat `c` until the configuration succeeds, then press `g` to generate the build files.

Then compile:

```bash
make -j$(nproc)
```

> [!NOTE]
> After a successful build, the Project Chrono example programs are placed in `libraries/chrono-build/bin/`, including the VSG demos (`demo_VSG_*`). Running one (`./<name-of-demo>`) is a good way to confirm that the VSG module built and linked correctly.

### Chrono build issues?
Check the [Google group](https://groups.google.com/g/projectchrono) maintained by Project Chrono.

### VSG-specific build issues?

VSG, vsgXchange, and vsgImGui are under active development, and their latest tags are not always compatible with each other or with this repository's Chrono release. `installer.py` therefore pins known-working versions (`VSG_REPOSITORIES` in `scripts/installer.py`: VulkanSceneGraph `v1.1.4`, vsgXchange `v1.1.2`, vsgImGui `v0.6.0`) and builds them in `scripts/cache/vsg/`. If you change these pins, check compatibility carefully: mismatches usually show up as `find_package(vsg)` version errors or missing-symbol compile errors in the `chrono_vsg` sources.

## Technical details

[Application build reference](Build-Reference) · [Libraries and lockstep interfaces reference](Libraries-and-Lockstep-Reference) · [Scripts and graphical interface reference](Scripts-Reference). See [Technical Reference](Technical-Reference) for all detailed guides.

