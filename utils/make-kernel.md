# install toolchain

Need to install cross-compiling toolchain since Ubunut is x86_64 arch.

```sh
# arm
sudo apt-get install gcc-aarch64-linux-gnu libncurses5-dev  build-essential git bison flex libssl-dev

# x86_64
sudo apt install -y build-essential libncurses-dev bison flex libssl-dev libelf-dev bc git
```

# clone kernel

```sh
makdir -P /code && cd /code

# vpn doesn't support git:// protocol
nohup git clone https://git.kernel.org/pub/scm/linux/kernel/git/torvalds/linux.git /code/linux &
```

## dev and bug-fix branches

| Subsystem | Dev branch | Bug-fix branch (current release) | Commit subject prefix | Git URL |
|---|---|---|---|---|
| Scheduler | `sched/core` | `sched/urgent` | `sched:`, `sched/<area>:` (e.g. `sched/fair:`) | https://git.kernel.org/pub/scm/linux/kernel/git/tip/tip.git |
| Locking | `locking/core` | `locking/urgent` | `locking/<area>:` (e.g. `locking/mutex:`) | https://git.kernel.org/pub/scm/linux/kernel/git/tip/tip.git |
| IRQ | `irq/core` | `irq/urgent` | `irq:`, `genirq:`, `irqchip:`, `irqchip/<driver>:` | https://git.kernel.org/pub/scm/linux/kernel/git/tip/tip.git |
| Timers | `timers/core` | `timers/urgent` | `timers:`, `hrtimers:`, `clocksource:`, `clockevents:` | https://git.kernel.org/pub/scm/linux/kernel/git/tip/tip.git |
| x86 | `x86/core` and other topic branches | `x86/urgent` | `x86/<area>:` (e.g. `x86/mm:`) | https://git.kernel.org/pub/scm/linux/kernel/git/tip/tip.git |
| Memory management | `mm-unstable`, `mm-stable` | `mm-hotfixes-unstable`, `mm-hotfixes-stable` | `mm:`, `mm/<area>:` (e.g. `mm/slab:`) | https://git.kernel.org/pub/scm/linux/kernel/git/akpm/mm.git |
| Networking — features | `main` | Use `net.git` below | `net:` or protocol/driver prefix (e.g. `tcp:`) | https://git.kernel.org/pub/scm/linux/kernel/git/netdev/net-next.git |
| Networking — fixes | Not a feature tree | `main` | `net:` or protocol/driver prefix (e.g. `tcp:`) | https://git.kernel.org/pub/scm/linux/kernel/git/netdev/net.git |
| Block / I/O | `for-next` | `block-<release>`; sometimes `block-<release>-fixes` | `block:`, `blk-mq:` or component/driver prefix | https://git.kernel.org/pub/scm/linux/kernel/git/axboe/linux.git |
| Cgroup | `for-next` | `for-<release>-fixes` | `cgroup:` | https://git.kernel.org/pub/scm/linux/kernel/git/tj/cgroup.git |
| DRM / graphics | `drm-next` | `drm-fixes` | `drm:`, `drm/<area>:` (e.g. `drm/i915:`) | https://gitlab.freedesktop.org/drm/kernel.git |
| ext4 | `dev` | `fixes` | `ext4:` | https://git.kernel.org/pub/scm/linux/kernel/git/tytso/ext4.git |
| USB | `usb-next` | `usb-linus` | `usb:` (e.g. `usb: xhci:`) | https://git.kernel.org/pub/scm/linux/kernel/git/gregkh/usb.git |
| Driver core | See note below | No dedicated fix branch currently published; see note below | `driver core:` | https://git.kernel.org/pub/scm/linux/kernel/git/gregkh/driver-core.git |
| Cross-subsystem integration | `master` | None; fixes go through the relevant subsystem | Prefix of the affected subsystem; no tree-specific prefix | https://git.kernel.org/pub/scm/linux/kernel/git/next/linux-next.git |
| Linus’s mainline | `master` | `master` receives subsystem fix pull requests | Prefix of the affected subsystem; no tree-specific prefix | https://git.kernel.org/pub/scm/linux/kernel/git/torvalds/linux.git |

Bug-fix branches above are for fixes targeting the current mainline release, not stable-kernel backport queues. Non-urgent fixes may still go through a development branch; maintainers decide the route. For tip, mainline bug fixes should apply against mainline even if the maintainer will queue them in an urgent branch.

Branch names were checked against the published refs on 2026-11-02. `<release>` is the major.minor version, not a literal branch name: examples currently include `block-7.4`, `block-7.4-fixes`, and `for-7.4-fixes`. Check the maintainer's latest pull request or guidance to select the active release branch; old release branches may remain published. The Block / I/O row covers block-layer fixes; io_uring uses separate `io_uring-<release>` branches in the same repository.

Memory management: `mm-hotfixes-unstable` is the staging queue and `mm-hotfixes-stable` is the stabilized hotfix queue. Here, “stable” describes the queue, not the kernel.org stable release trees. ext4 also publishes `for-stable`, which is separate from its mainline `fixes` branch.

Prefixes follow the code being changed, not the Git remote or target branch. Check recent commits touching the same files for the preferred spelling and capitalization.

The email tag is separate from the commit subject prefix: use `[PATCH net-next]` for networking development and `[PATCH net]` for networking fixes. Other subsystems generally use `[PATCH]`, unless their maintainers specify otherwise.

Driver core: select the base branch according to current maintainer guidance; do not assume `driver-core-next` or `driver-core-linus` is available. The repository currently publishes `main`, `master`, and topic branches rather than those dedicated queue names. Mainline is a suitable base for mainline fixes unless the maintainer requests another base.

```sh
# ~/.zshrc
LINUX_PWD="/Volumes/code/linux"

linux_remote_add() {
    local repo="${1:-/Volumes/code/linux}"
    local remote url current_url

    git -C "$repo" rev-parse --git-dir >/dev/null || return $?

    for remote url in                                                                   \
        tip     https://git.kernel.org/pub/scm/linux/kernel/git/tip/tip.git             \
        mm      https://git.kernel.org/pub/scm/linux/kernel/git/akpm/mm.git             \
        net     https://git.kernel.org/pub/scm/linux/kernel/git/netdev/net-next.git     \
        cgroup  https://git.kernel.org/pub/scm/linux/kernel/git/tj/cgroup.git           \
        ext4    https://git.kernel.org/pub/scm/linux/kernel/git/tytso/ext4.git          \
        blockio https://git.kernel.org/pub/scm/linux/kernel/git/axboe/linux.git         \
        drm     https://gitlab.freedesktop.org/drm/kernel.git                           \
        usb     https://git.kernel.org/pub/scm/linux/kernel/git/gregkh/usb.git          \
        driver  https://git.kernel.org/pub/scm/linux/kernel/git/gregkh/driver-core.git
    do
        if current_url=$(git -C "$repo" remote get-url "$remote" 2>/dev/null); then
            if [[ "$current_url" != "$url" ]]; then
                printf 'Refusing to change remote %s: %s (expected %s)\n' \
                    "$remote" "$current_url" "$url" >&2
                return 1
            fi
            printf 'Already configured: %s\n' "$remote"
        else
            git -C "$repo" remote add "$remote" "$url" || return $?
            printf 'Added: %s\n' "$remote"
        fi
    done
}

linux_remote_rm() {
    git remote | while IFS= read -r remote; do
        [[ "$remote" == origin ]] || git remote remove "$remote"
    done
}

linux_fetch() {
    local repo="$LINUX_PWD"
    local remote branch

    # driver is registered, but its development branch is not yet selected.
    # Fetch x86/core only; add other x86 topic branches here as needed.
    for remote branch in            \
        tip         sched/core      \
        tip         locking/core    \
        tip         irq/core        \
        tip         timers/core     \
        tip         x86/core        \
        mm          mm-stable       \
        net         main            \
        cgroup      for-next        \
        ext4        dev             \
        blockio     for-next
        # drm         drm-next       \
        # usb         usb-next       \
    do
        git -C "$repo" fetch "$remote" "$branch" || return $?
    done
}
```

## fetch tag

```sh
# fetch all tags
git fetch --tags

# fetch src(remote) tag as dst(local) tag
git fetch stable refs/tags/v6.1.120:refs/tags/v6.1.120

# list specific tag commit hash
git ls-remote stable refs/tags/v6.1.120

# filter tags
git tag -l | grep "v6.1.120*"

git show v6.1.120
```

# make ramfs

Linux needs root fs to start, we can do this by make a ramfs by busybox.

## make busybox

```sh
wget -P /code/ https://busybox.net/downloads/busybox-1.33.1.tar.bz2
tar -xjf busybox-1.33.1.tar.bz2 -C /code/
cd /code/busybox-1.33.1/
```

* specify compiler platform

    ```sh
    export ARCH=arm64 export CROSS_COMPILE=aarch64-linux-gnu-
    ```

* config busybox

    Remove networking/tc.c

    ```sh
    make menuconfig ARCH=arm64 ---> Settings --->  [*] Build static binary (no shared libs)
    ```

* make

    ```sh
    make -j$(nproc)
    make CONFIG_PREFIX=/code/ramfs install
    ```

_install dir under busybox is generated after successful make

## config ramfs

We need additional config to start init process:

* mkdir mkdir etc dev lib

    ```sh
    cd /code/busybox-1.33.1/_install
    mkdir -p etc/init.d dev lib
    ls
    # bin  dev  etc  lib  linuxrc  sbin  usr
    ```

* vim etc/profile

    This is a shell configuration file executed when a user logs into a shell

    ```sh
    #!/bin/sh
    export HOSTNAME=jemmy
    export USER=root
    export HOME=/home
    export PS1="[$USER@$HOSTNAME \W]\# "
    PATH=/bin:/sbin:/usr/bin:/usr/sbin
    LD_LIBRARY_PATH=/lib:/usr/lib:$LD_LIBRARY_PATH
    export PATH LD_LIBRARY_PATH
    ```

* vim etc/inittab

    This is the configuration file for the init process (PID 1), which is the first process started by the Linux kernel during boot. It tells init how to manage system initialization, runlevels, and processes.

    ```sh
    ::sysinit:/etc/init.d/rcS   #Runs the /etc/init.d/rcS script at boot.
    ::respawn:-/bin/sh          # Starts a login shell
    ::askfirst:-/bin/sh
    ::ctrlaltdel:/bin/umount -a -r  # Defines behavior for Ctrl+Alt+Del
    # ::ctrlaltdel:/sbin/reboot
    ```

* vim etc/fstab

    This file lists filesystems to be mounted during boot, specifying their mount points, types, and options.

    ```sh
    #device  mount-point        type     options    dump fsck order
    proc    /proc               proc    defaults    0   0
    tmpfs   /tmp                tmpfs   defaults    0   0
    sysfs   /sys                sysfs   defaults    0   0
    tmpfs   /dev                tmpfs   defaults    0   0
    debugfs /sys/kernel/debug   debugfs defaults    0   0
    kmod_mount /mnt             9p      trans=virtio 0  0
    ```

* vim etc/init.d/rcS

    This is a shell script executed during system initialization (often triggered by inittab’s sysinit entry). It performs early setup tasks.

    ```sh
    #!/bin/sh

    mkdir -p /proc /sys /tmp /mnt /dev /etc /var

    # Create essential device nodes
    mknod -m 622 /dev/console c 5 1
    mknod -m 666 /dev/null c 1 3
    mknod -m 666 /dev/zero c 1 5
    mknod -m 666 /dev/tty c 5 0

    /bin/mount -a
    # Mount virtual filesystems
    mount -t proc proc /proc
    mount -t sysfs sysfs /sys
    mount -t devtmpfs none /dev
    mkdir -p /dev/pts
    mount -t devpts devpts /dev/pts

    # Optional: run mdev
    /sbin/mdev -s
    ```

    ```sh
    chmod 0777 etc/init.d/rcS
    ```

* Note:
    1. busybox 作为linuxrc启动后， 会读取/etc/profile, 这里面设置了一些环境变量和shell的属性
    2. 根据/etc/fstab提供的挂载信息， 进行文件系统的挂载
    3. busybox 会从 /etc/inittab中读取sysinit并执行， 这里sysinit指向了/etc/init.d/rcS
    4. /etc/init.d/rcS 中 ，mdev -s 这条命令很重要， 它会扫描/sys目录，查找字符设备和块设备，并在/dev下mknod

* dev dir

    ```sh
    cd busybox-1.33.1/_install/dev

    sudo mknod -m 622 console c 5 1
    sudo mknod -m 666 null c 1 3
    sudo mknod -m 666 zero c 1 5
    sudo mknod -m 666 tty c 5 0
    ```

    Without console, user output can't print

* lib dir

    copy system lib to lib

    ```sh
    cd /code/busybox-1.33.1/_install/lib
    cp /usr/lib/x86_64-linux-gnu/*.so* -a .
    cp /usr/aarch64-linux-gnu/lib/*.so*  -a .
    ```

copy the ramfs to /code/ramfs:

```sh
cp -r /code/busybox-1.33.1/_install/* /code/ramfs
```

# make diskfs

1. Create an Empty Disk Image

    ```sh
    cd /code
    dd if=/dev/zero of=rootfs.ext4 bs=1M count=512
    ```

2. Format the Image

    ```sh
    mkfs.ext4 rootfs.ext4
    ```

3. Mount and Populate the Image

    ```sh
    # copy busybox
    mkdir /code/mnt
    sudo mount -o loop rootfs.ext4 /code/mnt

    sudo cp -r /path/to/busybox-1.36.1/_install/* /code/mnt/

    # copy LTP
    sudo mkdir -p mnt/opt/ltp
    sudo cp -rL /opt/ltp/* mnt/opt/ltp/  # LTP for aarch64
    ```

4. Verify Size

    ```sh
    du -sh mnt/  # Before unmounting, if still mounted
    ls -lh rootfs.ext4
    ```

5. Unmount

    ```sh
    sudo umount mnt
    ```

## bash

有些内核测试脚本需要bash才能执行，busybox里面自带的是sh，只能支持posix的标准shell，因此需要自己下载编译bash，并安装到内核的root目录下

```sh
wget https://ftp.gnu.org/gnu/bash/bash-5.0.tar.gz
tar xf bash-5.0.tar.gz
cd bash-5.0
./configure --host=aarch64-linux-gnu --prefix=/home/xxx/linux/linux-stable/root
make
make install
```

fmt

```sh
wget http://ftp.gnu.org/gnu/coreutils/coreutils-9.0.tar.xz
tar xf coreutils-9.0.tar.xz
cd coreutils-9.0
./configure --host=aarch64-linux-gnu --disable-nls  --prefix=/home/xxx/linux/linux-stable/root/gnu
make
make install
```

## ready-to-use-x86

```sh
# 1. download
wget https://cloud-images.ubuntu.com/jammy/current/jammy-server-cloudimg-amd64-root.tar.xz

sudo tar -xf jammy-server-cloudimg-amd64-root.tar.xz -C initramfs

# 2. Pack as initramfs
cd initramfs

vim init
```

```sh
#!/bin/sh

# Mount essential filesystems
mount -t devtmpfs devtmpfs /dev
mount -t proc proc /proc
mount -t sysfs sysfs /sys
mount -t tmpfs tmpfs /tmp

# Run the real init (systemd)
exec /sbin/init
```

```sh
chmod +x init

# enale password-less login
cd initramfs
# etc/shadow
change <root:*:20382:0:99999:7:::> to <root::20382:0:99999:7:::>

find . | cpio -H newc -o | gzip > ../initramfs.img

# 3. Boot QEMU
qemu-system-x86_64 \
    -m 65536 \
    -smp 112 \
    -kernel ~/code/linux/arch/x86/boot/bzImage \
    -initrd initramfs.img \
    -append "console=ttyS0" \
    -nographic
```

# make kernel

* [How to use the Microsoft Linux kernel v6 on Windows Subsystem for Linux version 2 (WSL2)](https://learn.microsoft.com/en-us/community/content/wsl-user-msft-kernel-v6)

## config

generate .config by arch/arm64/configs/defconfig

```shell
make defconfig ARCH=arm64
```

* .config for ramfs:

    ```sh
    CONFIG_DEBUG_INFO=y
    CONFIG_INITRAMFS_SOURCE="/code/ramfs" # the root dir of the ramfs
    CONFIG_INITRAMFS_ROOT_UID=0
    CONFIG_INITRAMFS_ROOT_GID=0
    CONFIG_DEBUG_SECTION_MISMATCH=y # prohibit inline while debuging
    ```

* .config for diskfs

    ```sh
    CONFIG_BLK_DEV_INITRD=n
    CONFIG_INITRAMFS_SOURCE=""
    CONFIG_EXT4_FS=y
    CONFIG_VIRTIO_BLK=y
    ```

```sh
# 1. General Perf Support
CONFIG_PERF_EVENTS=y
CONFIG_HW_PERF_EVENTS=y
CONFIG_FTRACE=y
CONFIG_FUNCTION_TRACER=y
CONFIG_STACKTRACE=y
CONFIG_KALLSYMS=y
CONFIG_KALLSYMS_ALL=y
CONFIG_DEBUG_FS=y

# Optional (recommended for more metrics/tools):
CONFIG_TRACING=y
CONFIG_SCHED_TRACER=y
CONFIG_FTRACE_SYSCALLS=y
CONFIG_FUNCTION_GRAPH_TRACER=y
CONFIG_TRACEPOINTS=y

# 2. eBPF Core Support, For loading and running BPF programs:
CONFIG_BPF=y
CONFIG_BPF_SYSCALL=y
CONFIG_BPF_JIT=y
CONFIG_HAVE_EBPF_JIT=y
CONFIG_CGROUP_BPF=y
CONFIG_BPF_EVENTS=y
CONFIG_BPF_LSM=y        # if you want LSM hooks
CONFIG_KPROBE_EVENTS=y
CONFIG_UPROBE_EVENTS=y
CONFIG_NET=y            # networking needed for tc/xdp

# 3. Networking + XDP (optional, if using eBPF for packet filtering)
CONFIG_BPF_JIT=y
CONFIG_NETFILTER_XT_MATCH_BPF=m
CONFIG_NETFILTER_XT_TARGET_BPF=m
CONFIG_XDP_SOCKETS=y
CONFIG_BPF_STREAM_PARSER=y

# 4. Helpers for bcc / bpftrace
CONFIG_IKHEADERS=m

# 5. Debugging / Development (optional but useful)
CONFIG_DEBUG_INFO=y
CONFIG_DEBUG_INFO_BTF=y
CONFIG_DEBUG_INFO_DWARF4=y
CONFIG_DEBUG_INFO_REDUCED=n
CONFIG_DEBUG_INFO_SPLIT=n
```

## make

```sh
time make -j$(nproc) ARCH=arm64 Image  CROSS_COMPILE=aarch64-linux-gnu-
```

To speed up compile we only build Image, exclude modules.

Just press Enter to accept the default when encounter a choice.

## start

```sh
# 1. roofs: ramfs
qemu-system-aarch64 \
    -m 4096M -smp 8 \
    -cpu cortex-a57 \
    -machine virt \
    -kernel ./arch/arm64/boot/Image \
    -append "rdinit=/linuxrc nokaslr console=ttyAMA0 loglevel=8" \
    -nographic

qemu-system-x86_64 \
    -machine q35 \
    -cpu max \
    -m 8196 \
    -kernel "/code/kern/arch/x86/boot/bzImage" \
    -nic user,model=virtio-net-pci \
    -append "nokaslr console=ttyS0 loglevel=8" \
    -nographic

# terminate qemu
ctl + a, x

# with diskfs as root fs
qemu-system-aarch64 \
    -m 4096M -smp 8 \
    -cpu cortex-a57 \
    -machine virt \
    -kernel arch/arm64/boot/Image \
    -hda /code/rootfs.ext4 \
    -append "root=/dev/vda rw nokaslr console=ttyAMA0 loglevel=8" \
    -nographic
```

```sh
# 2. rootfs: ArchLinux.utm
alias qemu-on='sudo qemu-system-aarch64 \
    -accel hvf \
    -machine virt \
    -cpu max \
    -m 8196 \
    -drive file=/Volumes/code/ArchLinux.utm/Data/BB208CBD-BFB4-4895-9542-48527C9E5473.qcow2,format=qcow2 \
    -kernel "/Volumes/code/linux/arch/arm64/boot/Image" \
    -nic vmnet-shared \
    -virtfs local,path=/Volumes/code,mount_tag=code,security_model=mapped-xattr \
    -append "root=/dev/vda2" -nographic'

alias numa-on='sudo qemu-system-aarch64 \
    -accel hvf \
    -machine virt \
    -cpu max \
    -smp cpus=8,sockets=4,cores=2,threads=1 \
    -m 16384 \
    -object memory-backend-ram,id=mem0,size=4G \
    -object memory-backend-ram,id=mem1,size=4G \
    -object memory-backend-ram,id=mem2,size=4G \
    -object memory-backend-ram,id=mem3,size=4G \
    -numa node,nodeid=0,cpus=0-1,memdev=mem0 \
    -numa node,nodeid=1,cpus=2-3,memdev=mem1 \
    -numa node,nodeid=2,cpus=4-5,memdev=mem2 \
    -numa node,nodeid=3,cpus=6-7,memdev=mem3 \
    -drive file=/Volumes/code/ArchLinux.utm/Data/BB208CBD-BFB4-4895-9542-48527C9E5473.qcow2,format=qcow2,if=none,id=disk0 \
    -device virtio-blk-pci,drive=disk0 \
    -kernel /Volumes/code/linux/arch/arm64/boot/Image \
    -append "root=/dev/vda2 console=ttyAMA0 console=ttyAMA1 console=hvc0" \
    -nic vmnet-shared \
    -virtfs local,path=/Volumes/code,mount_tag=code,security_model=mapped-xattr \
    \
    -serial mon:stdio \
    -serial telnet:127.0.0.1:4445,server,nowait \
    -device virtio-serial-pci \
    -device virtconsole,chardev=char0 \
    -chardev socket,id=char0,path=/tmp/hvc0,server=on,wait=off \
    -nographic'
```

```sh
# 3. UTM roofs with libvirt
function vm_start {
    local vm_state connection_error
    local uri='qemu:///system?socket=/opt/homebrew/var/run/libvirt/libvirt-sock'
    local -i deadline

    sudo brew services start libvirt || return $?

    if ! sudo pgrep -x virtlogd >/dev/null; then
        sudo /opt/homebrew/sbin/virtlogd --daemon || return $?
    fi

    # Homebrew can return before libvirt is accepting connections.
    deadline=$((SECONDS + 30))
    until connection_error=$(sudo env LC_ALL=C virsh -c "$uri" list --name 2>&1); do
        if (( SECONDS >= deadline )); then
            printf 'libvirt did not become ready within 30 seconds:\n%s\n' "$connection_error" >&2
            return 1
        fi
        sleep 1
    done

    vm_state=$(sudo env LC_ALL=C virsh -c "$uri" domstate Arch) || return $?
    case "$vm_state" in
        'shut off') sudo virsh -c "$uri" start Arch ;;
        running) printf 'Arch is already running.\n' ;;
        *)
            printf 'Arch is in state "%s"; not starting it.\n' "$vm_state" >&2
            return 1
            ;;
    esac
}

function vm_stop {
    local vm_state active_vms
    local -i deadline

    vm_state=$(sudo env LC_ALL=C virsh domstate Arch) || return $?
    if [[ "$vm_state" != 'shut off' ]]; then
        sudo virsh shutdown Arch || return $?
        deadline=$((SECONDS + 120))
        while true; do
            vm_state=$(sudo env LC_ALL=C virsh domstate Arch) || return $?
            [[ "$vm_state" == 'shut off' ]] && break
            if (( SECONDS >= deadline )); then
                printf 'Arch did not shut down within 120 seconds; leaving daemons running.\n' >&2
                return 1
            fi
            sleep 1
        done
    fi

    active_vms=$(sudo virsh list --name) || return $?
    if [[ -n "$active_vms" ]]; then
        printf 'Other VMs are still active; leaving daemons running:\n%s\n' "$active_vms" >&2
        return 1
    fi

    sudo brew services stop libvirt || return $?
    if sudo pgrep -x virtlogd >/dev/null; then
        sudo pkill -TERM -x virtlogd || return $?
    fi
    printf 'Arch is shut off; libvirt and virtlogd have been stopped.\n'
}

function vm_cso {
    if (( $# == 0 )); then
        sudo virsh console Arch
    elif (( $# == 1 )) && [[ "$1" == [0-3] ]]; then
        sudo virsh console Arch --devname "ua-hvc$1"
    else
        printf 'Usage: vm_cso [0|1|2|3]\n' >&2
        return 2
    fi
}

alias vm_mk='source bee-init && make Image -j$(nproc) ARCH=arm64 LLVM=1 HOSTCFLAGS="$HOSTCFLAGS -DO_LARGEFILE=0"  KBUILD_HOSTLDFLAGS="" "$@"'
alias vm_def='sudo virsh define /Users/jemmy/.config/libvirt/arch-linux.xml'
alias vm_undef='sudo virsh undefine Arch --nvram'
alias vm_list='sudo virsh list --all'
```

## gdb

[vs code installs c/c++ plugin](https://marketplace.visualstudio.com/items?itemName=ms-vscode.cpptools)

```sh
qemu-system-aarch64 \
    -m 4096M -smp 8 -cpu cortex-a57 \
    -machine virt -kernel arch/arm64/boot/Image \
    -append "rdinit=/linuxrc nokaslr console=ttyAMA0 loglevel=8" \
    -nographic -S -gdb tcp::6688
```

./vscode/launch.json:

```json
{
    // Use IntelliSense to learn about possible attributes.
    // Hover to view descriptions of existing attributes.
    // For more information, visit: https://go.microsoft.com/fwlink/?linkid=830387
    "version": "0.2.0",
    "configurations": [
        {
            "name": "kernel debug",
            "type": "cppdbg",
            "request": "launch",
            "program": "/code/linux/vmlinux",
            "cwd": "${workspaceFolder}",
            "MIMode": "gdb",
            "miDebuggerPath":"/usr/bin/gdb-multiarch",
            "miDebuggerServerAddress": "localhost:6688",
            "stopAtEntry": true,
            "setupCommands": [
                {
                    "description": "enable pretty print for gdb",
                    "text": "-enable-pretty-printing",
                    "ignoreFailures": true
                }
            ]
        }
    ]
}
```

or config "configurations" to xxx.code-workspace:

```json
{
    "launch": {
        "version": "0.2.0",
        "configurations": [
            ...
        ]
    }
}
```

## cleanup

```sh
# Removes most generated files (e.g., object files, binaries) but keeps the configuration (.config)
make clean

# Removes all generated files, including the .config file and backup files, returning the source tree to a pristine state
make mrproper

# Goes even further than mrproper by removing editor backup files, patch files, and other miscellaneous leftovers.
make distclean
```

## make on macOS

* [Kernel Programming Template for macOS + arm64 + VS Code](https://github.com/mastermakrela/kernel-dev)
* [Compiling Linux kernel on macOS](https://mastermakrela.com/kernel/lkp/kernel-dev-on-macos)
* [Building Linux kernel on macOS natively](https://seiya.me/blog/building-linux-on-macos-natively)

1. make a case-sensitive partiton

    Open `Disk Utility.app` and create an `APFS (Case-sensitive) partition`. You don't need to specify the size because it will scale automatically.

2. install tools and config environment

    [Bee Headers](https://github.com/bee-headers/homebrew-bee-headers) provides a set of headers including `byteswap.h`, `elf.h`, and `endian.h` that are required to build the Linux kernel. This project allows easy installation of these headers via Homebrew.

    ```
    # brew tap bee-headers/bee-headers
    brew tap bee-headers/bee-headers
    brew install bee-headers/bee-headers/bee-headers

    brew install make llvm lld findutils gnu-sed libelf qemu
    ```

    ```sh
    # ~/.zshrc
    export OPENSSL_ROOT=$(brew --prefix openssl)
    # prefer llvm rather than default clang provided by xcode
    export PATH="$(brew --prefix llvm)/bin:$PATH"
    ```

3. make kernel

    ```sh
    make defconfig ARCH=arm64 LLVM=1

    # source with every new shell:
    source bee-init
    time make Image -j$(nproc) ARCH=arm64
    ```

4. start qemu

    [Download the Arch Linux for UTM](https://mac.getutm.app/gallery/archlinux-arm)

    ```sh
    # -nic vmnet-shared needs root privilege
    sudo qemu-system-aarch64 \
        -machine virt \
        -cpu max \
        -m 8196 \
        -drive file=/Volumes/code/ArchLinux.utm/Data/BB208CBD-BFB4-4895-9542-48527C9E5473.qcow2,format=qcow2 \
        -kernel "/Volumes/code/linux/arch/arm64/boot/Image" \
        -nic vmnet-shared \
        -append "root=/dev/vda2" -nographic
    ```

## hvf

* [在 MacOS 上做 Linux 内核开发的一些有趣经验和坑](https://blog.hackret.com/2023/07/564/)

```sh
brew install libvirt
sudo brew services start libvirt
sudo virtlogd -d

mkdir -p /Users/jemmy/.config/libvirt/qemu/nvram/
cp /opt/homebrew/Cellar/qemu/10.0.3/share/qemu/edk2-arm-vars.fd /Users/jemmy/.config/libvirt/qemu/nvram/Arch_VARS.fd

# arch-linux.xml is in the same path with make-kernel.md
sudo virsh define /Users/jemmy/.config/libvirt/arch-linux.xml
sudo virsh undefine Arch --nvram

sudo virsh list --all

sudo virsh start Arch
sudo virsh shutdown Arch
sudo virsh destroy Arch

sudo virsh console Arch

# mount shared directory
sudo mount -t 9p code -o trans=virtio /code
# -t 9p: Specifies the 9p filesystem.
# code: The target name from the XML.
# -o trans=virtio: Uses the virtio transport for performance.
# /code: The local mount point in the guest.

mount | grep 9p
df -h /code
ls /code

# persistent the mount, add the cfg to /etc/fstab
code /code 9p trans=virtio,nofail 0 0

# unmount
lsof /code
sudo fuser -km /code
sudo umount /code
```

## change version

```sh
cd /Volumes/code/linux

# change to 6.17.0-rc3-00273-g0136b373651b
sed -i '' \
  -e 's/^VERSION = .*/VERSION = 6/' \
  -e 's/^PATCHLEVEL = .*/PATCHLEVEL = 17/' \
  -e 's/^SUBLEVEL = .*/SUBLEVEL = 0/' \
  -e 's/^EXTRAVERSION = .*/EXTRAVERSION = -rc3/' \
  Makefile

scripts/config --disable LOCALVERSION_AUTO
scripts/config --set-str LOCALVERSION "-00273-g0136b373651b"

make olddefconfig ARCH=arm64
make -j$(sysctl -n hw.ncpu) Image modules
```

# make ubuntu

```sh
cd /code/linux
cp "/boot/config-$(uname -r)" .config

scripts/config --set-str LOCALVERSION "-custom"
scripts/config --disable LOCALVERSION_AUTO

scripts/config --set-str SYSTEM_TRUSTED_KEYS ""
scripts/config --set-str SYSTEM_REVOCATION_KEYS ""

scripts/config --disable DEBUG_INFO
scripts/config --disable DEBUG_INFO_DWARF_TOOLCHAIN_DEFAULT
scripts/config --disable DEBUG_INFO_DWARF4
scripts/config --disable DEBUG_INFO_DWARF5
scripts/config --disable DEBUG_INFO_BTF
scripts/config --disable DEBUG_INFO_BTF_MODULES
scripts/config --enable DEBUG_INFO_NONE

# Optional for a first build: avoid Rust toolchain requirements.
scripts/config --disable RUST

make olddefconfig
```

```sh
make -j$(nproc)
make -s kernelrelease

# NSTALL_MOD_PATH=/lib/modules/<kernel-release>
# INSTALL_PATH=/boot
make modules_install && make install
```

```sh
KREL=$(make -s kernelrelease)

# Generate an initramfs explicitly if the installation hook did not.
if [[ ! -s "/boot/initrd.img-$KREL" ]]; then
    dracut --force "/boot/initrd.img-$KREL" "$KREL"
fi

update-grub

ls -lh "/boot/vmlinuz-$KREL" "/boot/initrd.img-$KREL"
ls -ld "/lib/modules/$KREL"

reboot
```

# ltp

```sh
git clone https://github.com/linux-test-project/ltp.git
cd ltp
make autotools
./configure
make -j$(nproc)
sudo make install # Installs to /opt/ltp on your workstation

# Copy LTP into Rootfs
sudo cp -r /opt/ltp/* /code/kern/root/ltp

sudo /opt/ltp/runltp -f sched
sudo /opt/ltp/bin/ltp -t rt_sched
```

# mail config

Configuring Custom SMTP Settings for Gmail
1. In your Google/Gmail account, go to svgexport-10Settings - See all settings.
2. Select the Forwarding and POP/IMAP tab.
3. Under the IMAP access section, toggle on the option to Enable IMAP.

Enable 2-Step Verification
1. Navigate to your [Google Account: App Passwords](https://myaccount.google.com/apppasswords)
2. Name your app Accredible, then click the Create button.
3. A new app password will be generated for you. Copy this password.

## .gitconfig

```sh
# /etc/gitconfig  # system-wide config
[b4]
    midmask = https://lore.kernel.org/%s
    thread = true
    save-to = /var/cache/b4/%s.mbox

[user]
    name = xxx
    email = xxx@gmail.com

[sendemail]
	smtpServer = smtp.gmail.com
	smtpServerPort = 587
	smtpEncryption = tls
	smtpUser = xxx@gmail.com
	smtpPass = xxx
	# suppresscc = self
    # auto cc
    cc = xxxx <xxx@gmail.com>
	confirm = always
    # only enable if send mail by msmtp
    # sendmailCmd = /usr/bin/msmtp
[https]
	proxy = http://localhost:7890
[http]
	proxy = http://localhost:7890
```

## msmtprc

```sh
sudo apt-get install msmtp
sudo apt install git-email

chmod 600 ~/.msmtprc
# allow gmail 587 port
sudo iptables -A OUTPUT -p tcp --dport 587 -j ACCEPT
```

```sh
# ~/.msmtprc
account default
host smtp.gmail.com
port 587
auth on
user xxx@gmail.com
password xxx
from xxx@gmail.com
tls on
tls_starttls on
logfile ~/.msmtp.log
```

# send patch

* https://blog.xzr.moe/archives/293/
* https://tinylab.org/mailing-list-intro/

* send at first time

    ```sh
    cd linux

    git add xxx.c
    git commit -s
    # -<n>: HEAD~n patches
    # -v<n>: n-th version of the patch
    git format-patch -<n> -v<n> --cover-letter --base=auto

    # format check
    ./scripts/checkpatch.pl  vx-000x-name.patch
    # get maitainer to cc
    ./scripts/get_maintainer.pl vx-000x-name.patch

    git send-email --to=xxx@gmail.com --cc=xxx@gmail.com vx-000x-name.patch
    ```

* send at subsequent time

    ```sh
    git add fs/namespace.c
    git commit -s --amend --no-edit
    git format-patch -<n> -v<n> --cover-letter --base=auto

    ./scripts/checkpatch.pl  v2-0001-xxx.patch v2-0002-xxx.patch

    git send-email \
    --dry-run \
    --to-cmd='./scripts/get_maintainer.pl --nogit --nogit-fallback --norolestats --nol' \
    --cc-cmd='./scripts/get_maintainer.pl --nogit --nogit-fallback --norolestats --nom' \
    --cc="linux-kernel@vger.kernel.org" \
    v2-0001-net-rps-consolidate-RPS-dispatch-into-netif_rps-h.patch

    git send-email \
    --in-reply-to=<message-id> \
    --to=dnlplm@xxx.yyy \
    --cc=bjorn@xxx.yyy \
    --subject='Re: [PATCH net 1/1] xxx' \
    ./v2-0001-xxx.patch ./v2-0002-xxx.patch
    ```

* `-<n>`: The latest n commits are all patched
* `--cover-latter`: Generate a [PATCH 0/n] introduction for the latest n patches
* `--annotate`: Reply code comment
* `--subject-prefix="PATCH <MOD NAME>"`
* `--in-reply-to`: Message id can be found at https://lore.kernel.org/all/ according to the patch name

# scripts/bloat-o-meter

```sh
cd /Volumes/code/linux

# Save current .config if you have one
[ -f .config ] && cp .config .config.saved

# Sanity: HEAD should be your v2 commit
git log -1 --oneline
# Expected: 25fc897 net/rps: consolidate RPS dispatch into netif_rps() helpers

# --- make config ---
make defconfig ARCH=arm64
# -e (enable) and -d (disable) configs
./scripts/config -e CONFIG_RPS -e CONFIG_XPS -e CONFIG_SMP \
                 -d CONFIG_DEBUG_INFO_REDUCED

# Kconfig re-evaluates all the deps and fills in the gaps that step 2 created.
make olddefconfig

# --- Build v2 (HEAD) ---
source bee-init
make net/core/dev.o -j$(nproc) ARCH=arm64 LLVM=1 \
     HOSTCFLAGS="$HOSTCFLAGS -DO_LARGEFILE=0" KBUILD_HOSTLDFLAGS=""
cp net/core/dev.o /tmp/dev.o.v2

# --- Build baseline (revert just the two files, no full checkout) ---
git checkout HEAD~1 -- net/core/dev.c include/linux/netdevice.h
make net/core/dev.o -j$(nproc) ARCH=arm64 LLVM=1 \
     HOSTCFLAGS="$HOSTCFLAGS -DO_LARGEFILE=0" KBUILD_HOSTLDFLAGS=""
cp net/core/dev.o /tmp/dev.o.base

# --- Restore v2 in the tree ---
git checkout HEAD -- net/core/dev.c include/linux/netdevice.h

./scripts/bloat-o-meter /tmp/dev.o.base /tmp/dev.o.v2 | tee /tmp/bloatometer.txt
```

```sh

# Evidence 2: disassembly diff (use llvm-objdump on macOS)
OBJDUMP=/opt/homebrew/opt/llvm/bin/llvm-objdump
for fn in netif_rx_internal netif_receive_skb_internal netif_receive_skb_list_internal; do
  $OBJDUMP -d --disassemble-symbols="$fn" --no-show-raw-insn --no-leading-addr \
     /tmp/dev.o.base > "/tmp/$fn.base.s" 2>/dev/null
  $OBJDUMP -d --disassemble-symbols="$fn" --no-show-raw-insn --no-leading-addr \
     /tmp/dev.o.v2   > "/tmp/$fn.v2.s"   2>/dev/null
  echo "===== $fn ====="
  diff -u "/tmp/$fn.base.s" "/tmp/$fn.v2.s" || true
done | tee /tmp/objdump-diff.txt
```

# b4

```sh
# retrieve whole patchset
b4 am <msg-id>

# fetch whole email
b4 mbox <msg-id>

# retrieve inline diff from an email reply
b4 mbox --single-message -o - '<msg-id>' | git mailinfo msg  patch
git apply patch
```

# git cmd

```sh
git rebase -i HEAD~<n>
# amend code
git add .
git commit --amend
git rebase --continue
```

```sh
repo init -u https://android.googlesource.com/platform/manifest -b master
repo sync -j8
repo status
repo diff
repo start <branch-name> --all
repo branches

repo upload .
repo list
repo info
repo forall -c 'git clean -fdx'
```

# vpn

## download

* [mihomo-linux-amd64-compatible-v1.19.24.gz - For x86 / x64 Linux](https://github.com/MetaCubeX/mihomo/releases/download/v1.19.24/mihomo-linux-amd64-compatible-v1.19.24.gz)
* [mihomo-linux-arm64-v1.19.24.gz - For ARM Linux](https://github.com/MetaCubeX/mihomo/releases/download/v1.19.24/mihomo-linux-arm64-v1.19.24.gz)
* [mihomo-darwin-amd64-compatible-v1.19.24.gz - For intel macOS](https://github.com/MetaCubeX/mihomo/releases/download/v1.19.24/mihomo-darwin-amd64-compatible-v1.19.24.gz)
* [mihomo-darwin-arm64-v1.19.24.gz  - For Apple silicon macOS](https://github.com/MetaCubeX/mihomo/releases/download/v1.19.24/mihomo-darwin-arm64-v1.19.24.gz)


```sh
gzip -dk mihomo-*-v1.19.24.gz
chmod +x mihomo-*-v1.19.24 #
cp mihomo-*-v1.19.24 /usr/local/bin/mihomo

mkdir /usr/local/etc/mihomo
cd /usr/local/etc/mihomo
# download proxy cfg
wget https://***.*/feeds/***/clash.yml
# rename
mv clash.yml ./config.yaml
# download Country.mmdb file
wget https://github.com/SukkaW/Koolshare-Clash/raw/refs/heads/master/koolclash/koolclash/config/Country.mmdb

# run clash
mihomo -d /usr/local/etc/mihomo # default 127.0.0.1:7890
```

Test
```sh
curl --proxy http://localhost:7890 https://kernel.org

curl --proxy http://localhost:7890 https://github.com
```

## config

* config terminal

    ```sh
    # ~/.bashrc
    export socks5='socks5://127.0.0.1:7891'
    export http_proxy='http://127.0.0.1:7890'
    export https_proxy='http://127.0.0.1:7890'
    ```

* config github
    * surge **Enhanced Mode** can capture SSH traffic, there no need to make this config

    ```sh
    # ~/.ssh/config
    Host github.com
        Hostname github.com
        ProxyCommand nc -v -X 5 -x 127.0.0.1:7891 %h %p

        # git-for-windows can replace nc with connect
        # ProxyCommand connect -S localhost:1085 %h %p

    Host kernel.org
        Hostname kernel.org
        ProxyCommand nc -x localhost:7890 %h %p
    ```

* config apt

    ```sh
    # /etc/apt/apt.conf.d/95proxies
    Acquire::http::Proxy "http://127.0.0.1:7890/";
    Acquire::https::Proxy "http://127.0.0.1:7890/";

    # update apt cache
    sudo apt-get update
    ```

## mihomo.service

```sh
# sudo vim /etc/systemd/system/clash.service
[Unit]
Description=mihomo VPN Daemon
After=network.target

[Service]
Type=simple
ExecStart=/usr/local/bin/mihomo -d /usr/local/etc/mihomo
Restart=on-failure
RestartSec=20s
StartLimitIntervalSec=60s
StartLimitBurst=3
User=nobody
Group=nogroup

[Install]
WantedBy=multi-user.target
```

```sh
sudo systemctl daemon-reload
sudo systemctl enable mihomo.service
sudo systemctl start mihomo.service
sudo systemctl status mihomo.service
sudo systemctl stop mihomo.service
```

## share macOS vpn to qemu

1. surge enables Enhanced Mode
2. macOS enables shareing network: setting -> general -> sharing -> internet sharing: from surge to thunderbolt bridge
3. add arg to qemu cmd: -nic vmnet-shared


# ssh

```sh
sudo apt install openssh-server
sudo service ssh status
sudo service ssh start
sudo nano /etc/ssh/sshd_config
sudo systemctl restart sshd.service

sudo passwd root # set root user pwd

ssh [username]@[public_IP] -p[port_number]
```

Avoid SSH timeout from the server

```sh
# /etc/ssh/sshd_config
TCPKeepAlive no
ClientAliveInterval 300
ClientAliveCountMax 2400

PermitRootLogin yes # allow root user ssh login
````

Avoid SSH timeout from the client

```sh
# ~/.ssh/config
ServerAliveInterval 300
```

# ubuntu on mac

* [Linux support for Apple devices with the T2 security chip](https://t2linux.org/#Installation)
* [Getting Wi-Fi and Bluetooth to work](https://wiki.t2linux.org/guides/wifi-bluetooth/)
* [Install drivers for the fan (if not working automatically or want to force a certain speed)](https://wiki.t2linux.org/guides/fan/)

## Remove GUI

```sh
sudo apt purge ubuntu-desktop gnome-shell gdm3
sudo apt autoremove

# Set the system to boot into multi-user (non-GUI) mode:
sudo systemctl set-default multi-user.target
```

## Power Management:

Install tlp to optimize battery life:
```sh
sudo apt install tlp
sudo systemctl enable tlp
```

## network

static ip:
```yaml
# /etc/netplan/01-netcfg.yaml
# /etc/netplan/90-NM-e3f02c4a-7917-42a7-811c-c01f902752db.yaml
network:
  version: 2
  renderer: NetworkManager
  wifis:
    wlp3s0:
      addresses:
        - 192.168.1.100/24
      gateway4: 192.168.1.1
      nameservers:
        addresses: [192.168.1.1, 114.114.114.114, 8.8.8.8, 8.8.4.4]
      access-points:
        "Jemmy_5G":
          auth:
            key-management: "psk"
            password: "jm123456"
      networkmanager:
        uuid: "e3f02c4a-7917-42a7-811c-c01f902752db"
        name: "Jemmy_5G"
```

If using networkd, disable NetworkManager to avoid conflicts:
```sh
sudo systemctl disable NetworkManager
sudo systemctl stop NetworkManager # ssh will disconnect
sudo systemctl enable systemd-networkd
sudo systemctl start systemd-networkd
```

Apply the Configuration
```sh
sudo chmod 600 /etc/netplan/01-network-manager-all.yaml

sudo netplan generate
sudo netplan apply
```

Verify the Static IP
```sh
ip addr show wlp3s0
ping 8.8.8.8
ping google.com
```

## Firewall (UFW):

```sh
sudo apt install ufw
sudo ufw allow OpenSSH
sudo ufw enable
```

## screen off

```sh
gsettings get org.gnome.desktop.session idle-delay

# set screen turn off after 30s inactivity
gsettings set org.gnome.desktop.session idle-delay 30
```

```sh
sudo sh -c 'echo 30 > /sys/module/kernel/parameters/consoleblank'
# To make this persistent
sudo nano /etc/default/grub
# Modify or add the consoleblank parameter in the GRUB_CMDLINE_LINUX_DEFAULT line:
GRUB_CMDLINE_LINUX_DEFAULT="quiet splash consoleblank=30"

sudo update-grub
```

## Troubleshooting

* The brightness of the screen is not fully dark, or screen shows nothing after reboot:

    ```sh
    # restart display-manager
    systemctl restart display-manager
    ```

* errors in systemctl status display-manager

    ```sh
    systemctl status display-manager

    gkr-pam: couldn't unlock the login keyring.
    gdm3[4388]: Gdm: on_display_added: assertion 'GDM_IS_REMOTE_DISPLAY (display)' failed
    gdm3[4388]: Gdm: on_display_removed: assertion 'GDM_IS_REMOTE_DISPLAY (display)' failed
    ```

    * Fix Keyring Issue

        ```sh
        rm -rf ~/.local/share/keyrings/*

        # /etc/pam.d/gdm-password and /etc/pam.d/gdm-launch-environment
        auth    optional    pam_gnome_keyring.so
        session optional    pam_gnome_keyring.so auto_start

        sudo systemctl restart display-manager
        ```

    * Address GDM Assertion Failures

        ```sh
        # /etc/gdm3/custom.conf
        [daemon]
        # Ensure Wayland or Xorg is correctly set
        # If you’re not using Wayland, set WaylandEnable=false and test.
        WaylandEnable=true

        sudo systemctl restart display-manager
        ```

    * Reinstall GDB

        If the above steps don’t resolve the issue, reinstall GDM:
        ```sh
        sudo apt install --reinstall gdm3
        sudo systemctl restart display-manager
        ```

    * Fallback to Another Display Manager

        ```sh
        sudo apt install lightdm
        sudo systemctl disable gdm3
        sudo systemctl enable lightdm
        sudo systemctl start lightdm
        ````
## change boot menuentry

look up entry index in [/boot/grub/grub.cfg](/boot/grub/grub.cfg)
```sh
menuentry 'Ubuntu                                                       # 0
submenu 'Advanced options for Ubuntu' $menuentry_id_option
    menuentry 'Ubuntu, with Linux 6.15.0-rc2+'                          # 1>0
    menuentry 'Ubuntu, with Linux 6.15.0-rc2+ (recovery mode)'          # 1>1
    menuentry 'Ubuntu, with Linux 6.11.0-21-generic'                    # 1>2
    menuentry 'Ubuntu, with Linux 6.11.0-21-generic (recovery mode)'    # 1>3
menuentry "Memory test (memtest86+x64.efi)"                             # 2
menuentry 'Memory test (memtest86+x64.efi, serial console)'             # 3
```

set defualt entry in [/etc/default/grub](/etc/default/grub)
```sh
GRUB_DEFAULT="1>2" # set entry to "menuentry 'Ubuntu, with Linux 6.11.0-21-generic'"
```

```sh
update-grub

reboot
```

## prevent auto sleep


```sh
sudo vim /etc/systemd/logind.conf
```

```sh
# Controls the action when the lid is closed (on battery or AC).
# HandleLidSwitch=suspend
HandleLidSwitch=ignore

# Applies when the laptop is on AC power.
# HandleLidSwitchExternalPower=suspend
HandleLidSwitchExternalPower=ignore

# Applies when connected to a dock or external display (if applicable).
HandleLidSwitchDocked=ignore
```

```sh
# turn off screen, max 65535
echo 0 > /sys/class/backlight/gmux_backlight/brightness

cat /sys/class/backlight/gmux_backlight/max_brightness

sudo systemctl restart systemd-logind
sudo reboot
```

# frp

* [GitHub Doc](https://github.com/fatedier/frp/blob/dev/README.md)
* download: https://github.com/fatedier/frp/releases

    ```sh
    cd /usr/local/bin
    wget xxxx
    gunzip xxx # tar -zvf xxx

    # mv frpc to client: /usr/local/bin
    # mv frps to server: /usr/local/bin
    ```

## server

* config frps.toml

    ```sh
    mkdir -p /usr/local/etc/frps
    vim /usr/local/etc/frpc/frps.toml
    ```

    ```sh
    [common]
    # frp listen port
    bind_port = 7000
    token = 52010

    # frp management port
    dashboard_port = 7500
    dashboard_user = admin
    dashboard_pwd = admin
    enable_prometheus = true

    # frp log config
    log_file = /var/log/frps.log
    log_level = info
    log_max_days = 3
    ```
* create frps.service

    ```sh
    sudo vim /etc/systemd/system/frps.service
    ```

    ```sh
    [Unit]
    # service name
    Description = frp server
    After = network.target syslog.target
    Wants = network.target

    [Service]
    Type = simple
    ExecStart = /usr/local/bin/frps -c /usr/local/etc/frps/frps.toml
    Restart=on-failure
    RestartSec=20s
    StartLimitIntervalSec=60s
    StartLimitBurst=3

    [Install]
    WantedBy = multi-user.target
    ```

* enable service

    ```sh
    sudo systemctl daemon-reload
    sudo systemctl enable frps
    sudo systemctl start frps
    ```

## client

* config frpc.toml

    ```sh
    mkdir -p /usr/local/etc/frpc
    vim /usr/local/etc/frpc/frpc.toml
    ```

    ```sh
    serverAddr = "139.196.161.94"
    # serverPort is used for communication between frps and frpc
    serverPort = 7000

    [[proxies]]
    name = "ssh"
    type = "tcp"
    localIP = "127.0.0.1"
    # localPort (listened on the client) and remotePort (exposed on the server)
    # are used for traffic going in and out of the frp system
    localPort = 22
    remotePort = 6000
    ```

* config frpc.service

    ```sh
    sudo vim /etc/systemd/system/frpc.service
    ```

    ```sh
    [Unit]
    # service name
    Description = frp client
    After = network.target syslog.target
    Wants = network.target

    [Service]
    Type = simple
    ExecStart = /usr/local/bin/frpc -c /usr/local/etc/frpc/frpc.toml
    Restart=on-failure
    RestartSec=20s
    StartLimitIntervalSec=60s
    StartLimitBurst=3

    [Install]
    WantedBy = multi-user.target
    ```

* enable service

    ```sh
    sudo systemctl daemon-reload
    sudo systemctl enable frpc
    sudo systemctl start frpc
    ```

## test

```sh
ssh -o Port=6000 user@server-ip-addr
```

```sh
# ~/.ssh/config
Host mbp2018-remote
  HostName server-ip-addr
  User root
  Port 6000
```

# vscode

## gtags

```sh
# macOs
brew install global

# ubuntu
sudo apt install global
```

[VS Code install C/C++ GNU Global plugin](https://marketplace.visualstudio.com/items/?itemName=jaycetyle.vscode-gnu-global)

VS code config:
```sh
# ubuntu
"gnuGlobal.gtagsExecutable": "/usr/bin/gtags",
"gnuGlobal.globalExecutable": "/usr/bin/global",

# macOS M chip
"gnuGlobal.gtagsExecutable": "/opt/homebrew/bin/gtags",
"gnuGlobal.globalExecutable": "/opt/homebrew/bin/global",

# macOs Intel chip
"gnuGlobal.gtagsExecutable": "/usr/local/bin/gtags",
"gnuGlobal.globalExecutable": "/usr/local/bin/global",
```

Usge:
```sh
# execute cmd in the root directory of the code
gtags -i

# enter F12 in vs code to goto the definition of symbol
```

[gtags.conf](https://fossies.org/linux/global/gtags.conf)
```sh
# ~/.globalrc
default:\
    :tc=native:

native:\
    :tc=gtags:

common:\
    :skip=out/,*.pid,*.sock:

gtags:\
    :tc=common:

# gtags --gtagsconf=~/.globalrc
```

# update ubuntu kernel

```sh
# cp kernel config from current system
cp /boot/config-$(uname -r) /code/ubuntu/.config

# reset config in .config
CONFIG_SYSTEM_TRUSTED_KEYS=""
CONFIG_SYSTEM_REVOCATION_KEYS=""
```

```sh
make -j$(nproc) && make modules -j$(nproc)

sudo make modules_install && sudo make install && sudo update-grub && sudo reboot

uname -a
```

| key | value
| :-: | :-:
| Linux | Kernel name: Indicates the operating system kernel is Linux, managing hardware and resources.
| jemmy | Hostname: The unique name of the machine, "jemmy," used for network or local identification.
| 6.15.0-rc2+ | Kernel version: Breaks down as 6.15.0 (major.minor.patch), rc2 (Release Candidate 2, a pre-release test version), + (custom patches or modifications applied).
| #10 | Build number: The 10th build of this kernel configuration on this system.
| SMP | Symmetric Multiprocessing: Kernel supports multiple CPU cores for parallel processing.
| PREEMPT_RT | Preempt Real-Time: Kernel is patched for real-time capabilities, prioritizing low-latency task scheduling for time-critical applications.
| Sun Apr 20 14:59:36 CST 2025  | Build timestamp: When the kernel was compiled (April 20, 2025, at 14:59:36 China Standard Time).
| x86_64 | CPU architecture (running): The kernel is running on a 64-bit x86 processor.
| x86_64 | Compiled architecture: The kernel was compiled for a 64-bit x86 architecture.
| x86_64 | User-space architecture: User programs interact with the system as 64-bit applications.
| GNU/Linux | OS flavor: Indicates a Linux system using GNU userland tools (standard utilities and libraries).

# new partition

```sh
# Identify the new partition:
sudo fdisk -l

# Format the partition as ext4:
sudo mkfs.ext4 /dev/nvme0n1p3

# Verify the filesystem:
sudo fsck /dev/nvme0n1p3

# Temporarily mount the new partition to test:
sudo mount /dev/nvme0n1p3 /code

# Verify the mount:
df -h /code

# Adjust permissions:
sudo chown root:root /code
sudo chmod u+rw /code

# Make the Mount Permanent
# Get the UUID of the new partition:
lsblk -f

# Edit /etc/fstab:
sudo nano /etc/fstab

# Add an entry:
UUID=4b363ad7-7792-4bdf-b2cb-069a8c278e4e /code ext4 defaults 0 2
# defaults: Standard mount options.
# 0 2: No fsck for non-root, check order 2.

# Test the fstab, If no errors, the configuration is correct.
sudo mount -a

# Verify:
df -h /code
```

# build perf

```sh
cd tools/perf

make clean
make ARCH=arm64 CROSS_COMPILE=aarch64-linux-gnu- \
     CC="aarch64-linux-gnu-gcc" \
     CXX="aarch64-linux-gnu-g++" \
     NO_SDT=1 NO_SLANG=1 NO_PERL=1 NO_PYTHON=1 \
     LIBELF_FOUND=yes LIBTRACEEVENT_FOUND=yes LIBCRYPTO_FOUND=yes \
     -j$(nproc)

# copy perf to rootfs
cp perf usr/bin

# enable related kernel configs
```

Download any missing *.so dependencies from [archlinuxarm.org](https://archlinuxarm.org/packages/aarch64/perf), mv the *.so to `usr/lib` since perf is dynamic linked.

# lore.kernel.org

**Search Tips**

Prefix | Meaning | Example
| - | - | - |
`s:` | Subject | `s:sched` or `s: "cache aware"`
`f:` | From | `f:peterz or f:mingo@`
`l:` | List-Id | `l:linux-kernel.vger.kernel.org`
`b:` | Body (incl. attachments) | `b:regression`
`nq:` | Non-quoted body text | `nq:bug (ignores quoted replies)`
`d:` | Date (sender clock) | `d:2026-09-01..` or `d:1.month.ago..` or `d:2026-09-01..2026-09-10`
`rt:` | Received time | `rt:1.week.ago..` `2.weeks.ago..`
`dfn:` | Filename in patch | `dfn:kernel/sched/*`
`dfhh:` | Function name in hunk | `dfhh:pick_next_task*`
`dfb: / dfa:` | Added / removed lines | `dfb:EEVDF`
`a:` | To + Cc + From | `a:torvalds`
`tc:` | To + Cc | `tc:stable@vger.kernel.org`

* Terms are `AND` by default
* `OR` must be uppercase
* `NOT` or `-` to exclude
* `"exact phrase"` for phrases
* `*` wildcards (on most prefixes)
* `Parentheses` for grouping

```sh
# Recent scheduler patches (files changed)
dfn:kernel/sched/* AND rt:1.month.ago..

# Subject contains "sched"
s:sched AND rt:2.weeks.ago..

# From main scheduler maintainers
(f:peterz OR f:mingo@ OR f:juri.lelli OR f:vincent.guittot) AND rt:1.month.ago..

# Function-level search
dfhh:schedule* OR dfhh:pick_next_task*

# Bug / regression mentions about scheduler
(nq:bug OR nq:regression) AND (s:sched OR dfn:kernel/sched/*) AND rt:1.month.ago..

# Combined high-signal query
(dfn:kernel/sched/* OR s:sched/ OR s:"sched:") AND rt:1.week.ago..
```

# https://patchew.org/linux/

**Search Tips**

Use the site's Search box or [a Linux-scoped search](https://patchew.org/search?q=project%3Alinux). Search uses `/search?q=...`, not `/linux/?q=...`; include `project:linux` to avoid results from other projects.

* `project:linux`: Restrict results to Linux patch series.
* `sched` or `subject:sched`: Search subject keywords, not bodies or filenames. Results are series heads (cover letters or standalone patches), not every message in a thread.
* `from:peterz`: Match a substring of the sender's name/address.
* `to:linux-kernel@vger.kernel.org`: Match a substring of recipients (To/Cc).
* `age:<1w` or `<1w`: Newer than one week; `age:>1m` means older than one month. Units: `d` = day, `w` = 7 days, `m` = 30 days, `y` = 365 days. Age uses the message date, not the last reply date.
* `is:complete`: All patches in the series have been received.
* `is:reviewed`: All patches in the series are marked reviewed.
* `is:obsolete` (also `is:obsoleted`, `is:old`): A newer revision exists; `not:obsolete` excludes superseded series.
* `is:merged`: Included in the project's tracked Git tree.
* `is:applied`: Patchew successfully applied the series and made a Git tree available; this does **not** mean the maintainer merged it.
* `is:tested`: Series marked tested; inspect individual results for pass/fail.
* `is:pull`: Pull requests.
* `has:replies`: Series received a reply apart from patches sent by the submitter.
* `success:git`, `failure:testing`, `pending:testing`, `running:testing`: Filter result states. Names match the named result and its dotted sub-results, e.g. `testing.TEST-NAME`. Success requires at least one matching result and all matching results to have succeeded.
* `maint:NAME` or `maintained-by:NAME`: Match recorded maintainer information; availability depends on project metadata.
* `id:MESSAGE-ID`: Exact Message-ID match; angle brackets are optional. Use the cover letter's ID for a multi-patch series, since search returns series heads.
* `ack:USERNAME`, `nack:USERNAME`, `review:USERNAME`, `queue:NAME`: Patchew user review/queue filters, distinct from email review tags. `me` refers to the logged-in user; `queue:NAME` searches that user's queue.

**Combining terms — different from lore.kernel.org**

* Space-separated terms are ANDed: `sched from:peterz`.
* Braces mean OR: `{sched locking}`.
* Parentheses group AND terms: `{(sched from:peterz) (locking from:mingo)}`.
* `!TERM` negates a term, e.g. `!has:replies`; `-TERM` also works.
* State shortcuts: `+reviewed` = `is:reviewed`, `-obsolete` = `not:obsolete`.
* Do not copy lore syntax such as `s:`, `dfn:`, `rt:`, or literal `AND` / `OR` / `NOT`. Patchew does not provide lore-style quoted phrases or wildcard syntax; use subject keywords and its grouping operators instead.

Example queries to paste into the Search box (the `#` lines are explanations, not part of the queries):

```text
# Recent scheduler series, excluding older revisions
project:linux sched age:<1w not:obsolete

# Scheduler or locking series from a particular sender
project:linux {sched locking} from:peterz age:<1m

# Complete series without replies
project:linux sched is:complete !has:replies not:obsolete

# Reviewed series not yet merged into the tracked tree
project:linux sched is:reviewed not:merged not:obsolete

# Series with a failed test result
project:linux failure:testing age:<1w

# Successfully applied series (not proof of upstream acceptance)
project:linux success:git sched age:<1m
```

Status filters depend on Patchew's imported mail, tracked Git tree, and configured testing; missing results do not prove a patch is untested or unmerged elsewhere.

Syntax reference: [Patchew search implementation and embedded help](https://github.com/patchew-project/patchew/blob/master/api/search.py).
