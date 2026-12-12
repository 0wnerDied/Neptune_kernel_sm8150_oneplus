# 一加 7 系列启动回放

本地数据目录为 `/mnt/data/Neptune-7-QEMU`。也可将完整目录移到另一台
x86-64 Linux 主机。运行环境需要 Python 3.11 以上、qemu-utils、
Docker 和本地 ubuntu:24.04 镜像。运行仓库中的脚本时可以使用
ONEPLUS_LAB 指定数据目录。虚拟盘和固件单独保存。

```sh
cd /mnt/data/Neptune-7-QEMU
./run.py pro12
./run.py pro12 --mode release --require-boot
./run.py pro12 --mode rcu-control
./run.py pro12 --mode rcu-fixed
```

| 配置 | 用户空间 | 启动方式 |
| --- | --- | --- |
| pro12 | 7 Pro，crDroid 13.2，H.41 | 两阶段 ramdisk |
| pro11 | 7 Pro，Project 1CE 20240502 | system-as-root |
| 7-12 | 一加 7，crDroid 11.7 | system-as-root |
| 7-11 | 一加 7，OOS11 | system-as-root |
| ice-headless | 7 Pro，1CE 无屏诊断副本 | 测试用 F2FS |

每次启动创建六个临时写入层。父镜像只读。A 槽 boot 和 dtbo
按虚拟 GPT 写入。虚拟机没有网络。运行结束时删除临时盘和客体
内存。串口、pstore 和 summary.json 留在 runs 下的独立目录。
init-pmsg 保存内核执行 /init 时的 pmsg 快照，pmsg-ramoops-0 保存
观察结束时的环形缓冲区。Android 日志量大时会覆盖前面的内核记录。
Android 回放通过 VirtIO RNG 提供随机数。手机上的随机数源需要另验。

- release 从 boot.img 解出手机内核，在 VirtIO SCSI 上运行。
- ufs 使用单独编译的 PCI UFS 内核。测试构建通过 Clang 文件覆盖
  将 PCI 主桥命名为一加 init 所需的 1d84000.ufshc，保留原厂挂载路径。
- 两个 rcu 模式使用测试 initramfs，比对 UFS 枚举期间每个 CPU
  的空闲事件与 RCU 回调。对照内核只把 PSCI 源文件换回 380c17e40203
  的版本。两者共用版本字符串，应按模式和内核 SHA256 区分。
- ice-headless 复用单独制作的无屏诊断盘。它使用修改过的
  vendor、挂载配置和空白测试数据分区，停用 Dash 与硬件合成服务，
  并请求停止 SurfaceFlinger。它只用于观察 Zygote 和系统服务。
  建议传入 --seconds 330。

## 更换测试内核

在对应底包的 7.3 源码根目录执行。VM 构建使用独立输出目录。

```sh
lab=/mnt/data/Neptune-7-QEMU
"$lab/build-ufs.sh" "$PWD" /tmp/oneplus7-ufs
"$lab/run.py" pro12 --images "$PWD/dist" --kernel /tmp/oneplus7-ufs/arch/arm64/boot/Image
"$lab/run.py" pro12 --mode release --images "$PWD/dist"
```

数据目录中的 vm 包含本地 QEMU 8.2.2、运行库、机型模板、GPT、
设备树工具、内核与跟踪 ramdisk。每个 profiles 子目录包含
lun0 至 lun5 的独立 qcow2 镜像、boot.img、dtbo.img、cmdline.txt
和来源记录。普通机型共享 7 Pro 测试盘的 GPT 结构，userdata
缩为 4 GiB。源仓库只跟踪启动工具。

## 判读

summary.json 的 goal 指明本次检查目标。failure 为空表示达到该目标。
host_time_limit 表示主机结束观察。boot_completed 单独记录 Android
是否报告 sys.boot_completed=1。

- storage 为默认目标。核对六个 LUN 与盘符、各盘分区号、内核交接、
  两阶段 init、system 和 vendor 挂载、SELinux 强制模式与 vdc 连接 vold。
- android 由 --require-boot 启用，另要求 Android 报告启动完成，
  Zygote 仅启动一次，SurfaceFlinger 没有 SIGABRT。该检查无法确认屏幕内容。
- rcu 要求六次回调均可配对、跟踪缓冲区完整、空闲事件符合所选内核，
  且虚拟机主动关机。早期地址被遮蔽时，同一标识出现重叠回调会报错。

两份 OOS12 回放盘的 vbmeta 自带 VerificationDisabled 标志。
摘要匹配只核对了传入参数，完整 AVB 启动链仍需在设备上验证。

QEMU 直接进入 Linux。移植的设备树内容限于 Android 固件节点、
机型标识和 ramoops。PCI UFS 不执行高通 PHY、ICE、RPMh、PMIC、
TrustZone 和 Adreno 的硬件流程。模拟时延用于相同环境内的对照。
