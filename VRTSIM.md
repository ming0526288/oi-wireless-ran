# VRTSIM 仿真命令

分支 `oi-wireless-ran-vrtsim-base` 将 VRTSIM 接入 `latency-gate0-100MHz-base` 的 100 MHz 门限 0 基线。VRTSIM 用共享内存在同一台 Linux 主机上的 gNB 与 UE 之间传递 I/Q 采样。`timescale=1.0` 表示仿真采样按现实时间推进，能观察到主机收发处理跟不上采样时钟的情况。本配置使用直通信道，适合先检查协议链路和主机实时处理。信道衰落、遮挡和硬件效应需用其他信道模型或真机验证。

## 下载和编译

```bash
cd ~/oiwireless
git clone --depth 1 --single-branch -b oi-wireless-ran-vrtsim-base https://github.com/ming0526288/oi-wireless-ran.git oi-wireless-ran-vrtsim-base
cd oi-wireless-ran-vrtsim-base
CCACHE_DISABLE=1 cmake -S . -B cmake_targets/ran_build/build -G Ninja \
  -DOAI_VRTSIM=ON -DCMAKE_BUILD_TYPE=RelWithDebInfo
CCACHE_DISABLE=1 cmake --build cmake_targets/ran_build/build \
  --target nr-softmodem nr-uesoftmodem vrtsim ldpc dfts params_libconfig -j 8
```

本机已有 `~/oiwireless/oi-wireless-ran-vrtsim-base` 时，直接进入目录编译。编译沿用原项目依赖，包括 `asn1c`、Ninja 和 CMake。

## 终端 1 · 核心网

```bash
cd ~/oiwireless/oiwireless-5gc-deploy
./run-5gc.sh
```

核心网已运行时直接复用。

## 终端 2 · 基站

```bash
cd ~/oiwireless/oi-wireless-ran-vrtsim-base/cmake_targets/ran_build/build
sudo OAI_RESEARCH_PROBE_POLICY=residual ./nr-softmodem -O ../../../targets/PROJECTS/GENERIC-NR-5GC/CONF/gnb1.sa.band261.fr2.66PRB.5slot.100MHz.gate0.vrtsim.conf \
  --sa --device.name vrtsim --vrtsim.role server --vrtsim.timescale 1.0 \
  --vrtsim.connection_descriptor /tmp/oi-vrtsim-261-01.desc \
  --vrtsim.shm_channel_name oi-vrtsim-261-01
```

等待 `libvrtsim.so` 加载和基站 RF 就绪。两端都使用 `--device.name vrtsim`，RFsim 的 `--rfsim` 和服务器地址参数只用于原 RFsim 命令。这里的 27.54756 GHz、n261、100 MHz、120 kHz、66 PRB、`D D D S U` 延续基线无线参数。`residual` 启用空闲探测后置。专用 `.vrtsim.conf` 去掉了真实射频中频，并把 RU 频段设为 n261。

## 终端 3 · UE

首次启动前，给本轮 UE 建一个独立网络命名空间，避免同机用户面绕过仿真链路。

```bash
cd ~/oiwireless/oi-wireless-ran-vrtsim-base/cmake_targets/ran_build/build
sudo ip netns add oi-vrt-ue1
sudo ip -n oi-vrt-ue1 link set lo up
sudo ip netns exec oi-vrt-ue1 bash --noprofile --norc
```

从同一个构建目录打开上面这个终端。在该终端直接执行 UE 命令，两端的描述文件和共享内存名称要相同。`-O` 指向与现有核心网订户匹配的本地 UE 配置。

```bash
sudo ./nr-uesoftmodem --band 261 -C 27547560000 -r 66 --numerology 3 --ssb 301 \
  --sa -O ../../../targets/PROJECTS/GENERIC-NR-5GC/CONF/ue.oiwireless.conf \
  --ue-txgain 0 --ue-rxgain 20 --ue-fo-compensation \
  --device.name vrtsim --vrtsim.role client --vrtsim.ue_id 0 \
  --vrtsim.connection_descriptor /tmp/oi-vrtsim-261-01.desc \
  --vrtsim.shm_channel_name oi-vrtsim-261-01
```

## 终端 4 · 测业务

等 UE 日志显示 `oaitun_ue1` 配置成功，再检查 IP 和路由。

```bash
sudo ip -n oi-vrt-ue1 -4 addr show dev oaitun_ue1
sudo ip -n oi-vrt-ue1 -4 route get 172.11.200.25 oif oaitun_ue1
sudo ip netns exec oi-vrt-ue1 ping -I oaitun_ue1 -c 20 -i 0.05 -s 56 172.11.200.25
```

结束时先在 UE、后在基站终端按 `Ctrl+C`，等这两个进程退出，再执行 `sudo ip netns delete oi-vrt-ue1`。同一套命令只用于同时运行一组同名 VRTSIM 进程。每个独立会话使用自己的描述文件与共享内存名。

## 多 UE 与信道范围

三 UE 时，在基站命令加入 `--vrtsim.num_ues 3`。三台 UE 各开一个终端，使用独立的网络命名空间和在核心网登记的三份不同订户配置，分别传入 `--vrtsim.ue_id 0`、`1`、`2`。两端应使用同一次编译的 `libvrtsim.so`，同一会话使用相同的描述文件和共享内存名。本直通配置中，基站写一份下行采样，每台 UE 按自己的接收位置读取，上行采样按 UE 分流。代码限制基站为一发一收、每台 UE 一发。

排查主机处理余量时，可在各 UE 命令加入 `--vrtsim.ue_cpu`，把采样线程放到指定 CPU。省略时沿用原亲和性。本机以倍率 0.5、UE 采样线程分别在 CPU 4、8、12，完成三 UE 并行 ping 短测。倍率 0.5 仅用于连通诊断，终端测得的是降速运行下的墙钟时间。当前倍率 1.0 已完成双 UE 注册和地址配置，双 UE 业务仍不稳定。

本分支从 OAI 上游 `fa72a30bf4` 移植实时采样和多 UE 共享内存代码，适配本仓库的射频设备接口。当前版本仅支持 I/Q 直通。`chanmod`、CIRDB 与外部 taps 不适用于这份移植。
