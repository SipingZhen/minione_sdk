# Jetson Orin 网线直连与 SSH 登录

当前开发电脑已经保存了永久连接 `Orin-Direct`。日常使用只需接好网线、等待 Orin 启动，然后在**开发电脑**的终端执行以下命令。

```bash
ssh nvidia@192.168.50.2
```

首次连接时，在 **Orin 本机**终端运行 `ssh-keygen -lf /etc/ssh/ssh_host_ed25519_key.pub`，将输出的 SHA256 指纹与电脑上 SSH 提示的 ED25519 指纹核对。若提示其他密钥类型，请核对对应的主机公钥。确认一致后输入 `yes`。若提示输入密码，使用 Orin 上 `nvidia` 用户的登录密码，输入时屏幕不会显示字符。

登录后可用以下命令确认当前用户和主机。执行 `exit` 返回开发电脑。

```bash
whoami
hostname
uname -m
```

当前 Orin 的用户名为 `nvidia`，主机名为 `ubuntu`，ARM64 系统的 `uname -m` 应显示 `aarch64`。

## 1. 已保存的网络配置

| 项目 | 当前设置 |
| --- | --- |
| 开发电脑有线网卡 | `enp43s0` |
| NetworkManager 连接名 | `Orin-Direct` |
| 开发电脑静态 IPv4 | `192.168.50.1/30`，子网掩码 `255.255.255.252` |
| Orin 当前有线 IPv4 | `192.168.50.2`，SSH 端口 `22` |
| 自动连接 | 开启，优先级为 `10` |
| 默认路由 | 有线直连不设置网关，IPv4 和 IPv6 均不接管默认路由 |
| 保存位置 | `/etc/NetworkManager/system-connections/Orin-Direct.nmconnection` |

永久配置保存在**开发电脑**上。Orin 端沿用原有地址，未修改其网络配置。重启或重新插线后，NetworkManager 会尝试自动启用该连接。如果 Orin 更换系统或 IP 发生变化，请在 Orin 本机运行 `ip -br -4 address`，核对有线网卡的地址。

直连时电脑仍可通过 Wi-Fi 上网，Mihomo 可继续运行。此配置没有开启网络共享，Orin 下载依赖仍需要自己的联网方式。

## 2. 连接不上时逐步检查

在**开发电脑**上执行以下命令。

```bash
nmcli -f NAME,DEVICE,TYPE connection show --active
ip -br -4 address show enp43s0
ip -4 route get 192.168.50.2
ping -c 3 -W 1 192.168.50.2
nc -vz -w 3 192.168.50.2 22
```

正常时，`Orin-Direct` 应绑定到 `enp43s0`，网卡地址是 `192.168.50.1/30`。路由输出应包含以下内容。

```text
192.168.50.2 dev enp43s0 src 192.168.50.1
```

| 现象 | 处理方法 |
| --- | --- |
| 网卡没有 IPv4 地址，或路由显示 `dev Mihomo` | 先执行下方的手动激活命令，再复查路由。之前这台电脑曾因有线网卡一直等待 DHCP 而走代理。 |
| 网卡显示 `NO-CARRIER` 或没有链路 | 检查网线、两端网口和 Orin 供电。 |
| 路由正确，但 ping 和 22 端口都超时 | 在 Orin 本机核对有线 IP，检查链路和防火墙。单独的 ping 超时不能判定 SSH 不可用。 |
| `Connection refused` | 在 Orin 本机执行 `systemctl status ssh` 和 `ss -ltn 'sport = :22'`，检查 SSH 服务和监听端口。 |
| `Permission denied` | 核对用户名、密码或 SSH 密钥。 |
| 主机密钥发生变化 | 先核对是否重刷过系统、IP 是否指向正确的设备，并在 Orin 本机核对指纹。 |

**已有配置时**，可以直接手动激活，不需要重新创建连接。

```bash
nmcli connection up "Orin-Direct" ifname enp43s0
ssh nvidia@192.168.50.2
```

若 Orin 未安装 SSH 服务，在 **Orin 本机**联网后执行以下命令。已经安装时只需检查服务状态，按需启动。

```bash
sudo apt update
sudo apt install openssh-server
sudo systemctl enable --now ssh
```

## 3. 换电脑或配置丢失时重建永久连接

以下命令适用于使用 NetworkManager 的 Linux 开发电脑。先运行 `nmcli device status` 查找有线网卡名称，再用 `nmcli connection show` 检查是否已有 `Orin-Direct`。若已有同名连接，使用第 2 节的激活命令即可。

仅当连接不存在且 Orin 仍使用 `192.168.50.2` 时，在**开发电脑**执行以下命令。把第一行替换为实际有线网卡名。

```bash
iface=enp43s0
nmcli connection add type ethernet ifname "$iface" \
  con-name Orin-Direct save yes autoconnect yes \
  connection.autoconnect-priority 10 \
  ipv4.method manual ipv4.addresses 192.168.50.1/30 \
  ipv4.never-default yes \
  ipv6.method link-local ipv6.never-default yes
nmcli connection up Orin-Direct ifname "$iface"
ip -4 route get 192.168.50.2
```

若系统提示权限不足，使用管理员权限运行上述 `nmcli connection add` 和 `nmcli connection up` 命令。日常 SSH 登录使用普通用户即可。

## 4. 切换回普通有线网络

`Orin-Direct` 会优先自动连接，电脑无法仅凭插入网线判断另一端是 Orin 还是路由器。切换前先退出 SSH，避免中断正在运行的远程任务。

将网线接到普通路由器后，在**开发电脑**激活原来的 DHCP 连接。其他电脑的连接名称可通过 `nmcli connection show` 查询。

```bash
nmcli connection up "有线连接 1" ifname enp43s0
```

重新接回 Orin 后，按第 2 节手动激活 `Orin-Direct` 即可。切换连接不会删除保存的静态 IP。

## 5. 通过网线传输 Minione 项目

按 [Jetson Orin ARM64 环境配置指南第 4 节](Jetson-Orin-ARM64环境配置.md#4-从开发电脑复制源码) 在开发电脑上打包源码。确认 Orin 主目录中没有需要保留的同名文件后，在**开发电脑**运行以下命令。

```bash
scp "$HOME/minione-src.tar.gz" nvidia@192.168.50.2:~/
```

传输完成后，使用本文开头的 SSH 命令登录 Orin，按环境配置指南继续解压和编译。
