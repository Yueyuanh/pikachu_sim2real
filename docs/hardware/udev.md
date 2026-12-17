# Pikachu 23-DoF USB 串口固定映射指南（udev 规则）

> 迁移并适配自上一代 `pikachu_deploy/udev/udev.md`，对应新版 **4 个 USB 串口外设**：
> - `/dev/can_lower`：达妙普通 USB2CAN #1（腿部 10 颗电机，`921600`）
> - `/dev/can_upper`：达妙普通 USB2CAN #2（手臂 8 + 头部 2 电机，`921600`）
> - `/dev/ds_ttl`：德晟 DSPower 总线舵机 USB-TTL（3 颗舵机，`115200`）
> - `/dev/usb_imu`：HiPNUC HI13 串口 IMU（`115200`）

## 为什么必须按物理 USB 口（`KERNELS`）绑定？

达妙普通 USB2CAN 模块的 `idVendor=2e88`、`idProduct=4603` 完全相同（且常见批次序列号相同），重启或重新插拔后 `/dev/ttyACM0` 与 `/dev/ttyACM1` 会随机互换，导致**下肢与上肢总线串线**。按主控机/Hub 的物理 USB 端口路径 `KERNELS` 绑定符号链接，即可彻底固定设备名。

---

## Step 1：插好 4 个设备并查询当前物理路径

```bash
ls -la /dev/ttyACM* /dev/ttyUSB*
```

逐个查看每个设备对应的 `idVendor`、`idProduct` 和物理端口 `KERNELS`（以 `/dev/ttyACM0` 为例）：

```bash
udevadm info -a -n /dev/ttyACM0 | grep -E "KERNELS|idVendor|idProduct|serial" | head -n 20
```

建议每次**只拔插一个设备**确认对应关系，记下 4 个物理口路径：
- `can_lower`（腿部 10 电机 USB2CAN，`2e88:4603`）→ `KERNELS=="..."`
- `can_upper`（臂头 10 电机 USB2CAN，`2e88:4603`）→ `KERNELS=="..."`
- `ds_ttl`（德晟舵机 TTL，常见 CH340 `1a86:7523` 或 FTDI/CP2102）→ `KERNELS=="..."`
- `usb_imu`（HiPNUC HI13，CP210x `10c4:ea60`）→ `KERNELS=="..."`

---

## Step 2：修改并安装本仓 udev 规则模板

规则模板位于 [`05-real-deploy/launch/99-pikachu-usb.rules`](../../05-real-deploy/launch/99-pikachu-usb.rules)，先将其中 `KERNELS=="..."` 替换为你本机 Step 1 查到的真实物理口，再复制到系统目录：

```bash
sudo cp 05-real-deploy/launch/99-pikachu-usb.rules /etc/udev/rules.d/
sudo udevadm control --reload-rules
sudo udevadm trigger
```

---

## Step 3：拔插验证固定设备名

```bash
ls -la /dev/can_lower /dev/can_upper /dev/ds_ttl /dev/usb_imu
```

预期输出类似（均指向对应 `/dev/ttyACM*` 或 `/dev/ttyUSB*`，且权限为 `0666`）：

```text
lrwxrwxrwx 1 root root 7 ... /dev/can_lower -> ttyACM0
lrwxrwxrwx 1 root root 7 ... /dev/can_upper -> ttyACM1
lrwxrwxrwx 1 root root 7 ... /dev/ds_ttl    -> ttyUSB0
lrwxrwxrwx 1 root root 7 ... /dev/usb_imu   -> ttyUSB1
```

> **提示**：也可以将当前用户加入 `dialout` 组作为双重权限保障：`sudo usermod -aG dialout $USER`（重新登录后生效）。
