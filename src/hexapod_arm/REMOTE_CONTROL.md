# Jetson on an iPhone hotspot, SSH from a laptop VM, controller on the laptop

## 1. Jetson joins the hotspot with a fixed address
```bash
nmcli device status                      # find the Wi-Fi interface (usually wlan0)
sudo nmcli device wifi connect "HOTSPOT-NAME" password "HOTSPOT-PASSWORD" ifname wlan0
ip -4 addr show wlan0; ip route | grep default     # note the subnet and gateway
nmcli connection show                    # exact connection name
```
iPhone hotspots normally use 172.20.10.0/28 with gateway 172.20.10.1 (usable .2 to .14). Pick a high address:
```bash
sudo nmcli connection modify "HOTSPOT-NAME" ipv4.method manual ipv4.addresses 172.20.10.12/28 \
  ipv4.gateway 172.20.10.1 ipv4.dns "172.20.10.1,8.8.8.8" connection.autoconnect yes connection.autoconnect-priority 10
sudo nmcli connection up "HOTSPOT-NAME"
```
## 2. SSH
```bash
sudo apt update && sudo apt install -y openssh-server avahi-daemon
sudo systemctl enable --now ssh
# from the VM:
ssh USER@172.20.10.12        # or ssh USER@HOSTNAME.local
```
## 3. Controller on the laptop
Laptop (pip install pygame):  `python3 joy_udp_sender.py --host 172.20.10.12 --token MYSECRET`
Jetson:  `ros2 launch hexapod_bringup arm_teleop.launch.py joy_driver:=udp joy_token:=MYSECRET`
(or `ros2 run hexapod_arm joy_udp_receiver --ros-args -p token:=MYSECRET`). Do not run joy_node / xbox360_usb_joy as well.
If the stream stops for 0.3 s every input is released (LB/RB deadman drop, robot and arm stop).
