# Robotdog Movement Setup Guide

This guide provides instructions to set up the development environment for the Robotdog Movement project using Raspberrypi 5.

---

## Prerequisites

Before proceeding, ensure you have the following installed on your Raspberrypi 5:
- **Python (suggest version: 3.12.7)** ( Some packages don't work on **python 3.13** or later version )
- **Git**

**Note:** If not using Raspberry Pi 5, some hardware-related functions may not work properly, such as the Servo, Camera Module, and Gyroscope Module. In this case, only the `.ipynb` files in the `notebooks` directory can be used.

**Note (Raspberry Pi OS Bookworm):** The system Python is **3.11**, and that works fine. Use the system Python to create the virtual environment rather than installing 3.12 separately: `picamera2` is installed by `apt` for the system Python, and `--system-site-packages` only picks it up when the venv uses the same Python version.

( A Linux OS is recommended )

---

## Steps to Set Up
### 1. System Setup

#### Update System Software
```bash
sudo apt update && sudo apt upgrade -y
```

#### Install System packages
```bash
sudo apt install libcamera-dev python3-picamera2
```

#### Enable I2C Connection
```bash
sudo raspi-config
```
Find i2c-interface and choose 'Enable', then restart to apply setting

Or enable it without the menu:
```bash
sudo raspi-config nonint do_i2c 0
```

```bash
sudo reboot
```

After rebooting, `/dev/i2c-1` should exist (`/dev/i2c-13` and `/dev/i2c-14` are the HDMI buses, not the GPIO I2C pins). With the servo board connected, `sudo i2cdetect -y 1` should show it at address `0x40`.

### 2. Clone the Repository and Create a Virtual Environment

The commands below put the project in `~/Desktop/robotdog-movement`. The paths in the auto-start service (see [Auto-start on Boot](#auto-start-on-boot)) assume this location.

#### Access to the repository (private repo)
If the repository is private, HTTPS clone fails with `could not read Username for 'https://github.com'`. Set up an SSH key on the Pi:
```bash
ssh-keygen -t ed25519 -C "$(whoami)@$(hostname)"
cat ~/.ssh/id_ed25519.pub
```
Add the printed public key at GitHub → Settings → **SSH and GPG keys** → **New SSH key**, then clone over SSH.

Clone the project from the Git repository to your local machine:
```bash
cd ~/Desktop
git clone git@github.com:QADIR-Zhang/robotdog-movement.git
cd robotdog-movement
```
(For a public repository, `git clone https://github.com/QADIR-Zhang/robotdog-movement.git` also works.)

#### On macOS/Linux:
Need system site packages for camera modules ( picamera2 )
```bash
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
```

Once activated, your terminal prompt should display the virtual environment name, e.g., `(.venv)`.

**Note:** The `.venv` stores absolute paths. If you move the project folder later, delete `.venv` and create it again (then redo the `PYTHONPATH` step and reinstall dependencies).

#### Set Up `PYTHONPATH`

Modify the `.venv/bin/activate` file to include the project root in `PYTHONPATH`. Add the following lines after `export PATH`:
```bash
...
export PATH

# Add the commands below
PYTHONPATH="$(dirname "$VIRTUAL_ENV"):$PYTHONPATH"
export PYTHONPATH

...
```
`activate` contains `export PATH` twice. The first one is indented inside the `deactivate ()` function; add the lines after the **second**, non-indented one (right after `PATH="$VIRTUAL_ENV/bin:$PATH"`).

Re-activate virtual environment!

Check it with `echo $PYTHONPATH`, which should print the project root.

---

### 3. Install Dependencies

Install the required Python packages using the `requirements.txt` file:
```bash
source .venv/bin/activate
pip install -r requirements.txt
```

`ultralytics` pulls in PyTorch (a ~480 MB download), so this can take a while. If it fails with `ReadTimeoutError`, retry with a longer timeout:
```bash
pip install --timeout 120 --retries 10 -r requirements.txt
```
pip installs nothing when any package fails, so re-run the whole command after an error.

### 4. Export the YOLO Model (NCNN)

The camera code loads `yolo11n_ncnn_model` from the current directory. Run the export from the **project root**:
```bash
source .venv/bin/activate
python scripts/export_yolo_ncnn.py
```
This downloads `yolo11n.pt` and creates the `yolo11n_ncnn_model/` folder in the project root. Both are git-ignored, so they need to be exported again on every new machine.

---

## Run

To verify everything is working:

1. Activate the virtual environment:
   ```bash
   source .venv/bin/activate
   ```

2. Run a script (e.g., `test_kinematics.py`) to ensure no errors occur:
   ```bash
   python tests/test_kinematics.py
   ```

If everything is configured correctly, the script should execute without issues.

3. Start the main program (from the project root):
   ```bash
   python main.py
   ```
   It starts the HTTP server on port `8000`. This needs the servo board connected; otherwise it stops with `ValueError: No I2C device at address: 0x40`.

---

## Auto-start on Boot

Run `main.py` automatically on boot with a systemd service. Create `/etc/systemd/system/robotdog.service`:
```ini
[Unit]
Description=Start Robotdog Main Script
After=network.target
StartLimitIntervalSec=0

[Service]
Type=simple
User=robotdog003
WorkingDirectory=/home/robotdog003/Desktop/robotdog-movement
Environment=PYTHONPATH=/home/robotdog003/Desktop/robotdog-movement
Environment=PYTHONUNBUFFERED=1
ExecStart=/home/robotdog003/Desktop/robotdog-movement/.venv/bin/python main.py
Restart=on-failure
RestartSec=5

[Install]
WantedBy=multi-user.target
```
- Change `User=` and the paths to your user name (`whoami`) and project location.
- `Environment=PYTHONPATH=...` is required: systemd does not run `.venv/bin/activate`, so without it the `src.` imports fail.
- `RestartSec=5` with `StartLimitIntervalSec=0` keeps retrying every 5 seconds, so the program still starts if the servo board powers up later than the Pi. While the hardware is missing, each retry reloads PyTorch and keeps one CPU core busy.

Enable and start it:
```bash
sudo systemctl daemon-reload
sudo systemctl enable robotdog.service
sudo systemctl start robotdog.service
```

View the logs:
```bash
journalctl -u robotdog.service -f
```

Stop it, or turn off auto-start:
```bash
sudo systemctl stop robotdog.service
sudo systemctl disable robotdog.service
```

**Caution:** once the servos are connected and powered, the robot may move when the service starts. Put it somewhere safe before booting.

---

## Wi-Fi Hotspot (Optional)

To let a controller connect to the robot directly, the Pi can act as a Wi-Fi hotspot using `setup_hotspot_24g.sh` (kept in `~/Desktop/hotspot/`, not in this repository).

Install the required packages first. The full `dnsmasq` package is needed: Raspberry Pi OS only ships `dnsmasq-base` (the command without the systemd service), and the script runs `systemctl restart dnsmasq`.
```bash
sudo apt install hostapd dnsmasq iptables
```

Commands:
```bash
sudo bash ~/Desktop/hotspot/setup_hotspot_24g.sh status
sudo bash ~/Desktop/hotspot/setup_hotspot_24g.sh ap
sudo bash ~/Desktop/hotspot/setup_hotspot_24g.sh client
sudo bash ~/Desktop/hotspot/setup_hotspot_24g.sh set-boot ap
sudo bash ~/Desktop/hotspot/setup_hotspot_24g.sh set-boot client
```
- `status`: show the current mode and services.
- `ap` / `client`: switch now.
- `set-boot ap` / `set-boot client`: choose the mode applied on boot.

In AP mode:
- SSID is `QADIR-XXXX`, where `XXXX` comes from the wlan0 MAC address.
- The Pi is at `192.168.5.1`, and the main program is at `http://192.168.5.1:8000`.

Things to know:
- AP mode uses `wlan0`, so the Pi has **no internet** unless an Ethernet cable is connected to `eth0`. If you are connected over Wi-Fi (SSH), switching to `ap` disconnects you.
- The boot service (`hotspot-mode.service`) runs the script from its absolute path, so do not move or rename the `hotspot` folder after running `set-boot`.

---

## Notes

- Ensure you activate the virtual environment in every new terminal session before running the scripts.
- If additional dependencies are added to `requirements.txt`, re-run `pip install -r requirements.txt` to install them.
- If `PYTHONPATH` not set which lead to `ModuleNotFoundError`, enter `export PYTHONPATH=$(pwd)` to set the `PYTHONPATH` to `project_root` (Need to `cd` to repo).
- `ImportError: cannot import name 'Optional' from 'typing_extensions'` means the old system `typing_extensions` is being used because the dependencies are not (fully) installed. Re-run `pip install -r requirements.txt`.
