# Install and uninstall

This page covers installing skydroid_bridge on the host, updating it, the setup logs and removing it again. The services and `skydroidctl` are described in the [workspace README](../README.md).

## Requirements

The installer refuses to start unless the host runs Ubuntu 22.04 with ROS 2 Humble in `/opt/ros/humble`, `python3` is `/usr/bin/python3`, the workspace path contains only `A-Z a-z 0-9 . _ / -`, 2 GB are free on its disk and no other program is bound to the web UI ports. Run it as the user the services run as, never with sudo; it asks for the sudo password when a step needs it.

## Install

The installer asks no configuration question: cameras, networks, branches and web UI access are set in the web UI afterwards.

```bash
cd <workspace>
./install.sh
```

On a terminal it first asks how to run; Enter keeps the setup running through a dropped SSH connection.

| Answer | Effect |
|---|---|
| 1 Attached | runs in this terminal; stops if the terminal disconnects |
| 2 Detached | runs in tmux session `skydroid-setup`; Ctrl-B, then d leaves it running |

| Command | Effect |
|---|---|
| `./install.sh --attached` | attached without the question |
| `./install.sh --detached` | detached without the question |
| `./install.sh --dry-run` | prints every change it would make; changes nothing |
| `tmux attach -t skydroid-setup` | returns to a detached setup |

A run installs the packages the workspace needs, builds the workspace, creates the camera settings folder, the media folder, the web UI certificate and the camera network profiles, and enables and starts the services. It ends with a summary: one line per step, the state of each adapter, warnings with their FIX lines, the web UI addresses, the skydroid_msgs line for other accounts and the log path.

- The ROS and MAVLink adapters stay off after the first install, unless the settings present before it have that branch on: a camera of an existing `config/cameras.yaml`, or the adapter's switch in an existing node file; later runs never switch an adapter. On a host without mavlink-router the MAVLink adapter stays off, and the summary reads `mavlink  off, MAVLink router not installed`.
- An existing `config/cameras.yaml` is split into the node file and one camera file per camera, and kept alongside as `cameras.yaml.bak`; while the core runs, the split happens at its next start. A refused split keeps the file and names the refusal with its FIX line.
- The https web UI at `https://<host-address>:8782/` answers from the run that creates its certificate; later runs keep the certificate, so a browser accepts it once.
- An apt package that would upgrade or remove an installed package is skipped and named, with the command that installs it by hand.
- A Python package present at another version than the pinned one is kept and named, with the command that installs the pinned version.

| Exit | Meaning |
|---|---|
| 0 | complete |
| 1 | a step failed; the summary names it and its FIX line |
| 2 | usage error |
| 3 | complete, reboot pending; the setup resumes after the reboot |
| 4 | refused before any change: a requirement unmet, run as root, another setup running, an interrupted uninstall, a web UI port held by another program, or the vehicle armed |
| 10 | detached setup still running |
| 130 | stopped by a signal |

## Reboot and resume

When a package needs a reboot, the summary ends with `reboot  required by <packages>`. After `sudo reboot` the setup resumes automatically in a detached tmux session, also with nobody logged in. The next terminal announces a resumed or finished setup and offers to attach; a resumed setup that needs the sudo password prompts for it in that session. After two consecutive runs interrupted by a reboot or power loss, the setup stops and the next terminal names the command to run it again.

## Update

The same command updates an install: a re-run changes only what differs, rebuilds the workspace and restarts each service whose code or unit changed. While the vehicle is armed, those restarts are skipped with a warning; run `./install.sh` again once the vehicle is disarmed.

## What the install adds

The install adds these items to the host.

| Item | Function |
|---|---|
| the units of the [workspace README](../README.md#services) | the core, the adapters, the web UI and the setup resume |
| `/usr/local/bin/skydroidctl` | the command-line tool |
| `/etc/profile.d/skydroid_msgs.sh` | the skydroid_msgs types in every login shell |
| `/opt/skydroid_msgs` | skydroid_msgs alone, for every account: `source /opt/skydroid_msgs/setup.bash` |
| `/etc/sudoers.d/skydroid_bridge` | lets the service user switch the two adapter services, restart the MAVLink router and run the helper without a password |
| `/usr/local/lib/skydroid_bridge/skydroid_network` | the helper: brings the camera profiles up and down, sets the web UI address and writes a MAVLink router file owned by root |
| `/etc/NetworkManager/dispatcher.d/90-skydroid-camera-route` | the route to the camera subnet while `Skydroid-G30` is up |
| `Skydroid-G30`, `Skydroid-direct` | the camera network profiles |
| `~/skydroid_media` | the media folder |
| `~/.config/skydroid_bridge` | the camera settings folder: `node.yaml` and `cameras/`, when none exists |
| `~/.config/skydroid_bridge/webui.crt`, `webui.key` | the self-signed certificate of the https web UI |
| a block in `~/.bashrc` | the setup announcement at the next terminal |
| linger of the service user | the setup resume with nobody logged in |

## Uninstall

The uninstaller prints its plan of what it removes, keeps and leaves, then carries it out without prompting.

```bash
cd <workspace>
./uninstall.sh
```

| Command | Effect |
|---|---|
| `./uninstall.sh --dry-run` | prints the plan and changes nothing |
| `./uninstall.sh --remove-router-endpoints` | removes the MAVLink router endpoints the bridge manages also with Manage router file off |

- It first removes the MAVLink router endpoints the bridge manages and restarts the router once. With Manage router file off on the Node tab it leaves the router file unchanged, and the plan and the closing lines name the file.
- It removes the items above, the workspace `build`, `install` and `log` folders it created, the service and video logs and the packages it installed, except what the bullets below keep.
- Items and packages present before the first install are kept, and the closing lines list them.
- The media folder, the camera settings folder, a split `config/cameras.yaml.bak`, the setup logs under `run_logs/setup/` and the stored firmware under `run_logs/firmware/` are kept; the closing lines name their paths.
- Libraries, headers, GStreamer plugins and build tools the install added remain installed; the `left in place` line names them with the command that removes them.
- It is refused while the vehicle is armed or a setup runs, and with `--remove-router-endpoints` while no mavlink-router runs or the router file is unreadable; an interrupted uninstall continues on the next `./uninstall.sh`.

| Exit | Meaning |
|---|---|
| 0 | removed |
| 1 | an item failed; a re-run continues |
| 2 | usage error |
| 4 | refused, nothing changed |
| 130 | stopped by a signal |

## Setup logs

Each install, update and uninstall attempt writes its own log under `run_logs/setup/`, numbered in attempt order; a setup resumed after a reboot continues the log of its attempt. The 10 most recent attempts are kept, and the summary names the log.

```bash
skydroidctl logs setup
```
