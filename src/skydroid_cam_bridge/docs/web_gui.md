# Web UI

The web UI operates and configures the cameras of the bridge from a browser, in five tabs: Control with the camera view and the video preview, Media, Configuration, Node and About. It is served at `http://<host-address>:8781/` and at `https://<host-address>:8782/` to any machine on a network of the host and needs no internet access. The https address carries a self-signed certificate: the browser warns once per machine, and the web UI opens after Proceed.

## Start and stop

The web UI starts on the first connection to port 8781 or 8782 and stops 60 s after the last request; it does not stop while a browser has the status stream or a video preview open. The socket unit `skydroid_webui.socket` listens on both ports from boot. The bridge keeps running whether the web UI runs or not, and the web UI shows every camera the bridge runs, including cameras with ROS and MAVLink off.

| Command | Effect |
|---|---|
| `systemctl status skydroid_webui.socket` | the listening ports |
| `systemctl status skydroid_webui` | whether the web UI is running now |
| `journalctl -u skydroid_webui` | web UI log: one line per start, stop and client error |

A web UI that does not load while the socket listens means the core service is down, and the web UI log shows `bridge  not running. Start skydroid_bridge.service.` Reload the page once the core runs.

## Tabs

The web UI has five tabs, each with the tab links in its top bar.

| Tab | Content |
|---|---|
| `/` Control | Camera list, connection badge, status line, preview and the camera view of the selected camera |
| `/media` Media | the media folder by camera, each camera's card |
| `/config` Configuration | the Cameras area, the Camera search card, each camera's connection, installation, ROS and firmware sections |
| `/node` Node | ROS, media, web UI; MAVLink and the router file on a host with mavlink-router |
| `/static/about.html` About | the workspace and package READMEs with contents, the version and the maintainer |

The Configuration and Node tabs show every section and every key the camera model supports. The camera view contains the camera and video controls; the Configuration tab contains the connection, installation, ROS branch and firmware settings of the camera.

These rules apply on every tab and to every camera model:

- A control the model lacks is absent, never greyed.
- A camera without a name of its own is named by its model, such as `C12`; a name equal to the model or the profile id counts as none. A named camera reads name and model, such as `Nose (C12)`.
- Each setting has one control on one tab.
- A section with fewer than three controls on a model joins the section named for it; Manual operation and Camera calibration never join another, and no section joins Manual operation. A closed section shows its title only.
- On the camera view a value is written the moment it changes: a box, a switch or a choice at once, a field on Enter or when it loses focus. On the Configuration and Node tabs each change waits for the Apply of its card. A reset icon, a small square right after its control, appears only where the value differs from the default, and its hover names the default.
- A field accepts only its type (whole number, decimal, IP address or text); on focus a greyed example is shown beside it.
- On the Configuration and Node tabs each setting is one row: its label, then its control with its readout and its refusal reason beside it.
- A number with a small set of valid values on the model is a drop-down of those values; a value the camera reads back outside them shows as one more entry that cannot be picked.
- On and off settings are switches; checkboxes are used where several items are selected from a set.

## Camera view

The Control tab shows Stream addresses beside the Camera list in the top bar, then the storage line, the preview with the stream choice and the status line under it, the last error under the line, the control column and the action log. The control column is beside the preview on a wide screen, its first section level with the top of the preview, and below it on a narrow one. No word beside a control reports a change in progress or written; a refused change shows its reason beside the control.

### Camera list

The Camera list in the top bar contains None and every configured camera, each named as on every tab, such as `C12` or `front (C12)`; a camera without a link reads `link down` after its name. Until the first selection, the Control tab shows the camera shown last when it is linked, else the first linked camera, and None while no camera is linked; None shows no camera view.

Selecting a linked camera opens its view at once. Selecting a camera without a link makes the bridge connect it: its view opens once the link comes up, and the list returns to None when no link comes up within 10 s.

### Status line

The status line under the preview, on the line of the stream choice, names the shown camera and contains three items, Link, Recording and Range, each changing within one status update. An item the model does not report is absent.

| Item | Reads |
|---|---|
| Link | `Link down` while the camera link is down; `Link lost` while the web UI gets no status from the bridge; absent while the link is up |
| Recording | `Recording SD card 00:42, System storage 00:42` for the targets that record; absent while none records |
| Range | `Range 12.3 m`, the laser rangefinder distance while the Rangefinder switch is on; absent while off or out of range |

The storage line above the preview and the control column lists SD card and System storage, each as used and free space, such as `SD card 30.4 GB used / 29.1 GB free` and `System storage 1.2 GB used / 98.8 GB free`. SD card reads `SD card missing` without a card, and is absent before the first card read and on a model that does not report its card. System storage is the use of the media folder and the free space left for it on its disk, within Folder size cap.

The status line reads `Link lost`, and the connection badge `link lost`, after 5 s without a status from the bridge. Every request still waiting then ends with `link lost`, so no control stays blocked, and the web UI connects again every 5 s. The first status after it reads the camera file and the camera settings again and opens new preview connections. A request the bridge does not answer ends after 48 s with `no reply from the bridge in 48 s`. The Configuration and Media tabs connect again after the same silence.

The last error under the line reads `Last error <n> s ago: <kind>`, in min past 120 s and in h past 120 min, and is absent while there is none. The kind is one word: settings, control, media, link, gimbal, attitude, tracking, network, firmware, maintenance, clock, AI, camera or command. It reports camera faults and failed actions only; a stalled stream is shown on its preview pane.

An angle, Center gimbal or Point down whose target the attitude does not approach within the slew time plus 2 s reads as a failed action, as does an angle whose target lies inside the angle limits and the attitude then misses by more than 3 deg, unless a newer gimbal command replaces it first.

### Preview

The preview shows each stream from the bridge's relay, which also serves the stream at `rtsp://<host-address>:8554/<camera>/<stream>`. Each pane keeps the aspect ratio of its stream and shows up to Preview frame rate frames per second (10 by default); one stream fills the width of the preview area up to the screen height, and Both shows the streams side by side at one height, stacked on a narrow screen. A pane whose stream fails to load shows the reason, and a pane whose stream stops delivering reads `Visible: no new frames` and opens a new connection every 10 s until frames arrive. Each browser's preview adapts its frame size and JPEG quality to that browser's link, from a small frame up to the stream size, while the frame rate stays.

On a model whose camera detects targets, each reported target shows as a box with its class and confidence; a detected landing tag shows as a marker on the main stream. On-camera AI in the Image section switches the camera's own target detection on and off.

The line directly under the preview starts with the stream choice Visible, Thermal and Both on a two-stream model, followed by the status line. The choice is saved for the camera and selects the streams a capture saves.

Stream addresses, beside the Camera list in the top bar, opens a panel over the tab that lists per stream the relay URL and the camera's own URL, each in a field as wide as its address with a Copy button, for QGC, VLC or any other RTSP player. The panel is closed when the tab loads, and a click outside it closes it. Any number of players can open a relay URL while the camera serves one session per stream; every player that opens the camera URL pulls its own copy over the radio link.

### Sections

The control column contains these sections, top to bottom.

| Section | Content | Open at first | Joins |
|---|---|---|---|
| Manual operation | rate joystick, Center gimbal, Follow and Lock, Point down, zoom, lens, range, Capture | yes | none |
| Image | Thermal palette, On-camera AI, image settings | no | Video |
| Video | Camera LED or Gimbal LED, stream flips, visible stream encoder settings; Advanced fold: On-screen display, Correct thermal vignetting | no | Image |
| Gimbal angle/speed | Full deflection rate, Yaw, Pitch, Angle speed, Point to angle | no | none |
| Camera calibration | camera lens calibration | no | none |

Image and Video joined read Image and video. Each section keeps its open state. Reload from camera, at the bottom right under the sections, reads every camera setting again, and Restart to apply appears beside it while a written change is pending until the camera's next start.

The action log under the column lists one line per action the bridge refuses or fails and per answer that reports a value or a warning, such as a measured distance, with Clear.

### Manual operation

The joystick is rate control only: hold and drag to move the gimbal, release to stop. Pointing is relative to the ground in every mount: joystick up tilts the view up whether the camera hangs below the vehicle or sits inverted on top. While Slow gimbal rates with zoom is on, on a model with zoom steps, the joystick rate slows as the zoom rises, to a tenth at the longest zoom and to 0.4 on the thermal view. After a release the C12 turns back in yaw by up to 3 deg over about 20 s.

Center gimbal, centred under the joystick, returns the gimbal to centre, and Point down aims the lens straight down; Point down is absent on the inverted mount.

Follow and Lock is one switch next to the joystick, Follow by default, on the C10, C10 Pro, C11, C13, C14 and C14PRO, and a refused change shows its reason beside it. The switch stays usable while ROS or MAVLink commands the gimbal, the latest mode sent from any of them is in force, and where the camera reports no mode the switch shows the mode last set; the bridge sends no mode at connect.

The zoom is one slider over the step range, titled Digital zoom, Optical zoom or Hybrid zoom as the model has it, with a tick mark at each preset and, on a hybrid zoom, at the telephoto switch step; the zoom factor shows beside the slider where the model states it. While the thumb moves the camera follows the newest step, and release sends the final step once. A zoom without steps shows Zoom in and Zoom out buttons that zoom while held, and Wide lens and Telephoto lens switch the lens on the C11, C13, C14 and C14PRO.

On a model with a laser rangefinder, Measure distance reads the range once and the action log shows it; the Rangefinder switch reads it twice a second while on.

The Capture part contains two target boxes, Camera SD card and System storage, and two buttons, Take photo and Record. System storage is the host; this computer, on every tab, is the machine the browser runs on. Each box belongs to its camera, and every photo or record command that names no target, from the web UI, ROS, MAVLink or the remote controller, uses the ticked targets. A box is absent where the camera lacks the target: Camera SD card on a model without the card photo and record commands, System storage on a model without a stream.

Both buttons are greyed out while neither box is ticked. Each is a toggle: Take photo is coloured while a photo or a photo interval runs, and Record is coloured and reads Stop recording while a target records.

Under the boxes the SD card and System storage lines of the storage line are listed again, each wherever the model has that store, also with its box absent; no line reports a photo taken or a recording, which the Recording item of the status line shows. A capture saves every stream on screen: with Both shown, Take photo with System storage ticked saves the visible and the thermal frame under one time stamp, and Record records both streams. A capture from ROS or MAVLink saves the streams of the camera's stored stream choice, the main stream until one is chosen.

### Image, video and settings

Each camera setting names the lens it acts on, such as Visible image style, Thermal palette or Visible recording resolution, and a choice shows names, such as Custom, Standard, Bright and Vivid for Visible image style. A setting is written to the camera the moment it changes and then shows the value read back from the camera, or the refusal beside it with the previous value restored; a write the camera ignores shows as not applied. Every setting changed in the web UI, over ROS or over MAVLink is saved to the camera's file. At connect the bridge reads every setting from the camera and writes none; where the camera reports a value other than the saved one, the field of that setting on the configuration page shows the camera's value on hover.

Only the settings the model supports appear: the C12 shows no Camera LED, no white balance and no thermal auto shutter. A setting the camera takes from a fixed set is a list of exactly those values: Visible stream bitrate offers 1024, 2048, 4096 and 8192 kbit/s on the C01, C01 Pro, C10, C10 Pro, C11, C12, C12AI, C13, C14 and C14PRO. No model offers a frame rate or keyframe interval setting; the camera's own values apply. Precise landing detection, on the C12PRO and C12AI, selects the landing tag the camera detects: Off, Large tag, Small tag or Surrounding tags. Visible stream resolution and Visible stream encoding, on the C12PRO, C14PRO and C14LITE, set the resolution and encoding of the camera's visible stream.

On a model with Standard and Inverted mounts the stream flip switches are absent, and each mount change sets both flips.

On-screen display and Correct thermal vignetting sit in the Advanced fold of the Video section, closed at each page load; the fold is absent on a model with neither. Correct thermal vignetting, on a model whose thermal lens supports it, starts one correction; a refusal shows under the button. Its hover text states the conditions: the lens close to a flat surface of even temperature that fills the thermal image, after 5 minutes powered on.

### Gimbal angle

The Gimbal angle/speed section sends yaw and pitch angles at Angle speed as entered, and the camera's own angle limits apply. The C12 turns to an angle at its own speed, whatever the Angle speed value; the joystick turns it at the commanded rate. Full deflection rate sets the rate a full joystick deflection commands, from 1 deg/s up to the model's rate ceiling; ROS and MAVLink rates are not capped by it. The C01 Pro shows no angle controls: it accepts pitch rates and its up, centre and down commands only.

Gimbal motion, calibration and mount changes are served whether the vehicle is armed or not, also during a calibration or a mount setup, and the latest command from the web UI, ROS or MAVLink is sent to the camera as given. The gimbal calibration and the trims are in the Advanced fold of the camera on the Configuration tab.

### Camera calibration

The Camera calibration section, on a model whose main stream takes a lens calibration, calibrates that stream from a printed board. The section opens with the Calibration switch, off at each page load; while it is off the section shows the switch alone. From the press of Start calibration until the run ends, also in a web UI opened while a calibration runs on the camera, the switch is on and greyed.

Calibration on shows the board settings, Start calibration and the line under them, and starts the board detection: while the preview shows the calibrated stream alone, its pane shows the last frame searched for the board with the corners found in it. An edit of a setting reaches the detection at once, and a board the bridge refuses shows its reason under the row. The detection keeps no frame and leaves the zoom free; Calibration off ends it. The settings start from the board of the stored calibration, else the model default, until edited.

| Setting | Values |
|---|---|
| Pattern | Chessboard, Circle grid, Asymmetric circle grid or ChArUco |
| Lens model | Pinhole: five distortion terms, `plumb_bob` in camera_info; Fisheye: four terms, `equidistant` |
| Count | Inner corners or Squares; absent on a circle grid, which counts circles |
| Columns, Rows | the counts across and down, labelled with the unit: `Columns, inner corners`, `Columns, squares` or `Columns, circles` |
| Square size, mm | the printed square size; Spacing, mm on a circle grid |
| Marker size, mm, Dictionary | ChArUco only |

Switching Count carries the counts entered over to the other unit: a board has one square more than inner corners on each axis.

Start calibration is a toggle like Record, greyed unless the preview shows the calibrated stream alone: with another stream on view the line under the row reads `Show the visible stream alone.` It starts the run from no frame with the settings entered and locks them: from the press until the run and its solve end, every setting is greyed and shows the board of the run. The run zooms the camera to step 0 and locks the zoom there: the zoom slider, the zoom buttons and the lens buttons are greyed with the reason as their hover, and every zoom command from the web UI, ROS or MAVLink is refused until the run ends; afterwards the zoom is the operator's again at step 0. While the run is on the button reads Stop calibration, the pane keeps showing the board detection, and a note under the row reads `Space captures a frame` until the run ends. The counter beside the button reads the frames kept against the solve minimum, `4 of 6 frames`, until the minimum is reached, then `7 frames`, and Calibrate appears beside it.

Space keeps the frame the pane shows, once per press and never while typing in a field. A refused capture shows its reason on the line under the row until the next capture, and the count stays. A view too close to a kept one reads `frame not kept, too close to a kept view. Move or tilt the board.`; a capture of the same frame, of a frame without the board or at a zoom step other than 0 is refused with its reason as well.

Four bars under the row, X, Y, Size and Skew, fill as the kept frames spread from left to right, from top to bottom, from far to near and over tilts of the board. A full bar turns green. The bars are a guide: Calibrate depends on the frame count alone.

Calibrate solves the frames kept and stores the solved calibration as the active file of the stream, in place of the one before. The line then reads `Saved /home/jetson/.config/skydroid_bridge/calibrations/front_visible.yaml, error 0.27 px`: the path of the file and the reprojection error. The run ends, its frames are dropped and the board detection returns. A stream running with a calibration restarts with the new one and its preview pauses meanwhile, else Restart to apply appears. A failed solve shows its reason and leaves the run on with its frames, for more captures.

Stop calibration ends the run without a calibration and drops its frames. Remove calibration, shown while a calibration is stored, asks for a confirmation and deletes the active file. The stored calibrations of the stream are managed on the Configuration tab, in the Advanced fold of the camera: listed, renamed, activated, uploaded, downloaded and deleted.

## Media

The Media tab lists the system's media folder, `~/skydroid_media` by default, by camera. Each camera with a camera file has a folder named after the camera, containing `pictures` and `videos`; other folders in the media folder are not listed. File names start with the camera folder and the capture time, then the stream, such as `c12_20261027_154240_349_visible.jpg` and `c12_20261027_154512_thermal_000.mp4`.

Each camera is a collapsible group, open unless closed on an earlier visit and titled with the camera's name as on every tab. A group contains its System storage block, headed by the path of the camera's folder, and on a model with the Camera SD card target its Camera storage block, which lists the camera's microSD card. Opening the tab or a group reads System storage and the card of each open group. A tile shows a thumbnail, a frame of the video for a video, and the file type while no thumbnail is available; card thumbnails load one picture and one video at a time. A card video thumbnail is read from the start of the file and shows the Video placeholder while it cannot be read; Rescan asks for a failed thumbnail again. The tools row applies to every group: Type (All types, Pictures, Videos), Sort (Newest first, Oldest first, Name, Largest first) and Rescan. A file opens in the viewer above the groups, with Download to this computer, Delete and Close.

| Control | Effect |
|---|---|
| a tile | shows the picture or plays the video in the viewer |
| tick box, Select all | selects files for the block's actions, which are greyed until a file is ticked |
| Download to this computer | asks for a folder and saves the ticked files there; the folder is offered first next time |
| Copy to system storage | Camera storage: copies the ticked files into the camera's pictures or videos folder |
| Delete | asks first, naming count, camera and storage; on the card only where the card accepts it |
| Rescan | reads System storage and the card of every open group again |

A refused action shows its reason in its block until the next action or Rescan. Camera storage reads the card anonymously from the camera's card server on the model's card port, then 2121, then 21; an unreached card reads `Card not reached. Rescan.` A card video plays in the viewer after Copy to system storage, and a card copy is named `<camera>_card_<card-file-name>`. A file still being written by a running recording is refused for deletion, with the way out.

The folder picker of Download to this computer exists in Chromium browsers on a secure address: `https://<host-address>:8782/media`, or `http://localhost:8781/` on the host itself. The Media tab opened over plain http from another machine names that https address at its top. Firefox, Safari and a Media tab over plain http save the file, or a zip of the ticked files, to the browser's download folder, or prompt for the location when the browser is set to.

## Configuration tab

The Configuration tab contains, top to bottom, the Cameras area, the Camera search card, the Refused values panel while a refusal stands, the selected camera's card and the action log. The top bar shows Discard changes and the restart buttons while a written change is pending; each card carries its own Apply ([Apply](#apply)). Each text field is as wide as the longest entry it takes.

### Cameras area

The Cameras area is the one place to add, find, remove and rebuild cameras. Each camera has its own camera file, named after its address and port, such as `192.168.144.108_5000.yaml`.

| Part | Content |
|---|---|
| list | camera, IP address, link, recording, SD card and video per camera; a row opens it |
| actions | Add camera, Remove camera, Find cameras with its results under the list |
| Profiles | the saved profiles, the last part of the area |

The Camera search card under the Cameras area contains Search at start, Subnets searched, Search timeout and Name prefix of found cameras in its Search settings fold, under a head with Discard changes, Reset all and Apply.

Add camera opens a row under the list for the name, the camera model, the IP address and Copy settings from, which accepts none or a listed camera, and Create camera creates the camera file from the model defaults. A copy takes that camera's settings with the next free ports and component ids, and the ROS names and camera, optical and rangefinder frames of its own name, and leaves its unit record out. Add camera is refused while a ROS name or a camera, optical or rangefinder frame of the new name belongs to another camera. An empty name defaults to the model name, numbered when already in use (C12, C12_2).

Two cameras never share an address and port. Remove camera deletes the shown camera's file after a confirmation.

Find cameras searches the subnets, the hosts the vendor reserves left out, and lists each camera found with its address and model. A camera already configured reads `listed as <camera>` and offers no action; its address is changed in its own Camera section. A camera not yet listed offers Add this camera, which opens the Add camera row filled with its model and address.

### Second camera on a factory address

Cameras of one model have the same factory address, and a second camera answers where a configured one already does. A camera found on an address already used by another configured camera offers `Add with address <free-address>`, the next free address on the subnet outside the hosts the vendor reserves (.10, .11, .19, .66, .100, .101 and .110 on 192.168.144.0/24), and opens these steps:

1. `Power off every other camera at <address>.` Continue pauses the bridge's link to the cameras at that address.
2. Read the camera reads the model of the one camera left and names it.
3. Name, New address and Camera to move (the new camera, or the configured one) are filled in, and Write the address sends the address change once after a confirmation.
4. The bridge waits up to 30 s for the camera to answer at the new address, then creates or renames its camera file and resumes the paused links.

Cancel ends the steps and resumes the links. Two cameras of one model on one address cannot be distinguished: power the others off before step 2.

A camera of another model answering at a configured address reads `<camera> address <address> in use by <model>`, with `another camera` where the model is unread, on the camera view and in the camera list. A configured camera found at a new address reads `<camera> found at <address>`; Follow writes the new address into its camera file and renames the file.

A camera answering away from its `identity.pinned_ip` reads `<camera> answers at <address>, pinned address <pinned-address>` in its Camera section, on a model that writes its address; Write pinned address gives the camera that address after a confirmation.

### Camera model and defaults

Camera model in the Camera section changes the model after the confirmation `Change <camera> to <model>? Settings reset to <model> defaults; name and address kept.`, and rebuilds the camera file from that model's defaults, keeping the name, the address, the port, the MAVLink listening port, the component ids, the install angle where the new model has one, and the mount where the new model offers it. Reset to defaults rebuilds the file from the same model after a confirmation and keeps the same values. The action log names each value the new model does not support. Camera model, Reset to defaults, Remove camera and Load of a saved profile take effect at once, outside Apply; with changes of the camera waiting, their confirmation ends with `Changes not applied are discarded.`, and the changes are dropped.

A profile can serve several model strings, such as C12 and C12PRO on c12: the model the camera reports selects the controls and settings in force, and Reset to defaults builds the file from that model's defaults. When an update brings newer defaults for a model, the camera file of each camera of that model is unchanged until Reset to defaults.

### Camera sections

A camera's sections are shown in its card below the Camera search card once its row is selected, under the heading `<camera> Settings` with Reset to defaults, Discard changes, Reset all and Apply. Camera and ROS are open at first; Gimbal, Video link and Recording and media are closed at first, and each joins Camera where it has fewer than three controls. Advanced, the last section of the camera, is closed at first and never joins another.

| Section | Content |
|---|---|
| Camera | Name, Camera model, IP address, Gateway, Control link, control port where the model offers a choice |
| Camera | Header case fallback, Zoom speed, Zoom command timeout, Mount, Install angle |
| ROS | ROS topics and services, Namespace, Vehicle body frame, World frame, TF stale timeout |
| ROS | Camera TF, Mount frame, Camera frame, Rangefinder TF, Rangefinder frame, Optical TF, an optical frame per stream (Visible optical frame, Thermal optical frame), Gimbal Control / Topics, Status Information, Topic and service names |
| ROS, per stream | Image base, Raw images, Compressed images, camera_info, Foxglove compressed video, alive, video/status, Frame rate cap |
| ROS | Image delivery, Image pixel format, Tracked point hold distance, Aim hold on lost position |
| Gimbal | Heading follow smoothing, Heading follow deadband, Slow gimbal rates with zoom, Rate command timeout, Full deflection rate, Angle speed |
| Video link | Stream URL, Forward video, Forward video to, Camera video link, Video jitter buffer |
| Recording and media | Geotag photos, Thumbnail cache cap |
| Advanced | Calibrate gimbal, Calibrate horizontal, Calibrate vertical, Trim X, Trim Y, Trim Z, Clear trims |
| Advanced, per calibration stream | Download, Remove calibration, Record orientation, the stored calibrations with Name, Rename, Activate, Download and Delete, Drop a calibration file here, Upload file, Name |

Thumbnail cache cap is the disk space, in MB, that the thumbnails of the camera's card on the Media tab take at most. Full deflection rate and Angle speed set the same values as the fields of the camera view's Gimbal angle/speed section; the newer value from either tab, ROS or MAVLink is in force and shows on both tabs.

The bridge reads the vehicle attitude and position from Vehicle body frame. The gimbal turns Camera frame, `<camera>_camera_link` by default, in Mount frame, `base_link` by default ([ros_interface.md](ros_interface.md#tf-frames)). Each stream's optical frame (Visible optical frame, Thermal optical frame), `<camera>_<stream>_optical` by default, and Rangefinder frame, `<camera>_rangefinder` by default on a model with a rangefinder, are attached to the camera frame. Camera TF publishes Mount frame to Camera frame, Optical TF Camera frame to each optical frame, and Rangefinder TF Camera frame to Rangefinder frame, each while on. Mount frame, Camera frame, the optical frames and Rangefinder frame also name the frame of the gimbal, camera, image and range topics, and each shows while ROS topics and services is on, its TF switch on or off. To use a camera, optical or rangefinder frame another node publishes, enter that node's frame name and switch the frame's TF off. A frame field shows its default, which follows a rename of the camera.

The camera's own switch ROS topics and services keeps one camera off the ROS branch; while it is off, the ROS section shows the switch alone. A camera publishes on ROS only while its own switch and ROS service on the Node tab are both on. The switch applies without a restart of the camera link; switching it off adds `<camera> ROS topics, services and images stop.` to the Apply confirmation.

Namespace under the switch is the prefix of the camera's topics and services, `/skydroid/<camera>` by default, and follows a rename of the camera. The camera's ROS parameters start with the camera name.

Gimbal Control / Topics, on a model with a gimbal, switches every gimbal topic, service and action of the fold below together and shows on while any of them is on; the TF frames of the camera and the gimbal are published either way. Status Information switches the topics `status`, `recording`, `camera/status`, `camera/settings`, `camera/zoom` and `camera/image_captured` together in the same way; the TF frames and the images stay. Topic and service names, a fold closed at first after the frame fields, lists each topic, service and action the model serves under the headings Topics, Services and Actions. Each row carries an on switch, on by default, and while on the name in effect under its default name; a name switched off is not created. A name without a leading `/` sits under the namespace, an emptied name returns to its default, and a name that is not a ROS name or that another name of the camera already uses, switched on or off, is refused.

The ROS rows of each stream are under the heading `<Stream> stream`. Image base is the base of the stream's names, the stream name under the namespace by default. Then each name the stream serves has its row with its switch and its name: Raw images (`image_raw`) and Compressed images (`image_raw/compressed`) publish the decoded stream, Foxglove compressed video (`packets`) publishes the camera's encoded video, off by default, and `camera_info`, `alive` and `video/status` switch on and off like the names of the fold. The `camera_info` row shows while Raw images or Compressed images is on. A name not renamed follows the image base ([video_pipeline.md](video_pipeline.md#topics-and-services)). Frame rate cap, shown while Raw images or Compressed images is on, limits the image rate, with the stream's own frame rate beside it as `up to 25 fps`.

A switch turned on, a camera name, a namespace or a topic or service name that makes the camera share a namespace or a name with another active camera ([ros_interface.md](ros_interface.md#ros-branch-keys)) is refused in place before Apply: the control returns to its previous value.

Apply of a name, a name switch or a stream switch restarts the camera's ROS topics, services and images under the new names, and the camera link keeps running. A key that needs the autopilot link, such as Geotag photos, shows only on the camera linked to MAVLink on the Node tab.

Control link appears only on a model with a choice of link, the C10 and the generic profile. The vehicle system id comes from the autopilot's heartbeat and is not a setting.

Mount, Install angle, IP address and Gateway are written through the camera with Apply. Mount is a toggle of the installs the model in force supports, with the mount in force pressed: Standard and Inverted where the camera supports the mount codes, and Nose on the C01, with an Install angle in whole degrees from 20 to 60 that the camera reads back. Nose sends the Install angle of the camera file with it. The C01 Pro has an electronic pitch-only gimbal and no Mount; Apply sends its Install angle, in whole degrees from 20 to 60, by itself, and the camera file takes the angle the camera reads back. A camera that does not answer or reads back another angle leaves the camera file unchanged, with the refusal beside the field. Install angle shows the angle the camera reports, else the camera file's, else the model default, 30 deg on the C01 and 45 deg on the C01 Pro, with `Not reported` beside it while the camera reports none; on the C01 Pro the angle shown then is a change when entered.

The Apply confirmation of a mount change carries `The gimbal moves without a command. Keep hands clear until it settles.`; on the C12PRO, C14PRO and C14LITE it adds `The camera restarts.` The change goes out once; the mount in force is never sent again, and a refusal shows beside the toggle. Beside the toggle, `Gimbal setup running` shows until the attitude settles and `Gimbal repeating its setup` when it has not settled 120 s after the change; the toggle accepts another change at any time. The bridge sets both stream flips with the mount and never sends the mount at connect.

IP address, on a model that supports an address write, sends the gateway and the address to the camera with Apply and waits up to 30 s for the camera to answer at the new address; the camera file is then updated to the new address, in its name as well, and the link, the video and the preview move to it. If the camera does not answer there, the camera file and the link are unchanged, and an address already used by another camera file is refused. On the C10, the C20 and the generic profile IP address writes the camera file only.

Gateway shows the gateway the camera reports, else the bridge's default, host 11 of the camera's network. With a new IP address and Gateway unchanged, the camera keeps its own gateway where it is in the new subnet, else takes host 11 of that subnet.

Stream URL, the first row of each stream in the Video link section, shows the relay URL of the stream at the address the web UI was opened on. Forward video to lists the receivers that accept video only on a UDP port, such as QGC on port 5600, each typed as host and port, with Add target and Remove target. Forward video switches forwarding on and off; while it is off, Forward video to is hidden and the targets stay in the camera file. Forwarding adds no second pull from the camera over the radio link.

### Advanced

The Advanced fold contains the gimbal calibration of the camera. Calibrate gimbal asks `Calibrate the gimbal on <camera>? Keep the vehicle level and still until it ends.`, then runs the horizontal and the vertical calibration one after the other and waits for the attitude to settle after each; `Gimbal calibrating, 24 s left` beside Mount shows the time left. A gimbal that does not move within a step's 30 s ends the calibration: the last error reads `gimbal`, and the bridge log reads `gimbal calibration not run`.

Calibrate horizontal and Calibrate vertical run one of the two steps alone, after the same confirmation, on the models and mounts that offer Calibrate gimbal; an inverted C12 class mount offers none. Trim X, Trim Y and Trim Z move the gimbal trim one step per press of `-` or `+` without a confirmation, and Clear trims sets every trim to zero; each is present where the model lists that trim code. The calibrate buttons are greyed from the press until the calibration ends or the camera refuses it. A refusal shows its text under the buttons.

Under the gimbal calibration, one `<Stream> stream calibrations` group per stream that takes a calibration, on the main stream of a model without electronic image stabilisation, lists the calibration files stored for the stream. The Active row names the active file with its lens model (Pinhole or Fisheye), its image size, its reprojection error and the stored entry it equals, with Download and Remove calibration; Record orientation shows on an active file without one and writes the current orientation into it. The stream publishes the active file at zoom step 0 only, from its next start; every other zoom step publishes the uncalibrated field of view, and the preview shows the uncorrected image. Each stored entry shows its name, lens model, image size, reprojection error and date, the active one marked `active`, with a Name field and Rename, enabled once the name differs, Activate, absent on the active entry, Download and Delete after `Delete the calibration <entry> of <camera>?`. Activate copies the entry to the active file and names it in the camera file; an entry the bridge cannot read shows its reason with Delete only. Drop a calibration file here and Upload file store a ROS camera_info YAML under the Name typed, else under the file name; the file is refused unless its image size equals the stream's and its camera matrix, distortion coefficients, rectification matrix and projection matrix are complete, and nothing becomes active. The list is read again after each action and each time the fold opens, and a refusal shows under the group.

### Firmware

The Firmware section, the last of the tab, applies to the selected camera and contains two cards, Camera and Gimbal. Each card shows Installed and Latest, such as `Installed  1.7.6` and `Latest  1.7.6, checked 18:25`; opening the section reads the installed versions, then the firmware server, and without internet access the section shows the Latest of the last read with `server not reached`. Below them every version of the camera's release line, which follows the installed version, is one selectable list, each row with its date and source (on server, stored or uploaded), the installed and the latest marked; a camera whose release line is not known lists no version.

The latest version is selected when it is newer than the installed one. One Flash button installs the selected version, older, newer or the same, after a confirmation that names the direction, such as `Flash camera firmware 1.7.5 on C12? Downgrade from 1.7.6. Keep the camera powered until the progress bar is full or a result line shows.` A server version reads `Download and flash` and is downloaded first.

The drop area accepts a `.zip`, `.pkg` or `.bin` image file from this computer, dropped or selected with Upload file, and stores it; the file is added to the list of the card it belongs to and nothing is installed until Flash. A flash is refused while recording, while the link is down, while a card list, copy or delete runs on the same camera, and when the image does not match the camera's model and release line; with the camera's MAVLink on, it is also refused while the vehicle is armed and until the autopilot heartbeat gives the armed state. A progress bar follows the flash, a result line reports a failed or unverified flash, and the camera is read again after it to show the new version.

A camera flash can reset the camera to the factory address, 192.168.144.108: when that address answers with the flashed model alone, the bridge moves the camera back to its own address, else the result line reads `camera at 192.168.144.108. Run Add camera.`

> On a vehicle with a second camera of the same model, power that camera off before a camera flash. Two cameras of one model on the factory address cannot be distinguished.

### Apply

A change on the Configuration or Node tab waits for the Apply of its card: each camera card, the Camera search card and the Node settings card of the Node tab carry Discard changes, Reset all and Apply in their head. Apply is greyed while no setting of its card differs from its value in force; a changed field carries a mark beside its label, and the camera list reads `Not applied` beside the camera. Apply writes the changes of its card together after one confirmation that names the changes and each drop, and the bridge then restarts only what the changes need: the camera, its ROS topics and images, the ROS or MAVLink service, the web UI, or the router once. A confirmation that names no drop is skipped. One Apply runs at a time on a tab. A camera's Apply also restarts the camera while `Restart <camera> to apply` names it, with the restart in the confirmation, and is refused while the camera records or while its camera file contains an error the Apply leaves.

Reset all drafts every setting of its card back to its default as changes waiting for Apply, without a confirmation; a setting at its default takes no change. A camera's Reset all keeps the name, the address, the MAVLink port and ids, the mount and the install angle, as Reset to defaults does, and the stream calibrations. It keeps the control port on a model without a choice of link; on a model with one, Control link and its port return to their defaults. The Node tab's Reset all leaves ROS service, MAVLink service, the Camera list, the linked camera's port and ids, Manage router file and Router file as they are. Discard changes in a card head returns the fields of that card to their values in force, and Discard changes in the top bar of the Configuration tab returns every card.

From its Apply until every applied setting reads back with its new value, a card is greyed: the camera file contains the value and the running camera follows it, the camera reports the new address, gateway, mount or install angle, and on the Node tab the node file, the service state and the MAVLink link show it. A setting that does not read back within 15 s shows `<setting>  not read back within 15 s. Check <camera>, then apply again.` under the card head, `<setting>  not read back within 15 s` on the Camera search and Node settings cards, and the card ungreys. With the camera not connected at Apply, the address, gateway, mount and install angle are not read back and the other settings read back from the file; a camera whose link drops with the Apply, as after a mount or address change, shows no line when it has not answered within 15 s. The lines clear at the card's next Apply or Discard changes. An Apply that is cancelled, refused or failed shows its line under the card head, and so does one whose confirmation the browser blocked: `apply  not sent - browser blocked the confirmation. Allow dialogs for this page, then apply.`

A setting that acts only while a switch is on is hidden while that switch, in force or changed, is off, on the Configuration and Node tabs. A change waiting on a hidden setting turns no Apply on and is never written: once the confirmation of its card's Apply is passed it is dropped. A refused value in a hidden field does not keep Apply greyed. On both tabs a hidden setting set back to its default, as Reset all does, is applied.

A value the web UI refuses keeps the Apply of its card greyed until it is corrected; a value the bridge refuses shows its reason beside its field and under Refused values, and nothing is written. A setting changed elsewhere, on the camera view, over ROS or over MAVLink, shows its new value where no change of it waits; a change of it waiting takes the new value, and the action log names the change dropped. A change whose control locks is dropped. Leaving a tab with changes waiting requires a confirmation.

Apply writes each changed key to the camera file and keeps every other line and comment of the file. While a written change is pending until the next start of a camera, one `Restart <camera> to apply` button names each camera the bridge reports as pending, also after a page load. The button restarts each named camera alone, and the other cameras keep running.

### Profiles

A saved profile is one camera's settings, stored under a name in the folder `presets` of the settings folder; the Profiles part, the last of the Cameras area, lists them. Save as stores the shown camera's settings under the typed name, without the unit record the bridge keeps for the camera and without the identity keys unless Include address is ticked: the IP address, the ports, the MAVLink port and ids, the TF frame names, the ROS namespace and names, and the forwarding targets. Delete removes a saved profile after a confirmation.

Load writes a saved profile into the shown camera's file and leaves the camera its own identity keys; Load with address writes them too, refused when another camera file already uses that address. Load omits the keys the camera model does not support and names them in the action log.

Dropping files on the drop area of the Profiles part imports them: `.yaml` and `.json` files, a `.zip` of them, or a multi-document yaml. Each saved profile is stored under its own name, and a name already in use gets a suffix named in the action log. A camera file is refused (use Add camera), a file that fails validation is refused with the reason, and the one settings file of an older install is refused (run the installer to split it).

Download, Download all and Download selected fetch saved profiles as a `.yaml` or a `.zip`.

## Node tab

The Node tab contains the node keys that apply to the host and the web UI, under a line with the up time of the bridge and of the web UI. ROS, Media and MAVLink are open at first, the other sections closed. The sections sit in the Node settings card, whose head carries Discard changes, Reset all and Apply as a camera card does ([Apply](#apply)). An emptied field returns its key to the default, and Camera definition address shows the address the definition takes while its value is empty.

| Section | Keys | Changes apply |
|---|---|---|
| ROS | ROS service, ROS domain (0 to 101), Local only | with Apply, which restarts ROS |
| Media | Media folder, Folder size cap, Video file length (0 to 3600 s, 0 by default; 0 does not split a recording by length), Video file type, Minimum free space | with Apply, from the next capture |
| MAVLink | MAVLink service, Camera, Listening port, Camera component id, Gimbal component id, Camera definition port, Camera definition address | with Apply; the camera definition fields restart MAVLink |
| MAVLink | Manage router file, Router file, the Router file text fold with the file editor, Save router file and Restore router file | Manage router file and Router file with Apply, the file on Save or Restore |
| Web UI | Web UI port, Web UI address | with Apply, which moves the web UI |
| Web UI | Preview frame rate, Preview quality | with Apply, which restarts the web UI |

ROS service and MAVLink service are at the top of their sections and start or stop that branch for every camera with Apply. Switching ROS service off asks for one confirmation, which names the topics that stop; MAVLink service switches with no confirmation and leaves mavlink-router running. Switching ROS service on or off shows the note `A camera publishes on ROS only with ROS service and its ROS topics and services on.` Switched off, also before Apply, ROS service hides ROS domain and Local only, and MAVLink service hides the camera definition fields, each with its restart button and with the values kept, a field with a refused value included; the Camera list, the linked camera's Listening port and component ids and the router file controls stay shown. Switched on before Apply, ROS service shows ROS domain and Local only, and Apply writes them before ROS starts. ROS programs on another machine receive the bridge topics only on the same domain and with Local only off. On a host without mavlink-router, the Node tab has no MAVLink section and no tab shows a MAVLink control; `skydroidctl mavlink off` still switches off a MAVLink service already on.

A Media folder change is refused while a camera records to System storage; files saved before are not moved. The media keys apply to every camera; the capture boxes of each camera select its targets.

Apply of Web UI port or Web UI address moves the web UI and opens it at the new address; Apply of a preview key restarts the web UI and reloads the page. A port, address or preview key written elsewhere shows Apply web UI address, which moves the web UI after a confirmation that names the new address, or Restart web UI to apply.

With a camera picked in the Camera list, Listening port, Camera component id and Gimbal component id of the MAVLink section show that camera's port and ids and set them with Apply, and the camera keeps running. A change of these fields or of the Camera list applies whether the vehicle is armed or not; while the camera's autopilot link is active, with an autopilot heartbeat within the last 5 s, its Apply confirmation adds `<camera> autopilot link active.`, as does any Apply that restarts the linked camera. A port outside 1024 to 65535, among the video relay ports, or used by another endpoint of the router file, another camera or another program of the host is refused. A Listening port change rewrites the camera's block and restarts the router once; with Manage router file off, the bridge listens on the new port once applied. The three fields are greyed out like the Camera list.

Router file and the Router file text fold, closed at first, show only while Manage router file is on in force on a host with mavlink-router. Router file shows the router file path in force, else the file of the running router, and the fold shows the whole file in an editor. Router file takes a `.conf` file in a MAVLink router folder: `/etc/mavlink-router` and the folders below it, `~/.config/mavlink-router` or `~/.local/share/mavlink-router`, or the running router's own file; any other path is refused. The editor then reads and saves that file, and an emptied field returns to the file of the running router. With a camera linked, a new Router file receives the camera's block and the router restarts, with Apply. An Apply of Router file or Manage router file while the editor has unsaved edits ends its confirmation with `Unsaved editor changes are discarded.` The bridge writes one endpoint block for the linked camera into that file, marked as managed by the bridge, and changes no other line; linking or unlinking a camera, an address change, a model change and a camera removal rewrite the managed block and restart the router once, and the ground station link drops for about 2 s. While mavlink-router is installed and stopped, the MAVLink service switch and the Camera list are greyed out.

Manage router file follows the MAVLink keys and is on by default. Switched off, the bridge neither reads nor writes the router file and never restarts the router, the block it wrote stays in the file, Router file and the fold are absent, and a mavlink-router of any account counts as running. A router file managed by hand needs one `UdpEndpoint` block in `Normal` mode with `Address = 127.0.0.1` and the Listening port the MAVLink section shows for the linked camera as `Port`: the block the bridge wrote, or a block written by hand in its place, with the bridge's block deleted in the same edit. Delete a block written by hand before switching Manage router file back on, or the camera's block takes the next free port and the block written by hand sends to a port nothing listens on.

A mavlink-routerd run by an account other than the bridge user or root is not used; while Manage router file is on, the MAVLink section shows `mavlink-routerd  pid <pid> runs as <account>, not used. Run it as <user> or root, or switch Manage router file off.`

While Manage router file is on and the router runs, the MAVLink section shows `router  block missing` when a camera is linked and the router file lacks that camera's block.

Save router file checks that the file parses, keeps the previous file as a backup and writes it. Restore router file asks a confirmation, unlinks the camera, writes back the file as it was before the bridge first changed it, without the managed block, and restarts the camera. The router reads a saved or restored file at its next start, and the line under the two buttons states the result.

## API

The HTTP API gives scripts the same functions with JSON bodies. Every write returns `ok`, with a `message` on a refusal or a warning; a refusal states the condition and the way out. Every `GET` route also accepts `HEAD` with the same status and headers and no body.

| Route | Content |
|---|---|
| `GET /api/status` | every camera state and the node facts |
| `GET /api/events` | the status as server-sent events at 2 Hz, and a `cfg` event at each camera list change and each write |
| `GET /api/schema` | label, help, section, unit, range, example and model condition of every field |
| `GET /api/config` | every camera's settings, its file name, defaults state and model defaults, calibration image sizes |
| `PUT /api/config` | refused: the changes are written with `POST /api/apply` or `PUT /api/node` |
| `POST /api/apply` | `{node, services, link, cameras, base, confirm}`: the changes with the values in force they were made over; without `confirm` the plan and its confirmation, with it the changes written together |
| `GET /api/profiles` | the profile names and their settings tables |
| `GET /api/node` | node keys by section and the values the file sets |
| `PUT /api/node` | one node key `{path, value}` or camera key `{camera, path, value}`; `null` sets the default |
| `POST /api/config/reload` | the files read again; with `{config}` the key paths where they differ from the form |
| `POST /api/discover` | a camera search over the configured subnets |
| `POST /api/cameras` | create a camera file `{name, profile, ip, port, copy_from}` from the model defaults |
| `DELETE /api/cameras/<camera>` | delete the camera file; takes `{"confirm": true}` |
| `POST /api/cameras/<camera>/model` | Change model `{profile, confirm}`: the file rebuilt from that model's defaults |
| `POST /api/cameras/<camera>/reset` | Reset to defaults `{confirm}`: the file rebuilt from its model's defaults |
| `POST /api/cameras/<camera>/preset` | Load preset `{preset, include_address}` into the camera file |
| `GET /api/collisions` | each configured address another camera answers at, each camera found at a new address |
| `POST /api/cameras/<camera>/follow` | `{ip, confirm}`: the camera file is updated to the address the camera now answers at |
| `GET /api/onboard` | the open second-camera setup and its step |
| `POST /api/onboard/<step>` | second-camera setup: `start`, `probe`, `commit` with `{new_ip, name, move, confirm}`, `cancel` |
| `GET /api/router` | the running MAVLink router: file, its source, unit, writable, restartable, managed by hand, routers of other accounts, managed block names, warning; 409 without mavlink-router |
| `GET /api/router/file` | the router file text; 409 without mavlink-router |
| `PUT /api/router/file` | `{text, confirm}`: the whole file after a parse check, the previous file kept as `.bak` |
| `POST /api/router/restore` | `{confirm}`: the router file as before the bridge first changed it; unlinks the camera |
| `GET /api/mavlink` | the camera linked to MAVLink, the selectable cameras, the listening port and component ids of every camera and the values each takes; 409 without mavlink-router |
| `PUT /api/mavlink` | `{camera}` links that camera and unlinks every other; `null` links none |
| `GET /api/services` | state of the ROS and MAVLink adapters |
| `POST /api/services/<adapter>` | `{on}` or `{restart: true}` for `ros` or `mavlink` |
| `GET /api/network` | the camera network profiles and their state |
| `POST /api/network/<profile>` | `{action}`, `up` or `down`: brings a camera network profile up or down |
| `POST /api/web/apply` | moves the web UI to the address and port of the node file |
| `POST /api/web/restart` | restarts the web UI process, for the preview keys |
| `GET /api/presets` | saved profiles: name, camera model, date, source camera when saved with the address |
| `POST /api/presets` | save `{name, camera}`; identity keys only with `include_address`; a name already in use needs `overwrite` |
| `GET /api/presets/<preset>.yaml` | one saved profile as a file |
| `GET /api/presets.zip` | every saved profile as a zip; `?names=<preset>,<preset>` a chosen set |
| `POST /api/presets/import` | a `.yaml`, `.json` or `.zip` body; a camera file is refused |
| `DELETE /api/presets/<preset>` | delete; takes `{"confirm": true}` |
| `POST /api/cameras/<camera>/presets/<preset>/load` | editor block and dropped keys; the camera keeps its identity keys unless `include_address` |
| `GET /api/media` | the media folder, its use and one group per camera folder |
| `GET /api/media/<folder>` | files of one camera folder: `source` host or camera, `type`, `sort` |
| `GET /api/media/<folder>/access` | card access of the folder's camera: `ftp`, `unknown` or `none` with the reason |
| `GET /api/media/<folder>/thumbnail` | JPEG thumbnail of the file `?name=`, with `source` |
| `GET /api/media/<folder>/download` | the file `?name=`, with byte ranges; `inline=1` plays it in the browser |
| `GET /api/media/<folder>/zip` | a zip of every `?name=` file |
| `POST /api/media/<folder>/rescan` | reads the folder again, or the card with `{"source": "camera"}` |
| `POST /api/media/<folder>/fetch` | copy card files into the camera's pictures or videos folder |
| `POST /api/media/<folder>/delete` | `{names, source, confirm: true}` |
| `GET /api/firmware/<camera>` | installed versions, the stored server answer, the version list per card |
| `POST /api/firmware/<camera>/check` | the server read again; returns the status |
| `POST /api/firmware/<camera>/flash` | install a listed version: `{image, confirm}` |
| `POST /api/firmware/<camera>/upload` | store an image file; nothing is installed |
| `GET /api/firmware/<camera>/progress` | the running flash and its result |
| `GET /api/cameras/<camera>/settings` | the settings table with allowed and current values |
| `GET /api/cameras/<camera>/calibration/<stream>` | the stored calibration: file name, image size, distortion model |
| `POST /api/cameras/<camera>/calibration/<stream>` | a camera_info YAML body (`application/yaml`) or JSON `{name, text}`; refused with the reason |
| `DELETE /api/cameras/<camera>/calibration/<stream>` | remove the stored calibration; takes `{"confirm": true}` |
| `POST /api/cameras/<camera>/calibration/<stream>/mode` | `{on: true, pattern, cols, rows, count_unit, square_mm, marker_mm, dictionary, lens_model}` starts the camera calibration mode from no frame; `count_unit` is `corners` or `squares`, ignored on a circle grid, and `lens_model` is `pinhole` or `fisheye`: the zoom goes to step 0 and stays locked; `{on: false}` stops it and drops its frames; with `preview: true`, on starts the board detection alone or gives a running one the board sent, with the zoom free and no frame kept, and off ends it without a solve |
| `GET /api/cameras/<camera>/calibration/<stream>/corners` | the last board detection of the running mode or preview: `found`, `points` as fractions of `frame_size`, `seq`, and `image`, the frame searched as a JPEG data URL, absent with `?after=<seq>` of that detection; a read with `?after=` naming the last detection answers at the next detection, 1 s at most; the mode or preview ends 30 s after the last read |
| `POST /api/cameras/<camera>/calibration/<stream>/capture` | `{seq}` keeps that detection of the running mode, `{}` the last one; `{cols, rows, count_unit, square_mm, pattern, lens_model}` one board frame from the stream; refused at a zoom step other than 0; the reply carries `frames` and `coverage`, `{x, y, size, skew}` each from 0 to 1; `DELETE` clears the frames |
| `POST /api/cameras/<camera>/calibration/<stream>/solve` | the lens solved from the captured frames |
| `POST /api/cameras/<camera>/calibration/<stream>/calibrate` | solves the frames of the running mode and stores the solved lens as the active file in place of the one before; the reply carries `result` with `rms_px` and `path`, the mode ends and its frames go; a failed solve is refused with its reason and the mode stays on |
| `POST /api/cameras/<camera>/calibration/<stream>/commit` | stores the solved file with the image orientation |
| `GET /api/cameras/<camera>/calibration/<stream>/file` | the active calibration as a file |
| `GET /api/cameras/<camera>/calibration/<stream>/library` | the stored calibrations of the stream: name, image size, date, the active one marked |
| `POST /api/cameras/<camera>/calibration/<stream>/library` | store a camera_info YAML body or JSON `{name, text}` under its name; refused at another image size; nothing becomes active |
| `GET /api/cameras/<camera>/calibration/<stream>/library/<entry>.yaml` | one stored calibration as a file |
| `POST /api/cameras/<camera>/calibration/<stream>/library/<entry>/rename` | `{to}`: the new name; a name in use is refused |
| `POST /api/cameras/<camera>/calibration/<stream>/library/<entry>/activate` | copies the entry to the active file and names it in the camera file |
| `DELETE /api/cameras/<camera>/calibration/<stream>/library/<entry>` | delete the entry; takes `{"confirm": true}`; the active file stays |
| `POST /api/cameras/<camera>/<action>` | one camera action from the table below |
| `GET /stream/<camera>/<stream>.mjpg` | MJPEG preview |
| `GET /definition/<profile>.xml` | the camera definition |
| `GET /static/<path>` | the web UI's HTML, CSS and JavaScript |

The camera actions take these bodies; `mount` and `network` also take `{"confirm": true}`.

| Action | Body | Effect |
|---|---|---|
| `rate` | `{yaw_dps, pitch_dps, seq, client, lease_s}` | gimbal rates, kept for `lease_s` after the post: 0.3 to 1.0 s, 0.5 s without it |
| `angle` | `{yaw_deg, pitch_deg, speed_dps}` | gimbal angles; an absent axis is left |
| `ptz` | `{name}` | one PTZ name; `follow` or `lock` sets the gimbal mode |
| `center`, `stop` | `{}`; `stop` also `{seq, client}` | centre the gimbal, stop its motion |
| `point_down` | `{}` | the camera's down command, else its lowest pitch; refused on the inverted mount |
| `capture` | `{targets, streams, count, interval_s}` | one photo, or `count` photos every `interval_s` |
| `record` | `{on, targets, streams}` | `targets` `["card"]`, `["host"]` or both |
| `targets` | `{card, host, streams}` | writes the capture boxes and the stream choice |
| `zoom` | `{preset}`, `{direction}`, `{step, seq}` or `{continuous}` | `direction` one step, `in` or 1, `out` or -1; `continuous` 1, -1 or 0 to stop |
| `lens` | `{lens}` | `tele` or `wide` |
| `palette`, `setting`, `settings` | `{name}`, `{key, value}`, `{values}` | camera settings |
| `ai_enable` | `{on}` | on-camera AI |
| `range`, `ranging` | `{}`, `{on}` | one range in metres; a read every 500 ms while on |
| `refresh` | `{}` | every camera setting read again |
| `mount`, `calibrate` | `{mode, install_angle_deg}`, `{kind}` | mount change, gimbal calibration |
| `install_angle` | `{install_angle_deg}` | install angle of a model without a Nose mount, 20 to 60 deg, read back |
| `vignetting` | `{}` | one thermal vignetting correction |
| `network` | `{ip, gateway}` | the camera address, answered at the new address within 30 s |
| `restart` | `{}` | starts the camera from its camera file; refused while the camera records |

Absent `targets` and `streams` default to the ticked boxes and the camera's stored stream choice, and an absent `gateway` keeps the camera's own where it is in the new subnet. A `step` zoom returns at once and the camera steps toward the newest step; a post whose `seq` is not above the last one returns `superseded` and is not sent, and a continuous zoom runs until 0 or until the zoom command silence passes without a post. A `rate` post whose `seq` is not above the last `rate` or `stop` `seq` from the same `client` returns `superseded` and is not sent. While a camera calibration mode runs, every zoom post, ROS zoom command and MAVLink zoom command is refused with `zoom refused - calibration running. Stop calibration to zoom.`, and the camera state carries the reason as `zoom_locked`. The replies of `GET /api/config`, of a camera key write and of `restart` list in `restart_pending` each camera whose running settings differ from its camera file in a key read at its start, or whose file the bridge does not run.

```bash
curl http://<host-address>:8781/api/status
curl -X POST -H 'Content-Type: application/json' -d '{"yaw_deg": 30, "pitch_deg": -45}' http://<host-address>:8781/api/cameras/<camera>/angle
```
