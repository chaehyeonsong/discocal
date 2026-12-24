---
sort: 3
---

# How To Run

## 0. Preprocess
Before start, take images for calbibration using a planar target with the circular pattern. See the [Guidance](./Guidance.md) section.

## 1. Prepare runfiles
### Option 1) Download runfile (Easy but only works on Ubuntu PC)
* Ubuntu + x86_64 (amd64): 
	[[Download_link]](https://www.dropbox.com/scl/fo/m7ugu49aboonfk1o55spk/ADgaLJ8n3V_oks52XEz2Sts?rlkey=noidt7em84dtzfbbxl0j28wxk&st=nzrwslgt&dl=0)

<!-- * Ubuntu + Arm64: 
	[[Download_link]](https://www.dropbox.com/scl/fo/j0s4rr1bkzul7r8bptks6/ADmWkbheq0jjjIbGLno8gw4?rlkey=xaflec5h9591i0dct8akb3p9z&st=qnqwcoul&dl=0) -->

The runfiles need no additional installation. They were tested on Ubuntu 20.04, 22.04, 24.04, and 26.04.

### Option 2) Build with docker (Supports all architectures)
```bash
$ git clone https://github.com/chaehyeonsong/discocal.git
$ cd discocal
$ docker compose up --build
```
After build, the runfiles `run_mono` and `run_stereo` will be created in discocal folder. You don't have to run the docker container additionally.

```note
Keep the `--build` option when you update DiscoCal with `git pull`. Without it, docker reuses the previous image and creates the old runfiles again.
```

```tip
If docker compose command is not installed or doesn't work, try this

`$ docker build -t chaehyeonsong/discocal . -f dockerfile`  
`$ docker run --rm --entrypoint sh chaehyeonsong/discocal -c "tar -C /app/dist -cf - ." | tar -xf -`
```



## 2. Modify the config file
- [`intrinsic.yaml`](../codes/intrinsic.yaml): This is a config template of **instrinsic calibration**


- [`extrinsic.yaml`](../codes/extrinsic.yaml): This is a config template of **extrinsic calibration**.  
With DiscoCal, extrinsic calibration for **n** cameras can be performed simultaneously.  
The relative poses of all cameras are estimated with respect to the first camera.

```note
Extrinsic calibration needs the intrinsic parameters of each camera. If you don't have them, run the intrinsic calibration (`run_mono`) for each camera first, and copy `fx`, `fy`, `cx`, `cy`, `skew`, and `d1` - `d4` from `intrinsic_parameters.yaml` to `extrinsic.yaml`. If `full_optimize` is `true`, they are used as initial values and optimized together with the relative poses.
```

## 3. Run 
* Intrinsic calibration
```bash
$ sudo chmod +x run_mono && ./run_mono [config_path]
```
* Extrinsic calibration
```bash
$ sudo chmod +x run_stereo && ./run_stereo [config_path]
```

You can download sample images in [here](https://www.dropbox.com/scl/fo/mdy8xivja5wfwrjpculb3/ALXiShefmtTgfacgkOm7Zcw?rlkey=0ndgwesufd22f7i0mcfrtl8uo&st=s99ke8pt&dl=0)

## 4. Check the results in the web viewer
If `visualize` is `true` in the config file, DiscoCal shows the results in your **web browser** after the detection. The page opens automatically. If it does not, open the address printed in the terminal (`http://localhost:8765` by default).

<img src="../figs/webviewer_sample.png" width="800">

1. **Check the detections.** Click an image to enlarge it, and uncheck the images whose circles are detected wrongly. Images without a detection are marked as *Not detected* and are not used.
2. **Press `Calibrate`.** The page shows the parameters with their uncertainty (± 2σ), the reprojection error, and the uncertainty map (if `evaluation` is `true`).
3. **Repeat if necessary.** You can change the selection and press `Calibrate` again. The saved files are overwritten by the last result.
4. **Press `Finish`** to quit the program.

For extrinsic calibration, the images of all cameras are grouped by scene, and the page shows the relative poses. Images are paired by their order in the folders, so every camera needs the same number of images.

If `visualize` is `false`, the calibration runs without the viewer and uses all detected images.

### Remote PC or docker container
The viewer does not need a display, so it also works on a remote PC. Forward the port when you connect, and open `http://localhost:8765` on your own PC:
```bash
$ ssh -L 8765:localhost:8765 [user]@[host]
```

| Option | Description |
|---|---|
| `--port [number]` | Port of the viewer. The default is 8765, or a free port if it is in use. |
| `--host 0.0.0.0` | Accept connections from outside. This is necessary inside a docker container (with `docker run -p 8765:8765`). |

```warning
With `--host 0.0.0.0`, anyone who can reach the port can open the viewer. Use it only in a trusted network.
```

### Saved files
* Intrinsic calibration: `calibration_results` folder in `img_dir`

| File | Description |
|---|---|
| `intrinsic_parameters.yaml` | Intrinsic parameters, their standard deviations (`sfx`, `sfy`, ...), and the reprojection error |
| `0.png`, `1.png`, ... | Images with the detected points |
| `calibration_uncertainty.png` | Uncertainty map (if `evaluation` is `true`) |
| `est_pose.txt` | Estimated target poses (if `save_pose` is `true`) |

* Extrinsic calibration: `results_path` folder in the config file

| File | Description |
|---|---|
| `relative_camera_poses.txt` | Pose of each camera with respect to the first camera |
| `camera0_intrinsic.yaml`, ... | Intrinsic parameters of each camera (optimized if `full_optimize` is `true`) |

## Demo video

[![Video Label](http://img.youtube.com/vi/75tsl_WARz4/0.jpg)](https://youtu.be/75tsl_WARz4)