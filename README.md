<a id="readme-top"></a>

<!-- PROJECT SHIELDS -->
[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![MIT License][license-shield]][license-url]



<!-- PROJECT LOGO -->
<br />
<div align="center">
  <a href="https://github.com/AbdillahHamzahAli/autonomus-drone">
    <img src="images/logo.png" alt="Logo: a quadcopter flying through an orange gate" width="80" height="80">
  </a>

<h3 align="center">Autonomus Drone</h3>

  <p align="center">
    A simulated racing drone that finds and flies through gates on its own, using one front camera.
    <br />
    <a href="#usage"><strong>Explore the docs »</strong></a>
    <br />
    <br />
    <a href="#about-the-project">View Demo</a>
    &middot;
    <a href="https://github.com/AbdillahHamzahAli/autonomus-drone/issues/new?labels=bug&template=bug-report---.md">Report Bug</a>
    &middot;
    <a href="https://github.com/AbdillahHamzahAli/autonomus-drone/issues/new?labels=enhancement&template=feature-request---.md">Request Feature</a>
  </p>
</div>



<!-- TABLE OF CONTENTS -->
<details>
  <summary>Table of Contents</summary>
  <ol>
    <li>
      <a href="#about-the-project">About The Project</a>
      <ul>
        <li><a href="#how-it-works">How It Works</a></li>
        <li><a href="#results">Results</a></li>
        <li><a href="#built-with">Built With</a></li>
      </ul>
    </li>
    <li>
      <a href="#getting-started">Getting Started</a>
      <ul>
        <li><a href="#prerequisites">Prerequisites</a></li>
        <li><a href="#installation">Installation</a></li>
      </ul>
    </li>
    <li>
      <a href="#usage">Usage</a>
      <ul>
        <li><a href="#flying-without-gps">Flying Without GPS</a></li>
        <li><a href="#automated-trials">Automated Trials</a></li>
        <li><a href="#custom-tracks">Custom Tracks</a></li>
        <li><a href="#retraining-the-detector">Retraining the Detector</a></li>
        <li><a href="#project-structure">Project Structure</a></li>
        <li><a href="#technical-notes">Technical Notes</a></li>
      </ul>
    </li>
    <li><a href="#roadmap">Roadmap</a></li>
    <li><a href="#contributing">Contributing</a></li>
    <li><a href="#license">License</a></li>
    <li><a href="#contact">Contact</a></li>
    <li><a href="#acknowledgments">Acknowledgments</a></li>
  </ol>
</details>



<!-- ABOUT THE PROJECT -->
## About The Project

![Left: the drone flying the oval track, seen from behind. Right: its camera with the detected gate corners][demo]

_A race at `speed:=8.0 max_accel:=8.0` without GPS (`nav:=vio`). Left: the recorded flight replayed with a camera behind the
drone, and a map of the flown path. Right: the drone's camera with the gate corners found by YOLO._

The drone is **not told where the gates are**. It only knows how many gates a lap has and how large the
opening is (1.5 m). It takes off, finds the gates with its camera, builds a map of them while flying, and plans a
smooth path through each one.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



### How It Works

![Data flow: Gazebo sends camera images to gate_detector, gate_mapper builds the gate map, racer sends setpoints to PX4, and PX4 drives the motors in Gazebo. With nav:=vio, OpenVINS estimates the drone pose from images and IMU and sends it to PX4. The referee scores the race from the true pose.][how-it-works]

_Editable source: [`images/how-it-works.excalidraw`](images/how-it-works.excalidraw), open it at [excalidraw.com](https://excalidraw.com)._

- **First lap:** the drone flies to the nearest gate ahead. **Later laps** repeat the order of the first.
- **Own position** comes from the PX4 estimator. By default it uses simulated GPS, IMU, magnetometer, and barometer.
  With `nav:=vio` it uses only the camera and the IMU, see [Flying Without GPS](#flying-without-gps).
- **The referee** uses the true position from Gazebo, which the flight system never sees.

### The Drone

![The racing drone from four angles][drone]

A 5-inch racing quadcopter built for this project. Its looks come from `sim/meshes/racing-fpv-drone.glb`. Its mass, motors,
PX4 settings, and the body size used by the referee come from the parts table in
`ws/src/drone_racing/drone_racing/drone.py`.

| | |
|---|---|
| Mass | 0.64 kg, including a 6S battery and a computer for the detector |
| Motor to motor | 220 mm diagonal, 5-inch propellers |
| Thrust-to-weight ratio | 8.5, from a bench test of a 2207 1950KV motor on 6S |
| Camera | 640 × 480 at 30 Hz, 100° wide, tilted up 10° |

The part masses and the propeller torque are estimates, not measurements of a real drone. The simulated camera sits 4 cm in
front of the lens of the 3D model, so that the propellers stay out of the image.

### Results

Races flown with camera-based gate detection and scored by the referee (24 December 2026), at the default `speed` 5 and
`max_accel` 6:

| Track | Position source | Runs | Gates passed | Median time (s) | Smallest clearance |
|---|---|---|---|---|---|
| oval | GPS | 3 | 18/18 | 9.3 | 0.38 m |
| oval, 3 laps | GPS | 1 | 18/18 | 33.8 | 0.37 m |
| slalom | GPS | 3 | 21/21 | 12.7 | 0.40 m |
| stacked | GPS | 3 | 24/24 | 19.8 | 0.27 m |
| oval | camera + IMU | 4 | 24/24 | 9.5 | 0.29 m |
| oval, 3 laps | camera + IMU | 1 | 18/18 | 33.5 | 0.33 m |
| oval, 8 laps | camera + IMU | 1 | 48/48 | 96.8 | 0.27 m |
| slalom | camera + IMU | 3 | 21/21 | 12.7 | 0.43 m |
| stacked | camera + IMU | 3 | 24/24 | 19.5 | 0.32 m |

The time runs from the first gate to the last. Clearance is the estimated gap between the propeller tips and the gate
frame.

These runs were flown before the 3D model and the faster tilt response were added. With both, one run per track and
position source passed all 42 gates, with a smallest clearance of 0.35 m.

The highest speed at which the drone passed five races in a row without touching a gate, with `max_accel` set to the same
number as `speed`:

| Track | Position source | `speed` (m/s) | Real top speed (m/s) | Median time (s) | Smallest clearance |
|---|---|---|---|---|---|
| oval | GPS | 10 | 7.7 | 7.3 | 0.24 m |
| oval | camera + IMU | 10 | 9.0 | 7.3 | 0.04 m |
| slalom | GPS | 11 | 9.9 | 9.0 | 0.25 m |
| slalom | camera + IMU | 11 | 10.8 | 9.1 | 0.18 m |
| stacked | GPS | 11 | 8.7 | 14.9 | 0.12 m |
| stacked | camera + IMU | 11 | 9.0 | 14.3 | 0.11 m |

One step (1 m/s) faster, at least one of up to five races failed on every track, with GPS as well as with camera and IMU.
The accelerometer logs of the 30 races in this table show no collisions. The motors never used more than 20% of their
thrust. The limit is how closely the drone follows its path: it reaches the requested acceleration about 0.2 s late.

On images from worlds it was not trained on, the detector reaches a corner mAP50 of 0.973 on 240 images of separate
gates and 0.984 on 120 images that include stacked gates. It takes 11-13 ms per
image on an RTX 3050 Laptop GPU.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



### Built With

* [![ROS 2][ROS2-shield]][ROS2-url]
* [![Gazebo][Gazebo-shield]][Gazebo-url]
* [![PX4][PX4-shield]][PX4-url]
* [![Ultralytics YOLO][YOLO-shield]][YOLO-url]
* [![PyTorch][PyTorch-shield]][PyTorch-url]
* [![OpenCV][OpenCV-shield]][OpenCV-url]
* [![Python][Python-shield]][Python-url]
* [![Docker][Docker-shield]][Docker-url]

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- GETTING STARTED -->
## Getting Started

Everything runs inside one Docker container, so ROS 2, Gazebo, and PX4 do not need to be installed on your machine.

### Prerequisites

* Linux with an X11 or XWayland desktop
* An NVIDIA GPU with its driver (tested on an RTX 3050 Laptop, 4 GB)
* About 20 GB of free disk space for the image
* Docker with Compose, the NVIDIA Container Toolkit, and `xhost`. On Arch Linux:
  ```sh
  sudo pacman -S docker docker-compose nvidia-container-toolkit xorg-xhost
  sudo nvidia-ctk runtime configure --runtime=docker
  sudo systemctl enable --now docker
  sudo systemctl restart docker
  ```

### Installation

1. Clone the repo
   ```sh
   git clone https://github.com/AbdillahHamzahAli/autonomus-drone.git
   cd autonomus-drone
   ```
2. Build the image. This compiles PX4 and only needs to be done once.
   ```sh
   ./dronectl rebuild
   ```
3. Build the ROS 2 workspace
   ```sh
   ./dronectl build
   ```
4. Check the installation
   ```sh
   ./dronectl test
   ```

The trained detector is included in `models/gate_pose.pt`, so no training is needed.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- USAGE EXAMPLES -->
## Usage

```sh
./dronectl sim      # terminal 1: Gazebo + PX4, wait for "Ready for takeoff"
./dronectl race     # terminal 2: start the race
./dronectl view     # optional: camera image with detections
```

The track is chosen in both terminals, the position source only in `sim`. For example, the stacked gates without GPS:

```sh
./dronectl sim track:=stacked nav:=vio    # terminal 1
./dronectl race track:=stacked            # terminal 2
```

To race again, stop `sim` with Ctrl+C and start it again, so the drone returns to the start.

| `race` argument | Default | Meaning |
|---|---|---|
| `speed:=3.0` | `5.0` | cruise speed, m/s |
| `max_accel:=5.0` | `6.0` | acceleration limit of the path, m/s² |
| `laps:=2` | `1` | number of laps |
| `track:=slalom` | `oval` | `oval`, `slalom`, or `stacked`; pass the same value to `sim` |
| `vision:=false` | `true` | read gate positions from the track file, for debugging |

Run `./dronectl help` for all commands. The command-line output is in Indonesian.

### Flying Without GPS

```sh
./dronectl sim nav:=vio     # terminal 1
./dronectl race             # terminal 2
```

| `nav` | PX4 position source |
|---|---|
| `gps` (default) | GPS, IMU, magnetometer, barometer |
| `vio` | camera and IMU, combined by [OpenVINS](https://github.com/rpng/open_vins) |
| `shadow` | same as `gps`, with OpenVINS running alongside so its drift can be measured |

The VIO position slowly drifts: up to 0.3 m in one to three laps and 0.9 m over 8 laps (448 m). The drone still
passes the gates because it keeps measuring them, so the gate map drifts along with its own position.

If VIO stops during a race, the drone brakes and lands. Without any position source it still slides sideways, and in a
test it touched the ground at about 4.5 m/s.

### Automated Trials

Fly one full race without a window and print the referee's result:

```sh
./dronectl trial track:=slalom speed:=4.0
./dronectl trial track:=stacked nav:=vio
TRIAL_TIMEOUT=150 ./dronectl trial laps:=3
scripts/batch.sh 5 nav:=vio track:=slalom    # 5 races, one line each in runs/batch.tsv
```

To measure the position error, record a trial and compare it with the true position:

```sh
TRIAL_BAG=full ./dronectl trial nav:=shadow
./dronectl python3 /project/scripts/nav_error.py /project/runs/trial/bag    # drift of PX4 and VIO
./dronectl bash /project/scripts/replay_vio.sh /project/runs/trial/bag num_pts=350    # try VIO settings without flying
./dronectl python3 /project/scripts/ekf_sources.py    # sensors PX4 used in the last flight
```

### Custom Tracks

Add `ws/src/drone_racing/config/track_<name>.yaml`, run `./dronectl build`, then pass `track:=<name>` to both `sim`
and `race`. The Gazebo world is generated from that file. Keep gates at least 3 m apart, and make sure the next gate is
visible after passing the previous one.

Two gates may also be stacked, as in `track_stacked.yaml`: same x and y, with the upper gate 2 m above the lower one so
that their frames touch. Place the other gates so that the drone turns around before it flies through the second
opening. It cannot fly through both openings in a row.

### Retraining the Detector

Retrain when the shape, color, or size of the gates changes. Labels are computed from the known gate positions, so
nothing is labeled by hand. The random worlds include stacked gates.

```sh
./dronectl dataset  # random worlds → data/gates
./dronectl train    # → models/gate_pose.pt
```

### Project Structure

| Path | Contents |
|---|---|
| `dronectl` | launcher for every command |
| `docker/` | image and container environment |
| `ws/src/drone_racing/drone_racing/drone.py` | the drone's parts, motors, and PX4 tuning |
| `sim/meshes/` | 3D model of the drone |
| `ws/src/drone_racing` | ROS 2 nodes, configuration, launch files, tests |
| `scripts/` | automated trials, position error, and VIO replay |
| `training/train.py` | YOLO training |
| `models/gate_pose.pt` | trained detector |

### Technical Notes

- All code uses ENU coordinates. PX4's NED frame only appears when messages are exchanged with PX4.
- `sim` writes the Gazebo model to `sim/models/racer5` from `drone.py` and `config/camera.yaml`. Edit those two files, not
  the model.
- The 3D model is a single mesh. `drone_mesh.py` cuts it into the body and four propellers so that the propellers can spin.
  The cut positions are measured for this file, so another 3D model needs its own values.
- OpenVINS officially supports ROS 2 only up to Humble. `docker/Dockerfile` patches it for Jazzy, and also makes it
  publish its position before the drone first moves, because PX4 needs a position to take off.
- PX4 reads `/model/<name>/odometry_with_covariance` from Gazebo as external vision. The referee's odometry plugin
  must not use that topic, or `nav:=vio` would fly on the true position. A test checks this.
- PX4 saves its parameters between sessions, so each `nav` mode in `sim.launch.py` sets every parameter it relies on.
- The PX4 version and the `px4_msgs` branch in `docker/Dockerfile` must match.
- The world is placed in Jakarta because magnetic declination there is close to zero. At PX4's default location
  (Zurich), the PX4 heading was 6° off from Gazebo.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- ROADMAP -->
## Roadmap

- [x] Offboard flight through known gates
- [x] Gate detection with YOLO-pose and an automatically labeled dataset
- [x] Camera-only racing over several laps
- [ ] Obstacles between gates, avoided with a depth camera (the path between gates is currently assumed to be clear)
- [ ] Comparison with GateNet
- [x] Flight without GPS

See the [open issues](https://github.com/AbdillahHamzahAli/autonomus-drone/issues) for proposed features and known issues.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- CONTRIBUTING -->
## Contributing

Contributions are **greatly appreciated**. If you have a suggestion, fork the repo and create a pull request, or open an
issue with the tag "enhancement".

1. Fork the Project
2. Create your Feature Branch (`git checkout -b feature/AmazingFeature`)
3. Run the tests (`./dronectl test`) and at least one race (`./dronectl trial`)
4. Commit your Changes (`git commit -m 'Add some AmazingFeature'`)
5. Push to the Branch (`git push origin feature/AmazingFeature`)
6. Open a Pull Request

<p align="right">(<a href="#readme-top">back to top</a>)</p>

### Top contributors:

<a href="https://github.com/AbdillahHamzahAli/autonomus-drone/graphs/contributors">
  <img src="https://contrib.rocks/image?repo=AbdillahHamzahAli/autonomus-drone" alt="contrib.rocks image" />
</a>



<!-- LICENSE -->
## License

The code in this repository is distributed under the MIT License. See [`LICENSE`](LICENSE) for more information.

Gate detection depends on [Ultralytics YOLO](https://github.com/ultralytics/ultralytics), which is licensed under
AGPL-3.0. Ultralytics applies the same license to models trained with it, which includes `models/gate_pose.pt`. Check
their terms before using this project in closed-source or commercial work.

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- CONTACT -->
## Contact

Hamzah Ali Abdillah - [@AbdillahHamzahAli](https://github.com/AbdillahHamzahAli)

Project Link: [https://github.com/AbdillahHamzahAli/autonomus-drone](https://github.com/AbdillahHamzahAli/autonomus-drone)

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- ACKNOWLEDGMENTS -->
## Acknowledgments

* [PX4-gazebo-models](https://github.com/PX4/PX4-gazebo-models), the source of the simulated sensor noise
* [Racing FPV Drone](https://mint.gg/free-3d-models/racing-fpv-drone) by Mint, the 3D model of the drone (CC0 1.0)
* [Skystars Koko 2207 test](https://www.firstquadcopter.com/reviews/skystars-koko-2207-1950kv-review/), the source of the
  motor thrust and speed
* [Micro XRCE-DDS Agent](https://github.com/eProsima/Micro-XRCE-DDS-Agent), the bridge between PX4 and ROS 2
* [Autonomous Drone Racing: A Survey](https://arxiv.org/abs/2301.01755)
* [Best-README-Template](https://github.com/othneildrew/Best-README-Template)

<p align="right">(<a href="#readme-top">back to top</a>)</p>



<!-- MARKDOWN LINKS & IMAGES -->
[contributors-shield]: https://img.shields.io/github/contributors/AbdillahHamzahAli/autonomus-drone.svg?style=for-the-badge
[contributors-url]: https://github.com/AbdillahHamzahAli/autonomus-drone/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/AbdillahHamzahAli/autonomus-drone.svg?style=for-the-badge
[forks-url]: https://github.com/AbdillahHamzahAli/autonomus-drone/network/members
[stars-shield]: https://img.shields.io/github/stars/AbdillahHamzahAli/autonomus-drone.svg?style=for-the-badge
[stars-url]: https://github.com/AbdillahHamzahAli/autonomus-drone/stargazers
[issues-shield]: https://img.shields.io/github/issues/AbdillahHamzahAli/autonomus-drone.svg?style=for-the-badge
[issues-url]: https://github.com/AbdillahHamzahAli/autonomus-drone/issues
[license-shield]: https://img.shields.io/github/license/AbdillahHamzahAli/autonomus-drone.svg?style=for-the-badge
[license-url]: https://github.com/AbdillahHamzahAli/autonomus-drone/blob/main/LICENSE
[demo]: images/demo.webp
[how-it-works]: images/how-it-works.png
[drone]: images/drone.png
[ROS2-shield]: https://img.shields.io/badge/ROS_2_Jazzy-22314E?style=for-the-badge&logo=ros&logoColor=white
[ROS2-url]: https://docs.ros.org/en/jazzy/
[Gazebo-shield]: https://img.shields.io/badge/Gazebo_Harmonic-F58113?style=for-the-badge&logo=gazebo&logoColor=white
[Gazebo-url]: https://gazebosim.org/
[PX4-shield]: https://img.shields.io/badge/PX4_v1.18-0A1E3C?style=for-the-badge
[PX4-url]: https://px4.io/
[YOLO-shield]: https://img.shields.io/badge/YOLO26--pose-111F68?style=for-the-badge&logo=ultralytics&logoColor=white
[YOLO-url]: https://docs.ultralytics.com/
[PyTorch-shield]: https://img.shields.io/badge/PyTorch-EE4C2C?style=for-the-badge&logo=pytorch&logoColor=white
[PyTorch-url]: https://pytorch.org/
[OpenCV-shield]: https://img.shields.io/badge/OpenCV-5C3EE8?style=for-the-badge&logo=opencv&logoColor=white
[OpenCV-url]: https://opencv.org/
[Python-shield]: https://img.shields.io/badge/Python_3.12-3776AB?style=for-the-badge&logo=python&logoColor=white
[Python-url]: https://www.python.org/
[Docker-shield]: https://img.shields.io/badge/Docker-2496ED?style=for-the-badge&logo=docker&logoColor=white
[Docker-url]: https://www.docker.com/
