# Legacypilot

This software includes contributions from [dragonpilot](https://github.com/dragonpilot-community/dragonpilot/tree/beta2) and [openpilot](https://github.com/commaai/openpilot).

NOTICE: legacypilot is not affiliated with comma.ai and is not an official comma.ai product. legacypilot is released under the terms of the MIT License. See the LICENSE file for more details.

## Status — Native Android (NDK C++23) Port (`native-android`)

[![services](android_native/docs/badge-services.svg)](android_native/BIT_PERFECT_SPEC.md#summary-by-service) [![macros & consts](android_native/docs/badge-constants.svg)](android_native/BIT_PERFECT_SPEC.md) [![state vars](android_native/docs/badge-state.svg)](android_native/BIT_PERFECT_SPEC.md) [![functions](android_native/docs/badge-functions.svg)](android_native/BIT_PERFECT_SPEC.md) [![parity tests](android_native/docs/badge-parity.svg)](android_native/PORT_PROGRESS.md#verified-benchmarks--parity-tests) [![POCO X6 5G](android_native/docs/badge-perf.svg)](android_native/PORT_PROGRESS.md#verified-benchmarks--parity-tests)

[![LegacyPilot Bit-Perfect Port Map](android_native/docs/progress.svg)](android_native/BIT_PERFECT_SPEC.md)

<sub>* Tracks **152** exact stock Ubuntu openpilot items (**85/152 · 55.9%** bit-exact: **36/55** macros & constants, **16/35** state variables, **33/62** functions & solvers) across **16** crucial driving services (**13/16** active on device, **4** at 100%). Vehicle-specific CAN hooks (`selfdrive/car/*`, `pandad`, `boardd`) are intentionally left blank (`SafetyMode::NoOutput`). Full symbol-by-symbol MACRO / STATE / FUNCTION table: [`android_native/BIT_PERFECT_SPEC.md`](android_native/BIT_PERFECT_SPEC.md).</sub>

### Exact Audit vs. Stock Ubuntu OpenPilot

| Service | Macros/Consts | State Vars | Functions | Total | Status | Spec & Remaining Items |
|---|---:|---:|---:|---:|---|---|
| [**`common`**](android_native/BIT_PERFECT_SPEC.md#common) | `6/6` | `1/2` | `3/4` | `10/12` | 🟡 **83%** | `Ratekeeper` (`keep_time`, `monitor_time`) |
| [**`camerad`**](android_native/BIT_PERFECT_SPEC.md#camerad) | `2/2` | `2/2` | `3/3` | `7/7` | 🟢 **100%** | None (100% bit-exact · `drop=0`) |
| [**`calibrationd`**](android_native/BIT_PERFECT_SPEC.md#calibrationd) | `5/5` | `1/1` | `4/4` | `10/10` | 🟢 **100%** | None (100% bit-exact · `4.2e-17 rad`) |
| [**`radard`**](android_native/BIT_PERFECT_SPEC.md#radard) | `3/3` | `2/2` | `4/4` | `9/9` | 🟢 **100%** | None (100% bit-exact · `1.4e-13`) |
| [**`desire_helper`**](android_native/BIT_PERFECT_SPEC.md#desire_helper) | `2/2` | `1/1` | `1/1` | `4/4` | 🟢 **100%** | None (100% bit-exact · `3.3e-16`) |
| [**`ui`**](android_native/BIT_PERFECT_SPEC.md#ui) | `1/1` | `1/1` | `3/4` | `5/6` | 🟡 **83%** | `uiPlan` MPC trajectory rendering |
| [**`managerd`**](android_native/BIT_PERFECT_SPEC.md#managerd) | `2/2` | `1/1` | `2/3` | `5/6` | 🟡 **83%** | Persistent thread-safe `Params` store |
| [**`modeld`**](android_native/BIT_PERFECT_SPEC.md#modeld) | `5/5` | `2/4` | `3/4` | `10/13` | 🟡 **77%** | Unpack `velocity`, `accel`, `orientation`, `orientationRate`, `meta.desireState`, `leadsV3` stds & `lead1` |
| [**`safety_model`**](android_native/BIT_PERFECT_SPEC.md#safety_model) | `2/3` | `2/3` | `5/6` | `9/12` | 🟡 **75%** | `MAX_WRONG_COUNTERS`, `steer_angle_cmd_checks`, `update_sample`, `safety_tick` |
| [**`sensord`**](android_native/BIT_PERFECT_SPEC.md#sensord) | `1/1` | `1/2` | `1/3` | `3/6` | 🟡 **50%** | Uncalibrated gyro bias, magnetometer, timestamp alignment |
| [**`thermald`**](android_native/BIT_PERFECT_SPEC.md#thermald) | `2/4` | `1/2` | `2/4` | `5/10` | 🟡 **50%** | `PowerMonitoring` (`power_monitoring.py`), `set_offroad_alert_if_changed` |
| [**`controlsd`**](android_native/BIT_PERFECT_SPEC.md#controlsd) | `3/6` | `1/7` | `1/7` | `5/20` | 🟡 **25%** | `AlertManager`, `VehicleModel`, `PIDController`, `LongControl`, `LatControl{PID,Torque,INDI,LQR,Angle}`, `VCruiseHelper`, `drive_helpers` |
| [**`plannerd (MPC)`**](android_native/BIT_PERFECT_SPEC.md#plannerd-mpc) | `2/6` | `0/2` | `1/7` | `3/15` | 🟡 **20%** | Real ACADOS SQP_RTI + HPIPM + BLASFEO C solvers (`LateralMpc` N=32, `LongitudinalMpc` N=12), `publish_ui_plan` |
| [**`locationd`**](android_native/BIT_PERFECT_SPEC.md#locationd) | `0/4` | `0/2` | `0/4` | `0/10` | ⚪ **0%** | Rednose C++/Eigen 22-state `LiveKalman` EKF & `Localizer` (`locationd.cc`) |
| [**`paramsd`**](android_native/BIT_PERFECT_SPEC.md#paramsd) | `0/2` | `0/2` | `0/2` | `0/6` | ⚪ **0%** | Rednose C++/Eigen 8-state `CarKalman` EKF & `ParamsLearner` (`paramsd.py`) |
| [**`torqued`**](android_native/BIT_PERFECT_SPEC.md#torqued) | `0/3` | `0/1` | `0/2` | `0/6` | ⚪ **0%** | `TorqueBuckets` + SVD/TLS `TorqueEstimator` (`torqued.py`) |
| **`Vehicle / CAN`** | `—` | `—` | `—` | `—` | ⚪ **Blank** | Intentionally left blank (`SafetyMode::NoOutput`) |

👉 **Complete symbol-by-symbol specification (all 152 MACROS, STATE VARS & FUNCTIONS)**: [`android_native/BIT_PERFECT_SPEC.md`](android_native/BIT_PERFECT_SPEC.md)


## About

legacypilot is a side project that enables comma.ai EON and Comma Two devices to use the dragonpilot. This project was started after comma.ai deprecated support for the EON in version 0.7.9 and for Comma Two in version 0.8.13.1, in order to provide continued access to these devices.

legacypilot combines the Nuclear Grade Model with the latest openpilot (almost) codebase to create a hybrid solution. With the legacypilot project, we have stripped out nearly 99% of the dragonpilot code.

In summary, legacypilot is based on Openpilot 0.8.16 with the latest vehicle model support from the Openpilot master branch.

Please note that this build is and will always be in the experimental phase and may not be suitable for use as a daily driver.

I recommend using the openpilot [commatwo_master](https://github.com/commaai/openpilot/tree/commatwo_master) branch for your daily driving needs.


## Why use legacypilot

I have decided to make this side project open source for users who wish to:

* Port unsupported vehicles using cheaper devices.
* Evaluate end-to-end lateral and longitudinal control on previously unsupported vehicles.
* Understand the limitations of legacy devices.
* Experience pure openpilot (without the modifications of dragonpilot)
* Make their own EON/C2 fork without spending hundreds of hours reverting and testing code.

By making this project open source, I hope to alleviate some of the frustration and complaints about not being able to access the dragonpilot source code.

I encourage users to consider purchasing a [comma 3x](https://shop.comma.ai) for the best and up-to-date openpilot experience.


## Limitations

* On-road tests are conducted exclusively in a 2021 Toyota C-HR; other models may not perform properly.
* ~~CAN-FD and BODY features are not supported due to outdated libraries in EON/C2 firmware.~~
* The driving AI model remains in version 0.8.16, as porting TinyGrad/PyOpenCL requires significant effort.
* The driver monitoring AI model remains in version 0.8.13.
* Navigation On Openpilot (NOO) is not supported, as it requires a newer driving model that is not currently available in legacypilot.
* Services are not optimized for resource usage, and using all services may result in overheating issues.
* Language files can only be generated in a PC due to missing Qt5 tools.
* webjoystick is disabled as it requires additional python modules. (aiohttp and others)
* Starting from August 7th, 2023, comma has removed ESP/GPS support from Panda. You can find more details about this change in this [link](https://github.com/commaai/panda/commit/c66b98b2a67441faa4cfcd36c3c9d9f90474cd08).
  * Going forward, I will focus solely on maintaining the safety aspects of the code, ensuring that vehicle support and safety declarations remain up to date.
* For safety concern, End-to-End / vision only longitudinal control only available in 0.8.16 driving model.


## Configuration

* For research purposes, the INDI and LQR lateral controllers have been restored. Please use the `dp_lat_controller` parameter to override the default controller (0 = DEFAULT, 1 = INDI, 2 = LQR).
* If you are not a Comma Two device, you can use the `dp_no_fan_ctrl` parameter to disable fan-related detection and control.
* The BODY has been tested and is working; however, I personally haven't tried it, so I'm not sure what steps are needed to get it to work.


## Red Panda (a.k.a. CAN-FD support)
The EON + Red Panda configuration has been tested and worked on [my Toyota](https://youtu.be/KgrI2Ley_Nk) (CAN), so technically it should work on CAN-FD vehicles. However, there are a couple of considerations:
* C2 will not function without hardware modification. You cannot connect the Red Panda directly to the C2 USB port.
* If any changes are made to the Red Panda firmware, the firmware needs to be pre-compiled on a PC and then uploaded to `/data/openpilot/panda/board/obj/`.
* Please be aware that you may encounter **CANBUS disconnection errors**. If this occurs, simply **power cycle BOTH your device and Red Panda**.


=======================

![openpilot on the comma 3X](https://github.com/commaai/openpilot/assets/4038174/f1081737-8718-4241-a22a-3ceba526361a)

Table of Contents
=======================

* [What is openpilot?](#what-is-openpilot)
* [Running in a car](#running-on-a-dedicated-device-in-a-car)
* [Running on PC](#running-on-pc)
* [Community and Contributing](#community-and-contributing)
* [User Data and comma Account](#user-data-and-comma-account)
* [Safety and Testing](#safety-and-testing)
* [Directory Structure](#directory-structure)
* [Licensing](#licensing)

---

What is openpilot?
------

[openpilot](http://github.com/commaai/openpilot) is an open source driver assistance system. Currently, openpilot performs the functions of Adaptive Cruise Control (ACC), Automated Lane Centering (ALC), Forward Collision Warning (FCW), and Lane Departure Warning (LDW) for a growing variety of [supported car makes, models, and model years](docs/CARS.md). In addition, while openpilot is engaged, a camera-based Driver Monitoring (DM) feature alerts distracted and asleep drivers. See more about [the vehicle integration](docs/INTEGRATION.md) and [limitations](docs/LIMITATIONS.md).

<table>
  <tr>
    <td><a href="https://youtu.be/NmBfgOanCyk" title="Video By Greer Viau"><img src="https://i.imgur.com/1w8c6d2.jpg"></a></td>
    <td><a href="https://youtu.be/VHKyqZ7t8Gw" title="Video By Logan LeGrand"><img src="https://i.imgur.com/LnBucik.jpg"></a></td>
    <td><a href="https://youtu.be/VxiR4iyBruo" title="Video By Charlie Kim"><img src="https://i.imgur.com/4Qoy48c.jpg"></a></td>
    <td><a href="https://youtu.be/-IkImTe1NYE" title="Video By Aragon"><img src="https://i.imgur.com/04VNzPf.jpg"></a></td>
  </tr>
  <tr>
    <td><a href="https://youtu.be/iIUICQkdwFQ" title="Video By Logan LeGrand"><img src="https://i.imgur.com/b1LHQTy.jpg"></a></td>
    <td><a href="https://youtu.be/XOsa0FsVIsg" title="Video By PinoyDrives"><img src="https://i.imgur.com/6FG0Bd8.jpg"></a></td>
    <td><a href="https://youtu.be/bCwcJ98R_Xw" title="Video By JS"><img src="https://i.imgur.com/zO18CbW.jpg"></a></td>
    <td><a href="https://youtu.be/BQ0tF3MTyyc" title="Video By Tsai-Fi"><img src="https://i.imgur.com/eZzelq3.jpg"></a></td>
  </tr>
</table>


Running on a dedicated device in a car
------

To use openpilot in a car, you need four things
* A supported device to run this software: a [comma 3X](https://comma.ai/shop/comma-3x) or comma three.
* This software. The setup procedure of the comma 3/3X allows the user to enter a URL for custom software.
The URL, openpilot.comma.ai will install the release version of openpilot. To install openpilot master, you can use installer.comma.ai/commaai/master, and replacing commaai with another GitHub username can install a fork.
* One of [the 250+ supported cars](docs/CARS.md). We support Honda, Toyota, Hyundai, Nissan, Kia, Chrysler, Lexus, Acura, Audi, VW, Ford and more. If your car is not supported but has adaptive cruise control and lane-keeping assist, it's likely able to run openpilot.
* A [car harness](https://comma.ai/shop/products/car-harness) to connect to your car.

We have detailed instructions for [how to mount the device in a car](https://comma.ai/setup).

Running on PC
------

All openpilot services can run as usual on a PC without requiring special hardware or a car. You can also run openpilot on recorded or simulated data to develop or experiment with openpilot.

With openpilot's tools, you can plot logs, replay drives, and watch the full-res camera streams. See [the tools README](tools/README.md) for more information.

You can also run openpilot in simulation [with the CARLA simulator](tools/sim/README.md). This allows openpilot to drive around a virtual car on your Ubuntu machine. The whole setup should only take a few minutes but does require a decent GPU.

A PC running openpilot can also control your vehicle if it is connected to a [webcam](https://github.com/commaai/openpilot/tree/master/tools/webcam), a [black panda](https://comma.ai/shop/products/panda), and a [harness](https://comma.ai/shop/products/car-harness).

Community and Contributing
------

openpilot is developed by [comma](https://comma.ai/) and by users like you. We welcome both pull requests and issues on [GitHub](http://github.com/commaai/openpilot). Bug fixes and new car ports are encouraged. Check out [the contributing docs](docs/CONTRIBUTING.md).

Documentation related to openpilot development can be found on [docs.comma.ai](https://docs.comma.ai). Information about running openpilot (e.g. FAQ, fingerprinting, troubleshooting, custom forks, community hardware) should go on the [wiki](https://github.com/commaai/openpilot/wiki).

You can add support for your car by following guides we have written for [Brand](https://blog.comma.ai/how-to-write-a-car-port-for-openpilot/) and [Model](https://blog.comma.ai/openpilot-port-guide-for-toyota-models/) ports. Generally, a car with adaptive cruise control and lane keep assist is a good candidate. [Join our Discord](https://discord.comma.ai) to discuss car ports: most car makes have a dedicated channel.

Want to get paid to work on openpilot? [comma is hiring](https://comma.ai/jobs#open-positions).

And [follow us on Twitter](https://twitter.com/comma_ai).

User Data and comma Account
------

By default, openpilot uploads the driving data to our servers. You can also access your data through [comma connect](https://connect.comma.ai/). We use your data to train better models and improve openpilot for everyone.

openpilot is open source software: the user is free to disable data collection if they wish to do so.

openpilot logs the road-facing cameras, CAN, GPS, IMU, magnetometer, thermal sensors, crashes, and operating system logs.
The driver-facing camera is only logged if you explicitly opt-in in settings. The microphone is not recorded.

By using openpilot, you agree to [our Privacy Policy](https://comma.ai/privacy). You understand that use of this software or its related services will generate certain types of user data, which may be logged and stored at the sole discretion of comma. By accepting this agreement, you grant an irrevocable, perpetual, worldwide right to comma for the use of this data.

Safety and Testing
----

* openpilot observes ISO26262 guidelines, see [SAFETY.md](docs/SAFETY.md) for more details.
* openpilot has software-in-the-loop [tests](.github/workflows/selfdrive_tests.yaml) that run on every commit.
* The code enforcing the safety model lives in panda and is written in C, see [code rigor](https://github.com/commaai/panda#code-rigor) for more details.
* panda has software-in-the-loop [safety tests](https://github.com/commaai/panda/tree/master/tests/safety).
* Internally, we have a hardware-in-the-loop Jenkins test suite that builds and unit tests the various processes.
* panda has additional hardware-in-the-loop [tests](https://github.com/commaai/panda/blob/master/Jenkinsfile).
* We run the latest openpilot in a testing closet containing 10 comma devices continuously replaying routes.

Directory Structure
------
    .
    ├── cereal              # The messaging spec and libs used for all logs
    ├── common              # Library like functionality we've developed here
    ├── docs                # Documentation
    ├── opendbc             # Files showing how to interpret data from cars
    ├── panda               # Code used to communicate on CAN
    ├── third_party         # External libraries
    └── system              # Generic services
        ├── camerad         # Driver to capture images from the camera sensors
        ├── clocksd         # Broadcasts current time
        ├── hardware        # Hardware abstraction classes
        ├── logcatd         # systemd journal as a service
        ├── loggerd         # Logger and uploader of car data
        ├── proclogd        # Logs information from /proc
        ├── sensord         # IMU interface code
        └── ubloxd          # u-blox GNSS module interface code
    └── selfdrive           # Code needed to drive the car
        ├── assets          # Fonts, images, and sounds for UI
        ├── athena          # Allows communication with the app
        ├── boardd          # Daemon to talk to the board
        ├── car             # Car specific code to read states and control actuators
        ├── controls        # Planning and controls
        ├── debug           # Tools to help you debug and do car ports
        ├── locationd       # Precise localization and vehicle parameter estimation
        ├── manager         # Daemon that starts/stops all other daemons as needed
        ├── modeld          # Driving and monitoring model runners
        ├── monitoring      # Daemon to determine driver attention
        ├── navd            # Turn-by-turn navigation
        ├── test            # Unit tests, system tests, and a car simulator
        └── ui              # The UI

Licensing
------

openpilot is released under the MIT license. Some parts of the software are released under other licenses as specified.

Any user of this software shall indemnify and hold harmless Comma.ai, Inc. and its directors, officers, employees, agents, stockholders, affiliates, subcontractors and customers from and against all allegations, claims, actions, suits, demands, damages, liabilities, obligations, losses, settlements, judgments, costs and expenses (including without limitation attorneys’ fees and costs) which arise out of, relate to or result from any use of this software by user.

**THIS IS ALPHA QUALITY SOFTWARE FOR RESEARCH PURPOSES ONLY. THIS IS NOT A PRODUCT.
YOU ARE RESPONSIBLE FOR COMPLYING WITH LOCAL LAWS AND REGULATIONS.
NO WARRANTY EXPRESSED OR IMPLIED.**

---

<img src="https://d1qb2nb5cznatu.cloudfront.net/startups/i/1061157-bc7e9bf3b246ece7322e6ffe653f6af8-medium_jpg.jpg?buster=1458363130" width="75"></img> <img src="https://cdn-images-1.medium.com/max/1600/1*C87EjxGeMPrkTuVRVWVg4w.png" width="225"></img>

[![openpilot tests](https://github.com/commaai/openpilot/workflows/openpilot%20tests/badge.svg?event=push)](https://github.com/commaai/openpilot/actions)
[![codecov](https://codecov.io/gh/commaai/openpilot/branch/master/graph/badge.svg)](https://codecov.io/gh/commaai/openpilot)
