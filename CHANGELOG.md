# Changelog

All notable changes to this project will be documented in this file.

The format is based on [Keep a Changelog](https://keepachangelog.com/en/1.1.0/),
and this project adheres to [Semantic Versioning](https://semver.org/spec/v2.0.0.html).

## [1.0.0] - 2026-12-14

Initial release.

### Supported

- Grippers: SCHUNK EGK, EGU and EZU with Ethernet interface (PROFINET, EtherNet/IP, EtherCAT)
- Electronics: BKE3 (firmware ≥ 6) and BKE2 (firmware ≤ 5), detected on connect
- LeRobot robot type `schunk_gripper` (tested with LeRobot 0.7.0, Python 3.12), with cameras
- Move Interpolate: cyclic position streaming at up to 100 Hz (BKE3)
- Standard commands: Grip, Grip at Position, Release, Open, Move Absolute, Move Relative, Jog, Stop, Fast Stop,
  Acknowledge, also as LeRobot actions (`mode="command"`)
- Python driver for use without LeRobot
- Examples, setup check and documentation, including the integration with a Trossen WidowX AI arm
