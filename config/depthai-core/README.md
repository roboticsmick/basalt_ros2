# DEPTHAI-CORE CALIBRATION

## OAK-FFC-3P 

The depthai-ros scripts publish the OAK-FFC-3P camera calibration parameters as a ROS2 topic. To calibrate the cameras and flash the parameters to the camera module follow the steps here: [DepthAI V3 Camera Calibration for the OAK-FFC-3P](https://github.com/roboticsmick/calibration_depthai_v3)

Note: The calibration generally fails on the first attempt calibrating directly from the images. 

```bash
python3 calibrate_depthai_v3.py -s 4.0 -brd OAK-FFC-3P-HQ83.json -nx 17 -ny 9 --ssh-preview
```

Rerunning it on the captured images seems to succeed.

```bash
python3 calibrate_depthai_v3.py -s 4.0 -brd OAK-FFC-3P-HQ83.json -m process -nx 17 -ny 9
```

## BNO086 IMU specification

* I<sup>2</sup>C (Default): Up to 400kHz
* SPI: Up to 3MHz
* UART: 3Mbps
* Rotation Vector
    * Dynamic Error: 3.5°
    * Static Error: 2.0°
* Gaming Rotation Vector
    * Dynamic Error: 2.5°
    * Static Error: 1.5°
    * Dynamic Heading Drift: 0.5° / min
* Geomagnetic Rotation Vector
    * Dynamic Rotation Error: 4.5°
    * Static Rotation Error: 3.0°
* Gravity Angle Error: 1.5°
* Linear Acceleration Accuracy: 0.35m/s<sup>2</sup>
* Accelerometer Accuracy: 0.3m/s<sup>2</sup>
* Gyroscope Accuracy: 3.1° / sec
* Magnetometer Accuracy: 1.4µT
