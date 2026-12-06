# Vision-Based Teleoperation of an ABB IRB 1200

A markerless teleoperation system for controlling the six-degree-of-freedom Cartesian pose of an ABB IRB 1200 industrial robot using an Intel RealSense D435 RGB-D camera and hand gestures.

The system combines 3D hand tracking, gesture recognition, and online motion reference generation to enable intuitive robot manipulation without wearable sensors or a dedicated master robot.

## System capabilities

- **Cartesian translation:** Maps 3D wrist displacement to TCP motion along the fixed robot reference-frame axes.
- **Tool-frame rotation:** Enables gesture-based rotation around the current local Tool X, Y, and Z axes using quaternion-based orientation control.
- **Gripper control:** Recognizes hand gestures to issue open and close commands through ABB Robot Web Services (RWS).
- **Clutch-based interaction:** Allows the operator to engage or disengage motion control and reposition the hand without issuing new motion targets.
- **Smooth reference generation:** Applies configurable velocity, acceleration, and jerk limits, with polynomial braking for normal stopping.
- **Motion feedback and evaluation:** Records target, reference, and actual TCP poses, timing information, and stopping responses.

## System architecture

```mermaid
flowchart TD
    H[Human operator] --> C[RGB-D camera]
    subgraph P1[Process 1: Application and perception]
        C --> V[3D hand tracking and gesture recognition]
        V --> F[Position filtering and gesture debouncing]
        UI[Operator interface] --> S[Shared control state]
        F --> S
        F --> RWS[RWS gripper interface]
    end
    subgraph P2[Process 2: Motion and EGM]
        S --> M[Online motion reference generation]
        M --> E[EGM pose interface]
    end
    E <-->|Pose reference and feedback| R[ABB IRB 1200 / Virtual Controller]
    RWS -->|Gripper commands| R
```

The software combines multiprocessing and multithreading to separate asynchronous vision processing from the EGM communication loop. The motion layer generates translation and orientation references within the EGM process using controller-clock timing. ABB EGM provides pose communication at a nominal 250 Hz, while RWS handles gripper commands independently.

The motion layer is configured with a maximum linear reference speed of 150 mm/s and a nominal rotation command speed of 20°/s.

## Experimental results

Preliminary experiments were conducted using recorded RGB-D input and the RobotStudio Virtual Controller. Tracking performance was evaluated by comparing the operator-derived target, the motion-layer reference, and the controller-reported actual TCP pose.

### Translation tracking

Position RMSE over armed samples:

| Experiment | Target–Actual | Reference–Actual | Target–Reference |
| :--- | ---: | ---: | ---: |
| Predominantly X | 19.10 mm | 10.42 mm | 8.99 mm |
| Predominantly Y | 15.42 mm | 8.59 mm | 7.29 mm |
| X/Z motion | 10.74 mm | 6.74 mm | 4.32 mm |

### Orientation tracking

The orientation-focused experiment yielded a reference-to-actual angular RMSE of **2.275°**, calculated using the relative rotation angle between unit quaternions. Absolute roll, pitch, and yaw angles are used for tracking visualization.

### Stopping response

Median results for eligible moving translation releases (pre-stop actual speed ≥ 20 mm/s):

| Experiment | Forward excursion | Return from peak | Settling time |
| :--- | ---: | ---: | ---: |
| Predominantly X | 23.13 mm | 0.32 mm | 452 ms |
| Predominantly Y | 16.78 mm | 0.29 mm | 422 ms |
| X/Z motion | 14.50 mm | 0.25 mm | 404 ms |

Excursion and return are evaluated over 500 ms after release. Settling is measured relative to the one-second terminal pose with a 0.25 mm tolerance and a minimum 80 ms hold.

> These results characterize the current virtual implementation, not physical robot accuracy or safety-rated stopping performance. The orientation experiment included a controller interruption and rotation-limit blocking events; further validation is required.

---

Graduation project — Mechatronics, Ho Chi Minh City University of Technology (HCMUT).
