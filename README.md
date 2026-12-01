# OMRON AMR – Autonomous Navigation Using MATLAB Simscape

## Project Overview

This project integrates a SolidWorks-designed OMRON-style Autonomous Mobile Robot (AMR) into MATLAB Simscape Multibody and implements LiDAR-based autonomous navigation in a simulated indoor environment.

The robot builds a live occupancy map, detects obstacles, plans safe paths using A* and navigates towards user-selected destinations. Its movement is visualised in Mechanics Explorer and a live navigation dashboard.

## Key Features

- SolidWorks CAD assembly integration with Simscape Multibody.
- 3D AMR modelling and differential-drive motion.
- Simulated 360° LiDAR scanning.
- Real-time occupancy grid mapping.
- A* path planning and obstacle inflation.
- Pure Pursuit path following and obstacle-aware braking.
- Dynamic destination selection and path replanning.
- Live visualisation of the robot, map, LiDAR scan and speed.

## Technologies Used

- SolidWorks
- MATLAB
- Simulink
- Simscape Multibody
- Navigation Toolbox
- Simscape Multibody Link


## How to Run

Open the repository folder in MATLAB and execute:

```matlab
run_amr
```
Select a destination on the floor-plan window.

Alternatively, specify a destination in metres:

```matlab
run_amr([3.9 3.9])
```

To rebuild the navigation model after modifying the environment:

```matlab
run_amr([], 'Rebuild', true)
```

## Visualisation

The simulation provides:

- **Mechanics Explorer:** 3D CAD robot movement.
- **Occupancy Grid:** Live environment mapping and planned path.
- **Robot POV:** Simulated onboard camera view.
- **LiDAR Scan**: Real-time surrounding obstacle measurements.
- **Navigation Dashboard:** Speed, obstacle clearance and navigation status.

Users can select new destinations during navigation and monitor the robot's response.
