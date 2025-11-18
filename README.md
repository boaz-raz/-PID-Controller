# PID Controller for Dubins Car Simulator

## Background

This project implements a PID (Proportional-Integral-Derivative) controller to guide a 2D Dubins car along predefined paths. The Dubins car model assumes a constant linear velocity (`v`) and uses the PID controller to modulate the angular velocity (`w`) to stay on track.

The controller's goal is to minimize the **cross-track error (CTE)**, which is the signed distance from the car to the target path.

This repository contains two simulations:

1. **`pid_car_straight_line_path.py`**: Demonstrates the car starting off a straight line and smoothly converging onto it.

2. **`pid_car_simulator_square.py`**: Demonstrates the car following a 40x40 square path, using a state machine to handle the 90-degree turns.

Both simulations are built in Python using `matplotlib` for visualization.

## Setup

### Create a virtual environment (only once)

```python
python3 -m venv .venv
```

### Activate it

```python
source .venv/bin/activate
```

### Install the packages you need

```python
pip install -r requirements.txt
```

## Run Program

To run the straight-line simulation:

```python
python3 pid_car_straight_line_path.py
```

To run the square path simulation:

```python
python3 pid_car_simulator_square.py
```
