# Remote Pipeline Surveillance System

Monitors a pipeline using an STM32 board with gas and ultrasonic sensors, and shows the readings on a web dashboard.

## Hardware
- STM32 NUCLEO-F103RB
- MQ-2 gas sensor (combustible gas and smoke)
- HC-SR04 ultrasonic sensor (distance)

## Project structure
- `firmware/`: STM32CubeIDE project
- `app.py`: Flask server
- `index.html`: web dashboard
- `thresholds.json`: alert limits

## Run the dashboard
    python -m venv .venv
    .venv\Scripts\activate
    pip install -r requirements.txt
    python app.py