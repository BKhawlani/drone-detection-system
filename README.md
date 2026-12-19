# Real-Time Drone Detection & IoT Alert System

A computer vision and embedded systems prototype that identifies drones in webcam or recorded video, displays detection results in a desktop application, and exchanges detection events with an ESP32-based alert subsystem over MQTT.

**Python · YOLO · OpenCV · PyQt5 · ESP32 · MQTT**

## Key capabilities

- Webcam and recorded-video input with live detection overlays.
- YOLO object detection with confidence filtering and duplicate-box suppression.
- Desktop dashboard with video controls, adjustable inference settings, detection counts, and FPS display.
- Background video-processing thread to keep the interface responsive.
- MQTT connection management and detection-event messaging for a separate embedded alert prototype.
- Model training artifacts and evaluation plots tracked in the repository.

## Architecture

```mermaid
flowchart LR
    V[Camera or video file] --> C[OpenCV]
    C --> Y[YOLO inference]
    Y --> F[Detection filtering]
    F --> UI[PyQt desktop dashboard]
    F --> M[MQTT event layer]
    M --> E[ESP32 alert prototype]
```

The Python application separates video processing, detection post-processing, MQTT communication and presentation through classes such as VideoThread, DetectionEnhancer, MQTTManager and DroneDetectionApp. This enables model experiments and UI interactions in one local demonstrator.

## Model development and evaluation

The project uses an annotated, single-class drone dataset and YOLO-format object detection training. Dataset preparation included image augmentation and bounding-box labeling, as described in the original project documentation.

The repository includes evaluation artifacts for precision, recall and training progress:

- [Precision-recall curve](Model%20Performance/PR_curve.png)
- [Precision curve](Model%20Performance/P_curve.png) and [recall curve](Model%20Performance/R_curve.png)
- [Normalized confusion matrix](Model%20Performance/confusion_matrix_normalized.png)
- [Training results](Model%20Performance/results.png)

Performance depends on the test data, camera conditions and hardware. No numerical accuracy or throughput guarantee is claimed.

## Technology stack

| Area | Tools |
| --- | --- |
| Object detection | Ultralytics YOLO |
| Video processing | OpenCV, NumPy |
| Desktop interface | PyQt5, Qt threads and signals |
| IoT communication | MQTT, Paho MQTT |
| Embedded system | ESP32 firmware |

## Repository structure

```text
FINAL INTERFACE.py     Desktop application and inference
Models/                Trained model artifacts
train/                 Model training materials
Model Performance/     Evaluation figures
esp32_code/            Embedded alert prototype
requirements.txt       Python dependencies
```

## Local demonstration

Use a Python environment compatible with the listed ML dependencies. From the repository root:

```bash
python -m venv .venv
# Activate the virtual environment for your operating system
python -m pip install -r requirements.txt
python -m pip install PyQt5
python "FINAL INTERFACE.py"
```

PyQt5 is imported by the desktop application but is not currently declared in requirements.txt. The application expects the local model artifact at Models/drone_detect.pt; ensure the model file is available. For a software-only demonstration, use an appropriate prerecorded test video or camera input and leave hardware disconnected. MQTT configuration is intended for an isolated test environment, not a public deployment.

## Project scope

This is a research and educational detection/notification prototype, not a certified surveillance or safety system. Reliability under unseen lighting, backgrounds, distance and weather requires additional validation. Secure MQTT configuration and reproducible dependency management are further engineering improvements.

**Author:** Bashar Alkhawlani — Computer Vision & Embedded Systems.
