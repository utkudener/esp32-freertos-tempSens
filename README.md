# ESP32 FreeRTOS Anomaly Detection System

> **Note:** This project was developed as an Electronic Engineering laboratory assignment. It demonstrates the implementation of a multi-tasking industrial anomaly detection architecture using FreeRTOS on an ESP32 microcontroller.

## 📌 Project Overview

This project simulates a factory production line monitoring system. It continuously reads temperature data (either via a physical DHT11 sensor or a random noise generator), establishes a statistical baseline of "normal" operations, and triggers an alarm if incoming data significantly deviates from this baseline.

The system is highly modular and utilizes **FreeRTOS** features such as `Tasks`, `Queues`, `Mutexes`, and `Task Notifications` to prevent race conditions and ensure deterministic execution.

---

## ⚙️ Working Logic & Architecture

The system operates using 5 independent FreeRTOS tasks, communicating securely via Queues and Semaphores (Mutexes):

### 1. Sensing Task (`read_sensor`)
* Wakes up exactly every 2 seconds using `vTaskDelayUntil()`.
* Reads temperature data. The data source can be toggled at compile-time using the `#define USE_DHT11` macro (1 for real sensor, 0 for simulation).
* Sends the read value to the `senseQueue`.
* Calculates the execution time drift to monitor RTOS scheduling delays.

### 2. Mode Controller Task (`switch_mode`)
Acts as the system's "Shift Manager". It alternates the system between two distinct operational modes:
* **Training Mode (60 seconds):** The system learns what "normal" looks like.
* **Inference Mode (10 seconds):** The system actively tests new data against the learned baseline.
* Upon switching from Training to Inference, this task computes the statistical **Mean** and **Variance** of the gathered data.

### 3. Processing Task (`process_sensor`)
Acts as the "Quality Controller" waiting at the end of the queue.
* **During Training:** Simply stores incoming values into a circular `history` array.
* **During Inference:** Applies a Euclidean-like distance formula `(value - mean) / sqrt(variance)` to incoming data. If the calculated distance exceeds the `ANOMALY_THRESHOLD` (3.0), it sends a direct Task Notification to the Actuator Task.

### 4. Drift Monitor Task (`time_controller`)
* Wakes up every 30 seconds.
* Calculates and prints the average microsecond delay (drift) experienced by the Sensing Task, providing insights into system load and timer accuracy.

### 5. Actuator Task (`anomaly_actuator`)
* Remains in a blocked, zero-CPU-usage state (`ulTaskNotifyTake`).
* Instantly wakes up and prints a high-priority ALARM message to the console only when explicitly notified by the Processing Task.

---

## 📊 Output Example

Below is a snapshot of the serial monitor output, demonstrating the mode switching, statistical calculations, and an anomaly trigger:

![Serial Monitor Output Example](OutputExample.png)

---

## 🚀 How to Build and Flash

1. Configure your hardware setup (Connect DHT11 Data pin to `GPIO 4` if using the real sensor).
2. Set the `USE_DHT11` macro in `main.c` according to your preference.
3. Build the project, flash it to your ESP32, and open the serial monitor:

```bash
idf.py build
idf.py -p (PORT) flash monitor