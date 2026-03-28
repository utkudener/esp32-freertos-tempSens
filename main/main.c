#include <stdio.h>
#include <math.h>
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_system.h"
#include <stdint.h>
#include "esp_random.h"
#include "driver/gpio.h"
#include "esp_timer.h"
#include "esp_log.h"

#include "dht.h"

// --- SENSOR SWITCH ---
#define USE_DHT11 1           // Set 1 for real DHT11 sensor, 0 for random number simulation
#define DHT_GPIO GPIO_NUM_4   // DHT11 Data Pin

// --- SYSTEM CONSTANTS ---
#define MODE_TRAINING        0
#define MODE_INFERENCE       1
#define MAX_HISTORY          100
#define ANOMALY_THRESHOLD    3.0
#define PERIOD_TRAINING      60
#define PERIOD_INFERENCE     10
#define PERIOD_DRIFT_COMPUTE 30
#define SENSING_INTERVAL     2
#define MAX_NOISE            20.0

static const char *TAG = "ACTUATOR";

// --- GLOBAL VARIABLES ---
int current_mode;
float current_temp;
float history[MAX_HISTORY];
float mean;
float variance;
double drift;
int num_sample = 0;
int num_sample_drift = 0;

// --- TASK HANDLES ---
TaskHandle_t sensingTaskHandle;
TaskHandle_t switchTaskHandle;
TaskHandle_t processTaskHandle;
TaskHandle_t controllerTaskHandle;
TaskHandle_t actuatorTaskHandle;

// --- QUEUE AND MUTEX HANDLES ---
QueueHandle_t senseQueue;
SemaphoreHandle_t modeMutex;
SemaphoreHandle_t historyMutex;
SemaphoreHandle_t statMutex;
SemaphoreHandle_t driftMutex;

// --- TASK 1: SENSING TASK ---
void read_sensor(void *pvParameters)
{
    TickType_t lastWakeTime = xTaskGetTickCount();
    TickType_t period = (SENSING_INTERVAL * 1000) / portTICK_PERIOD_MS;

    // Start timer for drift computation
    int64_t start_us = esp_timer_get_time(); 
    int64_t expected_time_us = start_us;

    while(1){
        #if USE_DHT11 == 1
            // 1. REAL SENSOR MODE (DHT11)
            int16_t temperature = 0;
            int16_t hum = 0;
            esp_err_t res = dht_read_data(DHT_TYPE_DHT11, DHT_GPIO, &hum, &temperature);

            if(res == ESP_OK){
                current_temp = temperature / 10.0f;
            }else{
                ESP_LOGE(TAG, "DHT11 Reading Error!");
                current_temp = 0.0f; // Prevent sending garbage data on error
            }
        #else 
            // 2. SIMULATION MODE (Random values)
            current_temp = (esp_random() / (float)UINT32_MAX) * 100.0f;
        #endif

        printf("[SENSE Task] Read Temperature: %.2f\n", current_temp);
        
        // Send the read value to the queue
        xQueueSend(senseQueue, &current_temp, portMAX_DELAY);
        
        // Sleep for exactly 2 seconds
        vTaskDelayUntil(&lastWakeTime, period);

        // --- DRIFT COMPUTATION ---
        expected_time_us += (int64_t) SENSING_INTERVAL * 1000000;
        int64_t actual_time_us = esp_timer_get_time();
        int64_t drift_us = actual_time_us - expected_time_us;

        // Take mutex to safely update global drift variables
        xSemaphoreTake(driftMutex, portMAX_DELAY);
        drift += (double)drift_us / 1000000.0;
        num_sample_drift += 1;
        xSemaphoreGive(driftMutex);
    }       
}

// --- HELPER FUNCTION: RECOMPUTE MEAN & VARIANCE ---
void recomputeMean(){
    float diff = 0;

    // Lock history and stats before calculating
    xSemaphoreTake(historyMutex, portMAX_DELAY);
    xSemaphoreTake(statMutex, portMAX_DELAY);

    mean = 0;
    variance = 0;

    // 1. Calculate Mean
    for(volatile int i = 0; i < num_sample; i++){
        mean += history[i];
    }
    if(num_sample > 0) mean = mean / num_sample;

    // 2. Calculate Variance
    for(int i = 0; i < num_sample; i++){
        diff = history[i] - mean;
        variance += diff * diff;
    }
    if(num_sample > 0) variance = variance / num_sample;

    // Release locks
    xSemaphoreGive(historyMutex);
    xSemaphoreGive(statMutex);
    printf("[SWITCH Task] New Reference -> Mean: %.2f, Variance: %.2f\n", mean, variance);
}

// --- TASK 2: MODE SWITCH CONTROLLER ---
void switch_mode(void *pvParameters) {
    TickType_t lastWakeTime = xTaskGetTickCount();
    TickType_t period_Training = (PERIOD_TRAINING * 1000) / portTICK_PERIOD_MS; 
    TickType_t period_Inference = (PERIOD_INFERENCE * 1000) / portTICK_PERIOD_MS; 
    
    TickType_t period = period_Training; // Start with training period
    
    while(1){
        vTaskDelayUntil(&lastWakeTime, period);
        xSemaphoreTake(modeMutex, portMAX_DELAY);

        if(current_mode == MODE_TRAINING){
            // SWITCH TO INFERENCE MODE
            current_mode = MODE_INFERENCE;
            xSemaphoreGive(modeMutex);
            period = period_Inference;
            
            recomputeMean(); // Calculate stats for the gathered data
            printf("[SWITCH Task] Training Finished -> Inference Mode Started\n");
        } else {
            // SWITCH TO TRAINING MODE
            current_mode = MODE_TRAINING;
            xSemaphoreGive(modeMutex);

            // Reset history counter for the new training phase
            xSemaphoreTake(historyMutex, portMAX_DELAY);
            num_sample = 0;
            xSemaphoreGive(historyMutex);
            
            period = period_Training;
            printf("[SWITCH Task] Inference Finished -> Training Mode Started\n");
        }
    }
}

// --- TASK 3: PROCESSING TASK ---
void process_sensor(void *pvParameters){
    float receivedValue;
    float anomalyDistance;
    int mode;

    while (1){
        // Wait for data from the sensing queue
        xQueueReceive(senseQueue, &receivedValue, portMAX_DELAY);
        printf("[PROCESS Task] Received value from queue: %.2f\n", receivedValue);

        // Check current operating mode
        xSemaphoreTake(modeMutex, portMAX_DELAY);
        mode = current_mode;
        xSemaphoreGive(modeMutex);

        if(mode == MODE_TRAINING){
            // Just record the data into history array
            xSemaphoreTake(historyMutex, portMAX_DELAY);
            history[num_sample] = receivedValue;
            num_sample = (num_sample + 1) % MAX_HISTORY; // Circular buffer logic
            xSemaphoreGive(historyMutex); 
        } else {
            // Inference: Calculate Euclidean-like distance
            xSemaphoreTake(statMutex, portMAX_DELAY);
            if(receivedValue > mean)
                anomalyDistance = (receivedValue - mean) / sqrt(variance);
            else
                anomalyDistance = (mean - receivedValue) / sqrt(variance);
            xSemaphoreGive(statMutex);
            
            printf("[PROCESS Task] Calculated Anomaly Distance: %.2f\n", anomalyDistance);
            
            // Trigger alarm if threshold is exceeded
            if(anomalyDistance > ANOMALY_THRESHOLD){
                printf("[PROCESS Task] WARNING! Threshold exceeded, triggering alarm!\n");
                xTaskNotify(actuatorTaskHandle, 0, eNoAction);
            }
        }
    }
}

// --- TASK 4: TIME DRIFT CONTROLLER ---
void time_controller(void *pvParameters){
    TickType_t lastWakeTime = xTaskGetTickCount();
    const TickType_t period = pdMS_TO_TICKS(PERIOD_DRIFT_COMPUTE * 1000);

    while(1){
        vTaskDelayUntil(&lastWakeTime, period);

        xSemaphoreTake(driftMutex, portMAX_DELAY);
        if(num_sample_drift > 0){
            drift = drift / num_sample_drift;
        }
        printf("[DRIFT_MONITOR] Average System Time Drift: %f seconds\n", drift);

        // Reset counters for the next 30-second window
        num_sample_drift = 0;
        xSemaphoreGive(driftMutex);
    }
}

// --- TASK 5: ANOMALY ACTUATOR (ALARM) ---
void anomaly_actuator(void *pvParameters) {  
    while (1) {
        // Task sleeps indefinitely until it receives a notification
        ulTaskNotifyTake(pdTRUE, portMAX_DELAY);
        
        // Executes only when an anomaly is detected
        ESP_LOGW(TAG, "*****************************************");
        ESP_LOGW(TAG, "!!! ANOMALY DETECTED! ALARM ACTIVATED !!!");
        ESP_LOGW(TAG, "*****************************************");
    }
}

// --- MAIN APPLICATION ENTRY POINT ---
void app_main(void){
    printf("--- EMBEDDED SYSTEM STARTING ---\n");

    // 1. Set initial mode to Training
    current_mode = MODE_TRAINING;

    // 2. Create the queue for sensor values (capacity: 50 floats)
    senseQueue = xQueueCreate(50, sizeof(float));

    // 3. Create Mutexes for shared resource protection
    modeMutex = xSemaphoreCreateMutex();
    historyMutex = xSemaphoreCreateMutex();
    statMutex = xSemaphoreCreateMutex();
    driftMutex = xSemaphoreCreateMutex();

    // 4. Create and start all tasks
    // Parameters: (Function, Name, Stack Size, Parameters, Priority, Task Handle)
    xTaskCreate(read_sensor,      "sensing",         2048, NULL, 1, &sensingTaskHandle);
    xTaskCreate(switch_mode,      "mode_controller", 2048, NULL, 1, &switchTaskHandle);
    xTaskCreate(process_sensor,   "processor",       2048, NULL, 1, &processTaskHandle);
    xTaskCreate(time_controller,  "time_controller", 2048, NULL, 1, &controllerTaskHandle);
    xTaskCreate(anomaly_actuator, "anomaly",         2048, NULL, 1, &actuatorTaskHandle);
    
    // FreeRTOS scheduler takes over from here.
}