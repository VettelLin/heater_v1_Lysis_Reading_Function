#include <Arduino.h>
#include <SerialCommands.h>
#include <STM32FreeRTOS.h>
#include "common.h"
#include "heater.h"

#ifdef V1
//V1
Heater heater1(PA4, PB12, 1, "U5");
Heater heater2(PA3, PB13, 2, "U6");
Heater heater3(PA2, PB14, 3, "U9");
Heater heater4(PA1, PB15, 4, "U10");
#endif

#ifdef V2
Heater heater1(PB0, PB12, 1, "U7");
Heater heater2(PB1, PB13, 2, "U9");
Heater heater3(PB10, PB14, 3, "U8");

Heater heater4(PB11, PB15, 4, "U10");
#endif

Heater *heaters[] = {&heater1, &heater2, &heater3, &heater4};
uint32_t loop_count=0;
bool started = false; // 是否开启控温
bool autoStart=false; // 是否自动开始
int duration=60;  //温度维持的时间(分钟数)
uint32_t stableStartMs=0;
char scmd_buffer[128];
SerialCommands scmds(&Serial, scmd_buffer, sizeof(scmd_buffer), "\r\n", " ");

int stableCount = 0;
const int stableThreshold = 100; // 连续10次都达标才算真正达标
double TOLERANCE = 0.5;   // 允许误差

uint8_t status_sys=0;

//SemaphoreHandle_t max31865Mutex;
//串口互斥锁
SemaphoreHandle_t serialMutex;

//This is the default handler, and gets called when no other command matches. 
void cmd_unrecognized(SerialCommands* sender, const char* cmd)
{
  xSemaphoreTake(serialMutex, portMAX_DELAY);
  sender->GetSerial()->print("Unrecognized command [");
  sender->GetSerial()->print(cmd);
  sender->GetSerial()->println("]");
  Serial.flush();
  xSemaphoreGive(serialMutex);
}
void cmd_set_args_call(SerialCommands* sender)
{
  xSemaphoreTake(serialMutex, portMAX_DELAY);
  double targetPoint = atof(sender->Next());
  duration=atoi(sender->Next());
  Heater::setTargetPoint(targetPoint);
  #ifdef DEBUG
  sender->GetSerial()->println("params:");
  sender->GetSerial()->print(Heater::getTargetPoint());
  sender->GetSerial()->print(",");
  sender->GetSerial()->print(duration);
  #endif
  Serial.println("@# P 1");
  Serial.flush();
  xSemaphoreGive(serialMutex);
}
void cmd_start_call(SerialCommands* sender){
  started = true;
  Heater::setStarted(started);
  xSemaphoreTake(serialMutex, portMAX_DELAY);
  sender->GetSerial()->println("@# S 1");
  xSemaphoreGive(serialMutex);
}
void cmd_stop_call(SerialCommands* sender){
  started = false;
  status_sys=0;
  Heater::setStarted(started);
  
  for (uint8_t i = 0; i < 4; i++)
  {
    heaters[i]->off();
  }
  xSemaphoreTake(serialMutex, portMAX_DELAY);
  sender->GetSerial()->println("@# T 1");
  xSemaphoreGive(serialMutex);
}
void cmd_sys_settings_call(SerialCommands* sender){
  double kp=atof(sender->Next());
  double ki=atof(sender->Next());
  double kd=atof(sender->Next());
  double upThreshold = atof(sender->Next());
  double downThreshold = atof(sender->Next());
  Heater::setPidParams(kp, ki, kd);
  Heater::setThresholds(upThreshold, downThreshold);
  xSemaphoreTake(serialMutex, portMAX_DELAY);
  sender->GetSerial()->println("sys settings:");
  sender->GetSerial()->print(kp);
  sender->GetSerial()->print(",");
  sender->GetSerial()->print(ki);
  sender->GetSerial()->print(",");
  sender->GetSerial()->print(kd);
  sender->GetSerial()->print(",");
  sender->GetSerial()->print(upThreshold);
  sender->GetSerial()->print(",");
  sender->GetSerial()->println(downThreshold);
  Serial.flush();
  xSemaphoreGive(serialMutex);
}

SerialCommand cmd_start("ON", cmd_start_call);
SerialCommand cmd_stop("OFF", cmd_stop_call);
SerialCommand cmd_set_args("SET", cmd_set_args_call);
SerialCommand cmd_set_thresholds("SYS", cmd_sys_settings_call);
bool allHeatersAtTarget() {
    double target = Heater::getTargetPoint();
    for (uint8_t i = 0; i < 4; i++) {
        double temp = heaters[i]->getTemperature();
        if (fabs(temp - target) > TOLERANCE) {
            return false;
        }
    }
    return true;
}
void SerialCommandTask(void *param) {
    while (1) {
        scmds.ReadSerial(); // 读取并处理串口命令
        vTaskDelay(pdMS_TO_TICKS(10)); // 每10ms检查一次
    }
}
void setup() {
  Serial.begin(115200);
  //max31865Mutex = xSemaphoreCreateMutex();
  serialMutex = xSemaphoreCreateMutex();
  Heater::setHeaters(heaters);
  //delay(500); // 等待串口初始化
  // 创建任务
  for (uint8_t i = 0; i < 4; i++) {
      heaters[i]->begin();
  }
  delay(3000);
  Serial.println("Heater system already ready.");
  //Heater::setTargetPoint(40.0); // 设置目标温度
  //Heater::setPidParams(60,3,6);
  //Heater::setStarted(started); // 设置是否开启控温
  if(autoStart){
    started=true;
    Heater::setTargetPoint(35); // 设置目标温度
    Heater::setPidParams(1.2,0.6,6);
    Heater::setThresholds(0.3,0.35);
    duration=120;
    Heater::setStarted(started);
    delay(1500);
  }
  scmds.SetDefaultHandler(cmd_unrecognized);
  scmds.AddCommand(&cmd_start);
  scmds.AddCommand(&cmd_stop);
  scmds.AddCommand(&cmd_set_args);
  scmds.AddCommand(&cmd_set_thresholds); // Removed undefined command
  // 创建串口命令任务
  xTaskCreate(SerialCommandTask, "SerialCmd", 256, NULL, 4, NULL);
  /* for (size_t i = 0; i < 4; i++)
  {
    xTaskCreate([](void *param) {
      while (1)
      {
        static_cast<Heater*>(param)->task();
        vTaskDelay(pdMS_TO_TICKS(20));
      }
    }, "HeaterTask", 256, heaters[i], 2, NULL);
  } */
 xTaskCreate([](void *param){
      while (1)
      {
        for (size_t i = 0; i < 4; i++)
        {
          heaters[i]->task();
          vTaskDelay(pdMS_TO_TICKS(5));
        }
        /* UBaseType_t stackRemain = uxTaskGetStackHighWaterMark(NULL);
        Serial.print("HeaterTask stack remain: ");
        Serial.println(stackRemain); */
      }
 }, "HeaterTask", 512, NULL, 3, NULL);
 
 xTaskCreate([](void *param){
  while (1)
  {
    if (started && allHeatersAtTarget()) {
        stableCount++;
        if (stableCount >= stableThreshold&&status_sys!=2) {
            status_sys = 2; // 2: 稳定
            stableStartMs = getCurrentMicros();
            xSemaphoreTake(serialMutex, portMAX_DELAY);
            Serial.println("@# HWS 1");
            xSemaphoreGive(serialMutex);
        }
    } else {
        stableCount = 0;
    }

    // if (status_sys == 2) {
    //     // 所有加热器都稳定后开始计时，当时长到达指定的分钟数以后，系统关机
    //     int elapsedSeconds = (getCurrentMicros() - stableStartMs) / 1000000; // 转换为秒
    //     if(elapsedSeconds>=duration*60){
    //         // 达到设定的持续时间，关闭加热器
    //         started = false;
    //         Heater::setStarted(started);
    //         for (uint8_t i = 0; i < 4; i++) {
    //           heaters[i]->off();
    //         }
    //         status_sys = 3; // 3: 完成
    //         xSemaphoreTake(serialMutex, portMAX_DELAY);
    //         Serial.println("@# HWT 1");
    //         xSemaphoreGive(serialMutex);
    //     } else {
    //         xSemaphoreTake(serialMutex, portMAX_DELAY);
    //         Serial.print("Heating stable for ");
    //         Serial.print(elapsedSeconds);
    //         Serial.print(" seconds.");
    //         xSemaphoreGive(serialMutex);
    //     }

    // }
     vTaskDelay(pdMS_TO_TICKS(100));
   }
 },"constantCheck",256,NULL,2,NULL);

xTaskCreate([](void *param) {
    while (1){
      xSemaphoreTake(serialMutex, portMAX_DELAY);
      loop_count++;
    //  if(loop_count%10==0)
    //   {
      Serial.print("loop_count: ");
      Serial.println(loop_count);
      for (size_t i = 0; i < 4; i++)
      {
        Serial.print(heaters[i]->getLabel());
        Serial.print(" resistance: ");
        Serial.print(heaters[i]->resistance_);
        Serial.print(" t: ");
        Serial.print(heaters[i]->getTemperature());
        Serial.print(" PID: ");
        Serial.println(heaters[i]->getOutput());
        Serial.flush();
        }
        xSemaphoreGive(serialMutex);
      // }
      vTaskDelay(pdMS_TO_TICKS(1000));
    }
  }, "printTask", 256, NULL, 1, NULL);
  //start task scheduling
  vTaskStartScheduler();
}

void loop() {
  //scmds.ReadSerial(); // 读取并处理串口命令
}
