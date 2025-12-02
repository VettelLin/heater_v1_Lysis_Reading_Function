#include <Arduino.h>
#include <SerialCommands.h>
#include <STM32FreeRTOS.h>
//#include <EEPROM.h>
#include "STM32_CAN.h"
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

//#define EEPROM_ADDR_MOD_ID 0x00
uint8_t MOD_ID=0x10; //模块ID，默认0xFF表示未设置

#if HC==4
Heater *heaters[] = {&heater1, &heater2, &heater3, &heater4};
#endif

#if HC==3
Heater *heaters[] = {&heater1, &heater2, &heater3};
#endif

uint32_t loop_count=0;
//bool started = false; // 是否开启控温
//bool autoStart=false; // 是否自动开始
int duration=60000000;  //温度维持的时间(分钟数)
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

STM32_CAN Can1( PA11, PA12);

// Monitoring helpers for RTOS tasks
volatile uint32_t heaterHeartbeat = 0; // incremented by HeaterTask each loop
TaskHandle_t heaterTaskHandle = NULL;  // handle for HeaterTask
const uint32_t HEATER_HEARTBEAT_TIMEOUT_MS = 3000; // ms before considering stalled
const UBaseType_t HEATER_STACK_WARN_THRESHOLD = 50; // words remaining threshold


//This is the default handler, and gets called when no other command matches. 
void cmd_unrecognized(SerialCommands* sender, const char* cmd)
{
  xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
  sender->GetSerial()->print("Unrecognized command [");
  sender->GetSerial()->print(cmd);
  sender->GetSerial()->println("]");
  Serial.flush();
  xSemaphoreGive(serialMutex);
}
void cmd_set_args_call(SerialCommands* sender)
{
  xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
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
  Heater::startAll();
  xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
  sender->GetSerial()->println("@# S 1");
  xSemaphoreGive(serialMutex);
}
void cmd_stop_call(SerialCommands* sender){
  status_sys=0;
  Heater::stopAll();
  xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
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
  /* const char* arg = sender->Next();
  if (arg) {
      int v = atoi(arg);
      if(v>=0x10 && v<0xFF){
          MOD_ID = (uint8_t)v;
          EEPROM.begin();
          EEPROM.update(EEPROM_ADDR_MOD_ID, MOD_ID);
      }
  } */
  xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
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
  /* sender->GetSerial()->print(" MOD_ID=");
  sender->GetSerial()->println(MOD_ID); */
  Serial.flush();
  xSemaphoreGive(serialMutex);
}
void cmd_get_modid_call(SerialCommands* sender){
  xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
  sender->GetSerial()->print("@# MODID ");
  sender->GetSerial()->println(MOD_ID);
  Serial.flush();
  xSemaphoreGive(serialMutex);
}
SerialCommand cmd_start("ON", cmd_start_call);
SerialCommand cmd_stop("OFF", cmd_stop_call);
SerialCommand cmd_set_args("SET", cmd_set_args_call);
SerialCommand cmd_set_thresholds("SYS", cmd_sys_settings_call);
//SerialCommand cmd_get_modid("GETMODID", cmd_get_modid_call);
bool allHeatersAtTarget() {
    double target = Heater::getTargetPoint();
    for (uint8_t i = 0; i < HC; i++) {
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

void parseCANMessage(const CAN_message_t& can_rx_msg) {
  // 标准帧协议（11-bit）：
  // 请求ID：0x61(START)/0x62(STOP)/0x63(READ_T)
  // 响应ID：0xE1/0xE2/0xE3
  // 数据区：buf[0]=0x5E，其后是 dock 列表（每字节一个）
  const uint16_t id = (uint16_t)can_rx_msg.id;
  if (can_rx_msg.len < 1) return;          // 至少包含帧头
  if (can_rx_msg.buf[0] != 0x5E) return;   // 帧头校验

  uint8_t func = 0;
  uint16_t resp_id = 0;
  if (id == 0x63) { func = 0x63; resp_id = 0xE3; }
  else if (id == 0x61) { func = 0x61; resp_id = 0xE1; }
  else if (id == 0x62) { func = 0x62; resp_id = 0xE2; }
  else { return; }

  const uint8_t payload_len = (can_rx_msg.len > 1) ? (can_rx_msg.len - 1) : 0; // 跳过帧头

  if (func == 0x63) {
    // 读取温度：请求 [5E, dock1, dock2, ...]；响应按 dock 逐帧返回
    if (payload_len == 0) return;
    for (uint8_t i = 0; i < payload_len; i++) {
      const uint8_t dock = can_rx_msg.buf[1 + i];
      uint8_t err = 1;
      int16_t temp_val = -999;
      if (dock < HC) {
        Heater* h = heaters[dock];
        if (h) {
          const double t = h->getTemperature();
          temp_val = (int16_t)round(t * 100.0); // 0.01°C
          err = 0;
        }
      }
      CAN_message_t tx = {};
      tx.id = resp_id;     // 标准帧
      tx.len = 5;          // [5E, dock, tH, tL, err]
      tx.buf[0] = 0x5E;
      tx.buf[1] = dock;
      tx.buf[2] = (uint8_t)((temp_val >> 8) & 0xFF);
      tx.buf[3] = (uint8_t)(temp_val & 0xFF);
      tx.buf[4] = err;

      if (!Can1.write(tx)) {
        // 简单重试一次
        vTaskDelay(pdMS_TO_TICKS(2));
        Can1.write(tx);
      }
    }
  } else if (func == 0x61 || func == 0x62) {
    // 启动/停止：请求 [5E, dock1, dock2, ...]；响应单帧 [5E, status...]
    if (payload_len == 0) return;
    const uint8_t max_items = 8 - 1; // DLC 8，预留1字节帧头
    const uint8_t total = payload_len > max_items ? max_items : payload_len;

    CAN_message_t tx = {};
    tx.id = resp_id;                 // 标准帧
    tx.len = (uint8_t)(1 + total);   // [5E, status...]
    tx.buf[0] = 0x5E;
    for (uint8_t j = 0; j < total; j++) {
      const uint8_t dock = can_rx_msg.buf[1 + j];
      uint8_t err = 1;
      if (dock < HC) {
        Heater* h = heaters[dock];
        if (h) {
          if (func == 0x61) h->setStarted(true);
          else h->off();
          err = 0;
        }
      }
      tx.buf[1 + j] = (uint8_t)((dock << 1) | (err & 0x1));
    }

    if (!Can1.write(tx)) {
      vTaskDelay(pdMS_TO_TICKS(2));
      Can1.write(tx);
    }
  }
}

void CANReceiveTask(void *param) {
    static CAN_message_t can_rx_msg;
    while (1) {
        if (Can1.read(can_rx_msg)) {
            // 处理接收到的CAN消息
            xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
            Serial.print("Received CAN message with ID: ");
            Serial.println(can_rx_msg.id, HEX);
            Serial.print("Data: ");
            for (uint8_t i = 0; i < can_rx_msg.len; i++) {
                Serial.print(can_rx_msg.buf[i], HEX);
                Serial.print(" ");
            }
            Serial.println();
            Serial.flush();
            xSemaphoreGive(serialMutex);
            parseCANMessage(can_rx_msg);
        }
        vTaskDelay(pdMS_TO_TICKS(10)); // 每10ms检查一次
    }
}
void setup() {
  Serial.begin(115200);
  // 从 EEPROM 恢复 MOD_ID（若未写过则保留默认）
  /* EEPROM.begin();
  uint8_t stored = 0xFF;
  EEPROM.get(EEPROM_ADDR_MOD_ID, stored);
  // 若 EEPROM 处于未写状态 (0xFF) 则保留默认值
  if (stored != 0xFF) {
    MOD_ID = stored;
  } */
  Can1.begin();
  Can1.setBaudRate(1000000); //250KBPS

  //max31865Mutex = xSemaphoreCreateMutex();
  serialMutex = xSemaphoreCreateMutex();
  
  Heater::setHeaters(heaters);
  //delay(500); // 等待串口初始化
  // 创建任务
  for (uint8_t i = 0; i < HC; i++) {
      heaters[i]->begin();
  }

  delay(3000);
  Serial.println("Heater system already ready.");
  //Heater::setTargetPoint(40.0); // 设置目标温度
  //Heater::setPidParams(60,3,6);
  //Heater::setStarted(started); // 设置是否开启控温
  if(AUTO_START){
    Heater::setTargetPoint(TARGET_TEMPERATURE); // 设置目标温度
    Heater::setPidParams(1.2,0.6,6);
    Heater::setThresholds(0.3,0.35);
    duration=120;
    Heater::startAll();
    delay(1500);
  }
  scmds.SetDefaultHandler(cmd_unrecognized);
  scmds.AddCommand(&cmd_start);
  scmds.AddCommand(&cmd_stop);
  scmds.AddCommand(&cmd_set_args);
  scmds.AddCommand(&cmd_set_thresholds); // Removed undefined command
  //scmds.AddCommand(&cmd_get_modid);
  
  xTaskCreate(CANReceiveTask, "CANRecv", 256, NULL, 5, NULL);
  // create task for writing test message with CAN (DISABLED)
  // xTaskCreate([](void *param) {
  //   CAN_message_t can_msg;
  //   can_msg.id = 0x11;
  //   can_msg.len = 8;
  //   can_msg.buf[0] = 0xDE;
  //   can_msg.buf[1] = 0xAD;
  //   can_msg.buf[2] = 0xBE;
  //   can_msg.buf[3] = 0xEF;
  //   can_msg.buf[4] = 0x01;
  //   can_msg.buf[5] = 0x02;
  //   can_msg.buf[6] = 0x03;
  //   can_msg.buf[7] = 0x04;
  //   while (1) {
  //       bool ok = Can1.write(can_msg);
  //       xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
  //       if (ok) {
  //           Serial.println("Sent test CAN message with ID 0x11");
  //       }else {
  //           Serial.println("Sent test CAN message failed");
  //       }
  //       Serial.flush();
  //       xSemaphoreGive(serialMutex);
  //       vTaskDelay(pdMS_TO_TICKS(2000)); // 每2秒发送一次
  //   }
  // }, "CANTestTx", 256, NULL, 2, NULL);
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
        for (size_t i = 0; i < HC; i++)
        {
          heaters[i]->task();
          vTaskDelay(pdMS_TO_TICKS(5));
        }
        // heartbeat: mark that HeaterTask completed one full loop
        heaterHeartbeat++;
        /* UBaseType_t stackRemain = uxTaskGetStackHighWaterMark(NULL);
        Serial.print("HeaterTask stack remain: ");
        Serial.println(stackRemain); */
      }
 }, "HeaterTask", 512, NULL, 3, &heaterTaskHandle);
 
 /* xTaskCreate([](void *param){
  while (1)
  {
    if (Heater::isStarted() && allHeatersAtTarget()) {
        stableCount++;
        if (stableCount >= stableThreshold&&status_sys!=2) {
            status_sys = 2; // 2: 稳定
            stableStartMs = getCurrentMicros();
            xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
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
    //         xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
    //         Serial.println("@# HWT 1");
    //         xSemaphoreGive(serialMutex);
    //     } else {
    //         xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
    //         Serial.print("Heating stable for ");
    //         Serial.print(elapsedSeconds);
    //         Serial.print(" seconds.");
    //         xSemaphoreGive(serialMutex);
    //     }

    // }
     vTaskDelay(pdMS_TO_TICKS(100));
   }
 },"constantCheck",256,NULL,2,NULL); */

xTaskCreate([](void *param) {
    while (1){
      xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
      loop_count++;
    //  if(loop_count%10==0)
    //   {
      Serial.print("loop_count: ");
      Serial.println(loop_count);
      for (size_t i = 0; i < HC; i++)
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

  // Monitor task: check HeaterTask heartbeat and stack remaining
  xTaskCreate([](void *param){
    uint32_t lastHeartbeat = heaterHeartbeat;
    uint32_t staleCount = 0;
    while (1) {
      vTaskDelay(pdMS_TO_TICKS(1000)); // 每1秒检查一次

      // 心跳检查
      if (heaterHeartbeat == lastHeartbeat) {
        staleCount++;
        if ((staleCount * 1000) >= HEATER_HEARTBEAT_TIMEOUT_MS) {
          if (serialMutex) {
            xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
            Serial.println("Monitor: HeaterTask heartbeat STALLED");
            Serial.flush();
            xSemaphoreGive(serialMutex);
          }
          // 可在此触发系统重启或看门狗
        }
      } else {
        lastHeartbeat = heaterHeartbeat;
        staleCount = 0;
      }

      // 堆栈与任务状态检查
      if (heaterTaskHandle != NULL) {
        UBaseType_t stackRem = uxTaskGetStackHighWaterMark(heaterTaskHandle);
        if (stackRem < HEATER_STACK_WARN_THRESHOLD) {
          if (serialMutex) {
            xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
            Serial.print("Monitor: HeaterTask low stack remain=");
            Serial.println(stackRem);
            Serial.flush();
            xSemaphoreGive(serialMutex);
          }
        }
        eTaskState state = eTaskGetState(heaterTaskHandle);
        if (serialMutex) {
          xSemaphoreTake(serialMutex, pdMS_TO_TICKS(200));
          Serial.print("Monitor: HeaterTask state=");
          Serial.println((int)state);
          // print heartbeat value for visibility
          Serial.print("Monitor: heaterHeartbeat=");
          Serial.println(heaterHeartbeat);
          Serial.flush();
          xSemaphoreGive(serialMutex);
        }
      }
    }
  }, "MonitorTask", 256, NULL, 2, NULL);
  //start task scheduling
  vTaskStartScheduler();
}

void loop() {
  //scmds.ReadSerial(); // 读取并处理串口命令
}
