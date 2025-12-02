#ifndef ZJD_HEATER_H
#define ZJD_HEATER_H
#include <Arduino.h>
#include <Adafruit_MAX31865.h>
#include <PID_v1.h>
#include <STM32FreeRTOS.h>
#include "common.h"
// PT1000的标称电阻值(1000欧姆)
#define RREF      4300.0  // 参考电阻值，根据你的实际电路修改
#define RNOMINAL  1000.0  // PT1000在0°C时的电阻值

class Heater {
private:
    Adafruit_MAX31865 max31865;
    const int8_t switch_pin_; // Pin for controlling the heater
    const int8_t cs_pin_;  //Chip select pin for MAX31865

    const uint8_t id_;
    const String label_;

    double temperature_=-999.0;
    double input_=-999.0;
    double output_=-1;
    static double targetPoint_;
    bool started_; //是否开启控温

    static SemaphoreHandle_t max31865Mutex;
    static double kp_, ki_, kd_,upThreshold_,downThreshold_;

    static Heater* heaters_[HC];

    PID pid;

    //disable copy
    Heater(const Heater&) = delete;
    Heater& operator=(const Heater&) = delete;

public:
    float resistance_=0;
    Heater(const int8_t cs_pin,const int8_t switch_pin,const uint8_t id,const String label)
        : cs_pin_(cs_pin), switch_pin_(switch_pin), id_(id), label_(label),
          max31865(cs_pin),
          pid(&input_, &output_, &targetPoint_, kp_, ki_, kd_,DIRECT) {
            
          };
    void begin();
    void task();
    void off();

    static double getTargetPoint() {
        return targetPoint_;
    }
    static void setTargetPoint(const double targetPoint) {
        targetPoint_ = targetPoint;
    }
    void setStarted(const bool started) {
        started_ = started;
    }
    bool isStarted() {
        return started_;
    }
    static void setPidParams(const double kp, const double ki, const double kd) {
        kp_ = kp;
        ki_ = ki;
        kd_ = kd;
    }

    static void setThresholds(const double upThreshold, const double downThreshold) {
        upThreshold_ = upThreshold;
        downThreshold_ = downThreshold;
    }
    uint8_t getId() const {
        return id_;
    }
    String getLabel() const {
        return label_;
    }
    double getTemperature() const {
        return temperature_;
    }

    double getOutput() const {
        return output_;
    }

    static void setHeaters(Heater* heaters[]) {
        for (int i = 0; i < HC; i++) {
            heaters_[i] = heaters[i];
        }
    }
    static void startAll() {
        for (int i = 0; i < HC; i++) {
            if (heaters_[i]) {
                heaters_[i]->setStarted(true);
            }
        }
    }
    static bool stopAll() {
        bool allStopped = true;
        for (int i = 0; i < HC; i++) {
            if (heaters_[i]) {
                heaters_[i]->off();
                if (heaters_[i]->isStarted()) {
                    allStopped = false;
                }
            }
        }
        return allStopped;
    }
};

#endif