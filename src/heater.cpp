#include <Arduino.h>
#include "common.h"
#include "heater.h"

double Heater::targetPoint_ = -999.0;
bool Heater::started_ = false;
Heater* Heater::heaters_[4] = {nullptr, nullptr, nullptr, nullptr};
double Heater::kp_ = 1.2;
double Heater::ki_ = 0.6;
double Heater::kd_ = 6;
double Heater::upThreshold_ = 0.3;
double Heater::downThreshold_ = 0.35;
SemaphoreHandle_t Heater::max31865Mutex=xSemaphoreCreateMutex();

void Heater::begin() {
    /* pinMode(switch_pin_, OUTPUT);

    #ifdef V1
    analogWrite(switch_pin_, 0);
    #endif

    #ifdef V2
    analogWrite(switch_pin_, 255);
    #endif */
    // Initialize the MAX31865 sensor
    max31865.begin(MAX31865_2WIRE);
    //max31865.autoConvert(true); // Enable auto conversion
    //delay(2000);

    pid.SetMode(AUTOMATIC);
    pid.SetSampleTime(50);
}
void Heater::task() {
    xSemaphoreTake(max31865Mutex, portMAX_DELAY);
    //while(1){
        uint8_t fault = max31865.readFault();
        if(fault){
            max31865.clearFault();
            #ifdef DEBUG
            Serial.print(label_);
            Serial.print(" MAX31865 Fault: ");
            Serial.println(fault, HEX);
            #endif
        }else{
            resistance_ = max31865.readRTD()*RREF/32768;
            temperature_=max31865.temperature(RNOMINAL, RREF);
            //计算input_
            /* double input=0;
            for(size_t i=0;i<4;i++){
                if(heaters_[i]->temperature_==-999.0){
                    input=temperature_;
                    break;
                }
                input+=heaters_[i]==this?0.4*temperature_:0.2*heaters_[i]->getTemperature();
            }
            input_ = input; */
            input_ = temperature_;
            if(DEBUG==1){
                Serial.print(label_);
                Serial.print(" Temperature: ");
                Serial.println(temperature_);
            }else if (DEBUG==2)
            {
                if(temperature_>32.5||temperature_<30.0)
                {
                    Serial.print(label_);
                    Serial.print(" Temperature: ");
                    Serial.println(temperature_);
                }
            }
            xSemaphoreGive(max31865Mutex);
            if(started_){
                /* if ((output_ >= 255 && temperature_ > targetPoint_) || (output_ <= 0 && temperature_ < targetPoint_)) {
                    //已经全关了，温度高于目标，禁用积分
                    //已经全开了，温度低于目标，禁用积分
                    pid.SetTunings(kp_, 0, kd_); // 禁用积分
                }else {
                    pid.SetTunings(kp_, ki_, kd_); // 恢复积分
                } */
                //output_=255;
                /* Serial.print("target:");
                Serial.println(targetPoint_);
                Serial.flush(); */
                if(targetPoint_-temperature_>downThreshold_){
                    output_ = 0;
                }else if (temperature_-targetPoint_ >= upThreshold_) {
                    output_ = 255; // 超温立即断电
                    //pid.SetTunings(kp_, 0, kd_); // 禁用积分
                } else {
                    pid.SetTunings(kp_, ki_, kd_); // 恢复积分
                    pid.Compute(); // 计算 PID 输出
                    output_ = constrain(255-output_, 0, 255); // 限制输出范围
                }
                /* if(fabs(targetPoint_ - temperature_) < 0.5){
                    output_ = constrain(output_, 127, 255);
                }else{
                    
                } */
                analogWrite(switch_pin_, output_);
            }
        }
    //}
}

void Heater::off() {
    output_ = 255;
    analogWrite(switch_pin_, output_);
    //digitalWrite(switch_pin_, HIGH);
}
