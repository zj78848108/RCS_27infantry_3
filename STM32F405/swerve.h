#pragma once

class Motor;

void swerve_init();
void swerve_update();

struct SWERVE
{
    Motor* motor = nullptr; // 本组舵向电机

    float vx = 0.0f;
    float vy = 0.0f;
    float setpos = 0.0f;    // 舵向目标，编码器计数
    float zero_ecd = 0.0f;

    float CalculateSpeed() const; // 返回本组驱动轮目标速度

    float CalculateTargetEcd() const;//返回舵向电机目标角度
};