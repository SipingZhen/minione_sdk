#include "convert.h"
#include <cmath>
#include <cstdlib>
#include <string>


// 编码后的整数限幅到 [-32765, 32765]，非有限值安全归零，超出范围时记录对应参数名。
static int16_t int16_limit(const float data, const std::string &str)
{
    if (!std::isfinite(data))
    {
        PRINT_ERROR("%s: non-finite value, clamped to 0", str.c_str());
        return 0;
    }

    if (data > 32765.0f)
    {
        PRINT_ERROR("%s: data=%.1f out of range [-32765, 32765], clamped", str.c_str(), data);
        return static_cast<int16_t>(32765);
    }

    if (data < -32765.0f)
    {
        PRINT_ERROR("%s: data=%.1f out of range [-32765, 32765], clamped", str.c_str(), data);
        return static_cast<int16_t>(-32765);
    }

    return static_cast<int16_t>(static_cast<int32_t>(data));
}

// 角度相关的控制量先换算到以圈数为基础的单位，再乘各自的协议比例。
static float conv_to_turns(const float in_data, const angle_unit_t type)
{
    switch (type)
    {
    case RADIAN_2PI:
        return in_data / MY_2PI;
    case ANGLE_360:
        return in_data / 360.0f;
    case TURNS:
        return in_data;
    default:
        PRINT_ERROR("conv_to_turns: invalid type=%d", static_cast<int>(type));
        exit(1);
        return 0.0f;
    }
}

// 将以圈数为基础的量换回 ANGLE_UNIT 所用的角度单位。
static float turns_to_conv(const float in_data, const angle_unit_t type)
{
    switch (type)
    {
    case RADIAN_2PI:
        return in_data * MY_2PI;
    case ANGLE_360:
        return in_data * 360.0f;
    case TURNS:
        return in_data;
    default:
        PRINT_ERROR("turns_to_conv: invalid type=%d", static_cast<int>(type));
        exit(1);
        return 0.0f;
    }
}


int16_t pos_float2int(float data)
{
    const float turns = conv_to_turns(data, static_cast<angle_unit_t>(ANGLE_UNIT));
    return int16_limit(turns * POS_SCALE, "pos");
}

float pos_int2float(int16_t data)
{
    const float turns = static_cast<float>(data) / POS_SCALE;
    return turns_to_conv(turns, static_cast<angle_unit_t>(ANGLE_UNIT));
}


int16_t vel_float2int(float data)
{
    const float turns = conv_to_turns(data, static_cast<angle_unit_t>(ANGLE_UNIT));
    return int16_limit(turns * VEL_SCALE, "vel");
}

float vel_int2float(int16_t data)
{
    const float turns = static_cast<float>(data) / VEL_SCALE;
    return turns_to_conv(turns, static_cast<angle_unit_t>(ANGLE_UNIT));
}


// 转矩只应用自身比例，无需换算角度单位。
int16_t tqe_float2int(float data)
{
    return int16_limit(data * TQE_SCALE, "tqe");
}

float tqe_int2float(int16_t data)
{
    return static_cast<float>(data) / TQE_SCALE;
}

int16_t acc_float2int(float data)
{
    const float turns = conv_to_turns(data, static_cast<angle_unit_t>(ANGLE_UNIT));
    return int16_limit(turns * ACC_SCALE, "acc");
}

// Kp 和 Kd 使用反向角度换算，再应用增益的协议比例。
int16_t kp_float2int(float data)
{
    const float turns = turns_to_conv(data, static_cast<angle_unit_t>(ANGLE_UNIT));
    return int16_limit(turns * PID_SCALE, "kp");
}

int16_t kd_float2int(float data)
{
    const float turns = turns_to_conv(data, static_cast<angle_unit_t>(ANGLE_UNIT));
    return int16_limit(turns * PID_SCALE, "kd");
}
