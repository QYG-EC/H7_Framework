/**
 * @file alg_filter_iir.cpp
 * @author zzm
 * @brief IIR滤波器
 * @version 1.1
 * @date 2026-07-31
 */

/* Includes ------------------------------------------------------------------*/

#include "alg_filter_iir.h"

#include <cmath>

/* Private macros ------------------------------------------------------------*/

/* Private types -------------------------------------------------------------*/

/* Private variables ---------------------------------------------------------*/

/* Private function declarations ---------------------------------------------*/

/* Function prototypes -------------------------------------------------------*/

/**
 * @brief 初始化一阶IIR低通滤波器
 *
 * @param __Cutoff_Frequency 截止频率, Hz
 * @param __Sampling_Frequency 采样频率, Hz
 * 匹配极点指数平滑系数（\f$f_c\f$ 限幅至 \f$[0,\ f_s/2]\f$）：
 * \f[
 * \alpha = 1 - \exp\!\left(-\frac{2\pi f_c}{f_s}\right) \in [0, 1]
 * \f]
 *
 */
void Class_Filter_IIR_First_Order::Init(
    const float &__Cutoff_Frequency,
    const float &__Sampling_Frequency)
{
    if (Basic_Math_Is_Invalid_Float(__Cutoff_Frequency) || Basic_Math_Is_Invalid_Float(__Sampling_Frequency) ||
        __Cutoff_Frequency <= 0.0f || __Sampling_Frequency <= 0.0f)
    {
        // 参数无效时旁路滤波器, 避免产生NaN或冻结输出。
        Alpha = 1.0f;
    }
    else
    {
        const float cutoff_frequency = Basic_Math_Constrain(
            __Cutoff_Frequency,
            0.0f,
            __Sampling_Frequency / 2.0f);

        Alpha = 1.0f - std::exp(
                           -2.0f * PI * cutoff_frequency /
                           __Sampling_Frequency);
        Alpha = Basic_Math_Constrain(Alpha, 0.0f, 1.0f);
    }

    Now = 0.0f;
    Out = 0.0f;
    Initialized_Flag = false;
}

/**
 * @brief 执行一次一阶IIR低通滤波
 *
 * \f[
 * y[k] = y[k-1] + \alpha\bigl(x[k] - y[k-1]\bigr)
 * \f]
 */
void Class_Filter_IIR_First_Order::TIM_Calculate_PeriodElapsedCallback()
{
    if (!Initialized_Flag)
    {
        return;
    }

    Out += Alpha * (Now - Out);
}

/**
 * @brief 初始化二阶IIR陷波滤波器
 *
 * @param __Center_Frequency 陷波中心频率, Hz
 * @param __Sampling_Frequency 采样频率, Hz
 * @param __Quality_Factor 品质因数Q
 * 设 \f$\omega_0 = 2\pi f_0 / f_s\f$、\f$\alpha = \sin\omega_0 / (2Q)\f$、\f$a_0 = 1 + \alpha\f$：
 * \f[
 * b_0 = b_2 = \frac{1}{a_0}, \qquad
 * b_1 = a_1 = \frac{-2\cos\omega_0}{a_0}, \qquad
 * a_2 = \frac{1 - \alpha}{a_0}
 * \f]
 *
 */
void Class_Filter_IIR_Second_Order_Notch::Init(
    const float &__Center_Frequency,
    const float &__Sampling_Frequency,
    const float &__Quality_Factor)
{
    B_0 = 1.0f;
    B_1 = 0.0f;
    B_2 = 0.0f;
    A_1 = 0.0f;
    A_2 = 0.0f;

    const bool parameter_valid =
        !Basic_Math_Is_Invalid_Float(__Center_Frequency) &&
        !Basic_Math_Is_Invalid_Float(__Sampling_Frequency) &&
        !Basic_Math_Is_Invalid_Float(__Quality_Factor) &&
        __Center_Frequency > 0.0f &&
        __Sampling_Frequency > 0.0f &&
        __Center_Frequency < __Sampling_Frequency / 2.0f &&
        __Quality_Factor > 0.0f;

    if (parameter_valid)
    {
        const float angular_frequency =
            2.0f * PI * __Center_Frequency / __Sampling_Frequency;
        const float cosine = std::cos(angular_frequency);
        const float alpha =
            std::sin(angular_frequency) / (2.0f * __Quality_Factor);
        const float inverse_a_0 = 1.0f / (1.0f + alpha);

        B_0 = inverse_a_0;
        B_1 = -2.0f * cosine * inverse_a_0;
        B_2 = inverse_a_0;
        A_1 = B_1;
        A_2 = (1.0f - alpha) * inverse_a_0;
    }

    Now = 0.0f;
    Input_1 = 0.0f;
    Input_2 = 0.0f;
    Output_1 = 0.0f;
    Output_2 = 0.0f;
    Out = 0.0f;
    Initialized_Flag = false;
}

/**
 * @brief 执行一次二阶IIR陷波滤波
 *
 * \f[
 * y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]
 * \f]
 */
void Class_Filter_IIR_Second_Order_Notch::TIM_Calculate_PeriodElapsedCallback()
{
    if (!Initialized_Flag)
    {
        return;
    }

    const float output = B_0 * Now + B_1 * Input_1 + B_2 * Input_2 -
                         A_1 * Output_1 - A_2 * Output_2;

    if (Basic_Math_Is_Invalid_Float(output))
    {
        Reset(Now);
        return;
    }

    Input_2 = Input_1;
    Input_1 = Now;
    Output_2 = Output_1;
    Output_1 = output;
    Out = output;
}

/**
 * @brief 初始化二阶IIR低通滤波器
 *
 * @param __Cutoff_Frequency 截止频率, Hz
 * @param __Sampling_Frequency 采样频率, Hz
 * @param __Quality_Factor 品质因数Q
 * 设 \f$\omega_0 = 2\pi f_c / f_s\f$、\f$\alpha = \sin\omega_0 / (2Q)\f$、\f$a_0 = 1 + \alpha\f$，
 * 采用半角恒等式 \f$1 - \cos\omega_0 = 2\sin^2(\omega_0/2)\f$ 避免小角相消：
 * \f[
 * b_0 = b_2 = \frac{\sin^2(\omega_0/2)}{a_0}, \qquad
 * b_1 = \frac{2\sin^2(\omega_0/2)}{a_0}, \qquad
 * a_1 = \frac{-2\cos\omega_0}{a_0}, \qquad
 * a_2 = \frac{1 - \alpha}{a_0}
 * \f]
 *
 */
void Class_Filter_IIR_Second_Order_Low_Pass::Init(
    const float &__Cutoff_Frequency,
    const float &__Sampling_Frequency,
    const float &__Quality_Factor)
{
    B_0 = 1.0;
    B_1 = 0.0;
    B_2 = 0.0;
    A_1 = 0.0;
    A_2 = 0.0;

    const bool parameter_valid =
        !Basic_Math_Is_Invalid_Float(__Cutoff_Frequency) &&
        !Basic_Math_Is_Invalid_Float(__Sampling_Frequency) &&
        !Basic_Math_Is_Invalid_Float(__Quality_Factor) &&
        __Cutoff_Frequency > 0.0f &&
        __Sampling_Frequency > 0.0f &&
        __Cutoff_Frequency < __Sampling_Frequency / 2.0f &&
        __Quality_Factor > 0.0f;

    if (parameter_valid)
    {
        const double angular_frequency =
            2.0 * 3.14159265358979323846 * static_cast<double>(__Cutoff_Frequency) /
            static_cast<double>(__Sampling_Frequency);
        const double half_sin = std::sin(0.5 * angular_frequency);
        const double numerator = 2.0 * half_sin * half_sin;
        const double alpha =
            std::sin(angular_frequency) / (2.0 * static_cast<double>(__Quality_Factor));
        const double inverse_a_0 = 1.0 / (1.0 + alpha);

        const double b_0 = 0.5 * numerator * inverse_a_0;
        const double b_1 = numerator * inverse_a_0;
        const double a_1 = -2.0 * (1.0 - numerator) * inverse_a_0;
        const double a_2 = (1.0 - alpha) * inverse_a_0;
        const double b_sum = 2.0 * b_0 + b_1;
        const double denom_sum = 1.0 + a_1 + a_2;

        // 防止极低截止频率导致 1 + A_1 + A_2 下溢为零而产生单位极点。
        if (std::isfinite(b_0) && std::isfinite(a_1) && std::isfinite(a_2) &&
            b_0 > 0.0 && denom_sum > 0.0 &&
            std::fabs(b_sum - denom_sum) <= 1.0e-3 * b_sum)
        {
            B_0 = b_0;
            B_1 = b_1;
            B_2 = b_0;
            A_1 = a_1;
            A_2 = a_2;
        }
    }

    Now = 0.0f;
    Input_1 = 0.0;
    Input_2 = 0.0;
    Output_1 = 0.0;
    Output_2 = 0.0;
    Out = 0.0f;
    Initialized_Flag = false;
}

/**
 * @brief 执行一次二阶IIR低通滤波
 *
 * \f[
 * y[k] = b_0 x[k] + b_1 x[k-1] + b_2 x[k-2] - a_1 y[k-1] - a_2 y[k-2]
 * \f]
 */
void Class_Filter_IIR_Second_Order_Low_Pass::TIM_Calculate_PeriodElapsedCallback()
{
    if (!Initialized_Flag)
    {
        return;
    }

    const double input = static_cast<double>(Now);
    const double output = B_0 * input + B_1 * Input_1 + B_2 * Input_2 -
                          A_1 * Output_1 - A_2 * Output_2;
    const float output_f32 = static_cast<float>(output);

    if (!std::isfinite(output) || Basic_Math_Is_Invalid_Float(output_f32))
    {
        Reset(Now);
        return;
    }

    Input_2 = Input_1;
    Input_1 = input;
    Output_2 = Output_1;
    Output_1 = output;
    Out = output_f32;
}
