/**
 * @file alg_rls.h
 * @brief 定长递推最小二乘辨识
 */

#ifndef __ALG_RLS_H
#define __ALG_RLS_H

#include <stdint.h>
#include <stddef.h>

#define RLS_MAX_DIMENSION 6

class Class_RLS
{
public:
    bool Init(uint8_t dimension, float forgetting_factor, float initial_covariance,
              const float *initial_parameters = NULL);
    bool Update(const float *features, float measurement);
    /**
     * @brief 标量观测的 SIFt-RLS 更新，仅在本帧特征提供信息的方向遗忘。
     * @note P0 * ||phi||^2 小于 1 - lambda 时只执行测量更新，以免微弱输入持续放大方差。
     *       P0 为初始协方差标量。lambda = 1 时与 Update 相同。
     * @see https://arxiv.org/abs/2404.10844
     */
    bool Update_Directional(const float *features, float measurement);
    void Reset();
    bool Get_Parameters(float *out, uint8_t capacity) const;
    float Get_Parameter(uint8_t index) const;
    uint8_t Get_Dimension() const;
    bool Get_Initialized_Flag() const;

protected:
    double Parameters[RLS_MAX_DIMENSION] = {};
    double Initial_Parameters[RLS_MAX_DIMENSION] = {};
    double Covariance[RLS_MAX_DIMENSION][RLS_MAX_DIMENSION] = {};
    double Initial_Covariance = 0.0;
    double Forgetting_Factor = 1.0;
    uint8_t Dimension = 0;
    bool Initialized_Flag = false;

private:
    bool Update_Sample(const float *features, float measurement, bool directional);
};

#endif
