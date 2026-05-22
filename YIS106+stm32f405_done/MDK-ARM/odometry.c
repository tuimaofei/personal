#include "odometry.h"
#include <string.h>
#include <math.h>

/************************** 内部宏定义（外部完全不可见） **************************/
#define DEG_TO_RAD 0.0174532925f
#define RAD_TO_DEG 57.2957795f

/************************** 内部数据结构（外部完全不可见） **************************/
typedef struct {
    float q0; // w
    float q1; // x
    float q2; // y
    float q3; // z
} Quaternion;

typedef struct {
    uint8_t state[3];
    uint16_t cnt_static[3];
    uint16_t cnt_motion[3];
} StaticDetector;

typedef struct {
    Quaternion q;
    float pitch;
    float roll;
    float yaw;
    bool init_done;
    uint8_t is_stationary;
    uint32_t stationary_time;
    StaticDetector static_detector;
} AttitudeState;

typedef struct {
    float q_lpf[4];
    float acc_lpf[3];
    float vel_lpf[3];
    
    float linear_acc_prev[3];
    float velocity_prev[3];
    float position_prev[3];
    
    float velocity_body[3];
    float velocity_nav[3];
    float position_body[3];
    float position_nav[3];
    
    uint32_t last_tick;
    float dt;
    
    float vel_drift[3];
} OdometryState;

// 完整的内部里程计状态结构体
struct Internal_IMU_Odometry {
    AttitudeState attitude;
    OdometryState odometry;
    bool data_updated;
};

/************************** 内部函数声明（外部完全不可见） **************************/
static float inv_sqrt(float x);
static void calc_gravity_vector(const float q[4], float g[3]);
static void reset_static_axis_vel(AttitudeState* att, OdometryState* odo, const float acc_raw[3]);
static uint8_t is_static(AttitudeState* att, const float acc_raw[3]);
static void body_to_nav(const Quaternion* q, const float body[3], float nav[3]);
static void nav_to_body(const Quaternion* q, const float nav[3], float body[3]);

/************************** 工具宏：不透明句柄转换 **************************/
#define GET_INTERNAL(odo) ((struct Internal_IMU_Odometry*)(odo))

/************************** 对外API实现 **************************/
void IMU_Odometry_Init(IMU_Odometry* odo)
{
    if (odo == NULL) {
        return;
    }
    
    struct Internal_IMU_Odometry* internal = GET_INTERNAL(odo);
    
    // 清零所有状态
    memset(internal, 0, sizeof(struct Internal_IMU_Odometry));
    
    // 初始化姿态
    internal->attitude.init_done = false;
    internal->attitude.is_stationary = 0;
    internal->attitude.stationary_time = 0;
    internal->attitude.q.q0 = 1.0f;
    internal->attitude.q.q1 = 0.0f;
    internal->attitude.q.q2 = 0.0f;
    internal->attitude.q.q3 = 0.0f;
    internal->attitude.pitch = 0.0f;
    internal->attitude.roll = 0.0f;
    internal->attitude.yaw = 0.0f;
    
    // 初始化静止检测状态机
    memset(&internal->attitude.static_detector, 0, sizeof(StaticDetector));
    
    // 初始化四元数低通滤波
    internal->odometry.q_lpf[0] = 1.0f;
    internal->odometry.q_lpf[1] = 0.0f;
    internal->odometry.q_lpf[2] = 0.0f;
    internal->odometry.q_lpf[3] = 0.0f;
    
    // 初始化时间
    internal->odometry.last_tick = 0;
    internal->odometry.dt = 0.001f;
    
    // 初始化数据更新标志
    internal->data_updated = false;
}

void IMU_Odometry_Reset(IMU_Odometry* odo)
{
    if (odo == NULL) {
        return;
    }
    
    struct Internal_IMU_Odometry* internal = GET_INTERNAL(odo);
    AttitudeState* att = &internal->attitude;
    OdometryState* state = &internal->odometry;
    
    // 重置静止检测状态机
    memset(&att->static_detector, 0, sizeof(StaticDetector));
    att->is_stationary = 0;
    att->stationary_time = 0;
    
    // 重置位置和速度
    memset(state->velocity_body, 0, sizeof(state->velocity_body));
    memset(state->velocity_nav, 0, sizeof(state->velocity_nav));
    memset(state->position_body, 0, sizeof(state->position_body));
    memset(state->position_nav, 0, sizeof(state->position_nav));
    memset(state->linear_acc_prev, 0, sizeof(state->linear_acc_prev));
    memset(state->velocity_prev, 0, sizeof(state->velocity_prev));
    memset(state->position_prev, 0, sizeof(state->position_prev));
    memset(state->vel_drift, 0, sizeof(state->vel_drift));
    
    // 重置时间
    state->last_tick = 0;
    
    // 标记数据已更新
    internal->data_updated = true;
}

void IMU_Odometry_Update(IMU_Odometry* odo, 
                         const float accel[3], 
                         const float gyro[3], 
                         const float quat[4], 
                         uint32_t timestamp)
{
    if (!odo || !accel || !gyro || !quat) {
        return;
    }

    struct Internal_IMU_Odometry* internal = GET_INTERNAL(odo);
    AttitudeState* att = &internal->attitude;
    OdometryState* state = &internal->odometry;

    // 1. 更新姿态数据
    att->q.q0 = quat[0];
    att->q.q1 = quat[1];
    att->q.q2 = quat[2];
    att->q.q3 = quat[3];
    
    // 从四元数计算欧拉角
    att->pitch = asinf(-2.0f * (quat[1]*quat[3] - quat[0]*quat[2]));
    att->roll = atan2f(2.0f * (quat[0]*quat[1] + quat[2]*quat[3]), 
                       quat[0]*quat[0] - quat[1]*quat[1] - quat[2]*quat[2] + quat[3]*quat[3]);
    att->yaw = atan2f(2.0f * (quat[1]*quat[2] + quat[0]*quat[3]), 
                      quat[0]*quat[0] + quat[1]*quat[1] - quat[2]*quat[2] - quat[3]*quat[3]);
    
    att->init_done = true;

    // 2. 计算时间间隔
    if (state->last_tick == 0) {
        state->last_tick = timestamp;
        return; // 第一次调用只记录时间
    }
    
    state->dt = (timestamp - state->last_tick) / 1000.0f;
    state->last_tick = timestamp;
    
    if (state->dt <= 0.0f || state->dt > 0.1f) {
        state->dt = 0.001f;
    }

    // 3. 四元数低通滤波 + 强制归一化
    state->q_lpf[0] = state->q_lpf[0] * (1.0f - ODOMETRY_Q_LPF_ALPHA) + att->q.q0 * ODOMETRY_Q_LPF_ALPHA;
    state->q_lpf[1] = state->q_lpf[1] * (1.0f - ODOMETRY_Q_LPF_ALPHA) + att->q.q1 * ODOMETRY_Q_LPF_ALPHA;
    state->q_lpf[2] = state->q_lpf[2] * (1.0f - ODOMETRY_Q_LPF_ALPHA) + att->q.q2 * ODOMETRY_Q_LPF_ALPHA;
    state->q_lpf[3] = state->q_lpf[3] * (1.0f - ODOMETRY_Q_LPF_ALPHA) + att->q.q3 * ODOMETRY_Q_LPF_ALPHA;

    const float q_norm_sq = state->q_lpf[0]*state->q_lpf[0] + state->q_lpf[1]*state->q_lpf[1] +
                            state->q_lpf[2]*state->q_lpf[2] + state->q_lpf[3]*state->q_lpf[3];
    const float q_norm = inv_sqrt(q_norm_sq);
    state->q_lpf[0] *= q_norm;
    state->q_lpf[1] *= q_norm;
    state->q_lpf[2] *= q_norm;
    state->q_lpf[3] *= q_norm;

    // 4. 计算重力分量并补偿
    float g_body[3];
    calc_gravity_vector(state->q_lpf, g_body);

    float linear_acc_body[3];
    linear_acc_body[0] = accel[0] + g_body[0] * ODOMETRY_GRAVITY;
    linear_acc_body[1] = accel[1] + g_body[1] * ODOMETRY_GRAVITY;
    linear_acc_body[2] = accel[2] + g_body[2] * ODOMETRY_GRAVITY - 0.03f;

    // 5. 线性加速度低通滤波
    state->acc_lpf[0] = state->acc_lpf[0] * (1.0f - ODOMETRY_ACC_LPF_ALPHA) + linear_acc_body[0] * ODOMETRY_ACC_LPF_ALPHA;
    state->acc_lpf[1] = state->acc_lpf[1] * (1.0f - ODOMETRY_ACC_LPF_ALPHA) + linear_acc_body[1] * ODOMETRY_ACC_LPF_ALPHA;
    state->acc_lpf[2] = state->acc_lpf[2] * (1.0f - ODOMETRY_ACC_LPF_ALPHA) + linear_acc_body[2] * ODOMETRY_ACC_LPF_ALPHA;

    // 6. 静止检测与速度清零
    reset_static_axis_vel(att, state, state->acc_lpf);

    // 7. 机体坐标系转导航坐标系
    Quaternion q_filtered = {
        .q0 = state->q_lpf[0],
        .q1 = state->q_lpf[1],
        .q2 = state->q_lpf[2],
        .q3 = state->q_lpf[3]
    };
    
    float linear_acc_nav[3];
    body_to_nav(&q_filtered, state->acc_lpf, linear_acc_nav);
    
    // 转换单位：g → cm/s2
    linear_acc_nav[0] *= ODOMETRY_M_S2_TO_CM_S2;
    linear_acc_nav[1] *= ODOMETRY_M_S2_TO_CM_S2;
    linear_acc_nav[2] *= ODOMETRY_M_S2_TO_CM_S2;

    // 8. 梯形积分计算速度
    state->velocity_nav[0] += (linear_acc_nav[0] + state->linear_acc_prev[0]) * 0.5f * state->dt;
    state->velocity_nav[1] += (linear_acc_nav[1] + state->linear_acc_prev[1]) * 0.5f * state->dt;
    state->velocity_nav[2] += (linear_acc_nav[2] + state->linear_acc_prev[2]) * 0.5f * state->dt;

    // 9. 速度漂移补偿
    state->velocity_nav[0] -= state->vel_drift[0] * state->dt;
    state->velocity_nav[1] -= state->vel_drift[1] * state->dt;
    state->velocity_nav[2] -= state->vel_drift[2] * state->dt;

    // 10. 梯形积分计算位置
    state->position_nav[0] += (state->velocity_nav[0] + state->velocity_prev[0]) * 0.5f * state->dt;
    state->position_nav[1] += (state->velocity_nav[1] + state->velocity_prev[1]) * 0.5f * state->dt;
    state->position_nav[2] += (state->velocity_nav[2] + state->velocity_prev[2]) * 0.5f * state->dt;

    // 11. 同步更新机体坐标系数据
    nav_to_body(&q_filtered, state->velocity_nav, state->velocity_body);
    nav_to_body(&q_filtered, state->position_nav, state->position_body);

    // 12. 保存历史值
    memcpy(state->linear_acc_prev, linear_acc_nav, sizeof(linear_acc_nav));
    memcpy(state->velocity_prev, state->velocity_nav, sizeof(state->velocity_nav));
    memcpy(state->position_prev, state->position_nav, sizeof(state->position_nav));

    // 13. 标记有新数据
    internal->data_updated = true;
}

bool IMU_Odometry_GetOutput(IMU_Odometry* odo, IMU_Odometry_Output* output)
{
    if (!odo || !output) {
        return false;
    }
    
    struct Internal_IMU_Odometry* internal = GET_INTERNAL(odo);
    
    if (!internal->data_updated) {
        return false;
    }
    
    // 原子复制：只复制外部需要的最终结果
    output->position[0] = internal->odometry.position_nav[0];
    output->position[1] = internal->odometry.position_nav[1];
    output->position[2] = internal->odometry.position_nav[2];
    
    output->velocity[0] = internal->odometry.velocity_nav[0];
    output->velocity[1] = internal->odometry.velocity_nav[1];
    output->velocity[2] = internal->odometry.velocity_nav[2];
    
    output->pitch = internal->attitude.pitch;
    output->roll = internal->attitude.roll;
    output->yaw = internal->attitude.yaw;
    
    output->is_stationary = (internal->attitude.is_stationary == 0x07); // 三轴都静止
    output->init_done = internal->attitude.init_done;
    
    // 清除更新标志
    internal->data_updated = false;
    
    return true;
}

/************************** 内部函数实现（外部完全不可见） **************************/
static float inv_sqrt(float x)
{
    float x2 = x * 0.5f;
    float y = x;
    int32_t i;
    memcpy(&i, &y, sizeof(i));
    i = 0x5f3759df - (i >> 1);
    memcpy(&y, &i, sizeof(y));
    y = y * (1.5f - (x2 * y * y));
    return y;
}

static void calc_gravity_vector(const float q[4], float g[3])
{
    const float q0 = q[0], q1 = q[1], q2 = q[2], q3 = q[3];
    
    g[0] = -2.0f * (q1*q3 - q0*q2);
    g[1] = -2.0f * (q0*q1 + q2*q3);
    g[2] = -(q0*q0 - q1*q1 - q2*q2 + q3*q3);
    
    const float g_norm_sq = g[0]*g[0] + g[1]*g[1] + g[2]*g[2];
    const float g_norm = inv_sqrt(g_norm_sq);
    g[0] *= g_norm;
    g[1] *= g_norm;
    g[2] *= g_norm;
}

static uint8_t is_static(AttitudeState* att, const float acc_raw[3])
{
    uint8_t curr_static_x = (fabsf(acc_raw[0]) < ODOMETRY_STATIC_ACC_THRESH) ? 1 : 0;
    uint8_t curr_static_y = (fabsf(acc_raw[1]) < ODOMETRY_STATIC_ACC_THRESH) ? 1 : 0;
    uint8_t curr_static_z = (fabsf(acc_raw[2]) < ODOMETRY_STATIC_ACC_THRESH) ? 1 : 0;

    uint8_t* state = att->static_detector.state;
    uint16_t* cnt_static = att->static_detector.cnt_static;
    uint16_t* cnt_motion = att->static_detector.cnt_motion;

    // X轴状态机
    if(curr_static_x) {
        cnt_static[0]++; cnt_motion[0] = 0;
        if(cnt_static[0] >= ODOMETRY_CONTINUOUS_STATIC_CNT) state[0] = 1;
    } else {
        cnt_motion[0]++; cnt_static[0] = 0;
        if(cnt_motion[0] >= ODOMETRY_CONTINUOUS_MOTION_CNT) state[0] = 0;
    }

    // Y轴状态机
    if(curr_static_y) {
        cnt_static[1]++; cnt_motion[1] = 0;
        if(cnt_static[1] >= ODOMETRY_CONTINUOUS_STATIC_CNT) state[1] = 1;
    } else {
        cnt_motion[1]++; cnt_static[1] = 0;
        if(cnt_motion[1] >= ODOMETRY_CONTINUOUS_MOTION_CNT) state[1] = 0;
    }

    // Z轴状态机
    if(curr_static_z) {
        cnt_static[2]++; cnt_motion[2] = 0;
        if(cnt_static[2] >= ODOMETRY_CONTINUOUS_STATIC_CNT) state[2] = 1;
    } else {
        cnt_motion[2]++; cnt_static[2] = 0;
        if(cnt_motion[2] >= ODOMETRY_CONTINUOUS_MOTION_CNT) state[2] = 0;
    }

    return (state[0] << 0) | (state[1] << 1) | (state[2] << 2);
}

static void reset_static_axis_vel(AttitudeState* att, OdometryState* odo, const float acc_raw[3])
{
    att->is_stationary = is_static(att, acc_raw);
    uint8_t x_sta = (att->is_stationary & 0x01);
    uint8_t y_sta = (att->is_stationary & 0x02) >> 1;
    uint8_t z_sta = (att->is_stationary & 0x04) >> 2;

    if (x_sta) {
        odo->velocity_body[0] = 0.0f;
        odo->velocity_nav[0]  = 0.0f;
        odo->linear_acc_prev[0] = 0.0f;
        odo->velocity_prev[0]  = 0.0f;
    }

    if (y_sta) {
        odo->velocity_body[1] = 0.0f;
        odo->velocity_nav[1]  = 0.0f;
        odo->linear_acc_prev[1] = 0.0f;
        odo->velocity_prev[1]  = 0.0f;
    }

    if (z_sta) {
        odo->velocity_body[2] = 0.0f;
        odo->velocity_nav[2]  = 0.0f;
        odo->linear_acc_prev[2] = 0.0f;
        odo->velocity_prev[2]  = 0.0f;
    }
}

static void body_to_nav(const Quaternion* q, const float body[3], float nav[3])
{
    const float q0 = q->q0, q1 = q->q1, q2 = q->q2, q3 = q->q3;
    
    nav[0] = (q0*q0 + q1*q1 - q2*q2 - q3*q3) * body[0] +
             (2*q1*q2 - 2*q0*q3) * body[1] +
             (2*q1*q3 + 2*q0*q2) * body[2];
             
    nav[1] = (2*q1*q2 + 2*q0*q3) * body[0] +
             (q0*q0 - q1*q1 + q2*q2 - q3*q3) * body[1] +
             (2*q2*q3 - 2*q0*q1) * body[2];
             
    nav[2] = (2*q1*q3 - 2*q0*q2) * body[0] +
             (2*q2*q3 + 2*q0*q1) * body[1] +
             (q0*q0 - q1*q1 - q2*q2 + q3*q3) * body[2];
}

static void nav_to_body(const Quaternion* q, const float nav[3], float body[3])
{
    const float q0 = q->q0, q1 = q->q1, q2 = q->q2, q3 = q->q3;
    
    body[0] = (q0*q0 + q1*q1 - q2*q2 - q3*q3) * nav[0] +
              (2*q1*q2 + 2*q0*q3) * nav[1] +
              (2*q1*q3 - 2*q0*q2) * nav[2];
              
    body[1] = (2*q1*q2 - 2*q0*q3) * nav[0] +
              (q0*q0 - q1*q1 + q2*q2 - q3*q3) * nav[1] +
              (2*q2*q3 + 2*q0*q1) * nav[2];
              
    body[2] = (2*q1*q3 + 2*q0*q2) * nav[0] +
              (2*q2*q3 - 2*q0*q1) * nav[1] +
              (q0*q0 - q1*q1 - q2*q2 + q3*q3) * nav[2];
}
