#ifndef __DM_MOTOR_DRV_H__
#define __DM_MOTOR_DRV_H__

#include <stdint.h>
#include "bsp_can.h"

#ifdef __cplusplus
extern "C" {
#endif

#define MIT_MODE   0x000U
#define POS_MODE   0x100U
#define SPD_MODE   0x200U
#define PSI_MODE   0x300U

#define KP_MIN     0.0f
#define KP_MAX     500.0f
#define KD_MIN     0.0f
#define KD_MAX     5.0f

/* 本车 DM-H3510 默认映射。单台电机有独立量程时以其 tmp 配置为准。 */
#define DM_H3510_PMAX            12.5f
#define DM_H3510_VMAX            40.0f
#define DM_H3510_TMAX            1.0f
#define DM_H3510_RATED_RPM       500.0f
#define DM_H3510_MAX_RPM         1700.0f
#define DM_H3510_MAX_MOS_TEMP_C  120.0f
#define DM_H3510_MAX_COIL_TEMP_C 100.0f

typedef enum
{
    Motor1 = 0, /* 后轮   Rear:        CAN_ID 0x01, MST_ID 0x11 */
    Motor2 = 1, /* 左前轮 Front-Left:  CAN_ID 0x02, MST_ID 0x12 */
    Motor3 = 2, /* 右前轮 Front-Right: CAN_ID 0x03, MST_ID 0x13 */
    num
} motor_num;

#define MOTOR_REAR         Motor1
#define MOTOR_FRONT_RIGHT  Motor3
#define MOTOR_FRONT_LEFT   Motor2

typedef enum
{
    mit_mode = 1,
    pos_mode = 2,
    spd_mode = 3,
    psi_mode = 4
} mode_e;

typedef enum
{
    DM_STATE_DISABLE   = 0x0,
    DM_STATE_ENABLE    = 0x1,
    DM_ERR_OVERVOLT    = 0x8,
    DM_ERR_UNDERVOLT   = 0x9,
    DM_ERR_OVERCURRENT = 0xA,
    DM_ERR_MOS_OT      = 0xB,
    DM_ERR_COIL_OT     = 0xC,
    DM_ERR_COM_LOST    = 0xD,
    DM_ERR_OVERLOAD    = 0xE
} dm_err_e;

typedef enum
{
    RID_UV_VALUE = 0,    /* 低压保护值 */
    RID_KT_VALUE = 1,    /* 扭矩系数 */
    RID_OT_VALUE = 2,    /* 过温保护值 */
    RID_OC_VALUE = 3,    /* 过流保护值 */
    RID_ACC      = 4,    /* 加速度 */
    RID_DEC      = 5,    /* 减速度 */
    RID_MAX_SPD  = 6,    /* 最大速度 */
    RID_MST_ID   = 7,    /* 反馈ID */
    RID_ESC_ID   = 8,    /* 接收ID */
    RID_TIMEOUT  = 9,    /* 超时警报时间 */
    RID_CMODE    = 10,   /* 控制模式 */
    RID_DAMP     = 11,   /* 电机粘滞系数 */
    RID_INERTIA  = 12,   /* 电机转动惯量 */
    RID_HW_VER   = 13,   /* 保留 */
    RID_SW_VER   = 14,   /* 软件版本号 */
    RID_SN       = 15,   /* 保留 */
    RID_NPP      = 16,   /* 电机极对数 */
    RID_RS       = 17,   /* 电阻 */
    RID_LS       = 18,   /* 电感 */
    RID_FLUX     = 19,   /* 磁链 */
    RID_GR       = 20,   /* 齿轮减速比 */
    RID_PMAX     = 21,   /* 位置映射范围 */
    RID_VMAX     = 22,   /* 速度映射范围 */
    RID_TMAX     = 23,   /* 扭矩映射范围 */
    RID_I_BW     = 24,   /* 电流环控制带宽 */
    RID_KP_ASR   = 25,   /* 速度环Kp */
    RID_KI_ASR   = 26,   /* 速度环Ki */
    RID_KP_APR   = 27,   /* 位置环Kp */
    RID_KI_APR   = 28,   /* 位置环Ki */
    RID_OV_VALUE = 29,   /* 过压保护值 */
    RID_GREF     = 30,   /* 齿轮力矩效率 */
    RID_DETA     = 31,   /* 速度环阻尼系数 */
    RID_V_BW     = 32,   /* 速度环滤波带宽 */
    RID_IQ_CL    = 33,   /* 电流环增强系数 */
    RID_VL_CL    = 34,   /* 速度环增强系数 */
    RID_CAN_BR   = 35,   /* CAN波特率代码 */
    RID_SUB_VER  = 36,   /* 子版本号 */
    RID_U_OFF    = 50,   /* u相偏置 */
    RID_V_OFF    = 51,   /* v相偏置 */
    RID_K1       = 52,   /* 补偿因子1 */
    RID_K2       = 53,   /* 补偿因子2 */
    RID_M_OFF    = 54,   /* 角度偏移 */
    RID_DIR      = 55,   /* 方向 */
    RID_P_M      = 80,   /* 电机位置 */
    RID_X_OUT    = 81    /* 输出轴位置 */
} rid_e;

/* 电机参数结构体 */
typedef struct
{
    uint8_t read_flag;
    uint8_t write_flag;
    uint8_t save_flag;
    uint8_t pending_reg_cmd;
    uint8_t pending_reg_id;

    float UV_Value;
    float KT_Value;
    float OT_Value;
    float OC_Value;
    float ACC;
    float DEC;
    float MAX_SPD;
    uint32_t MST_ID;
    uint32_t ESC_ID;
    uint32_t TIMEOUT;
    uint32_t cmode;
    float Damp;
    float Inertia;
    uint32_t hw_ver;
    uint32_t sw_ver;
    uint32_t SN;
    uint32_t NPP;
    float Rs;
    float Ls;
    float Flux;
    float Gr;
    float PMAX;
    float VMAX;
    float TMAX;
    float I_BW;
    float KP_ASR;
    float KI_ASR;
    float KP_APR;
    float KI_APR;
    float OV_Value;
    float GREF;
    float Deta;
    float V_BW;
    float IQ_cl;
    float VL_cl;
    uint32_t can_br;
    uint32_t sub_ver;
    float u_off;
    float v_off;
    float k1;
    float k2;
    float m_off;
    float dir;
    float p_m;
    float x_out;
    uint32_t last_reg_ack_ms;
    uint8_t last_reg_ack[8];
} esc_inf_t;

/* 电机回传信息结构体 */
typedef struct
{
    int id;
    int state;
    int p_int;
    int v_int;
    int t_int;
    int kp_int;
    int kd_int;
    float pos;
    float vel;
    float tor;
    float Kp;
    float Kd;
    float Tmos;
    float Tcoil;
    uint32_t rx_cnt;
    uint32_t last_rx_tick;
    uint8_t online;
    uint8_t after_enable; /* 本次使能请求之后收到的有效反馈 */
} motor_fbpara_t;

/* 电机参数设置结构体 */
typedef struct
{
    uint8_t mode;
    float pos_set;
    float vel_set;
    float tor_set;
    float cur_set;
    float kp_set;
    float kd_set;
} motor_ctrl_t;

typedef struct
{
    uint16_t id;
    uint16_t mst_id;
    motor_fbpara_t para;
    motor_ctrl_t ctrl;
    esc_inf_t tmp;
} motor_t;

float uint_to_float(int x_int, float x_min, float x_max, int bits);
int float_to_uint(float x_float, float x_min, float x_max, int bits);

void dm_motor_ctrl_send(hcan_t *hcan, motor_t *motor);
void dm_motor_enable(hcan_t *hcan, motor_t *motor);
void dm_motor_disable(hcan_t *hcan, motor_t *motor);
void dm_motor_clear_para(motor_t *motor);
void dm_motor_clear_err(hcan_t *hcan, motor_t *motor);
void dm_motor_save_zero(hcan_t *hcan, motor_t *motor);
void dm_motor_fbdata(motor_t *motor, uint8_t *rx_data);

uint8_t enable_motor_mode(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id);
uint8_t disable_motor_mode(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id);

/* 无效指令不发帧并返回非零，否则原样返回 CAN 入队结果。 */
uint8_t mit_ctrl(hcan_t *hcan, motor_t *motor, uint16_t motor_id,
                 float pos, float vel, float kp, float kd, float tor);
void pos_ctrl(hcan_t *hcan, uint16_t motor_id, float pos, float vel);
uint8_t spd_ctrl(hcan_t *hcan, uint16_t motor_id, float vel);
void psi_ctrl(hcan_t *hcan, uint16_t motor_id, float pos, float vel, float cur);

void save_pos_zero(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id);
void clear_err(hcan_t *hcan, uint16_t motor_id, uint16_t mode_id);

/* 返回 0 只表示成功提交 CAN 报文，寄存器操作仍须收到匹配的应答。 */
uint8_t read_motor_data(uint16_t id, uint8_t rid);
uint8_t read_motor_ctrl_fbdata(uint16_t id);
uint8_t write_motor_data(uint16_t id, uint8_t rid, uint8_t d0, uint8_t d1, uint8_t d2, uint8_t d3);
/* H3510 失能时一次保存全部寄存器，兼容参数 rid 不选择保存范围。 */
uint8_t save_motor_data(uint16_t id, uint8_t rid);

/* Hook called by read/write/save_motor_data so dm_motor_ctrl disambiguates MST_ID acks */
void dm_motor_mark_reg_pending(uint16_t id, uint8_t cmd, uint8_t rid);

#ifdef __cplusplus
}
#endif

#endif /* __DM_MOTOR_DRV_H__ */
