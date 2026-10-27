#ifndef __TASK_RS485_7_H
#define __TASK_RS485_7_H

#include "main.h"

/**
 * @brief  创建第7路RS485任务 (USART3, 物理端口索引6)
 * @note   根据拨码开关 BA7 决定 Modbus 主/从机模式
 *         BA5-BA6 决定波特率
 *
 *  主机模式:
 *    - 读取本板6路端口所有从机模块在线状态 → 生成本板报警变量
 *    - FC 03 读取从机通信板报警状态 (地址1)
 *    - FC 02 读取IO联网模块 DI0(切断开关)/DI1(断接开关) (地址4)
 *    - 根据报警真值表计算 蜂鸣器/报警灯/工作灯 状态
 *    - FC 05 写入IO联网模块 DO0(工作灯)/DO1(蜂鸣器)/DO2(报警灯)
 *    - 约 1s 一次向上位机上报 消音按钮/断接卡 状态 (00 A5 cut break)
 *
 *  从机模式:
 *    - FC 03/04 暴露本板报警状态给主机查询 (地址1)
 */

/* ---- Modbus 从机地址 ---- */
#define RS485_7_SLAVE_COMM_ADDR   1U    /* 从机通信板地址       */
#define RS485_7_IO_MODULE_ADDR    4U    /* IO联网模块地址       */

/* ---- IO联网模块 Modbus 寄存器地址 (MW-IOD0808B) ---- */
#define IO_MODULE_DI_START        0U    /* DI起始地址           */
#define IO_MODULE_DI_COUNT        2U    /* DI数量 (DI0=cut, DI1=break) */
#define IO_MODULE_DO_START        0U    /* DO/线圈起始地址      */
#define IO_MODULE_DO_WORK_LIGHT   0U    /* DO0: 工作灯(通信状态灯) */
#define IO_MODULE_DO_BUZZER       1U    /* DO1: 蜂鸣器          */
#define IO_MODULE_DO_ALARM_LIGHT  2U    /* DO2: 报警灯          */

/* ---- 从机通信板寄存器映射 ---- */
#define SLAVE_REG_ALARM_STATUS    0U    /* 保持寄存器0: 报警状态 */
#define SLAVE_REG_ALARM_RAW       1U    /* 保持寄存器1: ALARM原始值 */

/* ---- 全局状态变量 (供其他模块读取串口7的IO状态) ---- */
extern uint8_t g_rs485_7_local_alarm;    /* 本板报警状态 (主/从机均有效) */
extern uint8_t g_rs485_7_remote_alarm;   /* 远程板报警状态 (仅主机有效) */
extern uint8_t g_rs485_7_io_cut;         /* 切断开关状态 (仅主机有效)   */
extern uint8_t g_rs485_7_io_break;       /* 断接开关状态 (仅主机有效)   */
extern uint8_t g_rs485_7_work_light;     /* 工作灯状态 (仅主机有效)     */
extern uint8_t g_rs485_7_buzzer;         /* 蜂鸣器状态 (仅主机有效)     */
extern uint8_t g_rs485_7_alarm_light;    /* 报警灯状态 (仅主机有效)     */
extern uint8_t g_rs485_7_host_alarm;     /* 上位机心跳下发的全局报警参数 */

/* ---- 状态日志 UDP 上报开关 (主/从机模式都有效, 运行期可改) ----
 * 1 = 把串口7全部状态以变长帧发到 192.168.1.88:50000
 *     (主机: 每写完IO模块DO后; 从机: 按 500ms 限流)
 *     ⚠ 默认还叠了一层"只在报警时才发"的门槛, 见 task_rs485_7.c 里的
 *       DBG_LOG_ALARM_ONLY —— 常态静默, 便于抓偶发瞬态报警。
 * 0 = 关闭 (不建 socket, 不发包)
 * 上电默认 1. */
extern volatile uint8_t g_rs485_7_log_udp_enable;

/* ---- 函数声明 ---- */
void rs485_7_task_create(void);

/**
 * @brief  上位机心跳下发的全局报警参数 (由 client.c 收到心跳后调用)
 * @param  host_alarm  0=无报警, 1=有报警 (非 0 一律按 1 处理)
 * @note   只记录参数, 不区分主/从机模式 —— 是否参与判决由主机模式的
 *         真值表决定, 从机模式照旧不驱动 IO.
 */
void rs485_7_set_host_alarm(uint8_t host_alarm);

#endif /* __TASK_RS485_7_H */
