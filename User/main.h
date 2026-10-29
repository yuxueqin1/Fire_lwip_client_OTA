/**
  ******************************************************************************
  * @file    GPIO/GPIO_EXTI/Inc/main.h 
  * @author  MCD Application Team
  * @brief   Header for main.c module
  ******************************************************************************
  * @attention
  *
  * <h2><center>&copy; COPYRIGHT(c) 2017 STMicroelectronics</center></h2>
  *
  * Redistribution and use in source and binary forms, with or without modification,
  * are permitted provided that the following conditions are met:
  *   1. Redistributions of source code must retain the above copyright notice,
  *      this list of conditions and the following disclaimer.
  *   2. Redistributions in binary form must reproduce the above copyright notice,
  *      this list of conditions and the following disclaimer in the documentation
  *      and/or other materials provided with the distribution.
  *   3. Neither the name of STMicroelectronics nor the names of its contributors
  *      may be used to endorse or promote products derived from this software
  *      without specific prior written permission.
  *
  * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
  * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
  * IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE ARE
  * DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE LIABLE
  * FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR CONSEQUENTIAL
  * DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF SUBSTITUTE GOODS OR
  * SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS INTERRUPTION) HOWEVER
  * CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN CONTRACT, STRICT LIABILITY,
  * OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE) ARISING IN ANY WAY OUT OF THE USE
  * OF THIS SOFTWARE, EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
  *
  ******************************************************************************
  */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

/* Includes ------------------------------------------------------------------*/
#include "stm32f4xx_hal.h"
#include "debug.h"
#include "./usart/bsp_debug_usart.h"
#include "./led/bsp_led.h" 
#include "./eth/bsp_eth.h" 

/* FreeRTOSͷ�ļ� */
#include "FreeRTOS.h"
#include "task.h"
#include "queue.h"
#include "semphr.h"

#include  "mbport.h"
#include  "mbm.h"
#include  "mbframe.h"
#include  "mbtypes.h"
#include  "mbutils.h"
#include  "mbportlayer.h"
#include  "mbs.h"

void BSP_Init(void);
void WatchDog_Clear(void);

/* Exported types ------------------------------------------------------------*/

/* Exported constants --------------------------------------------------------*/
#define  MB_REG_HOLDING_START					0
#define  MB_REG_HOLDING_NREGS					3000

#define  MB_REG_INPUT_START						0
#define  MB_REG_INPUT_NREGS						50

/*======================================================================*/
/*  计轴采集协议 (PortType = 0x07) 相关常量                             */
/*  实时寄存器个数由模块类型决定, 取自 uart_module_profiles[]:          */
/*    普通计轴 0x50 = 10 寄存器 / 20 字节                               */
/*    高频计轴 0x53 = 28 寄存器 / 56 字节                               */
/*  故不再定义固定的 AXLE_REALTIME_REGS / AXLE_REALTIME_BYTES.          */
/*======================================================================*/

#define AXLE_MAX_CHANNELS     8U    /* 计轴脉冲最大通道数 (实际 0,1,2, 留余量) */

/*======================================================================*/
/*  直流3对线协议 (PortType = 0x08) 相关常量                             */
/*  实时寄存器个数由模块类型决定, 取自 uart_module_profiles[]:          */
/*    普通站台门/站场联 0x51/0x52 = 10 寄存器 / 20 字节                 */
/*    高频站台门/站场联 0x54/0x55 = 28 寄存器 / 56 字节                 */
/*  故不再定义固定的 DC3WIRE_REALTIME_REGS / DC3WIRE_REALTIME_BYTES.    */
/*======================================================================*/

/* Exported macro ------------------------------------------------------------*/
typedef            void        CPU_VOID;
typedef            char        CPU_CHAR;                        /*  8-bit character                                     */
typedef  unsigned  char        CPU_BOOLEAN;                     /*  8-bit boolean or logical                            */
typedef  unsigned  char        CPU_INT08U;                      /*  8-bit unsigned integer                              */
typedef    signed  char        CPU_INT08S;                      /*  8-bit   signed integer                              */
typedef  unsigned  short       CPU_INT16U;                      /* 16-bit unsigned integer                              */
typedef    signed  short       CPU_INT16S;                      /* 16-bit   signed integer                              */
typedef  unsigned  int         CPU_INT32U;                      /* 32-bit unsigned integer                              */
typedef    signed  int         CPU_INT32S;                      /* 32-bit   signed integer                              */
typedef  unsigned  long  long  CPU_INT64U;                      /* 64-bit unsigned integer                              */
typedef    signed  long  long  CPU_INT64S;                      /* 64-bit   signed integer                              */

typedef            float       CPU_FP32;                        /* 32-bit floating point                                */
typedef            double      CPU_FP64;                        /* 64-bit floating point                                */
/* Exported functions ------------------------------------------------------- */

#endif /* __MAIN_H */

/************************ (C) COPYRIGHT STMicroelectronics *****END OF FILE****/
