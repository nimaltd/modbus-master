/**
 * @file        mbm.h
 * @brief       Modbus RTU master on a UART, RS485 or RS232, on the STM32 HAL.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
 * @linkedin    https://www.linkedin.com/in/nimaltd
 * @youtube     https://www.youtube.com/@nimaltd
 * @instagram   https://instagram.com/github.nimaltd
 *
 * @copyright   (c) 2026 Nima Askari (NimaLTD)
 *              SPDX-License-Identifier: Apache-2.0
 *              See LICENSE.md in the project root for the full license text.
 */

#ifndef MBM_H
#define MBM_H

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include <stdbool.h>
#include <stdint.h>

#include "main.h"
#include "mbm_config.h"
#include "mbm_version.h"
#include "osal.h"

/*
 * ****************************************************************************************************
 * Configuration checks
 * ****************************************************************************************************
*/

/* The values MBM_TRANSFER takes. None is 0, so a misspelt one is an error here
   instead of quietly meaning one of them. */
#define MBM_TRANSFER_INTERRUPT  1
#define MBM_TRANSFER_DMA        2

#ifndef MBM_TRANSFER
#error "MBM_TRANSFER is not defined. Add it to mbm_config.h"
#elif (MBM_TRANSFER != MBM_TRANSFER_INTERRUPT) && (MBM_TRANSFER != MBM_TRANSFER_DMA)
#error "MBM_TRANSFER must be MBM_TRANSFER_INTERRUPT or MBM_TRANSFER_DMA"
#endif

#ifndef MBM_TIMEOUT_MS
#error "MBM_TIMEOUT_MS is not defined. Add it to mbm_config.h"
#elif (MBM_TIMEOUT_MS < 1U) || (MBM_TIMEOUT_MS > 60000U)
#error "MBM_TIMEOUT_MS must be 1 to 60000"
#endif

#ifndef MBM_BROADCAST_MS
#error "MBM_BROADCAST_MS is not defined. Add it to mbm_config.h"
#elif (MBM_BROADCAST_MS < 1U) || (MBM_BROADCAST_MS > 60000U)
#error "MBM_BROADCAST_MS must be 1 to 60000"
#endif

#ifdef __cplusplus
extern "C"
{
#endif

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/** The slave address that every slave listens to. For writes, and none answers. */
#define MBM_BROADCAST           0U

/** The bytes of the longest frame. */
#define MBM_FRAME_SIZE          256U

/** The bytes of a request before its data: slave, function, address, and a count or a value. */
#define MBM_REQUEST_SIZE        6U

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief What a call returns. Above 100, the slave answered with an exception: 100 and its code.
 */
typedef enum
{
    MBM_ERR_NONE     = 0,   /**< Done, or a job was started.                                  */
    MBM_ERR_INVALID  = 1,   /**< No init, a UART that does not fit, or arguments out of range. */
    MBM_ERR_BUSY     = 2,   /**< A job runs.                                                  */
    MBM_ERR_UART     = 3,   /**< The request did not go out, or the reception broke off.      */
    MBM_ERR_TIMEOUT  = 4,   /**< No answer.                                                   */
    MBM_ERR_ANSWER   = 5,   /**< An answer cut short, or not the one to this request.         */
    MBM_ERR_CRC      = 6,   /**< An answer with a bit wrong.                                  */
    MBM_ERR_MUTEX    = 7,   /**< The RTOS could not create or take the mutex.                 */
    MBM_ERR_FUNCTION = 101, /**< The slave does not know the function.                        */
    MBM_ERR_ADDRESS  = 102, /**< The slave has no such address, or not that many from there.  */
    MBM_ERR_VALUE    = 103, /**< The slave does not take that count or value.                 */
    MBM_ERR_DEVICE   = 104, /**< The slave failed while it did it.                            */
    MBM_ERR_ACCEPTED = 105, /**< The slave needs long for it, and has begun.                  */
    MBM_ERR_OCCUPIED = 106, /**< The slave is at something long. Try again later.             */

} mbm_err_t;

/*****************************************************************************************************/
/**
 * @brief What to read or write, by its number in the Modbus standard.
 */
typedef enum
{
    MBM_READ_COILS        = 1,  /**< Up to 2000 bits a master can also write, 0xxxx. */
    MBM_READ_INPUTS       = 2,  /**< Up to 2000 bits, 1xxxx.                         */
    MBM_READ_HOLDING_REGS = 3,  /**< Up to 125 registers one can also write, 4xxxx.  */
    MBM_READ_INPUT_REGS   = 4,  /**< Up to 125 registers, 3xxxx.                     */
    MBM_WRITE_COIL        = 5,  /**< One coil.                                       */
    MBM_WRITE_REG         = 6,  /**< One holding register.                           */
    MBM_WRITE_COILS       = 15, /**< Up to 1968 coils.                               */
    MBM_WRITE_REGS        = 16, /**< Up to 123 holding registers.                    */

} mbm_function_t;

/*****************************************************************************************************/
/**
 * @brief How a slave puts the bytes A to D of a 32 bit value, A the highest, in two registers.
 */
typedef enum
{
    MBM_ORDER_ABCD = 0, /**< The high half first. What the standard does. */
    MBM_ORDER_CDAB = 1, /**< The low half first. Common too.              */
    MBM_ORDER_BADC = 2, /**< The high half first, its bytes swapped.      */
    MBM_ORDER_DCBA = 3, /**< The low half first, its bytes swapped.       */

} mbm_order_t;

/*****************************************************************************************************/
/**
 * @brief What the library keeps for itself. Not yours to read or to change.
 */
typedef struct
{
    UART_HandleTypeDef *huart;                    /**< The UART. NULL until mbm_init() has worked.   */
    GPIO_TypeDef       *de_port;                  /**< Port of the driver enable, NULL without one.  */
    uint16_t           de_pin;                    /**< Its pin.                                      */
    uint16_t           gap;                       /**< The silence before a request, in ms.          */
    osal_mutex_t       mutex;                     /**< Lets one waiting call have the bus at a time. */
    osal_sem_t         answered;                  /**< Given by mbm_irq() when the answer is in.     */
    uint16_t           *values;                   /**< Where what is read goes, the caller's.        */
    uint16_t           count;                     /**< How many.                                     */
    uint16_t           send_len;                  /**< Bytes of the request.                         */
    uint16_t           answer_len;                /**< Bytes of the answer, 0 after a broadcast.     */
    __IO uint32_t      start;                     /**< HAL_GetTick() when the step began.            */
    __IO uint8_t       step;                      /**< What the job is doing.                        */
    __IO bool          waited;                    /**< The job is one a call waits for.              */
    mbm_err_t          result;                    /**< How the last job ended.                       */
    uint8_t            request[MBM_REQUEST_SIZE]; /**< How the request began.                        */
    uint8_t            frame[MBM_FRAME_SIZE];     /**< The request, then the answer.                 */

} mbm_priv_t;

/*****************************************************************************************************/
/**
 * @brief A Modbus master. Declare one for each UART and hand it to mbm_init().
 *
 * Everything in it belongs to the library.
 */
typedef struct
{
    mbm_priv_t priv; /**< The library's own. */

} mbm_t;

/*
 * ****************************************************************************************************
 * Public function prototypes
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Set up a master on a UART, and the pin that lets its RS485 driver send, if it has one.
 */
mbm_err_t mbm_init(mbm_t *handle, UART_HandleTypeDef *huart, GPIO_TypeDef *de_port, uint16_t de_pin);

/*****************************************************************************************************/
/**
 * @brief Go from sending to receiving, or wake the thread that waits. From the UART's callbacks.
 */
void mbm_irq(mbm_t *handle);

/*****************************************************************************************************/
/**
 * @brief Read coils, inputs or registers, one uint16_t each.
 */
mbm_err_t mbm_read(mbm_t *handle, uint8_t slave, mbm_function_t function, uint16_t address,
                   uint16_t *values, uint16_t count);

/*****************************************************************************************************/
/**
 * @brief Write coils or registers, one uint16_t each.
 */
mbm_err_t mbm_write(mbm_t *handle, uint8_t slave, mbm_function_t function, uint16_t address,
                    const uint16_t *values, uint16_t count);

/*****************************************************************************************************/
/**
 * @brief mbm_read() as a job. Returns at once, and mbm_process() moves it on.
 */
mbm_err_t mbm_read_nb(mbm_t *handle, uint8_t slave, mbm_function_t function, uint16_t address,
                      uint16_t *values, uint16_t count);

/*****************************************************************************************************/
/**
 * @brief mbm_write() as a job. Returns at once, and mbm_process() moves it on.
 */
mbm_err_t mbm_write_nb(mbm_t *handle, uint8_t slave, mbm_function_t function, uint16_t address,
                       const uint16_t *values, uint16_t count);

/*****************************************************************************************************/
/**
 * @brief Move the job on, and say how it goes: MBM_ERR_BUSY while it runs, then how it ended.
 */
mbm_err_t mbm_process(mbm_t *handle);

/*****************************************************************************************************/
/**
 * @brief Make one 32 bit number of two registers.
 */
uint32_t mbm_to_u32(const uint16_t regs[2], mbm_order_t order);

/*****************************************************************************************************/
/**
 * @brief Make a float of two registers.
 */
float mbm_to_float(const uint16_t regs[2], mbm_order_t order);

/*****************************************************************************************************/
/**
 * @brief Put a 32 bit number in two registers.
 */
void mbm_from_u32(uint16_t regs[2], uint32_t value, mbm_order_t order);

/*****************************************************************************************************/
/**
 * @brief Put a float in two registers.
 */
void mbm_from_float(uint16_t regs[2], float value, mbm_order_t order);

#ifdef __cplusplus
}
#endif

#endif /* MBM_H */
