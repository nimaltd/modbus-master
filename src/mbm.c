/**
 * @file        mbm.c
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

/*
 * ****************************************************************************************************
 * Includes
 * ****************************************************************************************************
*/

#include "mbm.h"
#include <string.h>

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

/* The bits of a character on the wire with its start, parity and stop. With no
   parity and one stop bit it is 10, and every time here is a little long. */
#define MBM_CHAR_BITS           11U

/* The silence that ends a frame: 3.5 characters, and never under 1.75 ms. */
#define MBM_GAP_TENTHS          35U
#define MBM_GAP_MIN_MS          2U

/* What sending may take beyond the time on the wire, for the interrupts. */
#define MBM_MARGIN_MS           10U

/* An answer: slave, function, a count of bytes, the bytes, and the CRC. */
#define MBM_ANSWER_HEAD         3U
#define MBM_CRC_SIZE            2U

/* The answer to a write: the first six bytes of the request, and the CRC. */
#define MBM_ANSWER_WRITE        (MBM_REQUEST_SIZE + MBM_CRC_SIZE)

/* An exception: slave, the function with this bit, the code, and the CRC. The
   codes above this limit have no meaning, and no room among the errors. */
#define MBM_EXCEPTION           0x80U
#define MBM_EXCEPTION_SIZE      5U
#define MBM_EXCEPTION_MAX       99U
#define MBM_EXCEPTION_BASE      100U

/* What a coil is written with to be 1. */
#define MBM_COIL_ON             0xFF00U

/* The first address after the last one. */
#define MBM_ADDRESS_END         0x10000U

/* The two bits an mbm_order_t is made of. */
#define MBM_ORDER_WORDS         1U
#define MBM_ORDER_BYTES         2U

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief What a job is doing.
 */
typedef enum
{
    MBM_STEP_IDLE    = 0, /**< Nothing: no job.                                  */
    MBM_STEP_CLAIMED = 1, /**< Nothing: a call has the bus and fills its job in. */
    MBM_STEP_WAIT    = 2, /**< Waits for the silence between two frames.         */
    MBM_STEP_SEND    = 3, /**< The request is on its way out.                    */
    MBM_STEP_RECEIVE = 4, /**< The answer comes in.                              */
    MBM_STEP_QUIET   = 5, /**< Gives the slaves their time after a broadcast.    */

} mbm_step_t;

/*
 * ****************************************************************************************************
 * Private function prototypes
 * ****************************************************************************************************
*/

static uint16_t  mbm_count_max(mbm_function_t function);
static bool      mbm_fits(const mbm_t *handle, mbm_function_t function, uint16_t address,
                          uint16_t count);
static bool      mbm_claim(mbm_t *handle);
static mbm_err_t mbm_start(mbm_t *handle, uint16_t len);
static mbm_err_t mbm_finish(mbm_t *handle);
static mbm_err_t mbm_advance(mbm_t *handle, bool waited);
static mbm_err_t mbm_move(mbm_t *handle, mbm_step_t step, uint32_t elapsed);
static mbm_err_t mbm_send(mbm_t *handle);
static mbm_err_t mbm_receive(mbm_t *handle, uint32_t elapsed);
static bool      mbm_is_exception(const mbm_t *handle);
static mbm_err_t mbm_judge(const mbm_t *handle);
static void      mbm_unpack(const mbm_t *handle);
static void      mbm_end(mbm_t *handle, mbm_err_t result);
static void      mbm_drive(const mbm_t *handle, GPIO_PinState state);
static uint32_t  mbm_time(const mbm_t *handle, uint16_t len);
static void      mbm_put(uint8_t *bytes, uint16_t value);
static uint16_t  mbm_crc(const uint8_t *data, uint16_t len);

/*
 * ****************************************************************************************************
 * Public function implementations
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief Set up a master on a UART, and the pin that lets its RS485 driver send, if it has one.
 *
 * @param[out] handle   Handle to set up.
 * @param[in]  huart    A UART for this alone, set up by CubeMX, with its global interrupt on. With
 *                      MBM_TRANSFER_DMA, a DMA for TX and one for RX, both in Normal mode.
 * @param[in]  de_port  Port of the driver enable, an output that is high to send. NULL for none.
 * @param[in]  de_pin   Its pin.
 * @return MBM_ERR_NONE, MBM_ERR_INVALID for a UART that does not fit, or MBM_ERR_MUTEX.
 */
mbm_err_t mbm_init(mbm_t *handle, UART_HandleTypeDef *huart, GPIO_TypeDef *de_port, uint16_t de_pin)
{
    mbm_err_t err = MBM_ERR_INVALID;
    uint32_t  gap;

    assert_param(handle != NULL);
    assert_param(huart != NULL);

    /* No UART marks the handle as not set up, and every call refuses it. */
    handle->priv.huart   = NULL;
    handle->priv.de_port = de_port;
    handle->priv.de_pin  = de_pin;
    handle->priv.step    = (uint8_t)MBM_STEP_IDLE;
    handle->priv.waited  = false;
    handle->priv.result  = MBM_ERR_INVALID;

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        /* The STM32 counts the parity as a bit of the word. So 8 bits of data are 8
           without a parity, and 9 with one. No baud rate: CubeMX's init comes later. */
        if ((huart->Init.BaudRate == 0U) ||
            (huart->Init.WordLength !=
             ((huart->Init.Parity == UART_PARITY_NONE) ? UART_WORDLENGTH_8B : UART_WORDLENGTH_9B)))
        {
            break;
        }

#if (MBM_TRANSFER == MBM_TRANSFER_DMA)
        /* A circular one never ends: it would send the request over and over. */
        if ((huart->hdmatx == NULL) || (huart->hdmatx->Init.Mode != DMA_NORMAL) ||
            (huart->hdmarx == NULL) || (huart->hdmarx->Init.Mode != DMA_NORMAL))
        {
            break;
        }
#endif

        if (osal_mutex_create(&handle->priv.mutex) != OSAL_ERR_NONE)
        {
            err = MBM_ERR_MUTEX;
            break;
        }

        /* What a thread sleeps on until the answer is in. */
        if (osal_sem_create(&handle->priv.answered) != OSAL_ERR_NONE)
        {
            err = MBM_ERR_MUTEX;
            break;
        }

        /* A tick may end right after it began, so the count of them is passed. */
        gap              = ((MBM_GAP_TENTHS * MBM_CHAR_BITS * 100U) / huart->Init.BaudRate) + 1U;
        handle->priv.gap = (uint16_t)((gap > MBM_GAP_MIN_MS) ? gap : MBM_GAP_MIN_MS);

#ifdef UART_FIFOMODE_ENABLE
        /* With the FIFO on, the HAL looks at the bytes only when enough of them are
           there, and an exception is too short for that. */
        (void)HAL_UARTEx_DisableFifoMode(huart);
#endif

        /* Whatever ran on the UART is over, and its receiver is free. */
        handle->priv.huart = huart;
        mbm_end(handle, MBM_ERR_NONE);
        err = MBM_ERR_NONE;
    }
    while (false);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Go from sending to receiving, or wake the thread that waits. From the UART's callbacks.
 *
 * @param[in,out] handle  Handle from mbm_init().
 */
void mbm_irq(mbm_t *handle)
{
    HAL_StatusTypeDef status;

    assert_param(handle != NULL);

    if (handle->priv.step == (uint8_t)MBM_STEP_SEND)
    {
        /* The last bit is out. A slave may answer 3.5 characters from now. */
        mbm_drive(handle, GPIO_PIN_RESET);
        handle->priv.start = HAL_GetTick();

        if (handle->priv.answer_len == 0U)
        {
            handle->priv.step = (uint8_t)MBM_STEP_QUIET;
        }
        else
        {
            /* What the receiver heard of the request, when it stays on meanwhile. */
            __HAL_UART_CLEAR_OREFLAG(handle->priv.huart);

            /* The HAL's own flush would do on every family, but it empties the transmitter
               too, and does not compile for an STM32F030 or F070, which cannot. */
#ifdef UART_RXDATA_FLUSH_REQUEST
            __HAL_UART_SEND_REQ(handle->priv.huart, UART_RXDATA_FLUSH_REQUEST);
#else
            __HAL_UART_FLUSH_DRREGISTER(handle->priv.huart);
#endif

#if (MBM_TRANSFER == MBM_TRANSFER_DMA)
            status = HAL_UART_Receive_DMA(handle->priv.huart, handle->priv.frame,
                                          handle->priv.answer_len);

            /* With these on, the HAL ends a reception by DMA at the first byte with some
               noise on it, right or wrong. The CRC is the better judge. */
            __HAL_UART_DISABLE_IT(handle->priv.huart, UART_IT_PE);
            __HAL_UART_DISABLE_IT(handle->priv.huart, UART_IT_ERR);
#else
            status = HAL_UART_Receive_IT(handle->priv.huart, handle->priv.frame,
                                         handle->priv.answer_len);
#endif

            /* Refused, the step stays, and mbm_process() finds that it takes too long. */
            if (status == HAL_OK)
            {
                handle->priv.step = (uint8_t)MBM_STEP_RECEIVE;
            }
        }
    }
    else if (handle->priv.step == (uint8_t)MBM_STEP_RECEIVE)
    {
        /* From HAL_UART_RxCpltCallback(): the answer is in. Nothing above calls the
           RTOS, so without that callback the interrupt may have any priority. */
        osal_sem_give(&handle->priv.answered);
    }
    else
    {
        /* No request is under way, so the callback is not about one. */
    }
}

/*****************************************************************************************************/
/**
 * @brief Read coils, inputs or registers, one uint16_t each. Not from an interrupt.
 *
 * @param[in,out] handle    Handle from mbm_init().
 * @param[in]     slave     The slave, 1 to 247.
 * @param[in]     function  MBM_READ_COILS, _INPUTS, _HOLDING_REGS or _INPUT_REGS.
 * @param[in]     address   The first one, counted from 0.
 * @param[out]    values    Where they go. A coil or an input is 0 or 1. Untouched after an error.
 * @param[in]     count     How many: up to 2000 bits or 125 registers.
 * @return MBM_ERR_NONE, or the MBM_ERR_ value that says what went wrong.
 */
mbm_err_t mbm_read(mbm_t *handle, uint8_t slave, mbm_function_t function, uint16_t address,
                   uint16_t *values, uint16_t count)
{
    mbm_err_t err = MBM_ERR_INVALID;

    assert_param(handle != NULL);

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        if (handle->priv.huart == NULL)
        {
            break;
        }

        /* For ever is safe: whoever has the bus gives it back when its own job has
           ended, and that has a time. */
        if (osal_mutex_lock(&handle->priv.mutex, HAL_MAX_DELAY) != OSAL_ERR_NONE)
        {
            err = MBM_ERR_MUTEX;
            break;
        }

        /* Marked as waited for, so mbm_process() from another thread leaves the job
           alone. A call refused started nothing, so there is nothing to wait for. */
        handle->priv.waited = true;
        err                 = mbm_read_nb(handle, slave, function, address, values, count);

        if (err == MBM_ERR_NONE)
        {
            err = mbm_finish(handle);
        }

        handle->priv.waited = false;
        osal_mutex_unlock(&handle->priv.mutex);
    }
    while (false);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Write coils or registers, one uint16_t each. Not from an interrupt.
 *
 * @param[in,out] handle    Handle from mbm_init().
 * @param[in]     slave     The slave, 1 to 247, or MBM_BROADCAST for all of them.
 * @param[in]     function  MBM_WRITE_COIL, _REG, _COILS or _REGS.
 * @param[in]     address   The first one, counted from 0.
 * @param[in]     values    What to write. A coil is 0, or anything else for 1.
 * @param[in]     count     How many: 1 for _COIL and _REG, up to 1968 for _COILS and 123 for _REGS.
 * @return MBM_ERR_NONE, or the MBM_ERR_ value that says what went wrong.
 */
mbm_err_t mbm_write(mbm_t *handle, uint8_t slave, mbm_function_t function, uint16_t address,
                    const uint16_t *values, uint16_t count)
{
    mbm_err_t err = MBM_ERR_INVALID;

    assert_param(handle != NULL);

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        if (handle->priv.huart == NULL)
        {
            break;
        }

        /* For ever is safe: whoever has the bus gives it back when its own job has
           ended, and that has a time. */
        if (osal_mutex_lock(&handle->priv.mutex, HAL_MAX_DELAY) != OSAL_ERR_NONE)
        {
            err = MBM_ERR_MUTEX;
            break;
        }

        /* Marked as waited for, so mbm_process() from another thread leaves the job
           alone. A call refused started nothing, so there is nothing to wait for. */
        handle->priv.waited = true;
        err                 = mbm_write_nb(handle, slave, function, address, values, count);

        if (err == MBM_ERR_NONE)
        {
            err = mbm_finish(handle);
        }

        handle->priv.waited = false;
        osal_mutex_unlock(&handle->priv.mutex);
    }
    while (false);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief mbm_read() as a job. Returns at once, and mbm_process() moves it on. Not from an interrupt.
 *
 * values must stay where it is until mbm_process() returns something other than MBM_ERR_BUSY.
 *
 * @param[in,out] handle    Handle from mbm_init().
 * @param[in]     slave     The slave, 1 to 247.
 * @param[in]     function  MBM_READ_COILS, _INPUTS, _HOLDING_REGS or _INPUT_REGS.
 * @param[in]     address   The first one, counted from 0.
 * @param[out]    values    Where they go. A coil or an input is 0 or 1. Untouched after an error.
 * @param[in]     count     How many: up to 2000 bits or 125 registers.
 * @return MBM_ERR_NONE once started, MBM_ERR_BUSY when another job runs, or what went wrong.
 */
mbm_err_t mbm_read_nb(mbm_t *handle, uint8_t slave, mbm_function_t function, uint16_t address,
                      uint16_t *values, uint16_t count)
{
    mbm_err_t err = MBM_ERR_INVALID;

    assert_param(handle != NULL);
    assert_param(values != NULL);

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        /* Nobody answers a broadcast, so there is nothing to read from it. */
        if ((slave == MBM_BROADCAST) || (function > MBM_READ_INPUT_REGS) ||
            !mbm_fits(handle, function, address, count))
        {
            /* mbm_process() reports it too. */
            handle->priv.result = err;
            break;
        }

        if (!mbm_claim(handle))
        {
            err = MBM_ERR_BUSY;
            break;
        }

        /* No break from here on: the bus is taken, and mbm_start() gives it back when
           the job cannot start. */
        handle->priv.request[0] = slave;
        handle->priv.request[1] = (uint8_t)function;
        mbm_put(&handle->priv.request[2], address);
        mbm_put(&handle->priv.request[4], count);

        handle->priv.values     = values;
        handle->priv.count      = count;
        handle->priv.answer_len = MBM_ANSWER_HEAD + MBM_CRC_SIZE;
        handle->priv.answer_len += (function <= MBM_READ_INPUTS) ? ((count + 7U) / 8U) : (2U * count);

        err = mbm_start(handle, MBM_REQUEST_SIZE);
    }
    while (false);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief mbm_write() as a job. Returns at once, and mbm_process() moves it on. Not from an interrupt.
 *
 * values is free again when this returns.
 *
 * @param[in,out] handle    Handle from mbm_init().
 * @param[in]     slave     The slave, 1 to 247, or MBM_BROADCAST for all of them.
 * @param[in]     function  MBM_WRITE_COIL, _REG, _COILS or _REGS.
 * @param[in]     address   The first one, counted from 0.
 * @param[in]     values    What to write. A coil is 0, or anything else for 1.
 * @param[in]     count     How many: 1 for _COIL and _REG, up to 1968 for _COILS and 123 for _REGS.
 * @return MBM_ERR_NONE once started, MBM_ERR_BUSY when another job runs, or what went wrong.
 */
mbm_err_t mbm_write_nb(mbm_t *handle, uint8_t slave, mbm_function_t function, uint16_t address,
                       const uint16_t *values, uint16_t count)
{
    mbm_err_t err  = MBM_ERR_INVALID;
    uint8_t   *data;
    uint8_t   size = 0U;
    uint16_t  word;
    uint16_t  i;

    assert_param(handle != NULL);
    assert_param(values != NULL);

    /* Runs once. A check that fails breaks out to the one return at the end. */
    do
    {
        if ((function < MBM_WRITE_COIL) || !mbm_fits(handle, function, address, count))
        {
            /* mbm_process() reports it too. */
            handle->priv.result = err;
            break;
        }

        if (!mbm_claim(handle))
        {
            err = MBM_ERR_BUSY;
            break;
        }

        /* No break from here on: the bus is taken, and mbm_start() gives it back when
           the job cannot start. */
        word = count;
        data = &handle->priv.frame[MBM_REQUEST_SIZE + 1U];

        if (function == MBM_WRITE_COIL)
        {
            word = (values[0] != 0U) ? MBM_COIL_ON : 0U;
        }
        else if (function == MBM_WRITE_REG)
        {
            word = values[0];
        }
        else if (function == MBM_WRITE_COILS)
        {
            /* Eight in a byte, the first one in its lowest bit. */
            size = (uint8_t)((count + 7U) / 8U);
            (void)memset(data, 0, size);

            for (i = 0U; i < count; i++)
            {
                if (values[i] != 0U)
                {
                    data[i / 8U] |= (uint8_t)(1U << (i % 8U));
                }
            }
        }
        else
        {
            size = (uint8_t)(2U * count);

            for (i = 0U; i < count; i++)
            {
                mbm_put(&data[2U * i], values[i]);
            }
        }

        handle->priv.request[0] = slave;
        handle->priv.request[1] = (uint8_t)function;
        mbm_put(&handle->priv.request[2], address);
        mbm_put(&handle->priv.request[4], word);

        handle->priv.frame[MBM_REQUEST_SIZE] = size;
        handle->priv.answer_len              = (slave == MBM_BROADCAST) ? 0U : MBM_ANSWER_WRITE;

        /* The count of bytes is there only when bytes follow. */
        err = mbm_start(handle, MBM_REQUEST_SIZE + ((size > 0U) ? (size + 1U) : 0U));
    }
    while (false);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Move the job on, and say how it goes. Call it from the thread that started the job.
 *
 * @param[in,out] handle  Handle from mbm_init().
 * @return MBM_ERR_BUSY while the job runs, then how it ended: MBM_ERR_NONE when it worked. Asked
 *         again, it says the same until the next job.
 */
mbm_err_t mbm_process(mbm_t *handle)
{
    assert_param(handle != NULL);

    return mbm_advance(handle, false);
}

/*****************************************************************************************************/
/**
 * @brief Make one 32 bit number of two registers.
 *
 * @param[in] regs   The two, as mbm_read() gave them.
 * @param[in] order  How the slave has them.
 * @return The number. Cast it to int32_t for a signed one.
 */
uint32_t mbm_to_u32(const uint16_t regs[2], mbm_order_t order)
{
    uint32_t swap = ((uint32_t)order & MBM_ORDER_WORDS);
    uint32_t value;

    assert_param(regs != NULL);

    value = ((uint32_t)regs[swap] << 16U) | regs[1U - swap];

    if (((uint32_t)order & MBM_ORDER_BYTES) != 0U)
    {
        value = ((value & 0x00FF00FFU) << 8U) | ((value >> 8U) & 0x00FF00FFU);
    }

    return value;
}

/*****************************************************************************************************/
/**
 * @brief Make a float of two registers.
 *
 * @param[in] regs   The two, as mbm_read() gave them.
 * @param[in] order  How the slave has them.
 * @return The number.
 */
float mbm_to_float(const uint16_t regs[2], mbm_order_t order)
{
    uint32_t bits = mbm_to_u32(regs, order);
    float    value;

    (void)memcpy(&value, &bits, sizeof(value));

    return value;
}

/*****************************************************************************************************/
/**
 * @brief Put a 32 bit number in two registers.
 *
 * @param[out] regs   The two, for mbm_write().
 * @param[in]  value  The number.
 * @param[in]  order  How the slave wants them.
 */
void mbm_from_u32(uint16_t regs[2], uint32_t value, mbm_order_t order)
{
    uint32_t swap = ((uint32_t)order & MBM_ORDER_WORDS);

    assert_param(regs != NULL);

    if (((uint32_t)order & MBM_ORDER_BYTES) != 0U)
    {
        value = ((value & 0x00FF00FFU) << 8U) | ((value >> 8U) & 0x00FF00FFU);
    }

    regs[swap]      = (uint16_t)(value >> 16U);
    regs[1U - swap] = (uint16_t)value;
}

/*****************************************************************************************************/
/**
 * @brief Put a float in two registers.
 *
 * @param[out] regs   The two, for mbm_write().
 * @param[in]  value  The number.
 * @param[in]  order  How the slave wants them.
 */
void mbm_from_float(uint16_t regs[2], float value, mbm_order_t order)
{
    uint32_t bits;

    (void)memcpy(&bits, &value, sizeof(bits));
    mbm_from_u32(regs, bits, order);
}

/*
 * ****************************************************************************************************
 * Private function implementations
 * ****************************************************************************************************
*/

/*****************************************************************************************************/
/**
 * @brief How many a function can move at once.
 *
 * @param[in] function  The function.
 * @return The number the standard gives, or 0 for a function that is none of ours.
 */
static uint16_t mbm_count_max(mbm_function_t function)
{
    uint16_t max;

    switch (function)
    {
        case MBM_READ_COILS:
        case MBM_READ_INPUTS:
            max = 2000U;
            break;

        case MBM_READ_HOLDING_REGS:
        case MBM_READ_INPUT_REGS:
            max = 125U;
            break;

        case MBM_WRITE_COIL:
        case MBM_WRITE_REG:
            max = 1U;
            break;

        case MBM_WRITE_COILS:
            max = 1968U;
            break;

        case MBM_WRITE_REGS:
            max = 123U;
            break;

        default:
            max = 0U;
            break;
    }

    return max;
}

/*****************************************************************************************************/
/**
 * @brief Whether a handle is set up, and a function can do so many from an address on.
 *
 * @param[in] handle    Handle to look at.
 * @param[in] function  The function.
 * @param[in] address   The first one.
 * @param[in] count     How many.
 * @return true when it can.
 */
static bool mbm_fits(const mbm_t *handle, mbm_function_t function, uint16_t address, uint16_t count)
{
    return (handle->priv.huart != NULL) && (count > 0U) && (count <= mbm_count_max(function)) &&
           (((uint32_t)address + count) <= MBM_ADDRESS_END);
}

/*****************************************************************************************************/
/**
 * @brief Take the bus for a new job, unless one has it.
 *
 * @param[in,out] handle  Handle from mbm_init().
 * @return true when the bus is this caller's.
 */
static bool mbm_claim(mbm_t *handle)
{
    bool     claimed = false;
    uint32_t primask = __get_PRIMASK();

    /* Two threads may ask at once, and only one may get it. */
    __disable_irq();

    if (handle->priv.step == (uint8_t)MBM_STEP_IDLE)
    {
        handle->priv.step = (uint8_t)MBM_STEP_CLAIMED;
        claimed           = true;
    }

    __set_PRIMASK(primask);

    return claimed;
}

/*****************************************************************************************************/
/**
 * @brief Start the job the handle describes.
 *
 * @param[in,out] handle  Handle with its bus taken, and its request and data filled in.
 * @param[in]     len     Bytes of the request without its CRC.
 * @return MBM_ERR_NONE, or MBM_ERR_UART when the UART does not take it.
 */
static mbm_err_t mbm_start(mbm_t *handle, uint16_t len)
{
    mbm_err_t err;
    uint16_t  crc;

    (void)memcpy(handle->priv.frame, handle->priv.request, MBM_REQUEST_SIZE);

    /* The CRC is the one thing that goes out low byte first. */
    crc                          = mbm_crc(handle->priv.frame, len);
    handle->priv.frame[len]      = (uint8_t)crc;
    handle->priv.frame[len + 1U] = (uint8_t)(crc >> 8U);
    handle->priv.send_len        = len + MBM_CRC_SIZE;
    handle->priv.step            = (uint8_t)MBM_STEP_WAIT;

    /* The bus has mostly been silent for long enough, and the request goes out now. */
    err = mbm_advance(handle, handle->priv.waited);

    return (err == MBM_ERR_BUSY) ? MBM_ERR_NONE : err;
}

/*****************************************************************************************************/
/**
 * @brief Wait for the job of a call that waits. Other threads run meanwhile.
 *
 * @param[in,out] handle  Handle from mbm_init().
 * @return How the job ended.
 */
static mbm_err_t mbm_finish(mbm_t *handle)
{
    mbm_err_t err;

    do
    {
#if (OSAL_RTOS != OSAL_RTOS_NONE)
        /* Until mbm_irq() says that the answer is in, or a tick at most, so it goes on
           without that call too, and through the steps that end by the clock. */
        (void)osal_sem_take(&handle->priv.answered, 1U);
#else
        osal_pause();
#endif
        err = mbm_advance(handle, true);
    }
    while (err == MBM_ERR_BUSY);

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Move the job on by one step, if it is there and one of the caller's kind.
 *
 * @param[in,out] handle  Handle from mbm_init().
 * @param[in]     waited  true from a call that waits for its own job.
 * @return MBM_ERR_BUSY while a job runs, then how it ended.
 */
static mbm_err_t mbm_advance(mbm_t *handle, bool waited)
{
    mbm_err_t  err = MBM_ERR_BUSY;
    mbm_step_t step;
    uint32_t   elapsed;
    bool       ours;
    uint32_t   primask = __get_PRIMASK();

    /* All at one moment: mbm_irq() may begin the next step in between, and another
       thread a job of its own. */
    __disable_irq();

    step    = (mbm_step_t)handle->priv.step;
    elapsed = HAL_GetTick() - handle->priv.start;
    ours    = (handle->priv.waited == waited);

    __set_PRIMASK(primask);

    if (step == MBM_STEP_IDLE)
    {
        err = handle->priv.result;
    }
    else if (ours)
    {
        err = mbm_move(handle, step, elapsed);

        if (err != MBM_ERR_BUSY)
        {
            mbm_end(handle, err);
        }
    }
    else
    {
        /* Another thread waits for this one in mbm_read() or mbm_write(), and moves
           it on itself. */
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Do what is to be done in a step.
 *
 * @param[in,out] handle   Handle with a job.
 * @param[in]     step     The step.
 * @param[in]     elapsed  Milliseconds since it began.
 * @return MBM_ERR_BUSY when the job goes on, or how it ended.
 */
static mbm_err_t mbm_move(mbm_t *handle, mbm_step_t step, uint32_t elapsed)
{
    mbm_err_t err = MBM_ERR_BUSY;

    switch (step)
    {
        case MBM_STEP_WAIT:
            /* Every slave sees the end of a frame in a silence, so a request too close
               behind the last answer is lost on them. */
            if (elapsed > handle->priv.gap)
            {
                err = mbm_send(handle);
            }
            break;

        case MBM_STEP_SEND:
            /* mbm_irq() ends this step. */
            if (elapsed > (mbm_time(handle, handle->priv.send_len) + MBM_MARGIN_MS))
            {
                err = MBM_ERR_UART;
            }
            break;

        case MBM_STEP_RECEIVE:
            err = mbm_receive(handle, elapsed);
            break;

        case MBM_STEP_QUIET:
            if (elapsed > MBM_BROADCAST_MS)
            {
                err = MBM_ERR_NONE;
            }
            break;

        case MBM_STEP_IDLE:
        case MBM_STEP_CLAIMED:
        default:
            /* Another thread is about to start a job. */
            break;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Send the request.
 *
 * @param[in,out] handle  Handle with a request in its frame.
 * @return MBM_ERR_BUSY, or MBM_ERR_UART when the UART does not take it.
 */
static mbm_err_t mbm_send(mbm_t *handle)
{
    mbm_err_t         err = MBM_ERR_BUSY;
    HAL_StatusTypeDef status;

    /* The step first: the interrupt that ends it may come before this returns. */
    handle->priv.start = HAL_GetTick();
    handle->priv.step  = (uint8_t)MBM_STEP_SEND;
    mbm_drive(handle, GPIO_PIN_SET);

#if (MBM_TRANSFER == MBM_TRANSFER_DMA)
    status = HAL_UART_Transmit_DMA(handle->priv.huart, handle->priv.frame, handle->priv.send_len);
#else
    status = HAL_UART_Transmit_IT(handle->priv.huart, handle->priv.frame, handle->priv.send_len);
#endif

    if (status != HAL_OK)
    {
        err = MBM_ERR_UART;
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief See what has come of the answer.
 *
 * @param[in,out] handle   Handle that receives.
 * @param[in]     elapsed  Milliseconds since the request was out.
 * @return MBM_ERR_BUSY while more is to come, or how the job ended.
 */
static mbm_err_t mbm_receive(mbm_t *handle, uint32_t elapsed)
{
    mbm_err_t err = MBM_ERR_BUSY;

    /* In this order: the last byte may come in between, and then the next look at it
       finds the answer whole. */
    bool     receiving = (handle->priv.huart->RxState == HAL_UART_STATE_BUSY_RX);
#if (MBM_TRANSFER == MBM_TRANSFER_DMA)
    uint16_t left      = (uint16_t)__HAL_DMA_GET_COUNTER(handle->priv.huart->hdmarx);
#else
    uint16_t left      = handle->priv.huart->RxXferCount;
#endif
    uint16_t received  = handle->priv.answer_len - left;

    /* The first byte has to come in time, and the others have theirs on top. */
    uint32_t limit = MBM_TIMEOUT_MS;

    if ((received > 0U) || !receiving)
    {
        limit += mbm_time(handle, handle->priv.answer_len);
    }

    /* The DMA counts a byte when it takes it from the UART. That the last one is in
       memory too is sure once the reception is over. */
    if ((left == 0U) && !receiving)
    {
        err = mbm_judge(handle);

        if (err == MBM_ERR_NONE)
        {
            mbm_unpack(handle);
        }
    }
    else if ((received >= MBM_EXCEPTION_SIZE) && mbm_is_exception(handle))
    {
        err = (mbm_err_t)(MBM_EXCEPTION_BASE + handle->priv.frame[2]);
    }
    else if (elapsed > limit)
    {
        /* Only now, also when the HAL gave up on a byte that the next one overwrote:
           the slave went on, and the next request is not to run into it. */
        if (!receiving)
        {
            err = MBM_ERR_UART;
        }
        else
        {
            err = (received == 0U) ? MBM_ERR_TIMEOUT : MBM_ERR_ANSWER;
        }
    }
    else
    {
        /* More is to come. */
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Whether the first bytes of the answer are a whole exception to this request.
 *
 * @param[in] handle  Handle with that many bytes received.
 * @return true when they are.
 */
static bool mbm_is_exception(const mbm_t *handle)
{
    const uint8_t *frame = handle->priv.frame;

    return (frame[0] == handle->priv.request[0]) &&
           (frame[1] == (handle->priv.request[1] | MBM_EXCEPTION)) &&
           (frame[2] > 0U) && (frame[2] <= MBM_EXCEPTION_MAX) &&
           (mbm_crc(frame, MBM_EXCEPTION_SIZE) == 0U);
}

/*****************************************************************************************************/
/**
 * @brief Judge a whole answer.
 *
 * @param[in] handle  Handle with the answer in its frame.
 * @return MBM_ERR_NONE, MBM_ERR_CRC or MBM_ERR_ANSWER.
 */
static mbm_err_t mbm_judge(const mbm_t *handle)
{
    mbm_err_t err  = MBM_ERR_NONE;
    bool      read = (handle->priv.request[1] <= (uint8_t)MBM_READ_INPUT_REGS);

    /* Over a frame and its own CRC, the CRC is 0. */
    if (mbm_crc(handle->priv.frame, handle->priv.answer_len) != 0U)
    {
        err = MBM_ERR_CRC;
    }
    else if (memcmp(handle->priv.frame, handle->priv.request, read ? 2U : MBM_REQUEST_SIZE) != 0)
    {
        /* From another slave, or to another request. A write comes back as it went. */
        err = MBM_ERR_ANSWER;
    }
    else if (read &&
             (handle->priv.frame[2] != (handle->priv.answer_len - MBM_ANSWER_HEAD - MBM_CRC_SIZE)))
    {
        err = MBM_ERR_ANSWER;
    }
    else
    {
        /* It is the answer. */
    }

    return err;
}

/*****************************************************************************************************/
/**
 * @brief Give the caller what was read. Nothing after a write.
 *
 * @param[in] handle  Handle with a good answer in its frame.
 */
static void mbm_unpack(const mbm_t *handle)
{
    const uint8_t *data = &handle->priv.frame[MBM_ANSWER_HEAD];
    uint16_t      i;

    if (handle->priv.request[1] <= (uint8_t)MBM_READ_INPUTS)
    {
        for (i = 0U; i < handle->priv.count; i++)
        {
            handle->priv.values[i] = (data[i / 8U] >> (i % 8U)) & 1U;
        }
    }
    else if (handle->priv.request[1] <= (uint8_t)MBM_READ_INPUT_REGS)
    {
        for (i = 0U; i < handle->priv.count; i++)
        {
            handle->priv.values[i] = (uint16_t)((data[2U * i] << 8U) | data[(2U * i) + 1U]);
        }
    }
    else
    {
        /* A write. */
    }
}

/*****************************************************************************************************/
/**
 * @brief End a job, and give the bus back.
 *
 * @param[in,out] handle  Handle from mbm_init().
 * @param[in]     result  How it ended.
 */
static void mbm_end(mbm_t *handle, mbm_err_t result)
{
    /* Also when nothing went wrong: after an exception the UART still waits for the
       longer answer. */
    (void)HAL_UART_Abort(handle->priv.huart);
    mbm_drive(handle, GPIO_PIN_RESET);

    /* The silence before the next request is counted from here. The step last: with
       it, another thread may begin. */
    handle->priv.start  = HAL_GetTick();
    handle->priv.result = result;
    handle->priv.step   = (uint8_t)MBM_STEP_IDLE;
}

/*****************************************************************************************************/
/**
 * @brief Turn the RS485 driver on or off, if there is a pin for it.
 *
 * @param[in] handle  Handle with its pin.
 * @param[in] state   GPIO_PIN_SET to send.
 */
static void mbm_drive(const mbm_t *handle, GPIO_PinState state)
{
    if (handle->priv.de_port != NULL)
    {
        HAL_GPIO_WritePin(handle->priv.de_port, handle->priv.de_pin, state);
    }
}

/*****************************************************************************************************/
/**
 * @brief How long bytes take on the wire.
 *
 * @param[in] handle  Handle with its UART.
 * @param[in] len     How many.
 * @return Milliseconds, rounded up.
 */
static uint32_t mbm_time(const mbm_t *handle, uint16_t len)
{
    return (((uint32_t)len * MBM_CHAR_BITS * 1000U) / handle->priv.huart->Init.BaudRate) + 1U;
}

/*****************************************************************************************************/
/**
 * @brief Write a 16 bit value into a frame, high byte first.
 *
 * @param[out] bytes  Where the two bytes go.
 * @param[in]  value  The value.
 */
static void mbm_put(uint8_t *bytes, uint16_t value)
{
    bytes[0] = (uint8_t)(value >> 8U);
    bytes[1] = (uint8_t)value;
}

/*****************************************************************************************************/
/**
 * @brief CRC-16 of Modbus.
 *
 * @param[in] data  The bytes.
 * @param[in] len   How many.
 * @return The CRC. 0 over a frame with its own CRC at the end.
 */
static uint16_t mbm_crc(const uint8_t *data, uint16_t len)
{
    uint16_t crc = 0xFFFFU;
    uint16_t i;
    uint8_t  bit;

    for (i = 0U; i < len; i++)
    {
        crc ^= data[i];

        for (bit = 0U; bit < 8U; bit++)
        {
            crc = ((crc & 1U) != 0U) ? (uint16_t)((crc >> 1U) ^ 0xA001U) : (uint16_t)(crc >> 1U);
        }
    }

    return crc;
}
