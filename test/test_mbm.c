/**
 * @file        test_mbm.c
 * @brief       Host unit tests for mbm, over a UART and slaves the tests make up.
 *
 * @author      Nima Askari (NimaLTD)
 * @website     https://nimaltd.com
 * @email       nima.askari@gmail.com
 * @github      https://www.github.com/nimaltd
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

#include <setjmp.h>
#include <stdbool.h>
#include <stdint.h>
#include <string.h>

#include "mbm.h"
#include "unity.h"

/*
 * ****************************************************************************************************
 * Macros
 * ****************************************************************************************************
*/

#define DE_PIN              0x0040U

/* The transfer this build has. The HAL calls of the other one are not there, so a
   use of them does not link. */
#if (MBM_TRANSFER == MBM_TRANSFER_DMA)
#define USES_DMA            true
#define HAL_TRANSMIT        HAL_UART_Transmit_DMA
#define HAL_RECEIVE         HAL_UART_Receive_DMA
#else
#define USES_DMA            false
#define HAL_TRANSMIT        HAL_UART_Transmit_IT
#define HAL_RECEIVE         HAL_UART_Receive_IT
#endif

/* The most of anything: every address there is. */
#define ALL                 65536U

/*
 * ****************************************************************************************************
 * Types
 * ****************************************************************************************************
*/

/* What a slave may do wrong. */
typedef enum
{
    FINE,           /* Nothing.                                             */
    SILENT,         /* It is not there.                                     */
    BAD_BIT,        /* One bit of the answer is wrong, in byte `where`.     */
    CUT,            /* The answer ends after `where` bytes.                 */
    OTHER_SLAVE,    /* The answer is another one's.                         */
    OTHER_FUNCTION, /* It is one to another function.                       */
    OTHER_ECHO,     /* It says that something else was written.             */
    OTHER_SIZE,     /* It says another count of bytes than it has.          */
    EXCEPTION,      /* The exception `where`.                               */
    BAD_EXCEPTION,  /* The exception 2 with a wrong CRC.                    */
    LOST_EXCEPTION, /* One from another slave, or to another function.      */
    OVERRUN,        /* An interrupt kept the UART's from byte `where`. With
                       DMA, the DMA failed on it.                           */
    NOISE,          /* Byte `where` is right, with noise on it.             */
    FAULTS,

} fault_t;

/*
 * ****************************************************************************************************
 * Global variables
 * ****************************************************************************************************
*/

static mbm_t              bus;
static UART_HandleTypeDef uart;
static DMA_HandleTypeDef  dma_tx;
static DMA_HandleTypeDef  dma_rx;
static GPIO_TypeDef       port;
static bool               has_de;

/* The clock, in microseconds, and the tick it began with. */
static uint64_t now;
static uint32_t tick_base;
static uint32_t primask;
static bool     in_isr;

/* The sender. */
static const uint8_t *tx_data;
static uint16_t      tx_size;
static uint16_t      tx_done;
static uint64_t      tx_start;
static uint8_t       sent[300];
static uint32_t      requests;
static HAL_StatusTypeDef tx_answer;
static bool          tc_lost;
static bool          rx_refused;
static bool          echo;

/* The receiver. */
static uint8_t  *rx_data;
static uint8_t  *landing;           /* Where the byte the DMA has just taken goes. */
static uint8_t  landing_byte;
static bool     parity_it;          /* The UART's interrupts for bytes that are wrong. */
static bool     error_it;
static uint8_t  dr;
static bool     dr_full;
static bool     overrun;
static bool     fifo;
static uint32_t aborts;

/* The slave, number 17, and what it has. */
static uint8_t  coils[ALL];
static uint8_t  inputs[ALL];
static uint16_t holding[ALL];
static uint16_t input_regs[ALL];
static fault_t  fault;
static uint32_t where;
static uint32_t latency;            /* Microseconds until its answer begins.   */
static uint8_t  answer[300];
static uint16_t answer_size;
static uint16_t answer_done;
static uint64_t answer_start;
static uint64_t bus_quiet;          /* When the last byte on the bus was over. */

/* What was wrong on the bus. */
static uint32_t too_close;
static uint32_t collisions;
static uint32_t bad_requests;

/* The RTOS. */
#define HAS_RTOS    (OSAL_RTOS != OSAL_RTOS_NONE)

static osal_err_t sem_answer;
static bool       sem_made;
static bool       sem_given;
static bool       rx_wired;     /* HAL_UART_RxCpltCallback() calls mbm_irq() too. */
static bool       in_tx;        /* Where nothing of the RTOS may be called.       */
static bool       mutex_made;
static bool       mutex_held;
static osal_err_t create_answer;
static osal_err_t lock_answer;
static uint32_t   pauses;
static void       (*other_thread)(void);

static jmp_buf assert_jump;
static bool    assert_expected;

static uint16_t values[2100];
static uint32_t seed;

/*
 * ****************************************************************************************************
 * Private function prototypes
 * ****************************************************************************************************
*/

static void deliver(void);

/*
 * ****************************************************************************************************
 * The CPU
 * ****************************************************************************************************
*/

void assert_failed(uint8_t *file, uint32_t line)
{
    (void)file;
    (void)line;

    if (!assert_expected)
    {
        TEST_FAIL_MESSAGE("assert_param failed");
    }

    longjmp(assert_jump, 1);
}

/* Time goes on, and the interrupts come when they are let. */
static void spend(uint64_t us)
{
    uint64_t until = now + us;

    while (now < until)
    {
        now++;

        if ((primask == 0U) && !in_isr)
        {
            deliver();
        }
    }
}

uint32_t HAL_GetTick(void)
{
    uint32_t tick;

    /* An interrupt may come on either side of a look at the clock. */
    spend(1U);
    tick = tick_base + (uint32_t)(now / 1000U);
    spend(1U);

    return tick;
}

uint32_t __get_PRIMASK(void)
{
    return primask;
}

void __set_PRIMASK(uint32_t priMask)
{
    primask = priMask;
    spend(1U);
}

void __disable_irq(void)
{
    primask = 1U;
}

/*
 * ****************************************************************************************************
 * The RTOS
 * ****************************************************************************************************
*/

void osal_pause(void)
{
    TEST_ASSERT_EQUAL_UINT32(0U, primask);
    pauses++;

    /* To the next tick, or one turn of a loop. */
    spend(HAS_RTOS ? (1000U - (now % 1000U)) : 20U);

    if (other_thread != NULL)
    {
        other_thread();
    }
}

osal_err_t osal_sem_create(osal_sem_t *sem)
{
    TEST_ASSERT_EQUAL_PTR(&bus.priv.answered, sem);
    sem_made  = (sem_answer == OSAL_ERR_NONE);
    sem_given = false;

    return sem_answer;
}

osal_err_t osal_sem_take(osal_sem_t *sem, uint32_t timeout_ms)
{
    osal_err_t err = OSAL_ERR_NONE;
    uint64_t   end = (now - (now % 1000U)) + (timeout_ms * 1000ULL);

    TEST_ASSERT_TRUE(HAS_RTOS);
    TEST_ASSERT_TRUE(sem_made);
    TEST_ASSERT_EQUAL_PTR(&bus.priv.answered, sem);
    TEST_ASSERT_EQUAL_UINT32(0U, primask);
    pauses++;

    while (!sem_given && (now < end))
    {
        spend(1U);
    }

    err       = sem_given ? OSAL_ERR_NONE : OSAL_ERR_TIMEOUT;
    sem_given = false;

    if (other_thread != NULL)
    {
        other_thread();
    }

    return err;
}

void osal_sem_give(osal_sem_t *sem)
{
    TEST_ASSERT_EQUAL_PTR(&bus.priv.answered, sem);
    TEST_ASSERT_TRUE(sem_made);
    TEST_ASSERT_FALSE_MESSAGE(in_tx, "the RTOS was called from HAL_UART_TxCpltCallback()");
    sem_given = true;
}

osal_err_t osal_mutex_create(osal_mutex_t *mutex)
{
    TEST_ASSERT_EQUAL_PTR(&bus.priv.mutex, mutex);
    mutex_made = (create_answer == OSAL_ERR_NONE);

    return create_answer;
}

osal_err_t osal_mutex_lock(osal_mutex_t *mutex, uint32_t timeout_ms)
{
    TEST_ASSERT_EQUAL_PTR(&bus.priv.mutex, mutex);
    TEST_ASSERT_EQUAL_HEX32(HAL_MAX_DELAY, timeout_ms);
    TEST_ASSERT_TRUE(mutex_made);
    TEST_ASSERT_FALSE(mutex_held);
    mutex_held = (lock_answer == OSAL_ERR_NONE);

    return lock_answer;
}

void osal_mutex_unlock(osal_mutex_t *mutex)
{
    TEST_ASSERT_EQUAL_PTR(&bus.priv.mutex, mutex);
    TEST_ASSERT_TRUE(mutex_held);
    mutex_held = false;
}

/*
 * ****************************************************************************************************
 * The bus
 * ****************************************************************************************************
*/

/* One character with what surrounds it, in microseconds. */
static uint32_t char_us(void)
{
    uint32_t bits = (uart.Init.Parity == UART_PARITY_NONE) ? 10U : 11U;

    return ((bits * 1000000U) + uart.Init.BaudRate - 1U) / uart.Init.BaudRate;
}

/* The CRC of Modbus the long way: from the highest bit on, mirrored in and out. */
static uint16_t crc_of(const uint8_t *data, size_t size)
{
    uint32_t crc    = 0xFFFFU;
    uint16_t mirror = 0U;

    for (size_t i = 0U; i < (8U * size); i++)
    {
        uint32_t bit = (data[i / 8U] >> (i % 8U)) & 1U;

        crc = (crc << 1U) ^ (((((crc >> 15U) & 1U) ^ bit) != 0U) ? 0x8005U : 0U);
    }

    for (uint32_t i = 0U; i < 16U; i++)
    {
        mirror = (uint16_t)((mirror << 1U) | ((crc >> i) & 1U));
    }

    return mirror;
}

static uint16_t word_at(const uint8_t *data)
{
    return (uint16_t)((data[0] << 8U) | data[1]);
}

/* The slave has a whole request. */
static void slave_hears(const uint8_t *data, uint16_t size)
{
    uint32_t address = word_at(&data[2]);
    uint32_t count   = word_at(&data[4]);
    uint32_t i;
    bool     good = (size >= 8U) && (crc_of(data, size - 2U) ==
                                     (uint16_t)(data[size - 2U] | (data[size - 1U] << 8U)));

    answer_size = 0U;
    answer_done = 0U;
    memset(answer, 0, sizeof(answer));

    if (!good)
    {
        bad_requests++;
    }
    else if ((data[0] == 17U) || (data[0] == 0U))
    {
        answer[0] = data[0];
        answer[1] = data[1];

        switch (data[1])
        {
            case 1U:
            case 2U:
                answer[2] = (uint8_t)((count + 7U) / 8U);
                for (i = 0U; i < count; i++)
                {
                    answer[3U + (i / 8U)] |=
                        (uint8_t)(((data[1] == 1U) ? coils : inputs)[address + i] << (i % 8U));
                }
                answer_size = 3U + answer[2];
                break;

            case 3U:
            case 4U:
                answer[2] = (uint8_t)(2U * count);
                for (i = 0U; i < count; i++)
                {
                    uint16_t value = ((data[1] == 3U) ? holding : input_regs)[address + i];

                    answer[3U + (2U * i)] = (uint8_t)(value >> 8U);
                    answer[4U + (2U * i)] = (uint8_t)value;
                }
                answer_size = 3U + answer[2];
                break;

            case 5U:
                bad_requests += ((count != 0U) && (count != 0xFF00U)) ? 1U : 0U;
                coils[address] = (count != 0U) ? 1U : 0U;
                break;

            case 6U:
                holding[address] = (uint16_t)count;
                break;

            case 15U:
                bad_requests += (data[6] != ((count + 7U) / 8U)) ? 1U : 0U;
                bad_requests += (size != (9U + data[6])) ? 1U : 0U;
                for (i = 0U; i < (8U * data[6]); i++)
                {
                    uint8_t bit = (data[7U + (i / 8U)] >> (i % 8U)) & 1U;

                    /* What is left of the last byte is 0. */
                    if (i < count)
                    {
                        coils[address + i] = bit;
                    }
                    else
                    {
                        bad_requests += bit;
                    }
                }
                break;

            case 16U:
                bad_requests += ((data[6] != (2U * count)) || (size != (9U + data[6]))) ? 1U : 0U;
                for (i = 0U; i < count; i++)
                {
                    holding[address + i] = word_at(&data[7U + (2U * i)]);
                }
                break;

            default:
                bad_requests++;
                break;
        }

        if (data[1] >= 5U)
        {
            memcpy(answer, data, 6U);
            answer_size = 6U;
        }
        else
        {
            bad_requests += (size != 8U) ? 1U : 0U;
        }

        answer[0] += (fault == OTHER_SLAVE) ? 1U : 0U;
        answer[1] += (fault == OTHER_FUNCTION) ? 1U : 0U;
        answer[2] += (fault == OTHER_SIZE) ? 1U : 0U;
        answer[5] ^= (fault == OTHER_ECHO) ? 1U : 0U;

        if ((fault == EXCEPTION) || (fault == BAD_EXCEPTION) || (fault == LOST_EXCEPTION))
        {
            answer[1]   = data[1] | 0x80U;
            answer[2]   = (fault == EXCEPTION) ? (uint8_t)where : 2U;
            answer_size = 3U;

            if (fault == LOST_EXCEPTION)
            {
                answer[where % 2U]++;
            }
        }

        answer[answer_size]      = (uint8_t)crc_of(answer, answer_size);
        answer[answer_size + 1U] = (uint8_t)(crc_of(answer, answer_size) >> 8U);
        answer_size += 2U;

        if (fault == BAD_BIT)
        {
            answer[where % answer_size] ^= 0x10U;
        }

        if (fault == BAD_EXCEPTION)
        {
            answer[4] ^= 1U;
        }

        if ((fault == CUT) && (where < answer_size))
        {
            answer_size = (uint16_t)where;
        }

        if ((fault == SILENT) || (data[0] == 0U))
        {
            answer_size = 0U;
        }

        answer_start = now + latency;
    }
    else
    {
        /* For a slave that is not there. */
    }
}

/* HAL_UART_RxCpltCallback(), as the README shows it. */
static void rx_complete(void)
{
    if (rx_wired)
    {
        mbm_irq(&bus);
    }
}

/* A byte is in, from the bus or from the master itself. */
static void receive(uint8_t byte)
{
    if ((answer_size > 0U) && (answer_done > 0U))
    {
        uint32_t at = answer_done - 1U;

        overrun = overrun || ((fault == OVERRUN) && (at == where));

        /* The HAL's own way with these: it goes on without DMA, and ends a DMA. */
        if (USES_DMA && ((error_it && (fault == NOISE) && (at == where)) ||
                         (parity_it && (fault == BAD_BIT) && (at == (where % answer_size)))))
        {
            uart.RxState = HAL_UART_STATE_READY;
        }
    }

    if (uart.RxState != HAL_UART_STATE_BUSY_RX)
    {
        overrun = overrun || dr_full;
        dr_full = true;
        dr      = byte;
    }
    else if (overrun)
    {
        /* The HAL's own way with it: over, and the count stays. */
        uart.RxState = HAL_UART_STATE_READY;
    }
    else if (USES_DMA)
    {
        /* Counted now, in memory after that, and the interrupt comes last. */
        landing      = rx_data;
        landing_byte = byte;
        rx_data++;
        dma_rx.Counter--;
    }
    else
    {
        *rx_data = byte;
        rx_data++;
        uart.RxXferCount--;

        if (uart.RxXferCount == 0U)
        {
            uart.RxState = HAL_UART_STATE_READY;
            rx_complete();
        }
    }
}

/* What has happened by now. */
static void deliver(void)
{
    if (landing != NULL)
    {
        *landing = landing_byte;
        landing  = NULL;
    }
    else if (USES_DMA && (uart.RxState == HAL_UART_STATE_BUSY_RX) && (dma_rx.Counter == 0U))
    {
        uart.RxState = HAL_UART_STATE_READY;
        rx_complete();
    }
    else
    {
        /* Nothing is on its way into memory. */
    }

    while ((tx_data != NULL) && (tx_done < tx_size) &&
           (now >= (tx_start + ((tx_done + 1ULL) * char_us()))))
    {
        sent[tx_done] = tx_data[tx_done];
        tx_done++;

        if (echo)
        {
            receive(sent[tx_done - 1U]);
        }

        if (has_de && ((port.ODR & DE_PIN) == 0U))
        {
            collisions++;
        }
    }

    if ((tx_data != NULL) && (tx_done == tx_size))
    {
        tx_data   = NULL;
        bus_quiet = now;
        slave_hears(sent, tx_size);

        if (!tc_lost)
        {
            in_isr = true;
            in_tx  = true;
            mbm_irq(&bus);
            in_tx  = false;
            in_isr = false;
        }
    }

    while ((answer_done < answer_size) && (now >= (answer_start + ((answer_done + 1ULL) * char_us()))))
    {
        if (has_de && ((port.ODR & DE_PIN) != 0U))
        {
            collisions++;
        }

        answer_done++;
        bus_quiet = now;
        receive(answer[answer_done - 1U]);
    }
}

void HAL_GPIO_WritePin(GPIO_TypeDef *GPIOx, uint16_t GPIO_Pin, GPIO_PinState PinState)
{
    TEST_ASSERT_EQUAL_PTR(&port, GPIOx);
    TEST_ASSERT_EQUAL_HEX16(DE_PIN, GPIO_Pin);
    port.ODR = (PinState == GPIO_PIN_SET) ? (port.ODR | GPIO_Pin) : (port.ODR & ~(uint32_t)GPIO_Pin);
}

HAL_StatusTypeDef HAL_TRANSMIT(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    TEST_ASSERT_TRUE(Size <= MBM_FRAME_SIZE);
    TEST_ASSERT_NULL(tx_data);

    if (tx_answer == HAL_OK)
    {
        /* A slave takes two frames with less than 3.5 characters between them for one. */
        if ((2U * (now - bus_quiet)) < (7U * char_us()))
        {
            too_close++;
        }

        collisions += (answer_done < answer_size) ? 1U : 0U;
        tx_data  = pData;
        tx_size  = Size;
        tx_done  = 0U;
        tx_start = now;
        requests++;
    }

    return tx_answer;
}

HAL_StatusTypeDef HAL_RECEIVE(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
    HAL_StatusTypeDef status = HAL_BUSY;

    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    TEST_ASSERT_TRUE((Size > 0U) && (Size <= MBM_FRAME_SIZE));

    if (!rx_refused && (uart.RxState == HAL_UART_STATE_READY))
    {
        status           = HAL_OK;
        rx_data          = pData;
        uart.RxState     = HAL_UART_STATE_BUSY_RX;
        parity_it        = (uart.Init.Parity != UART_PARITY_NONE);
        error_it         = true;

        /* With DMA the HAL leaves its own count as it was. */
        if (USES_DMA)
        {
            dma_rx.Counter = Size;
        }
        else
        {
            uart.RxXferCount = Size;
        }

        /* A byte left in the data register is the first one. */
        if (dr_full)
        {
            dr_full = false;
            receive(dr);
        }
    }

    return status;
}

HAL_StatusTypeDef HAL_UART_Abort(UART_HandleTypeDef *huart)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    aborts++;

    if (tx_data != NULL)
    {
        tx_data   = NULL;
        bus_quiet = now;
    }

    uart.RxState = HAL_UART_STATE_READY;
    landing      = NULL;
    dr_full      = false;
    overrun      = false;

    return HAL_OK;
}

HAL_StatusTypeDef HAL_UARTEx_DisableFifoMode(UART_HandleTypeDef *huart)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    fifo = false;

    return HAL_OK;
}

void uart_clear_overrun(UART_HandleTypeDef *huart)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    overrun = false;
}

void uart_flush(UART_HandleTypeDef *huart)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    dr_full = false;
}

void uart_disable_it(UART_HandleTypeDef *huart, uint32_t it)
{
    TEST_ASSERT_EQUAL_PTR(&uart, huart);
    parity_it = parity_it && (it != UART_IT_PE);
    error_it  = error_it && (it != UART_IT_ERR);
}

uint32_t dma_counter(const DMA_HandleTypeDef *hdma)
{
    TEST_ASSERT_EQUAL_PTR(&dma_rx, hdma);

    /* A byte may come in right before the look at it. */
    spend(1U);

    return hdma->Counter;
}

/*
 * ****************************************************************************************************
 * Helpers
 * ****************************************************************************************************
*/

static uint32_t any(uint32_t below)
{
    seed = (seed * 1103515245U) + 12345U;

    return (seed >> 8U) % below;
}

static void settings(uint32_t baud, bool parity)
{
    uart.Init.BaudRate   = baud;
    uart.Init.Parity     = parity ? UART_PARITY_EVEN : UART_PARITY_NONE;
    uart.Init.WordLength = parity ? UART_WORDLENGTH_9B : UART_WORDLENGTH_8B;
}

static void begin(uint32_t baud, bool parity)
{
    settings(baud, parity);
    TEST_ASSERT_EQUAL(MBM_ERR_NONE, mbm_init(&bus, &uart, has_de ? &port : NULL, DE_PIN));
}

/* The loop of a program with a job, that comes by every so many microseconds. */
static mbm_err_t follow(uint32_t every)
{
    mbm_err_t err;
    uint32_t  turns = 0U;

    do
    {
        spend(every);
        err = mbm_process(&bus);
        turns++;
        TEST_ASSERT_TRUE(turns < 10000000U);
    }
    while (err == MBM_ERR_BUSY);

    return err;
}

static void good(mbm_err_t err)
{
    TEST_ASSERT_EQUAL(MBM_ERR_NONE, err);
}

/* A request, byte for byte. */
static void expect_sent(const uint8_t *bytes, uint16_t size)
{
    TEST_ASSERT_EQUAL_UINT16(size, tx_done);
    TEST_ASSERT_EQUAL_HEX8_ARRAY(bytes, sent, size);
}

void setUp(void)
{
    uint32_t i;

    memset(&bus, 0, sizeof(bus));
    memset(&uart, 0, sizeof(uart));
    memset(&dma_tx, 0, sizeof(dma_tx));
    memset(&dma_rx, 0, sizeof(dma_rx));
    uart.RxState    = HAL_UART_STATE_READY;
    uart.hdmatx     = &dma_tx;
    uart.hdmarx     = &dma_rx;
    landing         = NULL;
    port.ODR        = 0U;
    has_de          = true;
    now             = 5000000U;
    tick_base       = 0U;
    primask         = 0U;
    in_isr          = false;
    tx_data         = NULL;
    tx_done         = 0U;
    requests        = 0U;
    tx_answer       = HAL_OK;
    tc_lost         = false;
    rx_refused      = false;
    echo            = false;
    dr_full         = false;
    overrun         = false;
    fifo            = true;
    aborts          = 0U;
    fault           = FINE;
    where           = 0U;
    latency         = 5000U;
    answer_size     = 0U;
    answer_done     = 0U;
    bus_quiet       = 0U;
    too_close       = 0U;
    collisions      = 0U;
    bad_requests    = 0U;
    sem_answer      = OSAL_ERR_NONE;
    sem_made        = false;
    sem_given       = false;
    rx_wired        = true;
    in_tx           = false;
    mutex_made      = false;
    mutex_held      = false;
    create_answer   = OSAL_ERR_NONE;
    lock_answer     = OSAL_ERR_NONE;
    pauses          = 0U;
    other_thread    = NULL;
    assert_expected = false;
    seed            = 1U;

    for (i = 0U; i < ALL; i++)
    {
        coils[i]      = (uint8_t)any(2U);
        inputs[i]     = (uint8_t)any(2U);
        holding[i]    = (uint16_t)any(65536U);
        input_regs[i] = (uint16_t)any(65536U);
    }

    memset(values, 0xA5, sizeof(values));
}

void tearDown(void)
{
    TEST_ASSERT_FALSE(mutex_held);
    TEST_ASSERT_EQUAL_UINT32(0U, primask);
    TEST_ASSERT_EQUAL_UINT32(0U, too_close);
    TEST_ASSERT_EQUAL_UINT32(0U, collisions);
    TEST_ASSERT_EQUAL_UINT32(0U, bad_requests);
}

/*
 * ****************************************************************************************************
 * Tests: setting up
 * ****************************************************************************************************
*/

/* Runs a call that must stop at an assert_param. */
#define STOPS(call)                                    \
    do                                                 \
    {                                                  \
        assert_expected = true;                        \
        if (setjmp(assert_jump) == 0)                  \
        {                                              \
            call;                                      \
            TEST_FAIL_MESSAGE("not stopped: " #call);  \
        }                                              \
        assert_expected = false;                       \
        primask         = 0U;                          \
        mutex_held      = false;                       \
    }                                                  \
    while (false)

static void test_null_pointers(void)
{
    STOPS((void)mbm_init(NULL, &uart, &port, DE_PIN));
    STOPS((void)mbm_init(&bus, NULL, &port, DE_PIN));
    begin(9600U, false);
    STOPS(mbm_irq(NULL));
    STOPS((void)mbm_read(NULL, 17U, MBM_READ_COILS, 0U, values, 1U));
    STOPS((void)mbm_write(NULL, 17U, MBM_WRITE_COIL, 0U, values, 1U));
    STOPS((void)mbm_read_nb(NULL, 17U, MBM_READ_COILS, 0U, values, 1U));
    STOPS((void)mbm_read_nb(&bus, 17U, MBM_READ_COILS, 0U, NULL, 1U));
    STOPS((void)mbm_write_nb(NULL, 17U, MBM_WRITE_COIL, 0U, values, 1U));
    STOPS((void)mbm_write_nb(&bus, 17U, MBM_WRITE_COIL, 0U, NULL, 1U));
    STOPS((void)mbm_process(NULL));
    STOPS((void)mbm_to_u32(NULL, MBM_ORDER_ABCD));
    STOPS((void)mbm_to_float(NULL, MBM_ORDER_ABCD));
    STOPS(mbm_from_u32(NULL, 0U, MBM_ORDER_ABCD));
    STOPS(mbm_from_float(NULL, 0.0f, MBM_ORDER_ABCD));
}

static void test_init_looks_at_the_uart(void)
{
    static const struct
    {
        uint32_t word;
        uint32_t parity;
        bool     fits;

    } formats[] = {
        { UART_WORDLENGTH_8B, UART_PARITY_NONE, true },
        { UART_WORDLENGTH_9B, UART_PARITY_EVEN, true },
        { UART_WORDLENGTH_9B, UART_PARITY_ODD, true },
        { UART_WORDLENGTH_8B, UART_PARITY_EVEN, false },
        { UART_WORDLENGTH_9B, UART_PARITY_NONE, false },
        { UART_WORDLENGTH_7B, UART_PARITY_NONE, false },
    };

    for (size_t i = 0U; i < (sizeof(formats) / sizeof(formats[0])); i++)
    {
        uart.Init.BaudRate   = 19200U;
        uart.Init.WordLength = formats[i].word;
        uart.Init.Parity     = formats[i].parity;
        TEST_ASSERT_EQUAL(formats[i].fits ? MBM_ERR_NONE : MBM_ERR_INVALID,
                          mbm_init(&bus, &uart, &port, DE_PIN));
        TEST_ASSERT_EQUAL(formats[i].fits ? MBM_ERR_NONE : MBM_ERR_INVALID,
                          mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));
    }

    settings(0U, false);
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_init(&bus, &uart, &port, DE_PIN));

    /* Whatever was in the handle before. */
    memset(&bus, 0xFF, sizeof(bus));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_init(&bus, &uart, &port, DE_PIN));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_process(&bus));
    memset(&bus, 0xFF, sizeof(bus));
    begin(9600U, false);
    good(mbm_process(&bus));
    good(mbm_read_nb(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));
    good(follow(100U));
}

static void test_init_looks_at_the_dma(void)
{
    mbm_err_t without = USES_DMA ? MBM_ERR_INVALID : MBM_ERR_NONE;

    settings(9600U, false);
    uart.hdmatx = NULL;
    TEST_ASSERT_EQUAL(without, mbm_init(&bus, &uart, &port, DE_PIN));
    uart.hdmatx = &dma_tx;
    uart.hdmarx = NULL;
    TEST_ASSERT_EQUAL(without, mbm_init(&bus, &uart, &port, DE_PIN));
    uart.hdmarx = &dma_rx;

    /* Round and round is for a stream of bytes, and not for a frame. */
    dma_tx.Init.Mode = DMA_CIRCULAR;
    TEST_ASSERT_EQUAL(without, mbm_init(&bus, &uart, &port, DE_PIN));
    dma_tx.Init.Mode = DMA_NORMAL;
    dma_rx.Init.Mode = DMA_CIRCULAR;
    TEST_ASSERT_EQUAL(without, mbm_init(&bus, &uart, &port, DE_PIN));
    dma_rx.Init.Mode = DMA_NORMAL;
    begin(9600U, false);
}

static void test_init_leaves_the_bus_to_the_others(void)
{
    port.ODR     = 0xFFFFU;
    uart.RxState = HAL_UART_STATE_BUSY_RX;
    begin(9600U, false);
    TEST_ASSERT_EQUAL_HEX32(0xFFFFU & ~DE_PIN, port.ODR);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.RxState);
    good(mbm_process(&bus));
#ifdef UART_FIFOMODE_ENABLE
    TEST_ASSERT_FALSE(fifo);
#endif
}

static void test_no_init_and_no_mutex(void)
{
    uart.RxState = HAL_UART_STATE_READY;
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_write(&bus, 17U, MBM_WRITE_COIL, 0U, values, 1U));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_read_nb(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_process(&bus));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_write_nb(&bus, 17U, MBM_WRITE_COIL, 0U, values, 1U));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_process(&bus));

    settings(9600U, false);
    create_answer = OSAL_ERR_MUTEX;
    TEST_ASSERT_EQUAL(MBM_ERR_MUTEX, mbm_init(&bus, &uart, &port, DE_PIN));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));

    create_answer = OSAL_ERR_NONE;
    sem_answer    = OSAL_ERR_SEM;
    TEST_ASSERT_EQUAL(MBM_ERR_MUTEX, mbm_init(&bus, &uart, &port, DE_PIN));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));

    sem_answer = OSAL_ERR_NONE;
    begin(9600U, false);
    lock_answer = OSAL_ERR_MUTEX;
    TEST_ASSERT_EQUAL(MBM_ERR_MUTEX, mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));
    TEST_ASSERT_EQUAL(MBM_ERR_MUTEX, mbm_write(&bus, 17U, MBM_WRITE_COIL, 0U, values, 1U));
    TEST_ASSERT_EQUAL_UINT32(0U, requests);
}

/*
 * ****************************************************************************************************
 * Tests: reading and writing
 * ****************************************************************************************************
*/

/* The frames of the well known examples, CRC and all. */
static void test_the_bytes_of_every_request(void)
{
    static const uint8_t  read_coils[]  = { 0x11, 0x01, 0x00, 0x13, 0x00, 0x25, 0x0E, 0x84 };
    static const uint8_t  read_inputs[] = { 0x11, 0x02, 0x00, 0xC4, 0x00, 0x16, 0xBA, 0xA9 };
    static const uint8_t  read_regs[]   = { 0x11, 0x03, 0x00, 0x6B, 0x00, 0x03, 0x76, 0x87 };
    static const uint8_t  read_in[]     = { 0x11, 0x04, 0x00, 0x08, 0x00, 0x01, 0xB2, 0x98 };
    static const uint8_t  coil[]        = { 0x11, 0x05, 0x00, 0xAC, 0xFF, 0x00, 0x4E, 0x8B };
    static const uint8_t  reg[]         = { 0x11, 0x06, 0x00, 0x01, 0x00, 0x03, 0x9A, 0x9B };
    static const uint8_t  ten[]         = { 0x11, 0x0F, 0x00, 0x13, 0x00, 0x0A,
                                            0x02, 0xCD, 0x01, 0xBF, 0x0B };
    static const uint8_t  two[]         = { 0x11, 0x10, 0x00, 0x01, 0x00, 0x02, 0x04,
                                            0x00, 0x0A, 0x01, 0x02, 0xC6, 0xF0 };
    static const uint16_t bits[]        = { 1, 0, 1, 1, 0, 0, 7, 0xFFFF, 1, 0 };
    static const uint16_t regs[]        = { 0x000A, 0x0102 };
    static const uint16_t three[]       = { 3 };

    begin(9600U, true);
    good(mbm_read(&bus, 17U, MBM_READ_COILS, 0x13U, values, 0x25U));
    expect_sent(read_coils, sizeof(read_coils));
    good(mbm_read(&bus, 17U, MBM_READ_INPUTS, 0xC4U, values, 0x16U));
    expect_sent(read_inputs, sizeof(read_inputs));
    good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 0x6BU, values, 3U));
    expect_sent(read_regs, sizeof(read_regs));
    good(mbm_read(&bus, 17U, MBM_READ_INPUT_REGS, 8U, values, 1U));
    expect_sent(read_in, sizeof(read_in));
    good(mbm_write(&bus, 17U, MBM_WRITE_COIL, 0xACU, three, 1U));
    expect_sent(coil, sizeof(coil));
    good(mbm_write(&bus, 17U, MBM_WRITE_REG, 1U, three, 1U));
    expect_sent(reg, sizeof(reg));
    good(mbm_write(&bus, 17U, MBM_WRITE_COILS, 0x13U, bits, 10U));
    expect_sent(ten, sizeof(ten));
    good(mbm_write(&bus, 17U, MBM_WRITE_REGS, 1U, regs, 2U));
    expect_sent(two, sizeof(two));
}

static void test_reads_of_every_size(void)
{
    static const uint16_t bits[] = { 1U, 2U, 7U, 8U, 9U, 15U, 16U, 17U, 1999U, 2000U };
    static const uint16_t regs[] = { 1U, 2U, 3U, 124U, 125U };
    size_t                n;
    uint32_t              i;

    begin(115200U, false);

    for (n = 0U; n < (sizeof(bits) / sizeof(bits[0])); n++)
    {
        uint16_t address = (uint16_t)any(ALL - bits[n]);

        memset(values, 0xA5, sizeof(values));
        good(mbm_read(&bus, 17U, MBM_READ_COILS, address, values, bits[n]));
        for (i = 0U; i < bits[n]; i++)
        {
            TEST_ASSERT_EQUAL_UINT16(coils[address + i], values[i]);
        }
        TEST_ASSERT_EQUAL_HEX16(0xA5A5U, values[bits[n]]);

        good(mbm_read(&bus, 17U, MBM_READ_INPUTS, address, values, bits[n]));
        for (i = 0U; i < bits[n]; i++)
        {
            TEST_ASSERT_EQUAL_UINT16(inputs[address + i], values[i]);
        }
        TEST_ASSERT_EQUAL_HEX16(0xA5A5U, values[bits[n]]);
    }

    for (n = 0U; n < (sizeof(regs) / sizeof(regs[0])); n++)
    {
        uint16_t address = (uint16_t)any(ALL - regs[n]);

        memset(values, 0xA5, sizeof(values));
        good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, address, values, regs[n]));
        TEST_ASSERT_EQUAL_HEX16_ARRAY(&holding[address], values, regs[n]);
        TEST_ASSERT_EQUAL_HEX16(0xA5A5U, values[regs[n]]);
        good(mbm_read(&bus, 17U, MBM_READ_INPUT_REGS, address, values, regs[n]));
        TEST_ASSERT_EQUAL_HEX16_ARRAY(&input_regs[address], values, regs[n]);
        TEST_ASSERT_EQUAL_HEX16(0xA5A5U, values[regs[n]]);
    }
}

static void test_writes_of_every_size(void)
{
    static const uint16_t bits[] = { 1U, 2U, 7U, 8U, 9U, 17U, 1967U, 1968U };
    static const uint16_t regs[] = { 1U, 2U, 122U, 123U };
    size_t                n;
    uint32_t              i;

    begin(115200U, false);

    for (n = 0U; n < (sizeof(bits) / sizeof(bits[0])); n++)
    {
        uint16_t address = (uint16_t)(1U + any(ALL - bits[n] - 1U));
        uint8_t  before  = coils[address - 1U];
        uint8_t  after   = coils[address + bits[n]];

        for (i = 0U; i < bits[n]; i++)
        {
            values[i] = (uint16_t)(any(2U) * (1U + any(65535U)));
        }

        good(mbm_write(&bus, 17U, MBM_WRITE_COILS, address, values, bits[n]));

        for (i = 0U; i < bits[n]; i++)
        {
            TEST_ASSERT_EQUAL_UINT8((values[i] != 0U) ? 1U : 0U, coils[address + i]);
        }
        TEST_ASSERT_EQUAL_UINT8(before, coils[address - 1U]);
        TEST_ASSERT_EQUAL_UINT8(after, coils[address + bits[n]]);
    }

    for (n = 0U; n < (sizeof(regs) / sizeof(regs[0])); n++)
    {
        uint16_t address = (uint16_t)any(ALL - regs[n]);

        for (i = 0U; i < regs[n]; i++)
        {
            values[i] = (uint16_t)any(65536U);
        }

        good(mbm_write(&bus, 17U, MBM_WRITE_REGS, address, values, regs[n]));
        TEST_ASSERT_EQUAL_HEX16_ARRAY(values, &holding[address], regs[n]);
    }

    for (n = 0U; n < 20U; n++)
    {
        uint16_t address = (uint16_t)any(ALL);

        values[0] = (uint16_t)((n % 3U) << 8U);
        good(mbm_write(&bus, 17U, MBM_WRITE_COIL, address, values, 1U));
        TEST_ASSERT_EQUAL_UINT8((values[0] != 0U) ? 1U : 0U, coils[address]);
        values[0] = (uint16_t)any(65536U);
        good(mbm_write(&bus, 17U, MBM_WRITE_REG, address, values, 1U));
        TEST_ASSERT_EQUAL_HEX16(values[0], holding[address]);
    }
}

static void test_what_does_not_fit_is_refused(void)
{
    static const struct
    {
        uint8_t        slave;
        mbm_function_t function;
        uint16_t       address;
        uint16_t       count;
        bool           fits;

    } calls[] = {
        { 17U, MBM_READ_COILS, 0U, 0U, false },
        { 17U, MBM_READ_COILS, 0U, 2001U, false },
        { 17U, MBM_READ_INPUTS, 0U, 2001U, false },
        { 17U, MBM_READ_HOLDING_REGS, 0U, 126U, false },
        { 17U, MBM_READ_INPUT_REGS, 0U, 126U, false },
        { 17U, MBM_READ_INPUT_REGS, 65535U, 1U, true },
        { 17U, MBM_READ_INPUT_REGS, 65535U, 2U, false },
        { 17U, MBM_READ_COILS, 63536U, 2000U, true },
        { 17U, MBM_READ_COILS, 63537U, 2000U, false },
        { 0U, MBM_READ_COILS, 0U, 1U, false },
        { 17U, (mbm_function_t)0, 0U, 1U, false },
        { 17U, (mbm_function_t)7, 0U, 1U, false },
        { 17U, (mbm_function_t)14, 0U, 1U, false },
        { 17U, (mbm_function_t)17, 0U, 1U, false },
        { 17U, MBM_WRITE_COIL, 0U, 0U, false },
        { 17U, MBM_WRITE_COIL, 0U, 2U, false },
        { 17U, MBM_WRITE_REG, 0U, 2U, false },
        { 17U, MBM_WRITE_REG, 65535U, 1U, true },
        { 17U, MBM_WRITE_COILS, 0U, 1969U, false },
        { 17U, MBM_WRITE_REGS, 0U, 124U, false },
        { 17U, MBM_WRITE_REGS, 65534U, 3U, false },
        { 17U, MBM_WRITE_REGS, 65534U, 2U, true },
    };

    begin(115200U, false);

    for (size_t i = 0U; i < (sizeof(calls) / sizeof(calls[0])); i++)
    {
        bool      read   = (calls[i].function <= MBM_READ_INPUT_REGS);
        mbm_err_t expect = calls[i].fits ? MBM_ERR_NONE : MBM_ERR_INVALID;
        uint32_t  before = requests;

        mbm_err_t err = read ? mbm_read(&bus, calls[i].slave, calls[i].function, calls[i].address,
                                        values, calls[i].count)
                             : mbm_write(&bus, calls[i].slave, calls[i].function, calls[i].address,
                                         values, calls[i].count);

        TEST_ASSERT_EQUAL(expect, err);
        TEST_ASSERT_EQUAL_UINT32(before + (calls[i].fits ? 1U : 0U), requests);
        TEST_ASSERT_EQUAL(expect, mbm_process(&bus));
    }

    /* A read is no write, and the other way round. */
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_write(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_write(&bus, 17U, MBM_READ_INPUT_REGS, 0U, values, 1U));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_read(&bus, 17U, MBM_WRITE_COIL, 0U, values, 1U));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_read(&bus, 17U, MBM_WRITE_REGS, 0U, values, 1U));
}

static void test_a_write_to_every_slave(void)
{
    uint64_t start;

    begin(9600U, false);
    spend(100000U);
    values[0] = 0x1234U;
    start     = now;
    good(mbm_write(&bus, MBM_BROADCAST, MBM_WRITE_REG, 7U, values, 1U));
    TEST_ASSERT_EQUAL_HEX16(0x1234U, holding[7]);

    /* 8 bytes, and the time for the slaves. */
    TEST_ASSERT_TRUE((now - start) > ((8U * 1042U) + (MBM_BROADCAST_MS * 1000U)));
    TEST_ASSERT_TRUE((now - start) < ((8U * 1042U) + ((MBM_BROADCAST_MS + 2U) * 1000U)));

    values[1] = 0x5678U;
    good(mbm_write(&bus, MBM_BROADCAST, MBM_WRITE_REGS, 7U, values, 2U));
    TEST_ASSERT_EQUAL_HEX16(0x5678U, holding[8]);
    good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 7U, values, 2U));
}

/*
 * ****************************************************************************************************
 * Tests: times
 * ****************************************************************************************************
*/

static void test_silence_between_two_frames(void)
{
    static const uint32_t bauds[] = { 1200U,  2400U,  4800U,   9600U,   19200U,
                                      38400U, 57600U, 115200U, 230400U, 1000000U };

    for (size_t i = 0U; i < (sizeof(bauds) / sizeof(bauds[0])); i++)
    {
        for (uint32_t turn = 0U; turn < 20U; turn++)
        {
            rx_wired = (turn % 2U) != 0U;
            now += any(1000U);
            begin(bauds[i], (turn % 4U) > 1U);

            /* 3.5 characters is also what a slave waits before it answers. */
            latency = (7U * char_us()) / 2U;
            good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 100U, values, 2U));
            good(mbm_read(&bus, 17U, MBM_READ_COILS, 100U, values, 2U));
            good(mbm_write(&bus, 17U, MBM_WRITE_REG, 100U, values, 1U));
        }
    }

    /* The other tests see too_close in tearDown(). And no longer than it has to be. */
    begin(115200U, false);
    latency  = 1000U;
    rx_wired = true;
    good(mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));
    {
        uint64_t start = now;

        good(mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));

        /* The silence, 8 and 6 bytes, and the slave. */
        TEST_ASSERT_TRUE((now - start) <
                         ((HAS_RTOS ? 4000U : 3000U) + (14U * 87U) + 1000U + 200U));
    }
}

static void test_a_slave_that_is_not_there(void)
{
    static const uint32_t bauds[] = { 1200U, 9600U, 115200U };

    for (size_t i = 0U; i < (sizeof(bauds) / sizeof(bauds[0])); i++)
    {
        uint64_t start;
        uint64_t took;

        begin(bauds[i], false);
        spend(100000U);
        start = now;
        TEST_ASSERT_EQUAL(MBM_ERR_TIMEOUT,
                          mbm_read(&bus, 18U, MBM_READ_HOLDING_REGS, 0U, values, 125U));
        took = now - start - (8U * char_us());
        TEST_ASSERT_TRUE(took >= (MBM_TIMEOUT_MS * 1000U));
        TEST_ASSERT_TRUE(took <= ((MBM_TIMEOUT_MS + 2U) * 1000U));
        TEST_ASSERT_EQUAL_HEX16(0xA5A5U, values[0]);
        good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 0U, values, 125U));
        memset(values, 0xA5, sizeof(values));
    }
}

static void test_a_slave_that_takes_its_time(void)
{
    static const uint32_t bauds[] = { 1200U, 9600U, 115200U };

    for (size_t i = 0U; i < (sizeof(bauds) / sizeof(bauds[0])); i++)
    {
        begin(bauds[i], true);

        /* Its first byte is in just before it is too late, and 254 more follow. */
        latency = (MBM_TIMEOUT_MS * 1000U) - char_us() - 100U;
        good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 9U, values, 125U));
        TEST_ASSERT_EQUAL_HEX16_ARRAY(&holding[9], values, 125U);
    }
}

static void test_the_clock_runs_over(void)
{
    /* The tick goes over its top after 49 days, at every point of a job. */
    for (uint32_t before = 1U; before < 40U; before++)
    {
        now       = 5000000U;
        bus_quiet = 0U;
        tick_base = 0U - (5000U + before);
        begin(9600U, false);
        good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 9U, values, 2U));
        TEST_ASSERT_EQUAL_HEX16_ARRAY(&holding[9], values, 2U);
    }
}

static void test_an_interrupt_at_any_point(void)
{
    /* The end of the request falls on every microsecond of a tick, and on every line
       of a loop that never stops asking. */
    for (uint32_t offset = 0U; offset < 1000U; offset++)
    {
        now       = 5000000U + offset;
        bus_quiet = 0U;
        begin(115200U, false);
        latency = 400U;
        good(mbm_read_nb(&bus, 17U, MBM_READ_HOLDING_REGS, 9U, values, 1U));
        good(follow(0U));
        TEST_ASSERT_EQUAL_HEX16(holding[9], values[0]);
    }
}

/*
 * ****************************************************************************************************
 * Tests: when it goes wrong
 * ****************************************************************************************************
*/

/* Reads 10 registers from a slave that does something wrong, and then once more. */
static void read_with(fault_t what, uint32_t at, mbm_err_t expect)
{
    uint64_t start = now;

    memset(values, 0xA5, sizeof(values));
    fault = what;
    where = at;
    TEST_ASSERT_EQUAL(expect, mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));
    TEST_ASSERT_TRUE((now - start) < ((MBM_TIMEOUT_MS + 100U) * 1000U));

    if (expect != MBM_ERR_NONE)
    {
        TEST_ASSERT_EACH_EQUAL_HEX16(0xA5A5U, values, 10U);
    }

    TEST_ASSERT_EQUAL(expect, mbm_process(&bus));
    fault = FINE;
    good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));
    TEST_ASSERT_EQUAL_HEX16_ARRAY(&holding[50], values, 10U);
}

static void test_answers_that_are_wrong(void)
{
    begin(9600U, false);

    for (uint32_t byte = 0U; byte < 25U; byte++)
    {
        read_with(BAD_BIT, byte, MBM_ERR_CRC);
        read_with(CUT, byte, (byte == 0U) ? MBM_ERR_TIMEOUT : MBM_ERR_ANSWER);
    }

    read_with(OTHER_SLAVE, 0U, MBM_ERR_ANSWER);
    read_with(OTHER_FUNCTION, 0U, MBM_ERR_ANSWER);
    read_with(OTHER_SIZE, 0U, MBM_ERR_ANSWER);

    /* What a write is answered with is looked at in full. */
    values[0] = 3U;
    fault     = OTHER_ECHO;
    TEST_ASSERT_EQUAL(MBM_ERR_ANSWER, mbm_write(&bus, 17U, MBM_WRITE_REG, 4U, values, 1U));
    TEST_ASSERT_EQUAL(MBM_ERR_ANSWER, mbm_write(&bus, 17U, MBM_WRITE_REGS, 4U, values, 3U));
    fault = OTHER_SIZE;
    TEST_ASSERT_EQUAL(MBM_ERR_ANSWER, mbm_write(&bus, 17U, MBM_WRITE_COIL, 4U, values, 1U));
    fault = OTHER_SLAVE;
    TEST_ASSERT_EQUAL(MBM_ERR_ANSWER, mbm_write(&bus, 17U, MBM_WRITE_COILS, 4U, values, 3U));
    fault = FINE;
    good(mbm_write(&bus, 17U, MBM_WRITE_REG, 4U, values, 1U));
}

static void test_exceptions(void)
{
    static const mbm_err_t named[] = { MBM_ERR_FUNCTION, MBM_ERR_ADDRESS,  MBM_ERR_VALUE,
                                       MBM_ERR_DEVICE,   MBM_ERR_ACCEPTED, MBM_ERR_OCCUPIED };

    begin(9600U, false);

    for (uint32_t code = 1U; code <= 6U; code++)
    {
        uint64_t start = now;

        read_with(EXCEPTION, code, named[code - 1U]);
        TEST_ASSERT_EQUAL(100U + code, named[code - 1U]);

        /* It does not wait for the 25 bytes of the other answer. */
        TEST_ASSERT_TRUE((now - start) < 100000U);
    }

    read_with(EXCEPTION, 11U, (mbm_err_t)111);
    read_with(EXCEPTION, 99U, (mbm_err_t)199);
    read_with(EXCEPTION, 100U, MBM_ERR_ANSWER);
    read_with(EXCEPTION, 0U, MBM_ERR_ANSWER);
    read_with(BAD_EXCEPTION, 0U, MBM_ERR_ANSWER);
    read_with(LOST_EXCEPTION, 0U, MBM_ERR_ANSWER);
    read_with(LOST_EXCEPTION, 1U, MBM_ERR_ANSWER);

    /* To a write, whose answer is only three bytes longer. */
    fault = EXCEPTION;
    where = 2U;
    TEST_ASSERT_EQUAL(MBM_ERR_ADDRESS, mbm_write(&bus, 17U, MBM_WRITE_REGS, 4U, values, 3U));
    where = 1U;
    TEST_ASSERT_EQUAL(MBM_ERR_FUNCTION, mbm_read(&bus, 17U, MBM_READ_COILS, 4U, values, 3U));
}

static void test_bytes_that_are_overwritten(void)
{
    begin(115200U, false);

    for (uint32_t byte = 0U; byte < 24U; byte++)
    {
        read_with(OVERRUN, byte, MBM_ERR_UART);
    }

    /* The slave goes on after that. It began late, and has 24 bytes to go. */
    begin(9600U, false);
    latency = (MBM_TIMEOUT_MS * 1000U) - 5000U;
    read_with(OVERRUN, 0U, MBM_ERR_UART);
}

static void test_bytes_with_noise(void)
{
    /* The CRC says whether a byte is right, and not the noise on it. */
    for (uint32_t parity = 0U; parity < 2U; parity++)
    {
        begin(19200U, parity != 0U);

        for (uint32_t byte = 0U; byte < 25U; byte++)
        {
            read_with(NOISE, byte, MBM_ERR_NONE);
            read_with(BAD_BIT, byte, MBM_ERR_CRC);
        }
    }
}

static void test_the_master_hears_itself(void)
{
    echo = true;
    begin(9600U, false);
    good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));
    TEST_ASSERT_EQUAL_HEX16_ARRAY(&holding[50], values, 10U);
    good(mbm_write(&bus, 17U, MBM_WRITE_REGS, 60U, values, 10U));
    TEST_ASSERT_EQUAL_HEX16_ARRAY(&holding[60], values, 10U);

    /* One byte is not yet an overrun, and is not to be the first of the answer. */
    echo = false;
    good(mbm_read_nb(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));
    spend(3000U);
    receive(0x55U);
    good(follow(100U));
    TEST_ASSERT_EQUAL_HEX16_ARRAY(&holding[50], values, 10U);
}

static void test_a_uart_that_does_not_send(void)
{
    uint64_t start;

    begin(9600U, false);
    tx_answer = HAL_BUSY;
    start     = now;
    TEST_ASSERT_EQUAL(MBM_ERR_UART, mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));
    TEST_ASSERT_TRUE((now - start) < 7000U);
    TEST_ASSERT_EQUAL_HEX32(0U, port.ODR);
    TEST_ASSERT_EQUAL(MBM_ERR_UART, mbm_write(&bus, 17U, MBM_WRITE_COIL, 0U, values, 1U));
    TEST_ASSERT_EQUAL(MBM_ERR_UART, mbm_process(&bus));
    tx_answer = HAL_OK;
    good(mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));

    /* mbm_irq() is not called: found out as soon as the bytes must be through. */
    tc_lost = true;
    spend(100000U);
    start = now;
    TEST_ASSERT_EQUAL(MBM_ERR_UART, mbm_write(&bus, 17U, MBM_WRITE_REGS, 0U, values, 123U));
    TEST_ASSERT_TRUE((now - start) > (255U * char_us()));
    TEST_ASSERT_TRUE((now - start) < ((255U * 1146U) + 13000U));
    TEST_ASSERT_EQUAL_HEX32(0U, port.ODR);

    /* The slave did answer, into a driver nobody had turned off. */
    TEST_ASSERT_EQUAL_UINT32(8U, collisions);
    collisions = 0U;
    tc_lost    = false;
    good(mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));

    rx_refused = true;
    TEST_ASSERT_EQUAL(MBM_ERR_UART, mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));
    TEST_ASSERT_EQUAL_HEX32(0U, port.ODR);
    rx_refused = false;
    good(mbm_read(&bus, 17U, MBM_READ_COILS, 0U, values, 1U));
}

/*
 * ****************************************************************************************************
 * Tests: jobs
 * ****************************************************************************************************
*/

static void test_a_job_step_by_step(void)
{
    uint64_t start;

    begin(9600U, false);
    spend(100000U);
    start = now;
    good(mbm_read_nb(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));

    /* On its way at once, and nothing waited. */
    TEST_ASSERT_EQUAL_UINT32(1U, requests);
    TEST_ASSERT_TRUE((now - start) < 20U);
    TEST_ASSERT_EQUAL_UINT32(0U, pauses);
    TEST_ASSERT_EQUAL(MBM_ERR_BUSY, mbm_process(&bus));
    good(follow(100U));
    TEST_ASSERT_EQUAL_HEX16_ARRAY(&holding[50], values, 10U);
    good(mbm_process(&bus));
    good(mbm_process(&bus));

    /* What is written may change as soon as the call is back. */
    values[0] = 0x1122U;
    values[1] = 0x3344U;
    good(mbm_write_nb(&bus, 17U, MBM_WRITE_REGS, 50U, values, 2U));
    memset(values, 0, sizeof(values));
    good(follow(100U));
    TEST_ASSERT_EQUAL_HEX16(0x1122U, holding[50]);
    TEST_ASSERT_EQUAL_HEX16(0x3344U, holding[51]);
    TEST_ASSERT_EQUAL_UINT32(0U, pauses);
}

static void test_a_job_asked_about_rarely(void)
{
    static const uint32_t every[] = { 1U, 37U, 1000U, 10000U, 700000U, 5000000U };

    begin(9600U, false);

    for (size_t i = 0U; i < (sizeof(every) / sizeof(every[0])); i++)
    {
        memset(values, 0, sizeof(values));
        good(mbm_read_nb(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 100U));
        good(follow(every[i]));
        TEST_ASSERT_EQUAL_HEX16_ARRAY(&holding[50], values, 100U);

        fault = EXCEPTION;
        where = 2U;
        good(mbm_read_nb(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 100U));
        TEST_ASSERT_EQUAL(MBM_ERR_ADDRESS, follow(every[i]));
        fault = FINE;
        good(mbm_write_nb(&bus, MBM_BROADCAST, MBM_WRITE_REG, 50U, values, 1U));
        good(follow(every[i]));
    }
}

static void test_a_bus_that_has_a_job(void)
{
    uint16_t others[4] = { 9U, 9U, 9U, 9U };

    begin(9600U, false);
    good(mbm_read_nb(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));

    for (uint32_t i = 0U; i < 30U; i++)
    {
        TEST_ASSERT_EQUAL(MBM_ERR_BUSY, mbm_read_nb(&bus, 17U, MBM_READ_COILS, 0U, others, 4U));
        TEST_ASSERT_EQUAL(MBM_ERR_BUSY, mbm_write_nb(&bus, 17U, MBM_WRITE_REG, 0U, others, 1U));
        TEST_ASSERT_EQUAL(MBM_ERR_BUSY, mbm_read(&bus, 17U, MBM_READ_COILS, 0U, others, 4U));
        TEST_ASSERT_EQUAL(MBM_ERR_BUSY, mbm_write(&bus, 17U, MBM_WRITE_REG, 0U, others, 1U));
        TEST_ASSERT_EQUAL(MBM_ERR_BUSY, mbm_process(&bus));
        spend(1000U);
    }

    good(follow(100U));
    TEST_ASSERT_EQUAL_HEX16_ARRAY(&holding[50], values, 10U);
    TEST_ASSERT_EQUAL_UINT16(9U, others[0]);
    TEST_ASSERT_EQUAL_UINT32(1U, requests);

    /* One of the wrong kind says so, also when it is asked again. */
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_read_nb(&bus, 17U, MBM_READ_COILS, 0U, others, 0U));
    TEST_ASSERT_EQUAL(MBM_ERR_INVALID, mbm_process(&bus));
}

/* Another thread, while one waits in a call. */
static void meddle(void)
{
    uint16_t others[2];
    uint32_t before = requests;

    /* The first request went out before anybody waited. */
    TEST_ASSERT_TRUE(requests > 0U);
    TEST_ASSERT_EQUAL(MBM_ERR_BUSY, mbm_process(&bus));
    TEST_ASSERT_EQUAL(MBM_ERR_BUSY, mbm_read_nb(&bus, 17U, MBM_READ_COILS, 0U, others, 2U));
    TEST_ASSERT_EQUAL_UINT32(before, requests);
}

static void test_a_call_that_waits_is_left_alone(void)
{
    begin(9600U, false);
    other_thread = meddle;
    spend(100000U);
    good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));
    good(mbm_write(&bus, 17U, MBM_WRITE_REGS, 60U, values, 10U));
    TEST_ASSERT_EQUAL_UINT32(2U, requests);
    TEST_ASSERT_TRUE(pauses > 20U);

    /* And its end is one a job can follow. */
    other_thread = NULL;
    good(mbm_process(&bus));
    good(mbm_read_nb(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));
    good(follow(100U));
}

static void test_the_callback_ends_the_wait(void)
{
    /* With the callback at the last byte, and without it at the next tick. */
    begin(115200U, false);
    latency = 1300U;
    good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 2U));
    TEST_ASSERT_TRUE((now - bus_quiet) < 30U);

    rx_wired = false;
    good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 2U));
    TEST_ASSERT_EQUAL(HAS_RTOS, (now - bus_quiet) >= 30U);
}

static void test_a_callback_that_is_not_ours(void)
{
    begin(9600U, false);
    mbm_irq(&bus);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.RxState);
    good(mbm_process(&bus));
    good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));

    /* While it waits for the silence, and while it receives. */
    good(mbm_read_nb(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));
    mbm_irq(&bus);
    TEST_ASSERT_EQUAL_HEX32(HAL_UART_STATE_READY, uart.RxState);
    spend(3000U);
    TEST_ASSERT_EQUAL(MBM_ERR_BUSY, mbm_process(&bus));

    while (uart.RxState != HAL_UART_STATE_BUSY_RX)
    {
        spend(1000U);
        TEST_ASSERT_EQUAL(MBM_ERR_BUSY, mbm_process(&bus));
    }

    spend(10000U);
    mbm_irq(&bus);
    good(follow(100U));
    TEST_ASSERT_EQUAL_HEX16_ARRAY(&holding[50], values, 10U);
}

static void test_a_master_without_a_driver(void)
{
    /* RS232, or an RS485 driver that turns by itself. */
    has_de = false;
    begin(9600U, false);
    good(mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));
    fault = SILENT;
    TEST_ASSERT_EQUAL(MBM_ERR_TIMEOUT, mbm_read(&bus, 17U, MBM_READ_HOLDING_REGS, 50U, values, 10U));
    TEST_ASSERT_EQUAL_HEX32(0U, port.ODR);
}

/* Anything after anything, at any speed, with interrupts at any point. */
static void test_anything(void)
{
    static const uint32_t bauds[] = { 9600U, 19200U, 115200U, 921600U };

    for (uint32_t turn = 0U; turn < 3000U; turn++)
    {
        uint16_t       count   = (uint16_t)(1U + any(20U));
        uint16_t       address = (uint16_t)any(ALL - 20U);
        bool           read    = any(2U) == 0U;
        bool           job     = any(2U) == 0U;
        mbm_function_t function;
        mbm_err_t      err;
        uint32_t       i;

        if ((turn % 100U) == 0U)
        {
            begin(bauds[any(4U)], any(2U) == 0U);
        }

        rx_wired = any(2U) == 0U;
        echo     = any(2U) == 0U;
        latency  = ((7U * char_us()) / 2U) + any(20000U);
        fault    = (any(4U) == 0U) ? (fault_t)any(FAULTS) : FINE;
        where    = any(4U) + ((fault == EXCEPTION) ? 1U : 0U);
        spend(any(4000U));

        if (read)
        {
            static const mbm_function_t reads[] = { MBM_READ_COILS, MBM_READ_INPUTS,
                                                    MBM_READ_HOLDING_REGS, MBM_READ_INPUT_REGS };

            function = reads[any(4U)];
            memset(values, 0xA5, sizeof(values));

            if (job)
            {
                good(mbm_read_nb(&bus, 17U, function, address, values, count));
                err = follow(1U + any(3000U));
            }
            else
            {
                err = mbm_read(&bus, 17U, function, address, values, count);
            }

            /* A byte of the data that is another one, CRC and all, is nothing anybody
               could see. */
            for (i = 0U; (i < count) && (fault != OTHER_ECHO); i++)
            {
                uint16_t is = (function == MBM_READ_COILS)          ? coils[address + i]
                              : (function == MBM_READ_INPUTS)       ? inputs[address + i]
                              : (function == MBM_READ_HOLDING_REGS) ? holding[address + i]
                                                                    : input_regs[address + i];

                TEST_ASSERT_EQUAL_HEX16((err == MBM_ERR_NONE) ? is : 0xA5A5U, values[i]);
            }
        }
        else
        {
            for (i = 0U; i < count; i++)
            {
                values[i] = (uint16_t)any(65536U);
            }

            function = (count == 1U) ? MBM_WRITE_REG : MBM_WRITE_REGS;

            if (job)
            {
                good(mbm_write_nb(&bus, 17U, function, address, values, count));
                err = follow(1U + any(3000U));
            }
            else
            {
                err = mbm_write(&bus, 17U, function, address, values, count);
            }

            TEST_ASSERT_EQUAL_HEX16_ARRAY(values, &holding[address], count);
        }

        switch (fault)
        {
            case FINE:
            case NOISE:
                good(err);
                break;

            case SILENT:
                TEST_ASSERT_EQUAL(MBM_ERR_TIMEOUT, err);
                break;

            case BAD_BIT:
                TEST_ASSERT_EQUAL(MBM_ERR_CRC, err);
                break;

            case CUT:
                TEST_ASSERT_EQUAL((where == 0U) ? MBM_ERR_TIMEOUT : MBM_ERR_ANSWER, err);
                break;

            case EXCEPTION:
                TEST_ASSERT_EQUAL(100U + where, err);
                break;

            case OVERRUN:
                TEST_ASSERT_EQUAL(MBM_ERR_UART, err);
                break;

            case OTHER_ECHO:
                if (!read)
                {
                    TEST_ASSERT_EQUAL(MBM_ERR_ANSWER, err);
                }
                break;

            default:
                TEST_ASSERT_EQUAL(MBM_ERR_ANSWER, err);
                break;
        }
    }
}

/*
 * ****************************************************************************************************
 * Tests: 32 bits in two registers
 * ****************************************************************************************************
*/

static void test_the_four_orders(void)
{
    static const struct
    {
        mbm_order_t order;
        uint16_t    regs[2];

    } orders[] = {
        { MBM_ORDER_ABCD, { 0x4148U, 0xF5C3U } },
        { MBM_ORDER_CDAB, { 0xF5C3U, 0x4148U } },
        { MBM_ORDER_BADC, { 0x4841U, 0xC3F5U } },
        { MBM_ORDER_DCBA, { 0xC3F5U, 0x4841U } },
    };

    for (size_t i = 0U; i < 4U; i++)
    {
        uint16_t regs[2] = { 0U, 0U };

        TEST_ASSERT_EQUAL_HEX32(0x4148F5C3U, mbm_to_u32(orders[i].regs, orders[i].order));
        TEST_ASSERT_TRUE(mbm_to_float(orders[i].regs, orders[i].order) == 12.56f);
        mbm_from_u32(regs, 0x4148F5C3U, orders[i].order);
        TEST_ASSERT_EQUAL_HEX16_ARRAY(orders[i].regs, regs, 2U);
        memset(regs, 0, sizeof(regs));
        mbm_from_float(regs, 12.56f, orders[i].order);
        TEST_ASSERT_EQUAL_HEX16_ARRAY(orders[i].regs, regs, 2U);
    }
}

/*
 * ****************************************************************************************************
 * Main
 * ****************************************************************************************************
*/

int main(void)
{
    UNITY_BEGIN();

    RUN_TEST(test_null_pointers);
    RUN_TEST(test_init_looks_at_the_uart);
    RUN_TEST(test_init_looks_at_the_dma);
    RUN_TEST(test_init_leaves_the_bus_to_the_others);
    RUN_TEST(test_no_init_and_no_mutex);
    RUN_TEST(test_the_bytes_of_every_request);
    RUN_TEST(test_reads_of_every_size);
    RUN_TEST(test_writes_of_every_size);
    RUN_TEST(test_what_does_not_fit_is_refused);
    RUN_TEST(test_a_write_to_every_slave);
    RUN_TEST(test_silence_between_two_frames);
    RUN_TEST(test_a_slave_that_is_not_there);
    RUN_TEST(test_a_slave_that_takes_its_time);
    RUN_TEST(test_the_clock_runs_over);
    RUN_TEST(test_an_interrupt_at_any_point);
    RUN_TEST(test_answers_that_are_wrong);
    RUN_TEST(test_exceptions);
    RUN_TEST(test_bytes_that_are_overwritten);
    RUN_TEST(test_bytes_with_noise);
    RUN_TEST(test_the_master_hears_itself);
    RUN_TEST(test_a_uart_that_does_not_send);
    RUN_TEST(test_a_job_step_by_step);
    RUN_TEST(test_a_job_asked_about_rarely);
    RUN_TEST(test_a_bus_that_has_a_job);
    RUN_TEST(test_a_call_that_waits_is_left_alone);
    RUN_TEST(test_the_callback_ends_the_wait);
    RUN_TEST(test_a_callback_that_is_not_ours);
    RUN_TEST(test_a_master_without_a_driver);
    RUN_TEST(test_anything);
    RUN_TEST(test_the_four_orders);

    return UNITY_END();
}
