/**
 * @file        mbm_config.h
 * @brief       Settings of mbm. This file is yours: an update keeps it.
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

#ifndef MBM_CONFIG_H
#define MBM_CONFIG_H

/*
 * ****************************************************************************************************
 * Configuration
 * ****************************************************************************************************
*/

/* USER CODE BEGIN MBM_CONFIGURATION */

/* What moves the bytes. One of:
     MBM_TRANSFER_INTERRUPT  the UART's interrupt, once for each byte
     MBM_TRANSFER_DMA        the DMA, with nothing for the CPU to do on the way
   The interrupt is all it takes up to 38400 baud. Above that, DMA is for a program
   that keeps interrupts waiting, or a CPU with much to do. It needs two channels of
   the UART in CubeMX, one for TX and one for RX, both in Normal mode. */
#define MBM_TRANSFER            MBM_TRANSFER_INTERRUPT

/* How long a slave may take to begin its answer, in milliseconds, 1 to 60000. The
   time its bytes need on the wire comes on top by itself. Most answer within 100.
   A slave that is not there costs this long each time. */
#define MBM_TIMEOUT_MS          500U

/* How long the bus is left alone after a write to every slave, in milliseconds, 1
   to 60000. None of them answers that, so this is their time to carry it out. The
   Modbus standard says 100 to 200. */
#define MBM_BROADCAST_MS        200U

/* USER CODE END MBM_CONFIGURATION */

#endif /* MBM_CONFIG_H */
