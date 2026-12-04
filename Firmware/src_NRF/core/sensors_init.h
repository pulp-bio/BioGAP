/*
 * ----------------------------------------------------------------------
 *
 * File: sensors_init.h
 *
 * Last edited: 02.12.2026
 *
 * Copyright (C) 2026, ETH Zurich and University of Bologna.
 *
 * Authors:
 * - Giusy Spacone (gspacone@iis.ee.ethz.ch), ETH Zurich
 * ----------------------------------------------------------------------
 * SPDX-License-Identifier: Apache-2.0
 *
 * Licensed under the Apache License, Version 2.0 (the License); you may
 * not use this file except in compliance with the License.
 * You may obtain a copy of the License at
 *
 * www.apache.org/licenses/LICENSE-2.0
 *
 * Unless required by applicable law or agreed to in writing, software
 * distributed under the License is distributed on an AS IS BASIS, WITHOUT
 * WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
 * See the License for the specific language governing permissions and
 * limitations under the License.
 */

#ifndef SENSORS_INIT_H
#define SENSORS_INIT_H

/**
 * @brief nRF-side init of all compiled-in sensors (SPI_A, ADS, dummy, mic,
 * IMU, PPG, WULPUS, board sync, mmWave, Sense-Trigger).
 * - shield rails stay off; each sensor powers up on its start command
 * @return 0 on success, non-zero -> main() returns (SPI_A / ADS pin failure).
 */
int sensors_init(void);

#endif // SENSORS_INIT_H
