/*
 * This file is part of Betaflight.
 *
 * Betaflight is free software. You can redistribute this software
 * and/or modify this software under the terms of the GNU General
 * Public License as published by the Free Software Foundation,
 * either version 3 of the License, or (at your option) any later
 * version.
 *
 * Betaflight is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.
 *
 * See the GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public
 * License along with this software.
 *
 * If not, see <http://www.gnu.org/licenses/>.
 */

#pragma once

#ifdef USE_ASCENT

#include <stdbool.h>
#include <stdint.h>

#define ASCENT_CHUNK 480
#define ASCENT_RING_SIZE 4096

void ascentInit(void);
void ascentUpdate(void);
void ascentBeginFrame(void);
void ascentEndFrame(void);
// Framed writes are committed or dropped as a whole.
void ascentWrite(const uint8_t *data, int len);
int ascentWriteFree(void);
bool ascentFlushed(void);
bool ascentIsAvailable(void);

#include <string.h>
static inline void ascentWriteByte(uint8_t value)
{
    ascentWrite(&value, 1);
}
#endif
