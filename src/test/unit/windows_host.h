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

// Included only by the native Windows host-test build.
#include <stdint.h>
#include <string.h>
#include <ctype.h>

#if defined(_WIN64) && !defined(CANARD_64_BIT)
// MinGW does not provide the __WORDSIZE macro used by libcanard.
#define CANARD_64_BIT 1
#endif

#define ffs __builtin_ffs
#ifdef __cplusplus
#define _Static_assert static_assert
#endif

static inline char *host_strsep(char **cursor, const char *delimiters)
{
    char *start = *cursor;
    if (!start) {
        return NULL;
    }
    char *end = start + strcspn(start, delimiters);
    if (*end) {
        *end = 0;
        *cursor = end + 1;
    } else {
        *cursor = NULL;
    }
    return start;
}
#define strsep host_strsep

static inline char *host_strcasestr(const char *text, const char *needle)
{
    do {
        const char *a = text;
        const char *b = needle;
        while (*a && *b && tolower((unsigned char)*a) == tolower((unsigned char)*b)) {
            a++;
            b++;
        }
        if (!*b) {
            return (char *)text;
        }
    } while (*text++);
    return NULL;
}
#define strcasestr host_strcasestr
