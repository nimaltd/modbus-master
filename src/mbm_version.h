/**
 * @file        mbm_version.h
 * @brief       The version of mbm, written by libNIMA from libnima.yml.
 *
 * Change version: in libnima.yml, not this file. libNIMA writes it again on every
 * install, and its editor whenever it saves libnima.yml.
 *
 * SPDX-License-Identifier: Apache-2.0
 */

#ifndef MBM_VERSION_H
#define MBM_VERSION_H

#define MBM_VERSION_MAJOR      2
#define MBM_VERSION_MINOR      0
#define MBM_VERSION_PATCH      0

/** The version as one number, for #if MBM_VERSION >= MBM_VERSION_OF(1, 2, 0). */
#define MBM_VERSION_OF(major, minor, patch)  ((major) * 65536UL + (minor) * 256UL + (patch))
#define MBM_VERSION            MBM_VERSION_OF(MBM_VERSION_MAJOR, MBM_VERSION_MINOR, MBM_VERSION_PATCH)

/** The version as text, such as "1.2.0", made from the three numbers. */
#define MBM_VERSION_STRING     MBM_VERSION_TEXT(MBM_VERSION_MAJOR) "." \
                               MBM_VERSION_TEXT(MBM_VERSION_MINOR) "." \
                               MBM_VERSION_TEXT(MBM_VERSION_PATCH)
#define MBM_VERSION_TEXT(x)    MBM_VERSION_TEXT_(x)
#define MBM_VERSION_TEXT_(x)   #x

#endif /* MBM_VERSION_H */
