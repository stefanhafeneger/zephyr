/*
 * SPDX-FileCopyrightText: Copyright (c) 2026 Stefan Hafeneger
 * SPDX-License-Identifier: Apache-2.0
 */

/* Cortex-M0+ start-up code; the Cortex-M4's vector table follows 1 KB up. */
KEEP(*(.m0p_vectors))
KEEP(*(.m0p_text))
. = 0x400;
