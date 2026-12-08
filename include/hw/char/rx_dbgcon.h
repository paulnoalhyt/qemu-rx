/*
 * Renesas RX E1/E2 debugger virtual console
 *
 * This program is free software; you can redistribute it and/or modify it
 * under the terms and conditions of the GNU General Public License,
 * version 2 or later, as published by the Free Software Foundation.
 */
#ifndef HW_CHAR_RX_DBGCON_H
#define HW_CHAR_RX_DBGCON_H

#include "chardev/char-fe.h"
#include "qom/object.h"

#define TYPE_RX_DBGCON "rx-dbgcon"
OBJECT_DECLARE_SIMPLE_TYPE(RXDbgConState, RX_DBGCON)

/* send debugger console output to another frontend when no chardev is set */
void rx_dbgcon_set_output_fallback(RXDbgConState *s, CharFrontend *fe);

#endif
