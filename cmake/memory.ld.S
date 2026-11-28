/*
 * Application memory regions derived from boards/<board>/mubl/board.h so the bootloader and
 * application share one definition of the flash and RAM map.
 */
#include "board.h"
#include "mubl_config.h"

MEMORY
{
    FLASH        (rx) : ORIGIN = MUBL_APP_BASE, LENGTH = MUBL_APP_SIZE
    CONFIG_FLASH (r)  : ORIGIN = MUBL_APP_BASE + MUBL_APP_SIZE, LENGTH = 4K
    RAM          (rw) : ORIGIN = MUBL_RAM_BASE + MUBL_RAM_RESERVED, LENGTH = MUBL_RAM_SIZE - MUBL_RAM_RESERVED
}
