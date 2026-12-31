# Recorded RTEMS API

The declarations that `rtems_init.c` and `rtems_shell_cmds.c` use, copied from
an installed RTEMS 6 BSP. With them `scripts/csrc-check.sh` compiles both files
on a host with `-Wall -Wextra -Werror`, since no CI runner has an RTEMS
compiler. `rtems_config.c` and `rtems_stats.c` are compiled only by an image
build.

To add a declaration, copy it byte for byte and in one piece between

```c
/* @rtems-api <header> */
/* @rtems-api-end */
```

from `$RTEMS_BSP_PREFIX/arm-rtems6/$RTEMS_BSP/lib/include` (BSP) or
`$RTEMS_BSP_PREFIX/arm-rtems6/include` (newlib). Lines of our own stand under
`/* @rtems-api-local: <why> */`. Then compare the copies with the BSP and
compile:

```bash
RTEMS_BSP_PREFIX=~/rtems-bsp/6 ./scripts/rtems-api-check.sh
./scripts/csrc-check.sh
```
