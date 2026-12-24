/*
 * The boot command line's tokeniser. See boot_args.h for why it is its own
 * translation unit rather than a static function inside rtems_init.c.
 */

#include <stdio.h>

#include "boot_args.h"

int epics_rtems_build_boot_argv(char *cmdline, char **argv, int argv_cap)
{
    const int maxargc = argv_cap - 1;
    char *src = cmdline;
    char *dst = cmdline;
    int argc = 0;
    int refused = 0;

    argv[argc++] = "rtems-ioc";

    for (;;) {
        char quote = '\0';
        char *token;

        while (*src == ' ' || *src == '\t') {
            ++src;
        }
        if (*src == '\0') {
            break;
        }

        token = dst;
        while (*src != '\0' && (quote != '\0' || (*src != ' ' && *src != '\t'))) {
            if (quote == '\0' && (*src == '"' || *src == '\'')) {
                quote = *src++;
            } else if (quote != '\0' && *src == quote) {
                quote = '\0';
                ++src;
            } else {
                *dst++ = *src++;
            }
        }
        if (*src != '\0') {
            ++src; /* the separator, now free to hold this token's NUL */
        }
        *dst++ = '\0';

        if (argc < maxargc) {
            argv[argc++] = token;
        } else {
            ++refused;
        }
    }

    argv[argc] = NULL;

    if (refused != 0) {
        printf("rtems-boot: ***** boot command line has %d token(s) more than "
               "the %d this image can hold; THEY WERE DROPPED. Raise "
               "EPICS_RTEMS_MAX_BOOT_ARGS and rebuild. *****\n",
               refused, maxargc - 1);
    }
    return argc;
}

static int is_octal(char c)
{
    return c >= '0' && c <= '7';
}

static char next_dhcp_char(const char **value)
{
    const char *s = *value;
    char c = *s++;

    if (c == '\\' && *s != '\0') {
        c = *s++;
        if (is_octal(c) && is_octal(s[0]) && is_octal(s[1])) {
            c = (char)(((c - '0') << 6) | ((s[0] - '0') << 3) | (s[1] - '0'));
            s += 2;
        }
    }
    *value = s;
    return c;
}

size_t epics_rtems_copy_dhcp_string(const char *value, char *buf, size_t cap)
{
    const char *s;
    size_t len = 0;

    for (s = value; *s != '\0'; ++len) {
        next_dhcp_char(&s);
    }
    if (len < cap) {
        for (s = value; *s != '\0';) {
            *buf++ = next_dhcp_char(&s);
        }
        *buf = '\0';
    }
    return len;
}

static int leave_waiting(struct epics_rtems_dhcp_cmdline *dhcp, int state)
{
    int waiting = EPICS_RTEMS_DHCP_WAITING;

    return __atomic_compare_exchange_n(&dhcp->state, &waiting, state, 0,
                                       __ATOMIC_ACQ_REL, __ATOMIC_ACQUIRE);
}

int epics_rtems_dhcp_is_bound(const struct epics_rtems_dhcp_cmdline *dhcp)
{
    return __atomic_load_n(&dhcp->state, __ATOMIC_ACQUIRE) ==
           EPICS_RTEMS_DHCP_BOUND;
}

void epics_rtems_dhcp_bound(struct epics_rtems_dhcp_cmdline *dhcp,
                            const char *value)
{
    if (__atomic_load_n(&dhcp->state, __ATOMIC_ACQUIRE) ==
        EPICS_RTEMS_DHCP_WAITING) {
        if (value != NULL) {
            size_t len = epics_rtems_copy_dhcp_string(value, dhcp->text,
                                                      sizeof(dhcp->text));

            dhcp->sent = len < sizeof(dhcp->text);
            if (!dhcp->sent) {
                printf("rtems-boot: ***** DHCP rtems_cmdline is %lu bytes, "
                       "buffer is %lu; IGNORED. Raise "
                       "EPICS_RTEMS_BOOT_CMDLINE_SIZE and rebuild. *****\n",
                       (unsigned long)len, (unsigned long)sizeof(dhcp->text));
            }
        }
        if (leave_waiting(dhcp, EPICS_RTEMS_DHCP_BOUND)) {
            return;
        }
    }
    if (value != NULL) {
        printf("rtems-boot: ***** DHCP rtems_cmdline IGNORED: this boot has "
               "its command line already. *****\n");
    }
}

int epics_rtems_dhcp_close(struct epics_rtems_dhcp_cmdline *dhcp,
                           char **cmdline)
{
    if (leave_waiting(dhcp, EPICS_RTEMS_DHCP_CLOSED) ||
        !epics_rtems_dhcp_is_bound(dhcp)) {
        return 0;
    }
    if (dhcp->sent) {
        *cmdline = dhcp->text;
    }
    return 1;
}
