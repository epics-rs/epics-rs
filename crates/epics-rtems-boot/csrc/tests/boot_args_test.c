/*
 * The boundary set for the functions of boot_args.h, run by
 * `scripts/csrc-check.sh` on every CI runner.
 *
 * Written in C rather than as a Rust `#[test]` on purpose: linking this
 * translation unit into the crate's own targets would put a build-script
 * artefact on the link line of every host binary that depends on
 * `epics-rtems-boot` — `epics-ca-rs` depends on it unconditionally — and that
 * package's contract is that it costs a host build nothing. A standalone driver
 * keeps the blast radius at zero and still runs the real code.
 *
 * One case per boundary, not one per story: what breaks a tokeniser is the
 * quote/separator edges and the capacity edge, not a plausible command line.
 */

#include <stdio.h>
#include <string.h>

#include "boot_args.h"

static int failures = 0;

static void check_argv(const char *what, const char *cmdline, int cap,
                       const char *const *want, int want_argc)
{
    char buf[1024];
    char *argv[EPICS_RTEMS_MAX_BOOT_ARGS + 2];
    int argc;
    int i;

    if (cap > (int)(sizeof(argv) / sizeof(argv[0]))) {
        printf("FAIL %s: cap %d exceeds the driver's argv\n", what, cap);
        ++failures;
        return;
    }
    if (strlen(cmdline) >= sizeof(buf)) {
        printf("FAIL %s: cmdline does not fit the driver's buffer\n", what);
        ++failures;
        return;
    }
    strcpy(buf, cmdline);

    argc = epics_rtems_build_boot_argv(buf, argv, cap);

    if (argc != want_argc) {
        printf("FAIL %s: argc %d, want %d\n", what, argc, want_argc);
        ++failures;
        return;
    }
    for (i = 0; i < want_argc; ++i) {
        if (argv[i] == NULL || strcmp(argv[i], want[i]) != 0) {
            printf("FAIL %s: argv[%d] = [%s], want [%s]\n", what, i,
                   argv[i] == NULL ? "(null)" : argv[i], want[i]);
            ++failures;
            return;
        }
    }
    if (argv[argc] != NULL) {
        printf("FAIL %s: argv[%d] is not NULL\n", what, argc);
        ++failures;
        return;
    }
    printf("ok   %s\n", what);
}

/* One boot: what the leases before and after the end of the wait bring. */
static void check_dhcp_boot(const char *what, int bound, const char *before,
                            const char *after, const char *want)
{
    static struct epics_rtems_dhcp_cmdline dhcp;
    char compiled_in[] = "C=1 D=2";
    char *cmdline = compiled_in;
    char *argv[4];
    int got;

    memset(&dhcp, 0, sizeof(dhcp));
    if (bound) {
        epics_rtems_dhcp_bound(&dhcp, before);
    }
    got = epics_rtems_dhcp_is_bound(&dhcp);
    if (got != bound || epics_rtems_dhcp_close(&dhcp, &cmdline) != bound) {
        printf("FAIL %s: bound %d, want %d\n", what, got, bound);
        ++failures;
        return;
    }
    epics_rtems_build_boot_argv(cmdline, argv, 4);
    epics_rtems_dhcp_bound(&dhcp, after);
    if (strcmp(argv[1], want) != 0) {
        printf("FAIL %s: argv[1] = [%s], want [%s]\n", what, argv[1], want);
        ++failures;
        return;
    }
    printf("ok   %s\n", what);
}

/* `want` is NULL when `value` must be refused for not fitting `cap`. */
static void check_dhcp_string(const char *what, const char *value, size_t cap,
                              const char *want, size_t want_len)
{
    char buf[64] = "before";
    size_t len = epics_rtems_copy_dhcp_string(value, buf, cap);

    if (len != want_len) {
        printf("FAIL %s: length %zu, want %zu\n", what, len, want_len);
        ++failures;
        return;
    }
    if (strcmp(buf, want != NULL ? want : "before") != 0) {
        printf("FAIL %s: [%s], want [%s]\n", what, buf,
               want != NULL ? want : "before");
        ++failures;
        return;
    }
    printf("ok   %s\n", what);
}

#define CAP ((int)(EPICS_RTEMS_MAX_BOOT_ARGS + 2))

int main(void)
{
    /* An unset EPICS_RTEMS_CMDLINE is the default, so this is every image
     * nobody configured: argv[0] alone, and the IOC takes its own defaults. */
    {
        static const char *const want[] = {"rtems-ioc"};
        check_argv("empty command line yields argv[0] alone", "", CAP, want, 1);
    }
    {
        static const char *const want[] = {"rtems-ioc", "EPICS_CA_SERVER_PORT=5099"};
        check_argv("one token", "EPICS_CA_SERVER_PORT=5099", CAP, want, 2);
    }
    /* Runs of separators, and both kinds, collapse — a hand-edited U-Boot
     * variable is full of them. */
    {
        static const char *const want[] = {"rtems-ioc", "A=1", "B=2", "/db/site.db"};
        check_argv("mixed and repeated separators collapse",
                   "  A=1\t\t B=2   /db/site.db  ", CAP, want, 4);
    }
    /* The case the quoting exists for: an address LIST is one value. Split
     * naively, "10.0.2.3" would arrive as a database file name. */
    {
        static const char *const want[] = {"rtems-ioc",
                                           "EPICS_CA_ADDR_LIST=10.0.2.2 10.0.2.3"};
        check_argv("a quoted value keeps its spaces",
                   "EPICS_CA_ADDR_LIST=\"10.0.2.2 10.0.2.3\"", CAP, want, 2);
    }
    {
        static const char *const want[] = {"rtems-ioc",
                                           "EPICS_CA_ADDR_LIST=10.0.2.2 10.0.2.3"};
        check_argv("quoting the whole assignment is the same token",
                   "\"EPICS_CA_ADDR_LIST=10.0.2.2 10.0.2.3\"", CAP, want, 2);
    }
    {
        static const char *const want[] = {"rtems-ioc", "X=a b"};
        check_argv("single quotes group too", "X='a b'", CAP, want, 2);
    }
    /* A quote group opens and closes mid-token; the quotes leave the token and
     * the halves join. */
    {
        static const char *const want[] = {"rtems-ioc", "ab cd", "e"};
        check_argv("a group closing mid-token rejoins", "a\"b c\"d e", CAP, want, 3);
    }
    /* The other quote character inside a group is data, not syntax. */
    {
        static const char *const want[] = {"rtems-ioc", "X=it's here"};
        check_argv("the other quote inside a group is data",
                   "\"X=it's here\"", CAP, want, 2);
    }
    /* An unterminated quote runs to the end rather than dropping the tail: a
     * truncated EPICS_CA_ADDR_LIST is a wrong address list. */
    {
        static const char *const want[] = {"rtems-ioc", "X=a b"};
        check_argv("an unterminated quote runs to the end", "X=\"a b", CAP, want, 2);
    }
    /* An empty quoted string is still a token — `X=` and `""` both reach the
     * IOC, which is what lets a site clear an inherited value. */
    {
        static const char *const want[] = {"rtems-ioc", "", "Y=2"};
        check_argv("an empty quoted token survives", "\"\" Y=2", CAP, want, 3);
    }
    /* The capacity edge. cap 3 holds argv[0], one token and the NULL, so the
     * second token is dropped and reported. */
    {
        static const char *const want[] = {"rtems-ioc", "A=1"};
        check_argv("tokens past capacity are dropped, not written",
                   "A=1 B=2 C=3", 3, want, 2);
    }
    /* Exactly full is not overflow. */
    {
        static const char *const want[] = {"rtems-ioc", "A=1", "B=2"};
        check_argv("a full argv is not an overflow", "A=1 B=2", 4, want, 3);
    }

    check_dhcp_string("a DHCP string without escapes is copied", "A=1 B=2", 64,
                      "A=1 B=2", 7);
    check_dhcp_string("dhcpcd's backslash before a quote goes",
                      "L=\\\"10.0.2.2 10.0.2.3\\\"", 64,
                      "L=\"10.0.2.2 10.0.2.3\"", 21);
    check_dhcp_string("every character dhcpcd escapes comes back",
                      "\\\"\\'\\$\\`\\\\\\|\\&", 64, "\"'$`\\|&", 7);
    check_dhcp_string("a byte dhcpcd writes in octal comes back",
                      "a\\011b\\303\\2511", 64, "a\tb\303\2511", 6);
    check_dhcp_string("a sent backslash before digits is no octal byte",
                      "\\\\011", 64, "\\011", 4);
    check_dhcp_string("a string that fills the buffer fits", "\\\"ab\\\"", 5,
                      "\"ab\"", 4);
    check_dhcp_string("a string one too long leaves the buffer", "\\\"ab\\\"", 4,
                      NULL, 4);

    check_dhcp_boot("a DHCP line replaces the compiled-in one", 1, "X=1 Y=2",
                    NULL, "X=1");
    check_dhcp_boot("a lease without a line keeps the compiled-in one", 1, NULL,
                    NULL, "C=1");
    check_dhcp_boot("a second lease leaves argv alone", 1, "X=1 Y=2", "Z=3 W=4",
                    "X=1");
    check_dhcp_boot("a line of the second lease only is not taken", 1, NULL,
                    "Z=3 W=4", "C=1");
    check_dhcp_boot("a lease after the wait leaves argv alone", 0, NULL,
                    "Z=3 W=4", "C=1");
    {
        static char line[EPICS_RTEMS_BOOT_CMDLINE_SIZE + 1];

        memset(line, 'x', sizeof(line) - 1);
        check_dhcp_boot("a DHCP line too long is not taken", 1, line, NULL,
                        "C=1");
        line[sizeof(line) - 2] = '\0';
        check_dhcp_boot("a DHCP line that just fits is taken", 1, line, NULL,
                        line);
    }

    if (failures != 0) {
        printf("\n%d boot-argument case(s) failed\n", failures);
        return 1;
    }
    printf("\nall boot-argument cases passed\n");
    return 0;
}
