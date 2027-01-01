/* LD_PRELOAD shim: measures the effective core frequency right before tic() and
 * right after toc() of upstream's timers, without touching the timed section.
 * Only CLOCK_MONOTONIC calls made from the main executable are handled (the
 * Julia runtime also reads that clock). One line per timed section goes to
 * $FREQ_LOG: f_before_GHz f_after_GHz wall_s thread_cpu_s */
#define _GNU_SOURCE
#include <dlfcn.h>
#include <link.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>

typedef int (*clock_fn)(clockid_t, struct timespec *);
static clock_fn real_clock;
static ElfW(Addr) exe_lo, exe_hi;
static int calls;
static double f_before, wall0, cpu0;

static double now(clockid_t id)
{
    struct timespec t;
    real_clock(id, &t);
    return (double)t.tv_sec + 1e-9 * (double)t.tv_nsec;
}

static double probe(void)
{
    const long n = 100000;              /* 100 dependent additions per turn */
    long i = n, x = 1;
    double t0 = now(CLOCK_MONOTONIC);
    __asm__ volatile("1:\n .rept 100\n add %2, %1\n .endr\n dec %0\n jnz 1b\n"
                     : "+r"(i), "+r"(x) : "r"(3L) : "cc");
    return 100.0 * (double)n / (now(CLOCK_MONOTONIC) - t0) * 1e-9;
}

static int first_object(struct dl_phdr_info *info, size_t size, void *data)
{
    (void)size; (void)data;
    for (int i = 0; i < info->dlpi_phnum; ++i)
        if (info->dlpi_phdr[i].p_type == PT_LOAD && (info->dlpi_phdr[i].p_flags & PF_X)) {
            exe_lo = info->dlpi_addr + info->dlpi_phdr[i].p_vaddr;
            exe_hi = exe_lo + info->dlpi_phdr[i].p_memsz;
        }
    return 1;                           /* the first object is the executable */
}

__attribute__((constructor)) static void setup(void)
{
    *(void **)&real_clock = dlsym(RTLD_NEXT, "clock_gettime");
    dl_iterate_phdr(first_object, NULL);
}

int clock_gettime(clockid_t id, struct timespec *ts)
{
    ElfW(Addr) from = (ElfW(Addr))__builtin_return_address(0);
    if (!real_clock) setup();
    if (id != CLOCK_MONOTONIC || from < exe_lo || from >= exe_hi)
        return real_clock(id, ts);
    if (calls++ % 2 == 0) {             /* tic */
        f_before = probe();
        cpu0 = now(CLOCK_THREAD_CPUTIME_ID);
        wall0 = now(CLOCK_MONOTONIC);
        return real_clock(id, ts);
    }
    int r = real_clock(id, ts);         /* toc */
    double wall = now(CLOCK_MONOTONIC) - wall0, cpu = now(CLOCK_THREAD_CPUTIME_ID) - cpu0;
    double f_after = probe();
    const char *name = getenv("FREQ_LOG");
    FILE *f = name ? fopen(name, "a") : NULL;
    if (f) {
        fprintf(f, "%.4f %.4f %.6f %.6f\n", f_before, f_after, wall, cpu);
        fclose(f);
    }
    return r;
}
