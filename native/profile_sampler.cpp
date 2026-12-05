// A sampling profiler for mica_line, for want of Instruments: link it in and
// every SIGPROF records the interrupted PC; at exit they are written, with the
// image slide, to $PROF_OUT (prof.txt by default) for tools/profile_report.py.
//
// macOS delivers SIGPROF at about 700 Hz whatever interval is asked for, and
// samples that land in the signal trampoline are the profiler's own cost;
// the report counts them separately. Built by `make -C native profile`.
#include <csignal>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <mach-o/dyld.h>
#include <sys/time.h>
#include <sys/ucontext.h>

namespace {
constexpr size_t MAX = 1 << 22;
uintptr_t samples[MAX];
size_t count;

void on_prof(int, siginfo_t *, void *context)
{
    auto *uc = static_cast<ucontext_t *>(context);
    if(count < MAX) samples[count++] = uc->uc_mcontext->__ss.__pc;
}

struct Profiler {
    Profiler()
    {
        struct sigaction sa {};
        sa.sa_sigaction = on_prof;
        sa.sa_flags = SA_SIGINFO | SA_RESTART;
        sigaction(SIGPROF, &sa, nullptr);
        itimerval t{{0, 100}, {0, 100}};
        setitimer(ITIMER_PROF, &t, nullptr);
    }
    ~Profiler()
    {
        itimerval off{};
        setitimer(ITIMER_PROF, &off, nullptr);
        FILE *f = std::fopen(std::getenv("PROF_OUT") ? std::getenv("PROF_OUT") : "prof.txt", "w");
        // The image slide, so addresses can be symbolised against the file.
        std::fprintf(f, "slide %lx\n", (unsigned long)_dyld_get_image_vmaddr_slide(0));
        for(size_t i = 0; i < count; ++i) std::fprintf(f, "%lx\n", (unsigned long)samples[i]);
        std::fclose(f);
    }
} profiler;
}
