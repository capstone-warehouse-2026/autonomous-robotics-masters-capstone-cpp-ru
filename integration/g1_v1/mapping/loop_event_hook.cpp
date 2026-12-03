// Developer instrumentation: observe the real Karto event, then forward unchanged.
// This must be loaded before libkartoSlamToolbox.so using LD_PRELOAD.
#include <string>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <dlfcn.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

// Export the exact nonvirtual C++ member symbol using its Linux x86_64 ABI:
// the implicit `this` pointer is the first argument. Avoid Karto headers/RTTI
// because ros2 run initially preloads this library into its Python launcher.
extern "C" void g1_karto_end_loop(const void *, const std::string &)
  asm("_ZNK5karto6Mapper18FireEndLoopClosureERKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEE");

extern "C" void g1_karto_end_loop(const void * mapper, const std::string & info)
{
  using Original = void (*)(const void *, const std::string &);
  static const auto original = reinterpret_cast<Original>(dlsym(RTLD_NEXT,
    "_ZNK5karto6Mapper18FireEndLoopClosureERKNSt7__cxx1112basic_stringIcSt11char_traitsIcESaIcEEE"));
  if (!original) {
    std::fputs("G1_LOOP_HOOK_FATAL original FireEndLoopClosure missing\n", stderr);
    std::abort();
  }
  original(mapper, info);
  static std::atomic<unsigned long> count{0};
  const auto number = ++count;
  const double wall_s = std::chrono::duration<double>(
    std::chrono::system_clock::now().time_since_epoch()).count();
  std::fprintf(stderr,
    "G1_KARTO_LOOP_CLOSED {\"schema\":1,\"event\":\"Mapper::FireEndLoopClosure\","
    "\"pid\":%d,\"count\":%lu,\"unix_wall_s\":%.6f}\n",
    static_cast<int>(getpid()), number, wall_s);
  std::fflush(stderr);
  const char * csv_path = std::getenv("G1_LOOP_EVENT_CSV");
  if (csv_path && *csv_path) {
    const int fd = open(csv_path, O_WRONLY | O_APPEND | O_CREAT | O_CLOEXEC, 0644);
    if (fd >= 0) {
      struct stat metadata{};
      if (fstat(fd, &metadata) == 0 && metadata.st_size == 0)
        dprintf(fd, "unix_wall_s,pid,event_count,event\n");
      dprintf(fd, "%.6f,%d,%lu,Mapper::FireEndLoopClosure\n", wall_s,
        static_cast<int>(getpid()), number);
      close(fd);
    } else {
      std::perror("G1_LOOP_EVENT_CSV");
    }
  }
}
