// Инструмент разработчика: наблюдаем настоящее событие Karto и передаём вызов без изменений.
// Библиотеку нужно загрузить до libkartoSlamToolbox.so через LD_PRELOAD.
#include <string>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <dlfcn.h>
#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

// Экспортируем точное имя невиртуального метода C++ по ABI Linux x86_64:
// неявный указатель `this` передаётся первым аргументом. Не используем заголовки и RTTI Karto,
// поскольку ros2 run сначала загружает эту библиотеку в свою программу запуска на Python.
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
