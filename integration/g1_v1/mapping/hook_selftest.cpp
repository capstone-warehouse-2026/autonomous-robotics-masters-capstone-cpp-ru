// Явно синтетическая проверка инструмента; не является доказательством замыкания контура.
#include <karto_sdk/Mapper.h>
int main() {
  karto::Mapper mapper;
  mapper.FireEndLoopClosure("SYNTHETIC INTERPOSITION SELFTEST ONLY");
}
