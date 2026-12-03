// Explicit synthetic instrumentation check; never loop-closure evidence.
#include <karto_sdk/Mapper.h>
int main() {
  karto::Mapper mapper;
  mapper.FireEndLoopClosure("SYNTHETIC INTERPOSITION SELFTEST ONLY");
}
