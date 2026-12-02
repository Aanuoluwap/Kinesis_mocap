// Compile-check harness: builds src/main.cpp against the stubs and runs setup() + a few loop()s.
#include "../../../src/main.cpp"
#include "../../../lib/vqf/vqf.cpp"
int main() { setup(); for (int i = 0; i < 1000; ++i) loop(); std::puts("main.cpp compiled and ran 1000 loop iterations"); }
