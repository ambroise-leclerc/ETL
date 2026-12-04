#include "harness.h"

// extern "C": with -ffreestanding Clang does not treat main specially and would mangle it
extern "C" int main(int argc, char **argv) { return etl_harness::run(argc, argv); }
