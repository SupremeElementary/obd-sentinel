// Pulls in your my_config.h, or the example when none exists yet (so the
// project still compiles straight after cloning).
#pragma once
#include "sentinel/explain.h"
#include "sentinel/pids.h"

#if __has_include("my_config.h")
#include "my_config.h"
#else
#include "config.example.h"
#endif
