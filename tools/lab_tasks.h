// Copyright (c) 2026 liulikui (original author of PathLab)
// SPDX-License-Identifier: BSD-3-Clause

#ifndef PATHLAB_LAB_TASKS_H
#define PATHLAB_LAB_TASKS_H

#ifdef __cplusplus
extern "C" {
#endif

typedef void (*pathlab_lab_write)(const char* text, void* user);
int pathlab_example_c(pathlab_lab_write write, void* user);
int pathlab_test_c(pathlab_lab_write write, void* user);

#ifdef __cplusplus
}

#include <iosfwd>
#include <string_view>

int pathlab_example_cpp(std::ostream& output);
int pathlab_test_cpp(bool full, std::ostream& output);
int pathlab_bench_hierarchy(bool hpa, std::ostream& output);
int pathlab_lab_run(std::string_view mode, std::ostream& output);
#endif

#endif
