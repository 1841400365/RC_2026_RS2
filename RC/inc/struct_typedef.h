#ifndef STRUCT_TYPEDEF_H
#define STRUCT_TYPEDEF_H

#include <stdint.h>

/* 直接复用标准头里的定宽整数类型，避免和 CMSIS/newlib 重定义冲突 */
typedef unsigned char bool_t;
typedef float fp32;
typedef double fp64;


#endif


